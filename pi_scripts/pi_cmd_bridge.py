#!/usr/bin/env python3
"""Raspberry Pi Remote Command Bridge Daemon.

Runs on the Pi (autostarted via systemd), connects to mavlink-router on
udpin:127.0.0.1:14553 as component 192, and listens for MAVLink 2 TUNNEL
commands from the Ground Station over the Pixhawk <-> DroneBridge ESP32 link.

Supports starting/stopping:
  1. geotag_vid_detection/pi_scout_runner.py
  2. pi_scripts/saketh.py

Streams stdout/stderr lines and process status back to the Ground Station.
"""

from __future__ import annotations

import argparse
import os
import queue
import signal
import subprocess
import sys
import threading
import time
from typing import Dict, Optional, Tuple

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "common"))
import remote_cmd_codec as rc  # noqa: E402

DIALECT = "ardupilotmega"


class ManagedProcess:
    """Manages a single subprocess and forwards its stdout/stderr lines."""

    def __init__(
        self,
        name: str,
        target_id: int,
        cmd: list[str],
        cwd: str,
        log_queue: "queue.Queue[Tuple[int, str]]",
        on_exit_cb,
    ) -> None:
        self.name = name
        self.target_id = target_id
        self.cmd = cmd
        self.cwd = cwd
        self._log_queue = log_queue
        self._on_exit_cb = on_exit_cb
        self._lock = threading.Lock()
        self._proc: Optional[subprocess.Popen] = None
        self.last_exit_code: Optional[int] = None

    def is_running(self) -> bool:
        with self._lock:
            return self._proc is not None and self._proc.poll() is None

    def start(self) -> Tuple[bool, str]:
        with self._lock:
            if self._proc is not None and self._proc.poll() is None:
                return False, f"{self.name} already running (pid={self._proc.pid})"
            if not os.path.isdir(self.cwd):
                return False, f"Missing directory: {self.cwd}"
            if not os.path.isfile(self.cmd[0]):
                return False, f"Missing python executable: {self.cmd[0]}"

            env = os.environ.copy()
            env["PYTHONUNBUFFERED"] = "1"
            try:
                self._proc = subprocess.Popen(
                    self.cmd,
                    cwd=self.cwd,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    bufsize=1,
                    env=env,
                )
                self.last_exit_code = None
            except Exception as exc:
                self._proc = None
                return False, f"Failed to start {self.name}: {exc}"

            proc = self._proc
            threading.Thread(
                target=self._reader_loop, args=(proc,), daemon=True
            ).start()
            return True, f"Started {self.name} (pid={proc.pid})"

    def stop(self) -> Tuple[bool, str]:
        with self._lock:
            proc = self._proc
            if proc is None or proc.poll() is not None:
                return False, f"{self.name} is not running"

        try:
            # Send SIGINT first so saketh.py / pi_scout_runner.py clean up safely
            sig = signal.SIGINT if os.name == "posix" else signal.CTRL_C_EVENT
            proc.send_signal(sig)
            try:
                proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                proc.terminate()
                try:
                    proc.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    proc.kill()
        except Exception as exc:
            return False, f"Error stopping {self.name}: {exc}"

        return True, f"Stopped {self.name}"

    def _enqueue_log(self, text: str) -> None:
        text = text.strip()
        if not text:
            return
        # Drop oldest if queue is full so memory stays bounded
        if self._log_queue.full():
            try:
                self._log_queue.get_nowait()
            except queue.Empty:
                pass
        try:
            self._log_queue.put_nowait((self.target_id, text))
        except queue.Full:
            pass

    def _reader_loop(self, proc: subprocess.Popen) -> None:
        assert proc.stdout is not None
        try:
            for line in proc.stdout:
                self._enqueue_log(line)
        except Exception as exc:
            self._enqueue_log(f"[reader error] {exc}")
        finally:
            code = proc.wait()
            with self._lock:
                self.last_exit_code = code
            self._enqueue_log(f"[{self.name} exited with code {code}]")
            self._on_exit_cb()


class PiCommandBridge:
    def __init__(self, conn_str: str, base_dir: str) -> None:
        self.conn_str = conn_str
        self.base_dir = os.path.abspath(os.path.expanduser(base_dir))
        self.master = mavutil.mavlink_connection(
            conn_str,
            source_system=1,
            source_component=rc.COMP_PI_BRIDGE,
            dialect=DIALECT,
        )
        self._tx_lock = threading.Lock()
        self._running = True
        self._log_queue: "queue.Queue[Tuple[int, str]]" = queue.Queue(maxsize=200)
        self._recent_cmds: Dict[Tuple[int, int], float] = {}
        self._seq_out = 0

        venv_py = os.path.join(self.base_dir, ".venv", "bin", "python")
        venv_py3 = os.path.join(self.base_dir, ".venv", "bin", "python3")
        py_scout = venv_py if os.path.isfile(venv_py) else sys.executable
        py_mission = venv_py3 if os.path.isfile(venv_py3) else py_scout

        self.scout = ManagedProcess(
            name="pi_scout_runner",
            target_id=rc.TARGET_SCOUT,
            cmd=[
                py_scout,
                "-u",
                "pi_scout_runner.py",
                "--port",
                "udpin:127.0.0.1:14551",
                "--ctrl-port",
                "14560",
                "--model",
                "models/yolo26n_640_ncnn_model",
                "--fps",
                "6",
            ],
            cwd=os.path.join(self.base_dir, "geotag_vid_detection"),
            log_queue=self._log_queue,
            on_exit_cb=self.send_status,
        )
        self.mission = ManagedProcess(
            name="saketh",
            target_id=rc.TARGET_MISSION,
            cmd=[
                py_mission,
                "-u",
                "saketh.py",
                "--kml",
                "cricket_ground.kml",
                "--conn",
                "udpin:127.0.0.1:14552",
                "--vision-port",
                "14560",
                "--alt",
                "10",
            ],
            cwd=os.path.join(self.base_dir, "pi_scripts"),
            log_queue=self._log_queue,
            on_exit_cb=self.send_status,
        )

    def _next_seq(self) -> int:
        self._seq_out = (self._seq_out + 1) & 0xFF
        return self._seq_out

    def send_tunnel(self, payload: bytes) -> None:
        padded = list(payload[: rc.TUNNEL_MAX_PAYLOAD])
        if len(padded) < rc.TUNNEL_MAX_PAYLOAD:
            padded.extend([0] * (rc.TUNNEL_MAX_PAYLOAD - len(padded)))
        with self._tx_lock:
            self.master.mav.tunnel_send(
                0,
                0,
                rc.TUNNEL_PAYLOAD_TYPE,
                len(payload),
                padded,
            )

    def send_status(self) -> None:
        payload = rc.make_status(
            scout_running=self.scout.is_running(),
            scout_code=self.scout.last_exit_code,
            mission_running=self.mission.is_running(),
            mission_code=self.mission.last_exit_code,
            seq=self._next_seq(),
        )
        self.send_tunnel(payload)

    def _handle_tunnel(self, payload: bytes) -> None:
        frame = rc.unpack_frame(payload)
        if not frame or frame["type"] != rc.MSG_CMD:
            return
        cmd_id = rc.parse_cmd(frame["body"])
        if cmd_id is None:
            return
        seq = frame["seq"]

        # Deduplicate retransmitted commands within 3 seconds
        now = time.time()
        key = (cmd_id, seq)
        if cmd_id != rc.CMD_GET_STATUS and now - self._recent_cmds.get(key, 0.0) < 3.0:
            return
        self._recent_cmds[key] = now
        # Prune old keys
        self._recent_cmds = {k: t for k, t in self._recent_cmds.items() if now - t < 10.0}

        print(f"[bridge] Received {rc.CMD_NAMES.get(cmd_id, cmd_id)} (seq={seq})")

        if cmd_id == rc.CMD_START_SCOUT:
            ok, note = self.scout.start()
        elif cmd_id == rc.CMD_STOP_SCOUT:
            ok, note = self.scout.stop()
        elif cmd_id == rc.CMD_START_MISSION:
            ok, note = self.mission.start()
        elif cmd_id == rc.CMD_STOP_MISSION:
            ok, note = self.mission.stop()
        elif cmd_id == rc.CMD_GET_STATUS:
            ok, note = True, "Status"
        else:
            ok, note = False, f"Unknown cmd {cmd_id}"

        print(f"[bridge] -> ok={ok}: {note}")
        self.send_tunnel(rc.make_ack(cmd_id, seq, ok, note))
        self.send_status()

    def _heartbeat_and_status_loop(self) -> None:
        while self._running:
            with self._tx_lock:
                self.master.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                    mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                    0,
                    0,
                    0,
                )
            self.send_status()
            time.sleep(1.0)

    def _log_sender_loop(self) -> None:
        while self._running:
            try:
                target_id, line = self._log_queue.get(timeout=0.2)
            except queue.Empty:
                continue
            payload = rc.make_log(target_id, line, seq=self._next_seq())
            self.send_tunnel(payload)
            # Rate limit to ~12 log lines/sec so we don't saturate ESP-NOW
            time.sleep(0.08)

    def run(self) -> None:
        print(f"[bridge] Listening on {self.conn_str} (base_dir={self.base_dir})")
        threading.Thread(target=self._heartbeat_and_status_loop, daemon=True).start()
        threading.Thread(target=self._log_sender_loop, daemon=True).start()

        try:
            while self._running:
                msg = self.master.recv_match(blocking=True, timeout=0.5)
                if msg is None:
                    continue
                if msg.get_type() == "TUNNEL" and msg.payload_type == rc.TUNNEL_PAYLOAD_TYPE:
                    self._handle_tunnel(bytes(msg.payload[: msg.payload_length]))
        except KeyboardInterrupt:
            print("\n[bridge] Shutting down...")
        finally:
            self._running = False
            if self.mission.is_running():
                self.mission.stop()
            if self.scout.is_running():
                self.scout.stop()


def main() -> None:
    default_base = os.path.abspath(
        os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
    )
    parser = argparse.ArgumentParser(description="Pi Remote Command Bridge")
    parser.add_argument(
        "--conn",
        default="udpin:127.0.0.1:14553",
        help="pymavlink connection to mavlink-router (default udpin:127.0.0.1:14553)",
    )
    parser.add_argument(
        "--base-dir",
        default=default_base,
        help=f"Repo root on the Pi (default: {default_base})",
    )
    args = parser.parse_args()
    PiCommandBridge(args.conn, args.base_dir).run()


if __name__ == "__main__":
    main()

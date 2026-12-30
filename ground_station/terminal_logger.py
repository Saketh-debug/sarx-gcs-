#!/usr/bin/env python3
"""Active, formatted terminal log recorder for the SARX Ground Station.

Stores live terminal outputs from every script run (Vision, Mission, Remote Pi
Shell), Pixhawk STATUSTEXT messages, and Ground Station events into a structured
per-session directory on the ground station laptop:

    ground_station/logs/<YYYY-MM-DD_HH-MM-SS>_<mode>/
      session_info.txt
      combined_session.log
      pixhawk_statustext.log
      vision/
        01_<timestamp>_<script>.log
      mission/
        01_<timestamp>_<script>.log
      shell/
        shell_commands.log

Every write is UTF-8 encoded, ANSI-stripped, thread-safe, and immediately flushed
to disk so logs are preserved even if the ground station exits abruptly.
"""

from __future__ import annotations

import atexit
import os
import re
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field
from datetime import datetime
from typing import Any, Dict, List, Optional, TextIO, Tuple

# Default base directory right next to ground_station/snapshots/
DEFAULT_LOGS_ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")

_ANSI_ESCAPE_RE = re.compile(r"\x1B(?:[@-Z\\-_]|\[[0-?]*[ -/]*[@-~])")
_EXIT_CODE_RE = re.compile(r"\[(?P<name>.+?)\s+exited with code\s+(?P<code>-?\d+)\]")
_SAFE_NAME_RE = re.compile(r"[^A-Za-z0-9_.-]+")

_RULE = "=" * 80


def _sanitize_name(raw: str, fallback: str = "script") -> str:
    """Turn a script filename into a safe, clean filename stem."""
    base = os.path.basename(str(raw or "").strip())
    if base.lower().endswith(".py"):
        base = base[:-3]
    clean = _SAFE_NAME_RE.sub("_", base).strip("._-")
    return clean or fallback


def _strip_ansi(text: str) -> str:
    return _ANSI_ESCAPE_RE.sub("", text)


def _ts_full(now: Optional[float] = None) -> str:
    dt = datetime.fromtimestamp(time.time() if now is None else now)
    return dt.strftime("%Y-%m-%d %H:%M:%S")


def _ts_ms(now: Optional[float] = None) -> str:
    dt = datetime.fromtimestamp(time.time() if now is None else now)
    return dt.strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]


def _ts_file(now: Optional[float] = None) -> str:
    dt = datetime.fromtimestamp(time.time() if now is None else now)
    return dt.strftime("%Y-%m-%d_%H-%M-%S")


def _format_duration(seconds: float) -> str:
    secs = max(0.0, float(seconds))
    if secs < 60.0:
        return f"{secs:.1f}s"
    mins, rem = divmod(int(round(secs)), 60)
    hours, mins = divmod(mins, 60)
    if hours > 0:
        return f"{hours}h {mins:02d}m {rem:02d}s"
    return f"{mins}m {rem:02d}s"


def open_directory_in_os(path: str) -> Tuple[bool, str]:
    """Open a directory in the host OS file manager (Windows Explorer, Finder, etc.)."""
    target = os.path.abspath(path)
    if not os.path.isdir(target):
        try:
            os.makedirs(target, exist_ok=True)
        except OSError as exc:
            return False, f"Cannot create logs folder: {exc}"
    try:
        if sys.platform == "win32":
            os.startfile(target)  # type: ignore[attr-defined]
        elif sys.platform == "darwin":
            subprocess.Popen(["open", target])
        else:
            subprocess.Popen(["xdg-open", target])
        return True, target
    except Exception as exc:
        return False, f"Failed to open folder: {exc}"


@dataclass
class _ScriptRun:
    channel: str  # "vision" or "mission"
    run_index: int
    script_name: str
    command_preview: str
    trigger: str
    path: str
    rel_path: str
    started_at: float
    started_at_str: str
    fh: Optional[TextIO] = None
    line_count: int = 0
    exit_code: Optional[int] = None
    status_stopped: bool = False
    finalized: bool = False
    ended_at: Optional[float] = None
    ended_at_str: Optional[str] = None
    end_reason: str = ""
    meta_extra: Dict[str, str] = field(default_factory=dict)

    def to_summary(self) -> Dict[str, Any]:
        return {
            "channel": self.channel,
            "run_index": self.run_index,
            "script": self.script_name,
            "command": self.command_preview,
            "trigger": self.trigger,
            "path": self.path,
            "rel_path": self.rel_path,
            "started_at": self.started_at_str,
            "ended_at": self.ended_at_str,
            "exit_code": self.exit_code,
            "line_count": self.line_count,
            "active": not self.finalized,
            "end_reason": self.end_reason,
        }


class TerminalSessionLogger:
    """Thread-safe active logger writing structured terminal output files to disk."""

    def __init__(
        self,
        mode: str = "ground",
        base_dir: Optional[str] = None,
        connection_summary: str = "Disconnected",
        auto_register_atexit: bool = True,
    ) -> None:
        self._lock = threading.RLock()
        self.mode = _sanitize_name(mode, fallback="ground")
        self.base_dir = os.path.abspath(base_dir or DEFAULT_LOGS_ROOT)
        now = time.time()
        self.started_at = now
        self.started_at_str = _ts_full(now)
        self.session_id = f"{_ts_file(now)}_{self.mode}"
        self.session_dir = self._allocate_unique_session_dir(self.session_id)
        self.session_id = os.path.basename(self.session_dir)

        self._vision_dir = os.path.join(self.session_dir, "vision")
        self._mission_dir = os.path.join(self.session_dir, "mission")
        self._shell_dir = os.path.join(self.session_dir, "shell")
        for d in (self.session_dir, self._vision_dir, self._mission_dir, self._shell_dir):
            os.makedirs(d, exist_ok=True)

        self.combined_path = os.path.join(self.session_dir, "combined_session.log")
        self.statustext_path = os.path.join(self.session_dir, "pixhawk_statustext.log")
        self.shell_path = os.path.join(self._shell_dir, "shell_commands.log")
        self.info_path = os.path.join(self.session_dir, "session_info.txt")

        self._connection_summary = connection_summary or "Disconnected"
        self._closed = False
        self._total_lines = 0
        self._seen_survivors: set[int] = set()
        self._connections_history: List[str] = []

        # Per-channel script run state
        self._run_counters: Dict[str, int] = {"vision": 0, "mission": 0}
        self._active_runs: Dict[str, Optional[_ScriptRun]] = {"vision": None, "mission": None}
        self._run_history: List[_ScriptRun] = []
        self._last_running_state: Dict[str, bool] = {"vision": False, "mission": False}
        self._last_gs_start_ts: Dict[str, float] = {"vision": 0.0, "mission": 0.0}

        # Open persistent session-wide files
        self._combined_fh: Optional[TextIO] = self._open_append(self.combined_path)
        self._statustext_fh: Optional[TextIO] = None
        self._shell_fh: Optional[TextIO] = None
        self._statustext_lines = 0
        self._shell_lines = 0
        self._shell_cmd_count = 0

        self._write_combined_header()
        self._write_session_info(ended=False)

        if auto_register_atexit:
            atexit.register(self.close)

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------
    def _allocate_unique_session_dir(self, base_id: str) -> str:
        os.makedirs(self.base_dir, exist_ok=True)
        candidate = os.path.join(self.base_dir, base_id)
        if not os.path.exists(candidate):
            return candidate
        suffix = 2
        while os.path.exists(f"{candidate}_{suffix}"):
            suffix += 1
        return f"{candidate}_{suffix}"

    @staticmethod
    def _open_append(path: str) -> Optional[TextIO]:
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            return open(path, "a", encoding="utf-8", errors="replace", newline="\n")
        except OSError:
            return None

    def _safe_write(self, fh: Optional[TextIO], text: str) -> None:
        if fh is None or fh.closed:
            return
        try:
            fh.write(text)
            fh.flush()
        except OSError:
            pass

    def _write_combined_header(self) -> None:
        header = (
            f"{_RULE}\n"
            "SARX GROUND STATION — COMBINED SESSION TERMINAL LOG\n"
            f"{_RULE}\n"
            f"Session     : {self.session_id}\n"
            f"Mode        : {self.mode}\n"
            f"Started At  : {self.started_at_str}\n"
            f"Logs Folder : {self.session_dir}\n"
            f"{_RULE}\n\n"
        )
        self._safe_write(self._combined_fh, header)

    def _write_combined_line(self, channel: str, tag: str, text: str, ts: Optional[float] = None) -> None:
        clean = _strip_ansi(str(text)).replace("\r\n", "\n").replace("\r", "\n").rstrip("\n")
        if not clean:
            return
        stamp = _ts_ms(ts)
        ch_lbl = channel.upper().ljust(10)
        for part in clean.split("\n"):
            self._safe_write(self._combined_fh, f"[{stamp}] [{ch_lbl}] [{tag}] {part}\n")
            self._total_lines += 1

    def _ensure_statustext_fh(self) -> Optional[TextIO]:
        if self._statustext_fh is None:
            self._statustext_fh = self._open_append(self.statustext_path)
            if self._statustext_fh is not None:
                self._safe_write(
                    self._statustext_fh,
                    (
                        f"{_RULE}\n"
                        "SARX GROUND STATION — PIXHAWK STATUSTEXT LOG\n"
                        f"{_RULE}\n"
                        f"Session     : {self.session_id}\n"
                        f"Started At  : {self.started_at_str}\n"
                        f"{_RULE}\n\n"
                    ),
                )
        return self._statustext_fh

    def _ensure_shell_fh(self) -> Optional[TextIO]:
        if self._shell_fh is None:
            self._shell_fh = self._open_append(self.shell_path)
            if self._shell_fh is not None:
                self._safe_write(
                    self._shell_fh,
                    (
                        f"{_RULE}\n"
                        "SARX GROUND STATION — REMOTE PI SHELL LOG\n"
                        f"{_RULE}\n"
                        f"Session     : {self.session_id}\n"
                        f"Started At  : {self.started_at_str}\n"
                        f"{_RULE}\n\n"
                    ),
                )
        return self._shell_fh

    def _write_session_info(self, ended: bool = False) -> None:
        now = time.time()
        lines = [
            _RULE,
            "SARX GROUND STATION — LOG SESSION SUMMARY",
            _RULE,
            f"Session ID   : {self.session_id}",
            f"Mode         : {self.mode}",
            f"Session Dir  : {self.session_dir}",
            f"Started At   : {self.started_at_str}",
            f"Status       : {'CLOSED' if ended else 'ACTIVE'}",
            f"Ended At     : {_ts_full(now) if ended else '(in progress)'}",
            f"Duration     : {_format_duration(now - self.started_at)}",
            f"Connection   : {self._connection_summary}",
            f"Total Lines  : {self._total_lines}",
            f"Shell Cmds   : {self._shell_cmd_count} ({self._shell_lines} lines)",
            f"STATUSTEXT   : {self._statustext_lines} lines",
            "",
            "Script Runs:",
        ]
        if not self._run_history:
            lines.append("  (none yet)")
        else:
            for r in self._run_history:
                state = "RUNNING" if not r.finalized else f"EXITED ({r.exit_code if r.exit_code is not None else '?'})"
                lines.append(
                    f"  - [{r.channel.upper()} #{r.run_index:02d}] {r.script_name} | {state} | "
                    f"{r.line_count} lines | {r.rel_path}"
                )
        if self._connections_history:
            lines.append("")
            lines.append("Connections:")
            for c in self._connections_history[-20:]:
                lines.append(f"  - {c}")
        lines.append(_RULE)

        tmp_path = self.info_path + ".tmp"
        try:
            with open(tmp_path, "w", encoding="utf-8", errors="replace", newline="\n") as f:
                f.write("\n".join(lines) + "\n")
                f.flush()
            os.replace(tmp_path, self.info_path)
        except OSError:
            pass

    def _channel_dir(self, channel: str) -> str:
        return self._vision_dir if channel == "vision" else self._mission_dir

    def _start_run_locked(
        self,
        channel: str,
        script_name: str,
        command_preview: str = "",
        trigger: str = "ground_station",
    ) -> _ScriptRun:
        if self._closed:
            raise RuntimeError("Logger is closed")
        prev = self._active_runs.get(channel)
        if prev is not None and not prev.finalized:
            self._finalize_run_locked(prev, reason="superseded by new run")

        self._run_counters[channel] = self._run_counters.get(channel, 0) + 1
        idx = self._run_counters[channel]
        now = time.time()
        safe_script = _sanitize_name(script_name, fallback=channel)
        fname = f"{idx:02d}_{_ts_file(now)}_{safe_script}.log"
        ch_dir = self._channel_dir(channel)
        path = os.path.join(ch_dir, fname)
        rel_path = os.path.relpath(path, self.session_dir).replace("\\", "/")

        fh = self._open_append(path)
        run = _ScriptRun(
            channel=channel,
            run_index=idx,
            script_name=script_name or safe_script,
            command_preview=command_preview or script_name or safe_script,
            trigger=trigger,
            path=path,
            rel_path=rel_path,
            started_at=now,
            started_at_str=_ts_full(now),
            fh=fh,
        )
        header = (
            f"{_RULE}\n"
            "SARX GROUND STATION — SCRIPT TERMINAL LOG\n"
            f"{_RULE}\n"
            f"Session     : {self.session_id}\n"
            f"Channel     : {channel.upper()} (Run #{idx:02d})\n"
            f"Script      : {run.script_name}\n"
            f"Command     : {run.command_preview}\n"
            f"Trigger     : {trigger}\n"
            f"Connection  : {self._connection_summary}\n"
            f"Started At  : {run.started_at_str}\n"
            f"{_RULE}\n\n"
        )
        self._safe_write(fh, header)
        self._active_runs[channel] = run
        self._run_history.append(run)
        self._write_session_info(ended=False)
        return run

    def _finalize_run_locked(self, run: _ScriptRun, reason: str = "exited") -> None:
        if run.finalized:
            return
        now = time.time()
        run.finalized = True
        run.ended_at = now
        run.ended_at_str = _ts_full(now)
        run.end_reason = reason
        exit_str = str(run.exit_code) if run.exit_code is not None else "unknown"
        footer = (
            f"\n{_RULE}\n"
            f"Ended At    : {run.ended_at_str}\n"
            f"Duration    : {_format_duration(now - run.started_at)}\n"
            f"Exit Code   : {exit_str}\n"
            f"Reason      : {reason}\n"
            f"Lines Saved : {run.line_count}\n"
            f"{_RULE}\n"
        )
        self._safe_write(run.fh, footer)
        if run.fh is not None:
            try:
                run.fh.close()
            except OSError:
                pass
            run.fh = None
        if self._active_runs.get(run.channel) is run:
            self._active_runs[run.channel] = None
        self._write_session_info(ended=False)

    def _write_run_line_locked(
        self,
        channel: str,
        tag: str,
        text: str,
        auto_script_name: Optional[str] = None,
        allow_create: bool = True,
    ) -> Optional[_ScriptRun]:
        clean = _strip_ansi(str(text)).replace("\r\n", "\n").replace("\r", "\n").rstrip("\n")
        if not clean:
            return None
        now = time.time()
        stamp = _ts_ms(now)

        run = self._active_runs.get(channel)
        if (run is None or run.finalized) and allow_create:
            fallback_script = auto_script_name or (
                "vision_stream" if channel == "vision" else "mission_stream"
            )
            run = self._start_run_locked(
                channel=channel,
                script_name=fallback_script,
                command_preview="(attached to live output stream)",
                trigger="live_stream",
            )

        if run is not None and not run.finalized:
            for part in clean.split("\n"):
                self._safe_write(run.fh, f"[{stamp}] [{tag}] {part}\n")
                run.line_count += 1

        self._write_combined_line(channel, tag, clean, ts=now)
        return run

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------
    def record_connection(
        self,
        connected: bool,
        port: str = "",
        baud: int = 0,
        mp_udp_port: int = 0,
        udp_mode: str = "",
        note: str = "",
    ) -> None:
        with self._lock:
            if self._closed:
                return
            if connected:
                summary = f"{port} @ {baud}"
                if mp_udp_port:
                    summary += f" (MP UDP {mp_udp_port}, {udp_mode})"
                self._connection_summary = summary
                self._connections_history.append(f"{_ts_full()} CONNECTED {summary}")
                self._write_combined_line("SYSTEM", "CONNECT", note or f"Connected {summary}")
            else:
                self._connections_history.append(f"{_ts_full()} DISCONNECTED")
                self._connection_summary = "Disconnected"
                self._write_combined_line("SYSTEM", "DISCONNECT", note or "Disconnected")
                # Finalize any still-open runs on disconnect so their files are cleanly closed
                for ch in ("vision", "mission"):
                    run = self._active_runs.get(ch)
                    if run is not None and not run.finalized:
                        self._finalize_run_locked(run, reason="link disconnected")
                    self._last_running_state[ch] = False
            self._write_session_info(ended=False)

    def record_script_start(
        self,
        channel: str,
        script_name: str,
        args_list: Optional[List[str]] = None,
        trigger: str = "ground_station",
    ) -> Optional[Dict[str, Any]]:
        if channel not in ("vision", "mission"):
            return None
        with self._lock:
            if self._closed:
                return None
            if channel == "vision":
                self._seen_survivors.clear()
            cmd_preview = " ".join([script_name] + [str(a) for a in (args_list or [])]).strip()
            run = self._start_run_locked(
                channel=channel,
                script_name=script_name,
                command_preview=cmd_preview,
                trigger=trigger,
            )
            self._last_gs_start_ts[channel] = time.time()
            self._write_run_line_locked(
                channel,
                "CMD",
                f"Dispatched START -> {cmd_preview}",
                allow_create=False,
            )
            return run.to_summary()

    def record_script_stop_requested(self, channel: str, reason: str = "stop requested") -> None:
        if channel not in ("vision", "mission"):
            return
        with self._lock:
            if self._closed:
                return
            self._write_run_line_locked(
                channel,
                "CMD",
                f"Dispatched STOP ({reason})",
                allow_create=False,
            )

    def record_process_status(
        self,
        scout_running: bool,
        scout_code: Optional[int],
        mission_running: bool,
        mission_code: Optional[int],
        scout_script_hint: str = "vision_script",
        mission_script_hint: str = "mission_script",
    ) -> bool:
        """Track Pi process running/stopped edges. Returns True if run state changed."""
        changed = False
        now = time.time()
        with self._lock:
            if self._closed:
                return False
            pairs = (
                ("vision", bool(scout_running), scout_code, scout_script_hint),
                ("mission", bool(mission_running), mission_code, mission_script_hint),
            )
            for ch, running, code, hint in pairs:
                was_running = self._last_running_state[ch]
                self._last_running_state[ch] = running
                run = self._active_runs.get(ch)

                if running and not was_running:
                    # External/SSH start detected (Ground Station didn't just open a run)
                    if run is None or run.finalized:
                        if (now - self._last_gs_start_ts[ch]) > 5.0:
                            self._start_run_locked(
                                channel=ch,
                                script_name=hint,
                                command_preview="(started externally on Pi)",
                                trigger="external_status",
                            )
                            changed = True
                elif not running:
                    if run is not None and not run.finalized:
                        if code is not None:
                            run.exit_code = int(code)
                        if was_running:
                            # Mark stopped but DO NOT close yet so trailing rate-limited
                            # MSG_LOG lines from pi_cmd_bridge still land in this run file.
                            run.status_stopped = True
                            self._write_run_line_locked(
                                ch,
                                "STATUS",
                                f"Process reported STOPPED (exit={code if code is not None else '?'})",
                                allow_create=False,
                            )
                            self._write_session_info(ended=False)
                            changed = True
        return changed

    def record_log_line(
        self,
        target: int,
        line: str,
        script_hint: Optional[str] = None,
    ) -> Optional[Dict[str, Any]]:
        """Record one live MSG_LOG line from Pi.

        target: 1 = Vision (SCOUT), 2 = Mission (MISSION), 3 = Shell (SHELL), other = System.
        """
        with self._lock:
            if self._closed:
                return None
            clean = _strip_ansi(str(line)).replace("\r\n", "\n").replace("\r", "\n").rstrip("\n")
            if not clean:
                return None

            if target == 1 or target == 2:
                channel = "vision" if target == 1 else "mission"
                run = self._write_run_line_locked(
                    channel,
                    "OUT",
                    clean,
                    auto_script_name=script_hint,
                    allow_create=True,
                )
                # Detect Pi's explicit process-exit marker: "[<name> exited with code <N>]"
                m = _EXIT_CODE_RE.search(clean)
                if m and run is not None and not run.finalized:
                    try:
                        run.exit_code = int(m.group("code"))
                    except ValueError:
                        pass
                    self._finalize_run_locked(run, reason="process exited")
                    return run.to_summary()
                return None

            if target == 3:
                now = time.time()
                stamp = _ts_ms(now)
                fh = self._ensure_shell_fh()
                for part in clean.split("\n"):
                    self._safe_write(fh, f"[{stamp}] [OUT] {part}\n")
                    self._shell_lines += 1
                self._write_combined_line("SHELL", "OUT", clean, ts=now)
                return None

            self._write_combined_line("BRIDGE", "OUT", clean)
            return None

    def record_shell_command(self, cmd_text: str) -> None:
        cleaned = str(cmd_text or "").strip()
        if not cleaned:
            return
        with self._lock:
            if self._closed:
                return
            now = time.time()
            stamp = _ts_ms(now)
            self._shell_cmd_count += 1
            fh = self._ensure_shell_fh()
            self._safe_write(
                fh,
                f"\n--- Command #{self._shell_cmd_count} @ {_ts_full(now)} ---\n"
                f"[{stamp}] [CMD] $ {cleaned}\n",
            )
            self._write_combined_line("SHELL", "CMD", f"$ {cleaned}", ts=now)
            self._write_session_info(ended=False)

    def record_ack(self, cmd_id: int, ok: bool, note: str, cmd_name: str = "") -> None:
        tag = "ACK OK" if ok else "ACK ERR"
        label = f"{cmd_name}: {note}" if cmd_name and note else (note or cmd_name)
        with self._lock:
            if self._closed:
                return
            if cmd_id in (1, 2):  # START_SCOUT / STOP_SCOUT
                run = self._write_run_line_locked("vision", tag, label, allow_create=False)
                if cmd_id == 1 and not ok and run is not None and not run.finalized:
                    self._finalize_run_locked(run, reason=f"start failed: {note or 'rejected'}")
            elif cmd_id in (3, 4):  # START_MISSION / STOP_MISSION
                run = self._write_run_line_locked("mission", tag, label, allow_create=False)
                if cmd_id == 3 and not ok and run is not None and not run.finalized:
                    self._finalize_run_locked(run, reason=f"start failed: {note or 'rejected'}")
            elif cmd_id in (10, 11):  # SHELL_EXEC / SHELL_CANCEL
                now = time.time()
                fh = self._ensure_shell_fh()
                self._safe_write(fh, f"[{_ts_ms(now)}] [{tag}] {label}\n")
                self._write_combined_line("SHELL", tag, label, ts=now)
            else:
                self._write_combined_line("BRIDGE", tag, label)

    def record_survivor(
        self,
        survivor_id: int,
        lat: float,
        lon: float,
        conf: float = 0.0,
    ) -> None:
        with self._lock:
            if self._closed:
                return
            if survivor_id in self._seen_survivors:
                return
            self._seen_survivors.add(survivor_id)
            line = (
                f"[SURVIVOR #{int(survivor_id):02d}] "
                f"lat={float(lat):.7f}, lon={float(lon):.7f} (conf={float(conf):.2f})"
            )
            self._write_run_line_locked("vision", "SURVIVOR", line, allow_create=False)

    def record_statustext(self, text: str) -> None:
        clean = _strip_ansi(str(text)).replace("\r\n", "\n").replace("\r", "\n").strip()
        if not clean:
            return
        with self._lock:
            if self._closed:
                return
            now = time.time()
            fh = self._ensure_statustext_fh()
            self._safe_write(fh, f"[{_ts_ms(now)}] {clean}\n")
            self._statustext_lines += 1
            self._write_combined_line("STATUSTEXT", "FC", clean, ts=now)

    def record_system(self, tag: str, text: str) -> None:
        with self._lock:
            if self._closed:
                return
            self._write_combined_line("SYSTEM", tag.upper(), text)

    def get_status(self) -> Dict[str, Any]:
        with self._lock:
            files: List[Dict[str, Any]] = []
            for root, _dirs, filenames in os.walk(self.session_dir):
                for fn in sorted(filenames):
                    if fn.endswith(".tmp"):
                        continue
                    fp = os.path.join(root, fn)
                    rel = os.path.relpath(fp, self.session_dir).replace("\\", "/")
                    try:
                        sz = os.path.getsize(fp)
                    except OSError:
                        sz = 0
                    files.append({"rel_path": rel, "size_bytes": sz})
            files.sort(key=lambda item: item["rel_path"])

            return {
                "enabled": not self._closed,
                "session_id": self.session_id,
                "mode": self.mode,
                "session_dir": self.session_dir,
                "base_dir": self.base_dir,
                "started_at": self.started_at_str,
                "total_lines": self._total_lines,
                "statustext_lines": self._statustext_lines,
                "shell_lines": self._shell_lines,
                "shell_commands": self._shell_cmd_count,
                "active_runs": {
                    ch: (run.to_summary() if run is not None and not run.finalized else None)
                    for ch, run in self._active_runs.items()
                },
                "runs": [r.to_summary() for r in self._run_history[-25:]],
                "file_count": len(files),
                "files": files,
            }

    def resolve_safe_log_path(self, rel_path: str) -> Optional[str]:
        """Resolve a relative path inside the active session_dir (blocks traversal)."""
        cleaned = str(rel_path or "").replace("\\", "/").lstrip("/")
        if not cleaned:
            return None
        candidate = os.path.normpath(os.path.join(self.session_dir, cleaned))
        session_abs = os.path.abspath(self.session_dir)
        if not (candidate == session_abs or candidate.startswith(session_abs + os.sep)):
            return None
        if not os.path.isfile(candidate):
            return None
        return candidate

    def open_session_folder(self) -> Tuple[bool, str]:
        return open_directory_in_os(self.session_dir)

    def close(self) -> None:
        with self._lock:
            if self._closed:
                return
            for ch in ("vision", "mission"):
                run = self._active_runs.get(ch)
                if run is not None and not run.finalized:
                    self._finalize_run_locked(run, reason="ground station closed")
            self._write_combined_line("SYSTEM", "CLOSE", "Ground station session closed")
            self._write_session_info(ended=True)
            for fh in (self._combined_fh, self._statustext_fh, self._shell_fh):
                if fh is not None and not fh.closed:
                    try:
                        fh.flush()
                        fh.close()
                    except OSError:
                        pass
            self._combined_fh = None
            self._statustext_fh = None
            self._shell_fh = None
            self._closed = True

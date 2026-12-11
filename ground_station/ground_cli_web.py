#!/usr/bin/env python3
"""Ground Station CLI + Web Launcher (built on SerialMavlinkBridge).

Opens the Ground ESP32 COM port once, forwards raw MAVLink to Mission Planner
on UDP 127.0.0.1:14550, serves a simple HTML button panel on http://127.0.0.1:8080,
and provides a guided.py-style interactive CLI.
"""

from __future__ import annotations

import argparse
import base64
from collections import deque
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import math
import os
import queue
import shlex
import socket
import sys
import threading
import time
import zlib
from typing import Any, Callable, Deque, Dict, Optional, Tuple

import serial
import serial.tools.list_ports
from pymavlink.dialects.v20 import ardupilotmega as mavlink2
try:
    from pymavlink import mavutil
except Exception:
    mavutil = None

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, SCRIPT_DIR)
sys.path.insert(0, os.path.join(SCRIPT_DIR, "..", "common"))

import remote_cmd_codec as rc  # noqa: E402


def _haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Great-circle distance in meters between two lat/lon points."""
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2.0 * r * math.asin(min(1.0, math.sqrt(a)))


class SerialMavlinkBridge:
    """Bridges Ground ESP32 COM port <-> Mission Planner UDP & TUNNEL codec."""

    def __init__(
        self,
        port: str,
        baud: int,
        mp_udp_port: int,
        on_event: Callable[[Dict[str, Any]], None],
    ) -> None:
        self.port = port
        self.baud = baud
        self.mp_udp_port = mp_udp_port
        self._on_event = on_event

        self._ser: Optional[serial.Serial] = None
        self._udp: Optional[socket.socket] = None
        self._tx_lock = threading.Lock()
        self._running = False

        self._mav_tx = mavlink2.MAVLink(None, srcSystem=255, srcComponent=190)
        self._mav_rx = mavlink2.MAVLink(None)
        self._seq = 0
        self._pending_acks: Dict[int, Any] = {}
        self._rx_parse_queue: "queue.Queue[bytes]" = queue.Queue(maxsize=512)
        self._ser_rx_bytes = 0
        self._ser_tx_bytes = 0
        self._udp_rx_bytes = 0
        self._udp_tx_bytes = 0
        self._home_lat: Optional[float] = None
        self._home_lon: Optional[float] = None
        self._cur_lat: Optional[float] = None
        self._cur_lon: Optional[float] = None
        self._tlm: Dict[str, Optional[float]] = {
            "alt": None,
            "groundspeed": None,
            "dist_wp": None,
            "yaw": None,
            "vspeed": None,
            "dist_mav": None,
        }

    def start(self) -> None:
        self._ser = serial.Serial(self.port, self.baud, timeout=0.01)
        self._udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._udp.bind(("127.0.0.1", 0))
        self._udp.settimeout(0.2)
        self._running = True

        threading.Thread(target=self._serial_rx_loop, daemon=True).start()
        threading.Thread(target=self._mav_parse_loop, daemon=True).start()
        threading.Thread(target=self._udp_rx_loop, daemon=True).start()
        threading.Thread(target=self._stats_loop, daemon=True).start()

    def stop(self) -> None:
        self._running = False
        if self._udp is not None:
            try:
                self._udp.close()
            except Exception:
                pass
            self._udp = None
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None

    def _write_serial(self, data: bytes) -> None:
        if not self._ser or not self._running:
            return
        with self._tx_lock:
            try:
                self._ser.write(data)
                self._ser_tx_bytes += len(data)
            except Exception as exc:
                self._on_event({"kind": "error", "text": f"Serial write error: {exc}"})

    def _serial_rx_loop(self) -> None:
        assert self._ser is not None
        assert self._udp is not None
        mp_addr = ("127.0.0.1", self.mp_udp_port)

        while self._running:
            try:
                waiting = self._ser.in_waiting
                chunk = self._ser.read(min(waiting, 4096) if waiting > 0 else 1)
            except Exception as exc:
                if self._running:
                    self._on_event({"kind": "error", "text": f"Serial read error: {exc}"})
                break
            if not chunk:
                continue

            self._ser_rx_bytes += len(chunk)

            if self.mp_udp_port > 0:
                try:
                    sent = self._udp.sendto(chunk, mp_addr)
                    self._udp_tx_bytes += sent
                except Exception:
                    pass

            if self._rx_parse_queue.full():
                try:
                    self._rx_parse_queue.get_nowait()
                except queue.Empty:
                    pass
            try:
                self._rx_parse_queue.put_nowait(chunk)
            except queue.Full:
                pass

    def _mav_parse_loop(self) -> None:
        while self._running:
            try:
                chunk = self._rx_parse_queue.get(timeout=0.2)
            except queue.Empty:
                continue
            try:
                msgs = self._mav_rx.parse_buffer(chunk)
            except Exception:
                continue
            if not msgs:
                continue
            for msg in msgs:
                self._handle_mavlink_msg(msg)

    def _stats_loop(self) -> None:
        while self._running:
            self._on_event({
                "kind": "stats",
                "ser_rx": self._ser_rx_bytes,
                "ser_tx": self._ser_tx_bytes,
                "udp_rx": self._udp_rx_bytes,
                "udp_tx": self._udp_tx_bytes,
            })
            time.sleep(0.5)

    def _udp_rx_loop(self) -> None:
        assert self._udp is not None
        while self._running:
            try:
                data, _ = self._udp.recvfrom(4096)
            except socket.timeout:
                continue
            except Exception:
                break
            if data:
                self._udp_rx_bytes += len(data)
                self._write_serial(data)

    def _handle_mavlink_msg(self, msg: Any) -> None:
        mtype = msg.get_type()
        if mtype == "HEARTBEAT":
            src_comp = msg.get_srcComponent()
            if src_comp == rc.COMP_PI_BRIDGE:
                self._on_event({"kind": "pi_hb", "ts": time.time()})
            elif src_comp == rc.COMP_AUTOPILOT:
                self._on_event({"kind": "fc_hb", "ts": time.time()})
            return

        if mtype == "GLOBAL_POSITION_INT":
            self._tlm["alt"] = msg.relative_alt / 1000.0
            self._cur_lat = msg.lat / 1e7
            self._cur_lon = msg.lon / 1e7
            if self._home_lat is not None and self._home_lon is not None:
                self._tlm["dist_mav"] = _haversine_m(
                    self._home_lat, self._home_lon, self._cur_lat, self._cur_lon
                )
            self._on_event({"kind": "tlm", "data": dict(self._tlm)})
            return

        if mtype == "HOME_POSITION":
            self._home_lat = msg.latitude / 1e7
            self._home_lon = msg.longitude / 1e7
            if self._cur_lat is not None and self._cur_lon is not None:
                self._tlm["dist_mav"] = _haversine_m(
                    self._home_lat, self._home_lon, self._cur_lat, self._cur_lon
                )
                self._on_event({"kind": "tlm", "data": dict(self._tlm)})
            return

        if mtype == "VFR_HUD":
            self._tlm["groundspeed"] = float(msg.groundspeed)
            self._tlm["vspeed"] = float(msg.climb)
            if self._tlm["alt"] is None:
                self._tlm["alt"] = float(msg.alt)
            if self._tlm["yaw"] is None:
                self._tlm["yaw"] = float(msg.heading) % 360.0
            self._on_event({"kind": "tlm", "data": dict(self._tlm)})
            return

        if mtype == "ATTITUDE":
            self._tlm["yaw"] = math.degrees(msg.yaw) % 360.0
            self._on_event({"kind": "tlm", "data": dict(self._tlm)})
            return

        if mtype == "NAV_CONTROLLER_OUTPUT":
            self._tlm["dist_wp"] = float(msg.wp_dist)
            self._on_event({"kind": "tlm", "data": dict(self._tlm)})
            return

        if mtype == "STATUSTEXT":
            raw_text = msg.text
            if isinstance(raw_text, bytes):
                raw_text = raw_text.decode("utf-8", errors="replace")
            clean_text = str(raw_text).rstrip("\x00").strip()
            if clean_text:
                ts_str = time.strftime("%d-%m-%Y %H:%M:%S")
                self._on_event({"kind": "statustext", "text": f"{ts_str} : {clean_text}"})
            return

        if mtype == "TUNNEL" and msg.payload_type == rc.TUNNEL_PAYLOAD_TYPE:
            payload = bytes(msg.payload[: msg.payload_length])
            frame = rc.unpack_frame(payload)
            if not frame:
                return
            ftype = frame["type"]
            body = frame["body"]

            if ftype == rc.MSG_STATUS:
                status = rc.parse_status(body)
                if status:
                    self._on_event({"kind": "status", "data": status})
            elif ftype == rc.MSG_LOG:
                log_entry = rc.parse_log(body)
                if log_entry:
                    self._on_event({"kind": "log", "data": log_entry})
            elif ftype == rc.MSG_ACK:
                ack = rc.parse_ack(body)
                if ack:
                    entry = self._pending_acks.get(frame["seq"])
                    if isinstance(entry, threading.Event):
                        entry.set()
                    elif isinstance(entry, dict):
                        entry["ack"] = ack
                        entry["ev"].set()
                    self._on_event({"kind": "ack", "data": ack})


class ExtendedGroundBridge(SerialMavlinkBridge):
    """Extends SerialMavlinkBridge with flags/args commands and zlib KML upload."""

    def __init__(self, port: str, baud: int, mp_udp_port: int, on_event) -> None:
        super().__init__(port, baud, mp_udp_port, on_event)
        self._kml_acks: Dict[int, threading.Event] = {}
        self._kml_ack_ok: Dict[int, bool] = {}

    def _handle_mavlink_msg(self, msg: Any) -> None:
        mtype = msg.get_type()
        src_comp = msg.get_srcComponent()
        if mtype == "TUNNEL" and msg.payload_type == rc.TUNNEL_PAYLOAD_TYPE:
            payload = bytes(msg.payload[: msg.payload_length])
            frame = rc.unpack_frame(payload)
            if frame and frame["type"] == rc.MSG_ACK:
                ack = rc.parse_ack(frame["body"])
                if ack and ack["cmd_id"] == rc.CMD_KML_UPLOAD:
                    seq = frame["seq"]
                    self._kml_ack_ok[seq] = ack["ok"]
                    ev = self._kml_acks.get(seq)
                    if ev:
                        ev.set()
        elif src_comp != rc.COMP_PI_BRIDGE:
            if mtype == "HEARTBEAT" and src_comp == rc.COMP_AUTOPILOT:
                armed = bool(msg.base_mode & 128)
                mode = mavutil.mode_string_v10(msg) if mavutil else f"mode({msg.custom_mode})"
                self._on_event({"kind": "fc_telem", "data": {"armed": armed, "mode": mode}})
            elif mtype == "GLOBAL_POSITION_INT":
                data: Dict[str, Any] = {
                    "lat": round(msg.lat / 1e7, 7),
                    "lon": round(msg.lon / 1e7, 7),
                    "rel_alt": round(msg.relative_alt / 1000.0, 2),
                }
                if msg.hdg != 65535:
                    data["yaw"] = round(msg.hdg / 100.0, 1)
                self._on_event({"kind": "fc_telem", "data": data})
            elif mtype == "HOME_POSITION":
                self._on_event({
                    "kind": "fc_home",
                    "lat": msg.latitude / 1e7,
                    "lon": msg.longitude / 1e7,
                })
            elif mtype == "NAV_CONTROLLER_OUTPUT":
                self._on_event({"kind": "fc_telem", "data": {"wp_dist": int(msg.wp_dist)}})
            elif mtype == "ATTITUDE":
                yaw_deg = (math.degrees(msg.yaw) + 360.0) % 360.0
                self._on_event({"kind": "fc_telem", "data": {"yaw": round(yaw_deg, 1)}})
            elif mtype == "GPS_RAW_INT":
                self._on_event({
                    "kind": "fc_telem",
                    "data": {
                        "fix": int(msg.fix_type),
                        "sats": int(msg.satellites_visible),
                        "hdop": round(msg.eph / 100.0, 2) if msg.eph != 65535 else None,
                    },
                })
            elif mtype == "SYS_STATUS":
                self._on_event({
                    "kind": "fc_telem",
                    "data": {
                        "volt": round(msg.voltage_battery / 1000.0, 2) if msg.voltage_battery != 65535 else None,
                        "bat_pct": int(msg.battery_remaining) if msg.battery_remaining >= 0 else None,
                    },
                })
            elif mtype == "VFR_HUD":
                self._on_event({
                    "kind": "fc_telem",
                    "data": {
                        "gspeed": round(msg.groundspeed, 1),
                        "climb": round(msg.climb, 2),
                        "yaw": round(float(msg.heading), 1),
                    },
                })
            elif mtype == "STATUSTEXT":
                text = msg.text.decode("utf-8", errors="replace") if isinstance(msg.text, bytes) else str(msg.text)
                text = text.rstrip("\x00 ").strip()
                if text:
                    self._on_event({"kind": "fc_statustext", "text": text})
        super()._handle_mavlink_msg(msg)

    def _pack_tunnel(self, payload: bytes) -> bytes:
        padded = list(payload) + [0] * (rc.TUNNEL_MAX_PAYLOAD - len(payload))
        return self._mav_tx.tunnel_encode(
            1,
            rc.COMP_PI_BRIDGE,
            rc.TUNNEL_PAYLOAD_TYPE,
            len(payload),
            padded,
        ).pack(self._mav_tx)

    def send_command_ex(self, cmd_id: int, flags: int = 0, arg_text: str = "") -> None:
        self._seq = (self._seq + 1) & 0xFF
        seq = self._seq
        payload = rc.make_cmd_ex(cmd_id, seq, flags=flags, arg_text=arg_text)
        pkt = self._pack_tunnel(payload)

        ack_ev = threading.Event()
        self._pending_acks[seq] = ack_ev

        def _send_with_retry() -> None:
            try:
                for attempt in range(3):
                    if not self._running:
                        return
                    self._write_serial(pkt)
                    if ack_ev.wait(timeout=0.6):
                        return
                    if attempt < 2:
                        self._on_event({
                            "kind": "info",
                            "text": f"Retrying {rc.CMD_NAMES.get(cmd_id, cmd_id)} ({attempt + 2}/3)...",
                        })
                self._on_event({
                    "kind": "error",
                    "text": f"No ACK from Pi Bridge for {rc.CMD_NAMES.get(cmd_id, cmd_id)}",
                })
            finally:
                self._pending_acks.pop(seq, None)

        threading.Thread(target=_send_with_retry, daemon=True).start()

    def _send_kml_frame_sync(self, payload: bytes, seq: int) -> bool:
        pkt = self._pack_tunnel(payload)
        ev = threading.Event()
        self._kml_acks[seq] = ev
        self._kml_ack_ok[seq] = False
        try:
            for _ in range(4):
                if not self._running:
                    return False
                self._write_serial(pkt)
                if ev.wait(timeout=0.8):
                    return self._kml_ack_ok.get(seq, False)
            return False
        finally:
            self._kml_acks.pop(seq, None)
            self._kml_ack_ok.pop(seq, None)

    def upload_kml_bytes(self, filename: str, raw_bytes: bytes, progress_cb=None) -> tuple[bool, str]:
        name = os.path.basename(filename.strip())
        if not name.lower().endswith(".kml"):
            return False, "File must have a .kml extension."

        compressed = zlib.compress(raw_bytes, level=9)
        crc = zlib.crc32(raw_bytes) & 0xFFFFFFFF
        chunk_size = rc.MAX_BODY_SIZE
        chunks = [
            compressed[i : i + chunk_size]
            for i in range(0, len(compressed), chunk_size)
        ] or [b""]

        self._on_event({
            "kind": "info",
            "text": f"Uploading {name}: {len(raw_bytes)}B -> {len(compressed)}B zlib ({len(chunks)} chunks)",
        })

        self._seq = (self._seq + 1) & 0xFF
        meta_seq = self._seq
        meta_payload = rc.make_kml_meta(name, len(chunks), crc, seq=meta_seq)
        if not self._send_kml_frame_sync(meta_payload, meta_seq):
            return False, f"Pi did not ACK KML header for {name}"

        for idx, chunk in enumerate(chunks):
            self._seq = (self._seq + 1) & 0xFF
            cseq = self._seq
            payload = rc.make_kml_chunk(idx, chunk, seq=cseq)
            if not self._send_kml_frame_sync(payload, cseq):
                return False, f"Failed at chunk {idx + 1}/{len(chunks)}"
            if progress_cb:
                progress_cb(idx + 1, len(chunks))

        return True, f"Uploaded {name} ({len(compressed)}B compressed, {len(chunks)} chunks)"


class GroundControlHub:
    """Shared state + command dispatch for both CLI and HTML UI."""

    def __init__(self, bridge: ExtendedGroundBridge) -> None:
        self.bridge = bridge
        self.lock = threading.Lock()
        self.last_fc_hb = 0.0
        self.last_pi_hb = 0.0
        self.status: Dict[str, Any] = {
            "scout_running": False,
            "scout_code": None,
            "mission_running": False,
            "mission_code": None,
        }
        self.logs: Deque[str] = deque(maxlen=150)
        self.scout_logs: Deque[str] = deque(maxlen=150)
        self.mission_logs: Deque[str] = deque(maxlen=150)
        self.pixhawk_logs: Deque[str] = deque(maxlen=150)
        self.fc_telem: Dict[str, Any] = {}
        self._home_lat: Optional[float] = None
        self._home_lon: Optional[float] = None
        self.kml_progress: Dict[str, Any] = {"active": False, "sent": 0, "total": 0, "note": ""}
        self._upload_lock = threading.Lock()

    @staticmethod
    def _haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
        r = 6371000.0
        p1, p2 = math.radians(lat1), math.radians(lat2)
        dp = math.radians(lat2 - lat1)
        dl = math.radians(lon2 - lon1)
        a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
        return 2.0 * r * math.asin(min(1.0, math.sqrt(a)))

    def on_event(self, ev: Dict[str, Any]) -> None:
        kind = ev.get("kind")
        with self.lock:
            if kind == "fc_hb":
                self.last_fc_hb = ev["ts"]
            elif kind == "fc_home":
                self._home_lat = ev["lat"]
                self._home_lon = ev["lon"]
            elif kind == "fc_telem":
                self.fc_telem.update(ev["data"])
                lat = self.fc_telem.get("lat")
                lon = self.fc_telem.get("lon")
                if lat and lon:
                    if self._home_lat is None or self._home_lon is None:
                        self._home_lat, self._home_lon = lat, lon
                    self.fc_telem["dist_to_mav"] = round(
                        self._haversine_m(self._home_lat, self._home_lon, lat, lon), 1
                    )
            elif kind == "fc_statustext":
                ts = time.strftime("%d-%m-%Y %H:%M:%S")
                self.pixhawk_logs.append(f"{ts} : {ev['text']}")
            elif kind == "pi_hb":
                self.last_pi_hb = ev["ts"]
            elif kind == "status":
                self.status = ev["data"]
            elif kind == "log":
                d = ev["data"]
                if d["target"] == rc.TARGET_SCOUT:
                    self.scout_logs.append(d["line"])
                    self._push_log(f"[SCOUT] {d['line']}")
                else:
                    self.mission_logs.append(d["line"])
                    self._push_log(f"[MISSION] {d['line']}")
            elif kind == "ack":
                d = ev["data"]
                tag = "OK" if d["ok"] else "ERR"
                self._push_log(f"[BRIDGE {tag}] {d['note']}")
            elif kind in ("error", "info"):
                self._push_log(f"[GROUND] {ev['text']}")

    def _push_log(self, line: str) -> None:
        self.logs.append(line)

    def get_state_dict(self) -> Dict[str, Any]:
        now = time.time()
        with self.lock:
            return {
                "fc_online": (now - self.last_fc_hb) < 3.5,
                "pi_online": (now - self.last_pi_hb) < 3.5,
                "status": dict(self.status),
                "kml_progress": dict(self.kml_progress),
                "logs": list(self.logs),
                "scout_logs": list(self.scout_logs),
                "mission_logs": list(self.mission_logs),
                "pixhawk_logs": list(self.pixhawk_logs),
                "fc_telem": dict(self.fc_telem),
            }

    def run_action(self, action: str, standby: bool = False, kml: str = "") -> tuple[bool, str]:
        act = action.strip().lower()
        if act in ("run_video_pipeline", "video", "start_scout"):
            flags = rc.FLAG_SCOUT_STANDBY if standby else 0
            self.bridge.send_command_ex(rc.CMD_START_SCOUT, flags=flags)
            return True, f"Sent run_video_pipeline (standby={standby})"
        if act in ("stop_video", "stop_scout"):
            self.bridge.send_command_ex(rc.CMD_STOP_SCOUT)
            return True, "Sent stop_video"
        if act in ("auto_flight", "flight", "start_mission"):
            self.bridge.send_command_ex(rc.CMD_START_MISSION, arg_text=kml.strip())
            return True, f"Sent auto_flight (kml={kml.strip() or 'default'})"
        if act in ("stop_flight", "stop_mission"):
            self.bridge.send_command_ex(rc.CMD_STOP_MISSION)
            return True, "Sent stop_flight"
        if act in ("status", "get_status"):
            self.bridge.send_command_ex(rc.CMD_GET_STATUS)
            return True, "Requested status"
        return False, f"Unknown action: {action}"

    def upload_kml_bytes(self, filename: str, raw_bytes: bytes) -> tuple[bool, str]:
        if not self._upload_lock.acquire(blocking=False):
            return False, "A KML upload is already in progress"
        try:
            with self.lock:
                self.kml_progress = {"active": True, "sent": 0, "total": 0, "note": f"Starting {filename}..."}

            def _prog(sent: int, total: int) -> None:
                with self.lock:
                    self.kml_progress = {"active": True, "sent": sent, "total": total, "note": f"{sent}/{total}"}

            ok, msg = self.bridge.upload_kml_bytes(filename, raw_bytes, progress_cb=_prog)
            with self.lock:
                self.kml_progress = {"active": False, "sent": 0, "total": 0, "note": msg}
                self._push_log(f"[KML] {msg}")
            return ok, msg
        finally:
            self._upload_lock.release()


def start_web_server(hub: GroundControlHub, host: str, port: int) -> ThreadingHTTPServer:
    html_path = os.path.join(SCRIPT_DIR, "launcher.html")

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:
            return

        def _send_json(self, code: int, data: Dict[str, Any]) -> None:
            body = json.dumps(data).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:
            if self.path in ("/", "/launcher.html"):
                if not os.path.isfile(html_path):
                    self.send_error(404, "launcher.html not found")
                    return
                with open(html_path, "rb") as f:
                    data = f.read()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
                return
            if self.path == "/api/state":
                self._send_json(200, hub.get_state_dict())
                return
            self.send_error(404)

        def do_POST(self) -> None:
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length > 0 else b"{}"
            try:
                body = json.loads(raw.decode("utf-8"))
            except Exception:
                self._send_json(400, {"ok": False, "msg": "Invalid JSON"})
                return

            if self.path == "/api/cmd":
                ok, msg = hub.run_action(
                    body.get("action", ""),
                    standby=bool(body.get("standby", False)),
                    kml=str(body.get("kml", "")),
                )
                self._send_json(200 if ok else 400, {"ok": ok, "msg": msg})
                return

            if self.path == "/api/upload_kml":
                fname = str(body.get("filename", "")).strip()
                b64 = str(body.get("content_b64", ""))
                try:
                    raw_kml = base64.b64decode(b64)
                except Exception as exc:
                    self._send_json(400, {"ok": False, "msg": f"Invalid base64: {exc}"})
                    return
                ok, msg = hub.upload_kml_bytes(fname, raw_kml)
                self._send_json(200 if ok else 400, {"ok": ok, "msg": msg})
                return

            self.send_error(404)

    server = ThreadingHTTPServer((host, port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


def interactive_cli(hub: GroundControlHub) -> None:
    print("\n--- SARX Ground Control CLI ---")
    print("Commands:")
    print("  run_video_pipeline [--standby]   (alias: video [--standby])")
    print("  stop_video")
    print("  auto_flight [kml_name]           (alias: flight [kml_name])")
    print("  stop_flight")
    print("  upload_kml <local_kml_path>      (alias: upload <path>)")
    print("  status | logs | quit")

    while True:
        try:
            raw = input("\ngcs> ").strip()
        except (EOFError, KeyboardInterrupt):
            break
        if not raw:
            continue

        try:
            parts = shlex.split(raw)
        except ValueError as exc:
            print(f"[-] Parse error: {exc}")
            continue

        cmd = parts[0].lower()
        args = parts[1:]

        if cmd in ("quit", "exit", "q"):
            break
        elif cmd in ("run_video_pipeline", "video"):
            standby = "--standby" in args
            _, msg = hub.run_action("run_video_pipeline", standby=standby)
            print(f"[+] {msg}")
        elif cmd == "stop_video":
            _, msg = hub.run_action("stop_video")
            print(f"[+] {msg}")
        elif cmd in ("auto_flight", "flight"):
            kml_name = args[0] if args else ""
            _, msg = hub.run_action("auto_flight", kml=kml_name)
            print(f"[+] {msg}")
        elif cmd == "stop_flight":
            _, msg = hub.run_action("stop_flight")
            print(f"[+] {msg}")
        elif cmd in ("upload_kml", "upload"):
            if not args:
                print("Usage: upload_kml <local_path_to_kml>")
                continue
            path = os.path.expanduser(args[0])
            if not os.path.isfile(path):
                print(f"[-] File not found: {path}")
                continue
            with open(path, "rb") as f:
                raw_kml = f.read()
            ok, msg = hub.upload_kml_bytes(os.path.basename(path), raw_kml)
            print(f"[{'+' if ok else '-'}] {msg}")
        elif cmd == "status":
            hub.run_action("status")
            time.sleep(0.25)
            st = hub.get_state_dict()
            s = st["status"]
            print(
                f"Pixhawk={'Online' if st['fc_online'] else 'Offline'} | "
                f"PiBridge={'Online' if st['pi_online'] else 'Offline'} | "
                f"Video={'RUNNING' if s.get('scout_running') else 'STOPPED'} | "
                f"Flight={'RUNNING' if s.get('mission_running') else 'STOPPED'}"
            )
        elif cmd == "logs":
            for line in hub.get_state_dict()["logs"][-20:]:
                print(line)
        else:
            print("Unknown command. Try: run_video_pipeline [--standby], stop_video, auto_flight [kml], stop_flight, upload_kml <path>, status, logs, quit")


def main() -> None:
    ports = [p.device for p in serial.tools.list_ports.comports()]
    default_port = ports[0] if ports else "COM3"

    parser = argparse.ArgumentParser(description="SARX Ground CLI & HTML Launcher")
    parser.add_argument("--port", default=default_port, help=f"Ground ESP32 COM port (default: {default_port})")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baudrate (default: 115200)")
    parser.add_argument("--mp-port", type=int, default=14550, help="Mission Planner UDP forward port (0 to disable)")
    parser.add_argument("--web-port", type=int, default=8080, help="Local HTML UI port (default: 8080)")
    parser.add_argument("--no-web", action="store_true", help="Disable local HTML UI server")
    args = parser.parse_args()

    hub_holder: Dict[str, GroundControlHub] = {}

    def _dispatch(ev: Dict[str, Any]) -> None:
        if "hub" in hub_holder:
            hub_holder["hub"].on_event(ev)

    bridge = ExtendedGroundBridge(args.port, args.baud, args.mp_port, _dispatch)
    hub = GroundControlHub(bridge)
    hub_holder["hub"] = hub

    bridge.start()
    print(f"[+] Connected to {args.port} @ {args.baud} (Mission Planner UDP -> 127.0.0.1:{args.mp_port})")

    server = None
    if not args.no_web:
        server = start_web_server(hub, "127.0.0.1", args.web_port)
        print(f"[+] HTML Launcher ready at http://127.0.0.1:{args.web_port}")

    try:
        interactive_cli(hub)
    finally:
        if server is not None:
            server.shutdown()
        bridge.stop()
        print("[+] Disconnected.")


if __name__ == "__main__":
    main()

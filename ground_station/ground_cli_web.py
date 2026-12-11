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
import re
import shlex
import sys
import threading
import time
import xml.etree.ElementTree as ET
import zlib
from typing import Any, Deque, Dict, List, Optional
from xml.sax.saxutils import escape as xml_escape

import serial.tools.list_ports
try:
    from pymavlink import mavutil
except Exception:
    mavutil = None

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, SCRIPT_DIR)
sys.path.insert(0, os.path.join(SCRIPT_DIR, "..", "common"))

import remote_cmd_codec as rc  # noqa: E402
from ground_launcher import SerialMavlinkBridge  # noqa: E402


COPTER_MODE_IDS: Dict[str, int] = {
    "STABILIZE": 0,
    "ACRO": 1,
    "ALT_HOLD": 2,
    "AUTO": 3,
    "GUIDED": 4,
    "LOITER": 5,
    "RTL": 6,
    "CIRCLE": 7,
    "LAND": 9,
    "DRIFT": 11,
    "SPORT": 13,
    "POSHOLD": 16,
    "BRAKE": 17,
    "SMART_RTL": 21,
}

PARAM_TYPE_NAMES: Dict[int, str] = {
    1: "UINT8",
    2: "INT8",
    3: "UINT16",
    4: "INT16",
    5: "UINT32",
    6: "INT32",
    9: "REAL32",
}


def build_kml_bytes(
    filename: str,
    waypoints: List[Dict[str, Any]],
    default_alt_m: float = 15.0,
) -> tuple[str, bytes]:
    """Serialize ordered waypoints into a Google Earth / ArduPilot compatible KML document."""
    clean_name = os.path.basename((filename or "mission_plan.kml").strip()) or "mission_plan.kml"
    if not clean_name.lower().endswith(".kml"):
        clean_name += ".kml"
    clean_name = re.sub(r"[^A-Za-z0-9._-]", "_", clean_name)

    coord_tokens: List[str] = []
    for idx, wp in enumerate(waypoints, 1):
        lat = float(wp["lat"])
        lon = float(wp["lon"])
        alt = float(wp.get("alt", default_alt_m) or default_alt_m)
        if not (math.isfinite(lat) and math.isfinite(lon) and math.isfinite(alt)):
            raise ValueError(f"Non-finite waypoint coordinate at index {idx}")
        if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
            raise ValueError(f"Out-of-range coordinate at waypoint {idx}: ({lat}, {lon})")
        coord_tokens.append(f"{lon:.7f},{lat:.7f},{alt:.1f}")

    if not coord_tokens:
        raise ValueError("At least one waypoint is required to build a KML file.")

    doc_title = xml_escape(clean_name)
    coords_str = " ".join(coord_tokens)
    kml_text = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<kml xmlns="http://www.opengis.net/kml/2.2">\n'
        "  <Document>\n"
        f"    <name>{doc_title}</name>\n"
        "    <Placemark>\n"
        f"      <name>{doc_title} Path</name>\n"
        "      <LineString>\n"
        "        <tessellate>1</tessellate>\n"
        "        <altitudeMode>relativeToGround</altitudeMode>\n"
        f"        <coordinates>{coords_str}</coordinates>\n"
        "      </LineString>\n"
        "    </Placemark>\n"
        "  </Document>\n</kml>\n"
    )
    return clean_name, kml_text.encode("utf-8")


class ExtendedGroundBridge(SerialMavlinkBridge):
    """Extends SerialMavlinkBridge with flags/args commands, KML upload, params & modes."""

    def __init__(self, port: str, baud: int, mp_udp_port: int, on_event, offline: bool = False) -> None:
        super().__init__(port, baud, mp_udp_port, on_event)
        self.offline = offline
        self._target_sys = 1
        self._target_comp = rc.COMP_AUTOPILOT
        self._kml_acks: Dict[int, threading.Event] = {}
        self._kml_ack_ok: Dict[int, bool] = {}

    def start(self) -> None:
        if self.offline:
            self._running = True
            return
        super().start()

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
                self._target_sys = msg.get_srcSystem() or 1
                self._target_comp = src_comp
                armed = bool(msg.base_mode & 128)
                mode = mavutil.mode_string_v10(msg) if mavutil else f"mode({msg.custom_mode})"
                self._on_event({"kind": "fc_telem", "data": {"armed": armed, "mode": mode}})
            elif mtype == "PARAM_VALUE":
                raw_id = msg.param_id
                pid = raw_id.decode("ascii", errors="replace") if isinstance(raw_id, bytes) else str(raw_id)
                pid = pid.rstrip("\x00 ").strip()
                if pid:
                    self._on_event({
                        "kind": "param_value",
                        "data": {
                            "id": pid,
                            "value": float(msg.param_value),
                            "type": int(msg.param_type),
                            "index": int(msg.param_index),
                            "count": int(msg.param_count),
                        },
                    })
                return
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

    def request_all_params(self) -> None:
        pkt = self._mav_tx.param_request_list_encode(
            self._target_sys, self._target_comp
        ).pack(self._mav_tx)
        self._write_serial(pkt)

    def request_param_read(self, param_id: str = "", param_index: int = -1) -> None:
        pid_bytes = param_id.encode("ascii", errors="ignore")[:16]
        pkt = self._mav_tx.param_request_read_encode(
            self._target_sys, self._target_comp, pid_bytes, int(param_index)
        ).pack(self._mav_tx)
        self._write_serial(pkt)

    def send_param_set(self, param_id: str, value: float, param_type: int = 9) -> None:
        pid_bytes = param_id.encode("ascii", errors="ignore")[:16]
        pkt = self._mav_tx.param_set_encode(
            self._target_sys,
            self._target_comp,
            pid_bytes,
            float(value),
            int(param_type),
        ).pack(self._mav_tx)
        self._write_serial(pkt)

    def set_flight_mode(self, mode_name: str) -> tuple[bool, str]:
        if self.offline:
            return False, "Cannot switch mode in offline mode (no ESP32 connected)."
        key = mode_name.strip().upper()
        if key not in COPTER_MODE_IDS:
            return False, f"Unsupported mode: {mode_name}"
        mode_id = COPTER_MODE_IDS[key]
        # MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1
        pkt = self._mav_tx.set_mode_encode(self._target_sys, 1, mode_id).pack(self._mav_tx)
        self._write_serial(pkt)
        return True, f"Sent mode change -> {key} (custom_mode={mode_id})"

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
        self.drone_trail: Deque[List[float]] = deque(maxlen=400)
        self.kml_name: str = ""
        self.kml_waypoints: List[Dict[str, Any]] = []
        self.detected_survivors: Dict[int, Dict[str, Any]] = {}
        self.kml_progress: Dict[str, Any] = {"active": False, "sent": 0, "total": 0, "note": ""}
        self._upload_lock = threading.Lock()
        self.params: Dict[str, Dict[str, Any]] = {}
        self._param_by_index: Dict[int, str] = {}
        self._param_events: Dict[str, threading.Event] = {}
        self.param_total: int = 0
        self.param_sync_active: bool = False
        self.param_last_rx: float = 0.0
        self._load_default_kml_preview()

    def _load_default_kml_preview(self) -> None:
        default_kml = os.path.join(SCRIPT_DIR, "..", "pi_scripts", "cricket_ground.kml")
        if os.path.isfile(default_kml):
            try:
                with open(default_kml, "rb") as f:
                    self._set_kml_preview("cricket_ground.kml", f.read())
            except Exception:
                pass

    def _set_kml_preview(self, filename: str, raw_bytes: bytes) -> None:
        try:
            root = ET.fromstring(raw_bytes.decode("utf-8", errors="replace"))
        except Exception:
            return
        wps: List[Dict[str, Any]] = []
        idx = 0
        for elem in root.iter():
            if elem.tag.split("}")[-1] != "coordinates":
                continue
            for token in (elem.text or "").strip().split():
                parts = token.split(",")
                if len(parts) < 2:
                    continue
                try:
                    lon = float(parts[0])
                    lat = float(parts[1])
                    alt = float(parts[2]) if len(parts) >= 3 else 15.0
                except ValueError:
                    continue
                if math.isfinite(lat) and math.isfinite(lon):
                    idx += 1
                    wps.append({
                        "name": f"WP{idx}",
                        "lat": lat,
                        "lon": lon,
                        "alt": alt if (math.isfinite(alt) and alt > 0.0) else 15.0,
                    })
        if wps:
            with self.lock:
                self.kml_name = os.path.basename(filename)
                self.kml_waypoints = wps

    _RE_SCOUT_SURV = re.compile(
        r"\[SURVIVOR CONFIRMED\]\s*ID:\s*#?(\d+)\s*\|\s*GPS:\s*\(([-0-9.]+),\s*([-0-9.]+)\)"
        r"(?:\s*\|\s*Conf:\s*([-0-9.]+))?(?:\s*\|\s*Detections:\s*(\d+))?(?:\s*\|\s*Defaults:\s*(True|False))?"
    )
    _RE_MISSION_SURV = re.compile(
        r"\[(PERSON DETECTED|SURVIVOR GEOTAGGED)\]\s*ID=(\d+)\s*(?:at|exact=)\s*\(([-0-9.]+),\s*([-0-9.]+)\)"
    )

    def _parse_survivor_log(self, line: str) -> None:
        m = self._RE_SCOUT_SURV.search(line)
        if m:
            sid = int(m.group(1))
            entry = self.detected_survivors.get(sid, {"id": sid})
            entry.update({
                "id": sid,
                "lat": float(m.group(2)),
                "lon": float(m.group(3)),
                "conf": float(m.group(4)) if m.group(4) else entry.get("conf"),
                "detections": int(m.group(5)) if m.group(5) else entry.get("detections"),
                "using_defaults": (m.group(6) == "True") if m.group(6) else entry.get("using_defaults", False),
                "status": entry.get("status", "CONFIRMED"),
                "updated_at": time.strftime("%H:%M:%S"),
            })
            self.detected_survivors[sid] = entry
            return
        m2 = self._RE_MISSION_SURV.search(line)
        if m2:
            tag, sid_s, lat_s, lon_s = m2.groups()
            sid = int(sid_s)
            entry = self.detected_survivors.get(sid, {"id": sid})
            entry.update({
                "id": sid,
                "lat": float(lat_s),
                "lon": float(lon_s),
                "status": "GEOTAGGED" if tag == "SURVIVOR GEOTAGGED" else "DETECTED",
                "updated_at": time.strftime("%H:%M:%S"),
            })
            self.detected_survivors[sid] = entry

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
                    if not self.drone_trail or self._haversine_m(
                        self.drone_trail[-1][0], self.drone_trail[-1][1], lat, lon
                    ) >= 0.4:
                        self.drone_trail.append([lat, lon])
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
                self._parse_survivor_log(d["line"])
                if d["target"] == rc.TARGET_SCOUT:
                    self.scout_logs.append(d["line"])
                    self._push_log(f"[SCOUT] {d['line']}")
                else:
                    self.mission_logs.append(d["line"])
                    self._push_log(f"[MISSION] {d['line']}")
            elif kind == "param_value":
                d = ev["data"]
                pid = str(d["id"])
                val = float(d["value"])
                ptype = int(d.get("type", 9))
                idx = int(d.get("index", -1))
                cnt = int(d.get("count", 0))
                if ptype in (1, 2, 3, 4, 5, 6):
                    # Format integer parameter types cleanly if exact integer value
                    display_val = int(round(val)) if abs(val - round(val)) < 1e-4 else round(val, 6)
                else:
                    display_val = round(val, 6)
                entry = {
                    "id": pid,
                    "value": display_val,
                    "raw_value": val,
                    "type": ptype,
                    "type_name": PARAM_TYPE_NAMES.get(ptype, str(ptype)),
                    "index": idx,
                    "count": cnt,
                    "updated_at": time.strftime("%H:%M:%S"),
                }
                self.params[pid] = entry
                if idx >= 0:
                    self._param_by_index[idx] = pid
                if cnt > 0:
                    self.param_total = max(self.param_total, cnt)
                self.param_last_rx = time.time()
                if self.param_total > 0 and len(self.params) >= self.param_total:
                    self.param_sync_active = False
                ev_wait = self._param_events.get(pid)
                if ev_wait is not None:
                    ev_wait.set()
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
            syncing = self.param_sync_active and (now - self.param_last_rx) < 4.0
            if self.param_sync_active and not syncing and (now - self.param_last_rx) >= 4.0:
                self.param_sync_active = False
            return {
                "offline": bool(getattr(self.bridge, "offline", False)),
                "fc_online": (now - self.last_fc_hb) < 3.5,
                "pi_online": (now - self.last_pi_hb) < 3.5,
                "status": dict(self.status),
                "kml_progress": dict(self.kml_progress),
                "logs": list(self.logs),
                "scout_logs": list(self.scout_logs),
                "mission_logs": list(self.mission_logs),
                "pixhawk_logs": list(self.pixhawk_logs),
                "fc_telem": dict(self.fc_telem),
                "home": {"lat": self._home_lat, "lon": self._home_lon},
                "drone_trail": list(self.drone_trail),
                "kml_name": self.kml_name,
                "kml_waypoints": list(self.kml_waypoints),
                "detected_survivors": [
                    self.detected_survivors[k] for k in sorted(self.detected_survivors)
                ],
                "param_summary": {
                    "received": len(self.params),
                    "total": self.param_total,
                    "syncing": syncing,
                },
            }

    def get_params_dict(self, query: str = "") -> Dict[str, Any]:
        q = query.strip().upper()
        now = time.time()
        with self.lock:
            syncing = self.param_sync_active and (now - self.param_last_rx) < 4.0
            items = [
                self.params[k]
                for k in sorted(self.params)
                if not q or q in k.upper()
            ]
            missing = 0
            if self.param_total > 0:
                missing = sum(1 for i in range(self.param_total) if i not in self._param_by_index)
            return {
                "total": self.param_total,
                "received": len(self.params),
                "missing": missing,
                "syncing": syncing,
                "params": items,
            }

    def request_all_params(self) -> tuple[bool, str]:
        if getattr(self.bridge, "offline", False):
            return False, "Cannot fetch parameters in offline mode (connect ESP32)."
        with self.lock:
            self.param_sync_active = True
            self.param_last_rx = time.time()
        self.bridge.request_all_params()
        self._push_log("[PARAMS] Requested Full Parameter List from Pixhawk (PARAM_REQUEST_LIST)")
        return True, "Requested full parameter list from Pixhawk"

    def request_missing_params(self) -> tuple[bool, str]:
        if getattr(self.bridge, "offline", False):
            return False, "Cannot fetch parameters in offline mode."
        with self.lock:
            if self.param_total <= 0:
                return False, "Fetch Full Parameter List first."
            missing_indices = [
                i for i in range(self.param_total) if i not in self._param_by_index
            ][:60]
        if not missing_indices:
            return True, "All parameters already received."

        def _worker() -> None:
            for idx in missing_indices:
                self.bridge.request_param_read(param_index=idx)
                time.sleep(0.03)

        threading.Thread(target=_worker, daemon=True).start()
        return True, f"Requested {len(missing_indices)} missing parameter(s)"

    def set_param(self, param_id: str, value: float) -> tuple[bool, str, Optional[Dict[str, Any]]]:
        pid = param_id.strip()
        if not pid:
            return False, "Parameter ID is required.", None
        if not math.isfinite(value):
            return False, "Parameter value must be a finite number.", None
        if getattr(self.bridge, "offline", False):
            return False, "Cannot write parameters in offline mode (connect ESP32).", None

        with self.lock:
            stored = self.params.get(pid)
            ptype = int(stored["type"]) if stored else 9
            ev = threading.Event()
            self._param_events[pid] = ev

        try:
            for _ in range(3):
                self.bridge.send_param_set(pid, value, param_type=ptype)
                if ev.wait(timeout=0.7):
                    with self.lock:
                        updated = dict(self.params.get(pid, {}))
                    self._push_log(f"[PARAMS] Set {pid} = {updated.get('value', value)} (confirmed)")
                    return True, f"Saved {pid} = {updated.get('value', value)}", updated
            return False, f"Sent PARAM_SET for {pid}, but timed out waiting for confirmation.", None
        finally:
            with self.lock:
                if self._param_events.get(pid) is ev:
                    self._param_events.pop(pid, None)

    def set_mode(self, mode_name: str) -> tuple[bool, str]:
        ok, msg = self.bridge.set_flight_mode(mode_name)
        with self.lock:
            self._push_log(f"[MODE] {msg}")
        return ok, msg

    def save_plan_kml(
        self,
        filename: str,
        waypoints: List[Dict[str, Any]],
        default_alt_m: float = 15.0,
        upload_to_pi: bool = True,
    ) -> tuple[bool, str, str]:
        try:
            clean_name, raw_kml = build_kml_bytes(filename, waypoints, default_alt_m=default_alt_m)
        except Exception as exc:
            return False, str(exc), ""

        local_dir = os.path.join(SCRIPT_DIR, "..", "pi_scripts")
        os.makedirs(local_dir, exist_ok=True)
        local_path = os.path.join(local_dir, clean_name)
        with open(local_path, "wb") as f:
            f.write(raw_kml)
        self._set_kml_preview(clean_name, raw_kml)

        if not upload_to_pi:
            with self.lock:
                self._push_log(f"[KML] Saved local {clean_name} ({len(waypoints)} WPs)")
            return True, f"Saved {clean_name} locally ({len(waypoints)} WPs)", clean_name

        if getattr(self.bridge, "offline", False):
            msg = f"Saved pi_scripts/{clean_name} locally ({len(waypoints)} WPs). Connect ESP32 to upload to Pi."
            with self.lock:
                self._push_log(f"[KML] {msg}")
            return True, msg, clean_name

        ok, up_msg = self.upload_kml_bytes(clean_name, raw_kml)
        if not ok:
            return False, f"Saved locally, but Pi upload failed: {up_msg}", clean_name
        return True, f"Saved & uploaded {clean_name} to Pi ({len(waypoints)} WPs)", clean_name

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
            if ok:
                self._set_kml_preview(filename, raw_bytes)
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
            path_only, _, query_str = self.path.partition("?")
            if path_only in ("/", "/launcher.html"):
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
            if path_only == "/api/state":
                self._send_json(200, hub.get_state_dict())
                return
            if path_only == "/api/params":
                from urllib.parse import parse_qs
                q_vals = parse_qs(query_str).get("q", [""])
                self._send_json(200, hub.get_params_dict(query=q_vals[0]))
                return
            if path_only == "/api/export_kml":
                with hub.lock:
                    name = hub.kml_name or "mission_plan.kml"
                    wps = list(hub.kml_waypoints)
                try:
                    clean_name, raw_kml = build_kml_bytes(name, wps)
                except Exception as exc:
                    self._send_json(400, {"ok": False, "msg": str(exc)})
                    return
                self.send_response(200)
                self.send_header("Content-Type", "application/vnd.google-earth.kml+xml")
                self.send_header("Content-Disposition", f'attachment; filename="{clean_name}"')
                self.send_header("Content-Length", str(len(raw_kml)))
                self.end_headers()
                self.wfile.write(raw_kml)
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

            if self.path == "/api/plan_kml":
                fname = str(body.get("filename", "mission_plan.kml")).strip()
                wps = body.get("waypoints", [])
                alt_m = float(body.get("alt", 15.0))
                upload_pi = bool(body.get("upload", True))
                ok, msg, clean_name = hub.save_plan_kml(fname, wps, default_alt_m=alt_m, upload_to_pi=upload_pi)
                self._send_json(200 if ok else 400, {"ok": ok, "msg": msg, "filename": clean_name})
                return

            if self.path == "/api/params/fetch":
                ok, msg = hub.request_all_params()
                self._send_json(200 if ok else 400, {"ok": ok, "msg": msg})
                return

            if self.path == "/api/params/fill_missing":
                ok, msg = hub.request_missing_params()
                self._send_json(200 if ok else 400, {"ok": ok, "msg": msg})
                return

            if self.path == "/api/params/set":
                pid = str(body.get("id", "")).strip()
                try:
                    val = float(body.get("value"))
                except (TypeError, ValueError):
                    self._send_json(400, {"ok": False, "msg": "Invalid numeric parameter value"})
                    return
                ok, msg, updated = hub.set_param(pid, val)
                self._send_json(200 if ok else 400, {"ok": ok, "msg": msg, "param": updated})
                return

            if self.path == "/api/mode":
                mode_name = str(body.get("mode", "")).strip()
                ok, msg = hub.set_mode(mode_name)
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
    all_ports = [p.device for p in serial.tools.list_ports.comports()]
    usb_ports = [d for d in all_ports if not d.startswith("/dev/ttyS")]
    default_port = usb_ports[0] if usb_ports else (all_ports[0] if all_ports else "COM3")

    parser = argparse.ArgumentParser(description="SARX Ground CLI & HTML Launcher")
    parser.add_argument("--port", default=default_port, help=f"Ground ESP32 COM port (default: {default_port})")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baudrate (default: 115200)")
    parser.add_argument("--mp-port", type=int, default=14550, help="Mission Planner UDP forward port (0 to disable)")
    parser.add_argument("--web-port", type=int, default=8080, help="Local HTML UI port (default: 8080)")
    parser.add_argument("--no-web", action="store_true", help="Disable local HTML UI server")
    parser.add_argument("--offline", action="store_true", help="Start Web UI offline without ESP32 serial (for KML planning)")
    args = parser.parse_args()

    hub_holder: Dict[str, GroundControlHub] = {}

    def _dispatch(ev: Dict[str, Any]) -> None:
        if "hub" in hub_holder:
            hub_holder["hub"].on_event(ev)

    bridge = ExtendedGroundBridge(args.port, args.baud, args.mp_port, _dispatch, offline=args.offline)
    hub = GroundControlHub(bridge)
    hub_holder["hub"] = hub

    bridge.start()
    if args.offline:
        print("[+] Started in --offline mode (Web UI path planner enabled, ESP32 serial disabled)")
    else:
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

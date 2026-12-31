#!/usr/bin/env python3
"""SARX Ground Station Web Bridge Server (HTTP + WebSocket + MJPEG).

Provides a clean local API for the React/Tauri Ground Station UI while keeping
100% compatibility with common/remote_cmd_codec.py, pi_scripts/kml_coverage.py,
DroneBridge ESP32 COM-to-UDP forwarding to Mission Planner, and USB FPV video.

Ports (localhost only by default):
  - HTTP API + static dist + MJPEG stream : http://127.0.0.1:8765
  - WebSocket live telemetry/logs stream  : ws://127.0.0.1:8766

Usage:
  .venv\\Scripts\\python.exe ground_station\\bridge_server.py
"""

from __future__ import annotations

import argparse
import asyncio
import base64
import concurrent.futures
import json
import math
import mimetypes
import os
import queue
import shutil
import socket
import sys
import threading
import time
import urllib.parse
import urllib.request
import zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Dict, List, Optional, Tuple

import serial
import serial.tools.list_ports
from pymavlink.dialects.v20 import ardupilotmega as mavlink2
from pymavlink import mavutil

try:
    import cv2  # type: ignore
except ImportError:
    cv2 = None  # type: ignore

try:
    import websockets  # type: ignore
except ImportError:
    websockets = None  # type: ignore

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
COMMON_DIR = os.path.join(REPO_ROOT, "common")
PI_SCRIPTS_DIR = os.path.join(REPO_ROOT, "pi_scripts")
STATIC_DIST_DIR = os.path.join(SCRIPT_DIR, "web", "dist")
UPLOAD_CACHE_DIR = os.path.join(SCRIPT_DIR, ".kml_cache")
TILE_CACHE_DIR = os.path.join(SCRIPT_DIR, "tile_cache")
TILE_MAX_DOWNLOAD_PER_JOB = 2500

TILE_LAYERS: Dict[str, Dict[str, str]] = {
    "satellite": {
        "url": "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}",
        "ext": "jpg",
        "mime": "image/jpeg",
    },
    "dark": {
        "url": "https://a.basemaps.cartocdn.com/dark_all/{z}/{x}/{y}.png",
        "ext": "png",
        "mime": "image/png",
    },
    "street": {
        "url": "https://server.arcgisonline.com/ArcGIS/rest/services/World_Street_Map/MapServer/tile/{z}/{y}/{x}",
        "ext": "jpg",
        "mime": "image/jpeg",
    },
}


def latlon_to_tile(lat_deg: float, lon_deg: float, zoom: int) -> Tuple[int, int]:
    lat_clamped = max(-85.05112878, min(85.05112878, float(lat_deg)))
    lat_rad = math.radians(lat_clamped)
    n = 2.0 ** zoom
    x = int((float(lon_deg) + 180.0) / 360.0 * n)
    y = int((1.0 - math.asinh(math.tan(lat_rad)) / math.pi) / 2.0 * n)
    max_idx = int(n) - 1
    return max(0, min(max_idx, x)), max(0, min(max_idx, y))


def enumerate_region_tiles(
    min_lat: float,
    max_lat: float,
    min_lon: float,
    max_lon: float,
    min_zoom: int,
    max_zoom: int,
) -> List[Tuple[int, int, int]]:
    z0 = max(1, min(20, int(min_zoom)))
    z1 = max(z0, min(19, int(max_zoom)))
    lo_lat, hi_lat = min(min_lat, max_lat), max(min_lat, max_lat)
    lo_lon, hi_lon = min(min_lon, max_lon), max(min_lon, max_lon)
    tiles: List[Tuple[int, int, int]] = []
    for z in range(z0, z1 + 1):
        x0, y0 = latlon_to_tile(hi_lat, lo_lon, z)
        x1, y1 = latlon_to_tile(lo_lat, hi_lon, z)
        for x in range(min(x0, x1), max(x0, x1) + 1):
            for y in range(min(y0, y1), max(y0, y1) + 1):
                tiles.append((z, x, y))
    return tiles


class OfflineTileCache:
    """Disk-backed cache-first proxy & region downloader for offline map tiles."""

    def __init__(self, root_dir: str, on_event) -> None:
        self.root_dir = root_dir
        self._on_event = on_event
        self._lock = threading.Lock()
        self._cancel = threading.Event()
        self._job: Dict[str, Any] = {
            "running": False,
            "layer": "satellite",
            "region_name": "",
            "done": 0,
            "total": 0,
            "downloaded": 0,
            "skipped": 0,
            "failed": 0,
            "error": "",
        }
        os.makedirs(self.root_dir, exist_ok=True)

    def tile_path(self, layer: str, z: int, x: int, y: int) -> Optional[str]:
        spec = TILE_LAYERS.get(layer)
        if not spec:
            return None
        return os.path.join(self.root_dir, layer, str(z), str(x), f"{y}.{spec['ext']}")

    def get_tile(self, layer: str, z: int, x: int, y: int, offline_only: bool = False) -> Tuple[Optional[bytes], str, str]:
        spec = TILE_LAYERS.get(layer)
        if not spec:
            return None, "text/plain", "invalid_layer"
        path = self.tile_path(layer, z, x, y)
        if path and os.path.isfile(path):
            try:
                with open(path, "rb") as f:
                    data = f.read()
                if data:
                    return data, spec["mime"], "cache"
            except OSError:
                pass
        if offline_only:
            return None, spec["mime"], "miss_offline"

        url = spec["url"].format(z=z, x=x, y=y)
        try:
            req = urllib.request.Request(url, headers={"User-Agent": "SARX-GroundStation/1.0"})
            with urllib.request.urlopen(req, timeout=6) as resp:
                if resp.status != 200:
                    return None, spec["mime"], f"http_{resp.status}"
                data = resp.read()
            if not data:
                return None, spec["mime"], "empty"
            if path:
                os.makedirs(os.path.dirname(path), exist_ok=True)
                tmp = path + ".tmp"
                with open(tmp, "wb") as f:
                    f.write(data)
                os.replace(tmp, path)
            return data, spec["mime"], "upstream"
        except Exception:
            return None, spec["mime"], "error"

    def estimate_region(
        self,
        min_lat: float,
        max_lat: float,
        min_lon: float,
        max_lon: float,
        min_zoom: int,
        max_zoom: int,
        layer: str = "satellite",
    ) -> Dict[str, Any]:
        tiles = enumerate_region_tiles(min_lat, max_lat, min_lon, max_lon, min_zoom, max_zoom)
        cached = 0
        for z, x, y in tiles:
            p = self.tile_path(layer, z, x, y)
            if p and os.path.isfile(p):
                cached += 1
        avg_kb = 14.0 if layer == "satellite" else 4.0
        to_fetch = len(tiles) - cached
        return {
            "total_tiles": len(tiles),
            "already_cached": cached,
            "to_download": to_fetch,
            "est_mb": round((to_fetch * avg_kb) / 1024.0, 2),
            "capped": len(tiles) > TILE_MAX_DOWNLOAD_PER_JOB,
            "max_allowed": TILE_MAX_DOWNLOAD_PER_JOB,
        }

    def stats(self) -> Dict[str, Any]:
        layers_out: Dict[str, Dict[str, Any]] = {}
        total_count = 0
        total_bytes = 0
        for name in TILE_LAYERS:
            ldir = os.path.join(self.root_dir, name)
            cnt = 0
            sz = 0
            if os.path.isdir(ldir):
                for _root, _dirs, files in os.walk(ldir):
                    for fn in files:
                        if fn.endswith(".tmp"):
                            continue
                        fp = os.path.join(_root, fn)
                        try:
                            sz += os.path.getsize(fp)
                            cnt += 1
                        except OSError:
                            pass
            layers_out[name] = {
                "count": cnt,
                "size_bytes": sz,
                "size_mb": round(sz / (1024.0 * 1024.0), 2),
            }
            total_count += cnt
            total_bytes += sz
        with self._lock:
            job_copy = dict(self._job)
        return {
            "layers": layers_out,
            "total_count": total_count,
            "total_size_mb": round(total_bytes / (1024.0 * 1024.0), 2),
            "cache_dir": self.root_dir,
            "job": job_copy,
        }

    def clear(self, layer: Optional[str] = None) -> Dict[str, Any]:
        if layer:
            if layer in TILE_LAYERS:
                ldir = os.path.join(self.root_dir, layer)
                if os.path.isdir(ldir):
                    shutil.rmtree(ldir, ignore_errors=True)
        else:
            for name in TILE_LAYERS:
                ldir = os.path.join(self.root_dir, name)
                if os.path.isdir(ldir):
                    shutil.rmtree(ldir, ignore_errors=True)
        return self.stats()

    def cancel(self) -> None:
        self._cancel.set()

    def _emit_job(self) -> None:
        with self._lock:
            payload = dict(self._job)
        self._on_event({"kind": "tile_cache_progress", "data": payload})

    def start_region_download(
        self,
        layer: str,
        min_lat: float,
        max_lat: float,
        min_lon: float,
        max_lon: float,
        min_zoom: int,
        max_zoom: int,
        region_name: str = "Selected Area",
    ) -> Dict[str, Any]:
        if layer not in TILE_LAYERS:
            raise ValueError(f"Unsupported layer: {layer}")
        with self._lock:
            if self._job["running"]:
                raise RuntimeError("A tile download is already running")
        tiles = enumerate_region_tiles(min_lat, max_lat, min_lon, max_lon, min_zoom, max_zoom)
        if not tiles:
            raise ValueError("No tiles in selected region")
        if len(tiles) > TILE_MAX_DOWNLOAD_PER_JOB:
            raise ValueError(
                f"Region requires {len(tiles)} tiles (max {TILE_MAX_DOWNLOAD_PER_JOB}). Lower max zoom or shrink area."
            )

        self._cancel.clear()
        with self._lock:
            self._job = {
                "running": True,
                "layer": layer,
                "region_name": region_name,
                "done": 0,
                "total": len(tiles),
                "downloaded": 0,
                "skipped": 0,
                "failed": 0,
                "error": "",
            }
        self._emit_job()

        def _worker() -> None:
            try:
                def _fetch_one(t: Tuple[int, int, int]) -> str:
                    if self._cancel.is_set():
                        return "cancelled"
                    z, x, y = t
                    p = self.tile_path(layer, z, x, y)
                    if p and os.path.isfile(p):
                        return "skipped"
                    data, _mime, src = self.get_tile(layer, z, x, y, offline_only=False)
                    if data and src == "upstream":
                        return "downloaded"
                    if data and src == "cache":
                        return "skipped"
                    return "failed"

                last_emit = 0.0
                with concurrent.futures.ThreadPoolExecutor(max_workers=6) as pool:
                    for result in pool.map(_fetch_one, tiles):
                        if self._cancel.is_set():
                            break
                        with self._lock:
                            self._job["done"] += 1
                            if result == "downloaded":
                                self._job["downloaded"] += 1
                            elif result == "skipped":
                                self._job["skipped"] += 1
                            elif result == "failed":
                                self._job["failed"] += 1
                        now = time.monotonic()
                        if now - last_emit >= 0.15:
                            last_emit = now
                            self._emit_job()
            except Exception as exc:
                with self._lock:
                    self._job["error"] = str(exc)
            finally:
                with self._lock:
                    self._job["running"] = False
                    if self._cancel.is_set():
                        self._job["error"] = "Cancelled"
                self._emit_job()
                self._on_event({
                    "kind": "info",
                    "text": f"[Tiles] Saved {self._job['downloaded']} new ({self._job['skipped']} cached, {self._job['failed']} failed) for {region_name}",
                })

        threading.Thread(target=_worker, daemon=True).start()
        return {"ok": True, "total": len(tiles), "region_name": region_name}

for _p in (COMMON_DIR, PI_SCRIPTS_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import remote_cmd_codec as rc  # noqa: E402
import kml_coverage  # noqa: E402
from terminal_logger import TerminalSessionLogger  # noqa: E402

CAM_SERVO_DEFAULT_CH = 9
CAM_SERVO_MIN_CH = 9
CAM_SERVO_MAX_CH = 16
CAM_SERVO_PWM_0DEG = 900
CAM_SERVO_PWM_90DEG = 1880
CAM_SERVO_PRESETS = [
    {"label": "-90° (Nadir)", "angle": -90.0},
    {"label": "-45° (Oblique)", "angle": -45.0},
    {"label": "0° (Horizon)", "angle": 0.0},
]

_MAV_RESULT_NAMES = {
    mavlink2.MAV_RESULT_ACCEPTED: "ACCEPTED",
    mavlink2.MAV_RESULT_TEMPORARILY_REJECTED: "TEMP_REJECTED",
    mavlink2.MAV_RESULT_DENIED: "DENIED",
    mavlink2.MAV_RESULT_UNSUPPORTED: "UNSUPPORTED",
    mavlink2.MAV_RESULT_FAILED: "FAILED",
    mavlink2.MAV_RESULT_IN_PROGRESS: "IN_PROGRESS",
}

_MODE_MAPPING_CACHE: Dict[int, str] = {}
try:
    _MODE_MAPPING_CACHE = {
        int(v): str(k) for k, v in mavutil.mode_mapping_bynumber(mavlink2.MAV_TYPE_QUADROTOR).items()
    }
except Exception:
    _MODE_MAPPING_CACHE = {
        0: "STABILIZE",
        1: "ACRO",
        2: "ALT_HOLD",
        3: "AUTO",
        4: "GUIDED",
        5: "LOITER",
        6: "RTL",
        9: "LAND",
        16: "POSHOLD",
        17: "BRAKE",
    }

_GPS_FIX_NAMES = {
    0: "NO_GPS",
    1: "NO_FIX",
    2: "2D_FIX",
    3: "3D_FIX",
    4: "DGPS",
    5: "RTK_FLOAT",
    6: "RTK_FIXED",
}


def camera_angle_to_pwm(angle_deg: float) -> int:
    if not math.isfinite(angle_deg) or not (-90.0 <= angle_deg <= 90.0):
        raise ValueError("Angle must be between -90° and 90°")
    pwm = CAM_SERVO_PWM_0DEG + (abs(angle_deg) / 90.0) * (
        CAM_SERVO_PWM_90DEG - CAM_SERVO_PWM_0DEG
    )
    return int(round(pwm))


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2.0 * r * math.asin(min(1.0, math.sqrt(a)))


def drain_mavlink_frames(buf: bytearray, force_flush: bool = False) -> List[bytes]:
    frames: List[bytes] = []
    while buf:
        magic = buf[0]
        if magic not in (0xFD, 0xFE):
            idx_v2 = buf.find(0xFD)
            idx_v1 = buf.find(0xFE)
            candidates = [i for i in (idx_v2, idx_v1) if i != -1]
            if not candidates:
                frames.append(bytes(buf))
                buf.clear()
                break
            cut = min(candidates)
            frames.append(bytes(buf[:cut]))
            del buf[:cut]
            continue

        if magic == 0xFD:
            if len(buf) < 10:
                if force_flush:
                    frames.append(bytes(buf[:1]))
                    del buf[:1]
                    force_flush = False
                    continue
                break
            payload_len = buf[1]
            incompat = buf[2]
            sig_len = 13 if (incompat & 0x01) else 0
            frame_len = 12 + payload_len + sig_len
        else:
            if len(buf) < 6:
                if force_flush:
                    frames.append(bytes(buf[:1]))
                    del buf[:1]
                    force_flush = False
                    continue
                break
            payload_len = buf[1]
            frame_len = 8 + payload_len

        if len(buf) < frame_len:
            if force_flush or len(buf) > 1024:
                frames.append(bytes(buf[:1]))
                del buf[:1]
                force_flush = False
                continue
            break

        frames.append(bytes(buf[:frame_len]))
        del buf[:frame_len]
    return frames


def parse_video_source(raw: str) -> Any:
    text = str(raw).strip()
    if not text:
        return 0
    first_token = text.split()[0]
    if first_token.isdigit() and (len(text) == len(first_token) or text[len(first_token)] == " "):
        return int(first_token)
    if text.isdigit():
        return int(text)
    return text


def open_cv_capture(source: Any, backend: str) -> Any:
    assert cv2 is not None
    if isinstance(source, int) and sys.platform == "win32" and backend == "dshow":
        return cv2.VideoCapture(source, cv2.CAP_DSHOW)
    return cv2.VideoCapture(source)


def spec_to_json(spec: list) -> List[Dict[str, Any]]:
    return [
        {
            "flag": flag,
            "kind": kind,
            "defaultEnabled": bool(en),
            "defaultValue": str(val),
            "help": help_txt,
        }
        for flag, kind, en, val, help_txt in spec
    ]


class SerialMavlinkBridge:
    """Bridges Ground ESP32 COM port <-> Mission Planner UDP, TUNNEL codec & telemetry."""

    UDP_MODE_PUSH = "udp_push"
    UDP_MODE_HOST = "udp_host"

    def __init__(
        self,
        port: str,
        baud: int,
        mp_udp_port: int,
        on_event,
        udp_mode: str = UDP_MODE_PUSH,
    ) -> None:
        self.port = port
        self.baud = baud
        self.mp_udp_port = mp_udp_port
        self.udp_mode = udp_mode
        self._on_event = on_event

        self._ser: Optional[serial.Serial] = None
        self._udp: Optional[socket.socket] = None
        self._mp_target: Optional[Tuple[str, int]] = None
        self._tx_lock = threading.Lock()
        self._running = False

        self._mav_tx = mavlink2.MAVLink(None, srcSystem=255, srcComponent=190)
        self._mav_rx = mavlink2.MAVLink(None)
        self._pi_sysid: Optional[int] = None
        self._fc_sysid: Optional[int] = None
        self._seq = 0
        self._pending_acks: Dict[int, Dict[str, Any]] = {}
        self._servo_ack_lock = threading.Lock()
        self._pending_servo_ack: Optional[Dict[str, Any]] = None
        self._servo_cmd_lock = threading.Lock()
        self._servo_raw: Dict[int, int] = {}
        self._last_servo_raw_emit = 0.0
        self._last_tlm_emit = 0.0
        self._rx_parse_queue: "queue.Queue[bytes]" = queue.Queue(maxsize=512)
        self._ser_rx_bytes = 0
        self._ser_tx_bytes = 0
        self._udp_rx_bytes = 0
        self._udp_tx_bytes = 0

        self._tlm: Dict[str, Any] = {
            "lat": None,
            "lon": None,
            "home_lat": None,
            "home_lon": None,
            "alt": None,
            "alt_msl": None,
            "groundspeed": None,
            "airspeed": None,
            "dist_wp": None,
            "yaw": None,
            "pitch": None,
            "roll": None,
            "heading": None,
            "throttle": None,
            "vspeed": None,
            "dist_mav": None,
            "fix_type": None,
            "fix_name": None,
            "satellites": None,
            "hdop": None,
            "battery_v": None,
            "battery_a": None,
            "battery_pct": None,
            "mode": None,
            "armed": None,
        }

    def start(self) -> None:
        if self.udp_mode == self.UDP_MODE_HOST and self.mp_udp_port <= 0:
            raise ValueError("MP UDP port must be > 0 in UDPCI Host mode")

        self._ser = serial.Serial(self.port, self.baud, timeout=0.01, write_timeout=1.0)
        try:
            self._udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            if hasattr(socket, "SIO_UDP_CONNRESET"):
                try:
                    self._udp.ioctl(socket.SIO_UDP_CONNRESET, False)
                except Exception:
                    pass
            if self.udp_mode == self.UDP_MODE_HOST:
                self._udp.bind(("0.0.0.0", self.mp_udp_port))
                self._mp_target = None
            else:
                self._udp.bind(("127.0.0.1", 0))
                self._mp_target = (
                    ("127.0.0.1", self.mp_udp_port) if self.mp_udp_port > 0 else None
                )
            self._udp.settimeout(0.2)
        except Exception:
            if self._udp is not None:
                try:
                    self._udp.close()
                except Exception:
                    pass
                self._udp = None
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None
            raise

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

    def _emit_tlm(self, force: bool = False) -> None:
        now = time.monotonic()
        if force or now - self._last_tlm_emit >= 0.08:  # ~12 Hz max to browser
            self._last_tlm_emit = now
            self._on_event({"kind": "tlm", "data": dict(self._tlm)})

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
        rx_buf = bytearray()
        last_rx_ts = time.monotonic()

        while self._running:
            try:
                waiting = self._ser.in_waiting
                chunk = self._ser.read(min(waiting, 4096) if waiting > 0 else 1)
                if chunk and self._ser.in_waiting > 0:
                    chunk += self._ser.read(min(self._ser.in_waiting, 4096))
            except Exception as exc:
                if self._running:
                    self._on_event({"kind": "error", "text": f"Serial read error: {exc}"})
                break

            now = time.monotonic()
            if chunk:
                self._ser_rx_bytes += len(chunk)
                rx_buf.extend(chunk)
                last_rx_ts = now
                if self._rx_parse_queue.full():
                    try:
                        self._rx_parse_queue.get_nowait()
                    except queue.Empty:
                        pass
                try:
                    self._rx_parse_queue.put_nowait(chunk)
                except queue.Full:
                    pass

            if rx_buf:
                stalled = (now - last_rx_ts) >= 0.04
                frames = drain_mavlink_frames(rx_buf, force_flush=stalled)
                if frames:
                    last_rx_ts = now
                    target = self._mp_target
                    if target is not None:
                        for pkt in frames:
                            try:
                                self._udp_tx_bytes += self._udp.sendto(pkt, target)
                            except OSError:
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
                data, addr = self._udp.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError as exc:
                if not self._running:
                    break
                if isinstance(exc, ConnectionResetError) or getattr(exc, "winerror", None) in (10052, 10053, 10054):
                    continue
                self._on_event({"kind": "error", "text": f"UDP rx error: {exc}"})
                break
            if data:
                if self.udp_mode == self.UDP_MODE_HOST and self._mp_target != addr:
                    self._mp_target = addr
                    self._on_event({
                        "kind": "info",
                        "text": f"Mission Planner UDPCI client connected from {addr[0]}:{addr[1]}",
                    })
                self._udp_rx_bytes += len(data)
                self._write_serial(data)

    def _handle_mavlink_msg(self, msg: Any) -> None:
        mtype = msg.get_type()
        if mtype == "HEARTBEAT":
            src_comp = msg.get_srcComponent()
            src_sys = int(msg.get_srcSystem() or 0)
            if src_comp == rc.COMP_PI_BRIDGE:
                if src_sys > 0:
                    self._pi_sysid = src_sys
                self._on_event({"kind": "pi_hb", "ts": time.time(), "sysid": src_sys})
            elif src_comp == rc.COMP_AUTOPILOT:
                if src_sys > 0:
                    self._fc_sysid = src_sys
                armed = bool(int(getattr(msg, "base_mode", 0)) & mavlink2.MAV_MODE_FLAG_SAFETY_ARMED)
                custom_mode = int(getattr(msg, "custom_mode", 0))
                mode_name = _MODE_MAPPING_CACHE.get(custom_mode, f"MODE_{custom_mode}")
                self._tlm["armed"] = armed
                self._tlm["mode"] = mode_name
                self._on_event({"kind": "fc_hb", "ts": time.time(), "sysid": src_sys})
                self._emit_tlm()
            return

        if mtype == "GLOBAL_POSITION_INT":
            lat = msg.lat / 1e7
            lon = msg.lon / 1e7
            self._tlm["alt"] = msg.relative_alt / 1000.0
            self._tlm["alt_msl"] = msg.alt / 1000.0
            if abs(lat) > 0.001 or abs(lon) > 0.001:
                self._tlm["lat"] = lat
                self._tlm["lon"] = lon
                if self._tlm["home_lat"] is not None and self._tlm["home_lon"] is not None:
                    self._tlm["dist_mav"] = haversine_m(
                        self._tlm["home_lat"], self._tlm["home_lon"], lat, lon
                    )
            self._emit_tlm()
            return

        if mtype == "HOME_POSITION":
            hlat = msg.latitude / 1e7
            hlon = msg.longitude / 1e7
            if abs(hlat) > 0.001 or abs(hlon) > 0.001:
                self._tlm["home_lat"] = hlat
                self._tlm["home_lon"] = hlon
                if self._tlm["lat"] is not None and self._tlm["lon"] is not None:
                    self._tlm["dist_mav"] = haversine_m(
                        hlat, hlon, self._tlm["lat"], self._tlm["lon"]
                    )
                self._emit_tlm()
            return

        if mtype == "VFR_HUD":
            self._tlm["groundspeed"] = float(msg.groundspeed)
            self._tlm["airspeed"] = float(getattr(msg, "airspeed", 0.0))
            self._tlm["vspeed"] = float(msg.climb)
            self._tlm["heading"] = float(msg.heading) % 360.0
            self._tlm["throttle"] = int(getattr(msg, "throttle", 0))
            if self._tlm["alt"] is None:
                self._tlm["alt"] = float(msg.alt)
            if self._tlm["yaw"] is None:
                self._tlm["yaw"] = float(msg.heading) % 360.0
            self._emit_tlm()
            return

        if mtype == "ATTITUDE":
            self._tlm["roll"] = math.degrees(msg.roll)
            self._tlm["pitch"] = math.degrees(msg.pitch)
            self._tlm["yaw"] = math.degrees(msg.yaw) % 360.0
            self._emit_tlm()
            return

        if mtype == "NAV_CONTROLLER_OUTPUT":
            self._tlm["dist_wp"] = float(msg.wp_dist)
            self._emit_tlm()
            return

        if mtype == "GPS_RAW_INT":
            fix = int(getattr(msg, "fix_type", 0))
            eph = int(getattr(msg, "eph", 65535))
            self._tlm["fix_type"] = fix
            self._tlm["fix_name"] = _GPS_FIX_NAMES.get(fix, f"FIX_{fix}")
            self._tlm["satellites"] = int(getattr(msg, "satellites_visible", 0))
            self._tlm["hdop"] = None if eph >= 65535 else round(eph / 100.0, 2)
            self._emit_tlm()
            return

        if mtype == "SYS_STATUS":
            mv = int(getattr(msg, "voltage_battery", 65535))
            ca = int(getattr(msg, "current_battery", -1))
            rem = int(getattr(msg, "battery_remaining", -1))
            self._tlm["battery_v"] = None if mv >= 65535 or mv == 0 else round(mv / 1000.0, 2)
            self._tlm["battery_a"] = None if ca < 0 else round(ca / 100.0, 1)
            self._tlm["battery_pct"] = None if rem < 0 else rem
            self._emit_tlm()
            return

        if mtype == "COMMAND_ACK":
            if int(msg.command) == mavlink2.MAV_CMD_DO_SET_SERVO:
                with self._servo_ack_lock:
                    waiter = self._pending_servo_ack
                    if waiter is not None:
                        waiter["result"] = int(msg.result)
                        waiter["ev"].set()
            return

        if mtype == "SERVO_OUTPUT_RAW":
            port = int(getattr(msg, "port", 0))
            changed = False
            if port == 0:
                for ch in range(9, 17):
                    val = getattr(msg, f"servo{ch}_raw", None)
                    if val is not None and self._servo_raw.get(ch) != int(val):
                        self._servo_raw[ch] = int(val)
                        changed = True
            elif port == 1:
                for idx in range(1, 9):
                    ch = idx + 8
                    val = getattr(msg, f"servo{idx}_raw", None)
                    if val is not None and self._servo_raw.get(ch) != int(val):
                        self._servo_raw[ch] = int(val)
                        changed = True
            now_m = time.monotonic()
            if changed or (self._servo_raw and now_m - self._last_servo_raw_emit >= 1.0):
                self._last_servo_raw_emit = now_m
                self._on_event({"kind": "servo_raw", "data": dict(self._servo_raw)})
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
                    if entry:
                        entry["ack"] = ack
                        entry["ev"].set()
                    self._on_event({"kind": "ack", "data": ack})
            elif ftype == rc.MSG_SURVIVOR:
                surv = rc.parse_survivor(body, flags=frame["flags"])
                if surv:
                    ack_pkt = self._pack_tunnel(
                        rc.make_survivor_ack(surv["id"], seq=self._next_seq())
                    )
                    self._write_serial(ack_pkt)
                    self._on_event({"kind": "survivor", "data": surv})

    def _next_seq(self) -> int:
        self._seq = (self._seq + 1) & 0xFF
        return self._seq

    def _pack_tunnel(self, payload: bytes) -> bytes:
        padded = list(payload[: rc.TUNNEL_MAX_PAYLOAD])
        if len(padded) < rc.TUNNEL_MAX_PAYLOAD:
            padded.extend([0] * (rc.TUNNEL_MAX_PAYLOAD - len(padded)))
        target_sys = self._pi_sysid or self._fc_sysid or 1
        return self._mav_tx.tunnel_encode(
            target_sys,
            rc.COMP_PI_BRIDGE,
            rc.TUNNEL_PAYLOAD_TYPE,
            len(payload),
            padded,
        ).pack(self._mav_tx)

    def _send_tunnel_and_wait(
        self,
        payload: bytes,
        seq: int,
        label: str,
        retries: int = 3,
        timeout: float = 0.7,
    ) -> Tuple[bool, str]:
        pkt = self._pack_tunnel(payload)
        ev = threading.Event()
        entry: Dict[str, Any] = {"ev": ev, "ack": None}
        self._pending_acks[seq] = entry
        try:
            for attempt in range(retries):
                if not self._running:
                    return False, "Disconnected"
                self._write_serial(pkt)
                if ev.wait(timeout=timeout):
                    ack = entry.get("ack") or {}
                    return bool(ack.get("ok", False)), str(ack.get("note", ""))
                if attempt < retries - 1:
                    self._on_event({
                        "kind": "info",
                        "text": f"Retrying {label} ({attempt + 2}/{retries})...",
                    })
            return False, f"No ACK from Pi Bridge for {label}"
        finally:
            self._pending_acks.pop(seq, None)

    def send_command(
        self,
        cmd_id: int,
        args_dict: Optional[Dict[str, Any]] = None,
        flags: int = 0,
        arg_text: str = "",
    ) -> None:
        def _worker() -> None:
            label = rc.CMD_NAMES.get(cmd_id, str(cmd_id))
            if args_dict is None:
                seq = self._next_seq()
                ok, note = self._send_tunnel_and_wait(
                    rc.make_cmd_ex(cmd_id, seq, flags=flags, arg_text=arg_text), seq, label
                )
                if not ok:
                    self._on_event({"kind": "error", "text": note})
                return

            json_str = json.dumps(args_dict, separators=(",", ":"))
            json_bytes = json_str.encode("utf-8")
            if len(json_bytes) <= rc.MAX_BODY_SIZE - 1:
                seq = self._next_seq()
                ok, note = self._send_tunnel_and_wait(
                    rc.make_cmd_ex(cmd_id, seq, flags=flags, arg_text=json_str),
                    seq,
                    label,
                )
                if not ok:
                    self._on_event({"kind": "error", "text": note})
                return

            crc = zlib.crc32(json_bytes) & 0xFFFFFFFF
            compressed = zlib.compress(json_bytes, level=9)
            chunks = [
                compressed[i : i + rc.MAX_BODY_SIZE]
                for i in range(0, len(compressed), rc.MAX_BODY_SIZE)
            ]
            meta_seq = self._next_seq()
            ok, note = self._send_tunnel_and_wait(
                rc.make_args_meta(cmd_id, len(chunks), crc, seq=meta_seq),
                meta_seq,
                f"{label} ARGS_META",
            )
            if not ok:
                self._on_event({"kind": "error", "text": note})
                return

            for idx, chunk in enumerate(chunks):
                c_seq = self._next_seq()
                ok, note = self._send_tunnel_and_wait(
                    rc.make_args_chunk(idx, chunk, seq=c_seq),
                    c_seq,
                    f"{label} ARGS {idx + 1}/{len(chunks)}",
                )
                if not ok:
                    self._on_event({"kind": "error", "text": note})
                    return

            seq = self._next_seq()
            ok, note = self._send_tunnel_and_wait(
                rc.make_cmd_ex(cmd_id, seq, flags=flags | rc.FLAG_USE_STAGED_ARGS),
                seq,
                label,
            )
            if not ok:
                self._on_event({"kind": "error", "text": note})

        threading.Thread(target=_worker, daemon=True).start()

    def send_shell_exec(self, cmd_text: str) -> None:
        def _worker() -> None:
            cleaned = cmd_text.strip()
            if not cleaned:
                return
            label = rc.CMD_NAMES[rc.CMD_SHELL_EXEC]
            raw_bytes = cleaned.encode("utf-8")
            if len(raw_bytes) <= rc.MAX_BODY_SIZE - 1:
                seq = self._next_seq()
                ok, note = self._send_tunnel_and_wait(
                    rc.make_cmd_ex(rc.CMD_SHELL_EXEC, seq, flags=0, arg_text=cleaned),
                    seq,
                    label,
                )
                if not ok:
                    self._on_event({"kind": "error", "text": note})
                return

            json_bytes = json.dumps({"cmd": cleaned}, separators=(",", ":")).encode("utf-8")
            crc = zlib.crc32(json_bytes) & 0xFFFFFFFF
            compressed = zlib.compress(json_bytes, level=9)
            chunks = [
                compressed[i : i + rc.MAX_BODY_SIZE]
                for i in range(0, len(compressed), rc.MAX_BODY_SIZE)
            ]
            meta_seq = self._next_seq()
            ok, note = self._send_tunnel_and_wait(
                rc.make_args_meta(rc.CMD_SHELL_EXEC, len(chunks), crc, seq=meta_seq),
                meta_seq,
                f"{label} META",
            )
            if not ok:
                self._on_event({"kind": "error", "text": note})
                return

            for idx, chunk in enumerate(chunks):
                c_seq = self._next_seq()
                ok, note = self._send_tunnel_and_wait(
                    rc.make_args_chunk(idx, chunk, seq=c_seq),
                    c_seq,
                    f"{label} {idx + 1}/{len(chunks)}",
                )
                if not ok:
                    self._on_event({"kind": "error", "text": note})
                    return

            seq = self._next_seq()
            ok, note = self._send_tunnel_and_wait(
                rc.make_cmd_ex(rc.CMD_SHELL_EXEC, seq, flags=rc.FLAG_USE_STAGED_ARGS),
                seq,
                label,
            )
            if not ok:
                self._on_event({"kind": "error", "text": note})

        threading.Thread(target=_worker, daemon=True).start()

    def set_servo(
        self,
        channel: int,
        pwm: int,
        label: str = "",
        retries: int = 3,
        timeout: float = 0.8,
    ) -> None:
        def _worker() -> None:
            if not (CAM_SERVO_MIN_CH <= channel <= CAM_SERVO_MAX_CH):
                self._on_event({
                    "kind": "servo_ack",
                    "ok": False,
                    "channel": channel,
                    "pwm": pwm,
                    "raw": None,
                    "label": label,
                    "note": f"Channel {channel} blocked (use AUX {CAM_SERVO_MIN_CH}-{CAM_SERVO_MAX_CH})",
                })
                return
            if not (500 <= pwm <= 2500):
                self._on_event({
                    "kind": "servo_ack",
                    "ok": False,
                    "channel": channel,
                    "pwm": pwm,
                    "raw": None,
                    "label": label,
                    "note": f"PWM {pwm} out of safe range (500-2500 us)",
                })
                return

            with self._servo_cmd_lock:
                target_sys = self._fc_sysid or 1
                ack_res: Optional[int] = None
                for attempt in range(retries):
                    if not self._running:
                        self._on_event({
                            "kind": "servo_ack",
                            "ok": False,
                            "channel": channel,
                            "pwm": pwm,
                            "raw": None,
                            "label": label,
                            "note": "Disconnected",
                        })
                        return

                    ev = threading.Event()
                    waiter: Dict[str, Any] = {"ev": ev, "result": None}
                    with self._servo_ack_lock:
                        self._pending_servo_ack = waiter

                    try:
                        pkt = self._mav_tx.command_long_encode(
                            target_sys,
                            rc.COMP_AUTOPILOT,
                            mavlink2.MAV_CMD_DO_SET_SERVO,
                            attempt,
                            float(channel),
                            float(pwm),
                            0.0, 0.0, 0.0, 0.0, 0.0,
                        ).pack(self._mav_tx)
                        self._write_serial(pkt)
                        if ev.wait(timeout=timeout):
                            ack_res = waiter.get("result")
                            break
                    finally:
                        with self._servo_ack_lock:
                            if self._pending_servo_ack is waiter:
                                self._pending_servo_ack = None

                if ack_res is None:
                    self._on_event({
                        "kind": "servo_ack",
                        "ok": False,
                        "channel": channel,
                        "pwm": pwm,
                        "raw": self._servo_raw.get(channel),
                        "label": label,
                        "note": f"No ACK from Pixhawk for ch{channel} -> {pwm} us",
                    })
                    return

                ok = ack_res in (
                    mavlink2.MAV_RESULT_ACCEPTED,
                    mavlink2.MAV_RESULT_IN_PROGRESS,
                )
                if ok:
                    time.sleep(0.15)
                raw = self._servo_raw.get(channel)
                res_name = _MAV_RESULT_NAMES.get(ack_res, f"RESULT_{ack_res}")
                if ok:
                    raw_txt = f" (RAW {raw} us)" if raw is not None else ""
                    if raw is not None and abs(raw - pwm) > 15:
                        note = f"ch{channel} -> {pwm} us {raw_txt} [clamped/mismatch]"
                        ok = False
                    else:
                        note = f"OK: ch{channel} -> {pwm} us{raw_txt}"
                else:
                    note = f"ch{channel} -> {pwm} us failed ({res_name})"

                self._on_event({
                    "kind": "servo_ack",
                    "ok": ok,
                    "channel": channel,
                    "pwm": pwm,
                    "raw": raw,
                    "label": label,
                    "note": note,
                })

        threading.Thread(target=_worker, daemon=True).start()

    def upload_kml_bytes(self, filename: str, raw: bytes) -> None:
        clean_name = os.path.basename(filename.strip())

        def _worker() -> None:
            crc = zlib.crc32(raw) & 0xFFFFFFFF
            compressed = zlib.compress(raw, level=9)
            chunks = [
                compressed[i : i + rc.MAX_BODY_SIZE]
                for i in range(0, len(compressed), rc.MAX_BODY_SIZE)
            ] or [b""]

            self._on_event({"kind": "info", "text": f"Uploading {clean_name} ({len(chunks)} chunks)..."})
            meta_seq = self._next_seq()
            ok, note = self._send_tunnel_and_wait(
                rc.make_kml_meta(clean_name, len(chunks), crc, seq=meta_seq),
                meta_seq,
                f"KML_META ({clean_name})",
                retries=4,
                timeout=0.9,
            )
            if not ok:
                self._on_event({"kind": "kml_done", "ok": False, "note": note, "filename": clean_name})
                return

            for idx, chunk in enumerate(chunks):
                c_seq = self._next_seq()
                ok, note = self._send_tunnel_and_wait(
                    rc.make_kml_chunk(idx, chunk, seq=c_seq),
                    c_seq,
                    f"KML {idx + 1}/{len(chunks)}",
                    retries=4,
                    timeout=0.9,
                )
                if not ok:
                    self._on_event({"kind": "kml_done", "ok": False, "note": note, "filename": clean_name})
                    return
                self._on_event({
                    "kind": "info",
                    "text": f"Uploading {clean_name}: {idx + 1}/{len(chunks)} chunks",
                })

            self._on_event({"kind": "kml_done", "ok": True, "note": note, "filename": clean_name})

        threading.Thread(target=_worker, daemon=True).start()

    def upload_targets(self, targets: List[Dict[str, Any]]) -> None:
        def _worker() -> None:
            ids = [int(t["id"]) for t in targets]
            raw = json.dumps({"targets": targets}, separators=(",", ":")).encode("utf-8")
            crc = zlib.crc32(raw) & 0xFFFFFFFF
            compressed = zlib.compress(raw, level=9)
            chunks = [
                compressed[i : i + rc.MAX_BODY_SIZE]
                for i in range(0, len(compressed), rc.MAX_BODY_SIZE)
            ] or [b""]

            self._on_event({
                "kind": "info",
                "text": f"Uploading {len(targets)} target(s) ({len(chunks)} chunks)...",
            })
            meta_seq = self._next_seq()
            ok, note = self._send_tunnel_and_wait(
                rc.make_targets_meta(len(chunks), crc, seq=meta_seq),
                meta_seq,
                f"TARGETS_META ({len(targets)})",
                retries=4,
                timeout=0.9,
            )
            if not ok:
                self._on_event({"kind": "targets_done", "ok": False, "note": note, "count": len(targets), "ids": ids})
                return

            for idx, chunk in enumerate(chunks):
                c_seq = self._next_seq()
                ok, note = self._send_tunnel_and_wait(
                    rc.make_targets_chunk(idx, chunk, seq=c_seq),
                    c_seq,
                    f"TARGETS {idx + 1}/{len(chunks)}",
                    retries=4,
                    timeout=0.9,
                )
                if not ok:
                    self._on_event({"kind": "targets_done", "ok": False, "note": note, "count": len(targets), "ids": ids})
                    return

            self._on_event({"kind": "targets_done", "ok": True, "note": note, "count": len(targets), "ids": ids})

        threading.Thread(target=_worker, daemon=True).start()


class VideoStreamWorker:
    """Zero-lag OpenCV video reader encoding JPEG frames for MJPEG streaming."""

    def __init__(self, get_tlm_cb, on_event) -> None:
        self._get_tlm = get_tlm_cb
        self._on_event = on_event
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._latest_bgr: Any = None
        self._latest_jpeg: Optional[bytes] = None
        self._frame_seq = 0
        self._status = "Stopped"
        self._status_level = "idle"
        self._hud = True
        self._fps = 0.0
        self._res = (0, 0)

    def start(self, source: Any, backend: str = "dshow", width: int = 0, height: int = 0, hud: bool = True) -> None:
        if cv2 is None:
            raise RuntimeError("opencv-python is not installed")
        self.stop()
        self._hud = bool(hud)
        self._running = True
        self._set_status("Opening video source...", "warn")
        self._thread = threading.Thread(
            target=self._run,
            args=(source, backend, width, height),
            daemon=True,
        )
        self._thread.start()

    def set_hud(self, enabled: bool) -> None:
        self._hud = bool(enabled)

    def stop(self) -> None:
        self._running = False
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.5)
        self._thread = None
        with self._cond:
            self._latest_jpeg = None
            self._cond.notify_all()
        self._set_status("Stopped", "idle")

    def is_running(self) -> bool:
        return self._running

    def get_status(self) -> Dict[str, Any]:
        with self._lock:
            return {
                "running": self._running,
                "text": self._status,
                "level": self._status_level,
                "fps": round(self._fps, 1),
                "width": self._res[0],
                "height": self._res[1],
            }

    def save_snapshot(self) -> Optional[str]:
        if cv2 is None:
            return None
        with self._lock:
            frame = None if self._latest_bgr is None else self._latest_bgr.copy()
        if frame is None:
            return None
        snap_dir = os.path.join(SCRIPT_DIR, "snapshots")
        os.makedirs(snap_dir, exist_ok=True)
        out_path = os.path.join(snap_dir, time.strftime("fpv_%Y-%m-%d_%H-%M-%S.png"))
        if cv2.imwrite(out_path, frame):
            return out_path
        return None

    def wait_next_jpeg(self, last_seq: int, timeout: float = 1.0) -> Tuple[int, Optional[bytes]]:
        with self._cond:
            if self._running and self._frame_seq == last_seq:
                self._cond.wait(timeout=timeout)
            return self._frame_seq, self._latest_jpeg

    def _set_status(self, text: str, level: str) -> None:
        with self._lock:
            self._status = text
            self._status_level = level
        self._on_event({
            "kind": "video_status",
            "data": {
                "running": self._running,
                "text": text,
                "level": level,
                "fps": round(self._fps, 1),
                "width": self._res[0],
                "height": self._res[1],
            },
        })

    def _draw_hud(self, frame: Any) -> None:
        h, w = frame.shape[:2]
        tlm = self._get_tlm()
        alt = "--" if tlm.get("alt") is None else f"{tlm['alt']:.1f}m"
        gs = "--" if tlm.get("groundspeed") is None else f"{tlm['groundspeed']:.1f}m/s"
        yaw = "--" if tlm.get("yaw") is None else f"{tlm['yaw']:.0f}deg"
        dist = "--" if tlm.get("dist_mav") is None else f"{tlm['dist_mav']:.0f}m"
        hud = f"ALT {alt} | GS {gs} | YAW {yaw} | DIST {dist}"
        cv2.rectangle(frame, (0, 0), (w, 26), (12, 16, 22), -1)
        cv2.putText(frame, hud, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (80, 235, 255), 1, cv2.LINE_AA)

    def _run(self, source: Any, backend: str, req_w: int, req_h: int) -> None:
        assert cv2 is not None
        cap = None
        try:
            cap = open_cv_capture(source, backend)
            if not cap or not cap.isOpened():
                self._running = False
                self._set_status(f"Cannot open source {source!r}", "error")
                return
            try:
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            except Exception:
                pass
            if req_w > 0 and req_h > 0:
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(req_w))
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(req_h))

            self._set_status("Waiting for video signal...", "warn")
            fail_count = 0
            fps_t0 = time.monotonic()
            fps_frames = 0
            last_status_ts = 0.0

            while self._running:
                ok, frame = cap.read()
                if not ok or frame is None or frame.size == 0:
                    fail_count += 1
                    if fail_count >= 25:
                        self._set_status("No signal (check VTX / USB receiver)", "warn")
                    time.sleep(0.03)
                    continue

                fail_count = 0
                fps_frames += 1
                now = time.monotonic()
                dt = now - fps_t0
                if dt >= 1.0:
                    self._fps = fps_frames / dt
                    fps_frames = 0
                    fps_t0 = now

                h, w = frame.shape[:2]
                draw = frame.copy() if self._hud else frame
                if self._hud:
                    self._draw_hud(draw)
                ok_enc, buf = cv2.imencode(".jpg", draw, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
                if not ok_enc:
                    continue

                with self._cond:
                    self._latest_bgr = frame
                    self._latest_jpeg = buf.tobytes()
                    self._frame_seq += 1
                    self._res = (w, h)
                    self._cond.notify_all()

                if now - last_status_ts >= 1.0:
                    last_status_ts = now
                    fps_txt = f"{self._fps:.1f} fps" if self._fps > 0 else "receiving"
                    self._set_status(f"LIVE {w}x{h} @ {fps_txt}", "ok")
        except Exception as exc:
            self._running = False
            self._set_status(f"Video error: {exc}", "error")
        finally:
            if cap is not None:
                try:
                    cap.release()
                except Exception:
                    pass
            if not self._running:
                self._set_status("Stopped", "idle")


class GroundBridgeApp:
    """Shared state container coordinating SerialMavlinkBridge, Video, and WS broadcast."""

    def __init__(self) -> None:
        self.bridge: Optional[SerialMavlinkBridge] = None
        self._state_lock = threading.Lock()
        self._ws_loop: Optional[asyncio.AbstractEventLoop] = None
        self._ws_clients: set = set()
        self._uploaded_kml_files: set[str] = set()

        self.connected = False
        self.connection_cfg: Dict[str, Any] = {
            "port": "",
            "baud": 115200,
            "mp_udp_port": 14550,
            "udp_mode": "udp_push",
        }
        self.last_fc_hb = 0.0
        self.last_pi_hb = 0.0
        self.telemetry: Dict[str, Any] = {}
        self.scout_status: Dict[str, Any] = {"running": False, "code": None, "known": False}
        self.mission_status: Dict[str, Any] = {"running": False, "code": None, "known": False}
        self.survivor_count_pi = 0
        self.servo_raw: Dict[int, int] = {}
        self.stats: Dict[str, int] = {"ser_rx": 0, "ser_tx": 0, "udp_rx": 0, "udp_tx": 0}
        self.active_note = ""
        self._active_scout_script: str = rc.DEFAULT_SCOUT_SCRIPT
        self._active_mission_script: str = (
            "scout_sweep.py" if "scout_sweep.py" in rc.MISSION_SCRIPTS else rc.DEFAULT_MISSION_SCRIPT
        )
        self.logger = TerminalSessionLogger(mode="web")
        self.video = VideoStreamWorker(lambda: dict(self.telemetry), self.on_event)
        self.tiles = OfflineTileCache(TILE_CACHE_DIR, self.on_event)

    def set_ws_loop(self, loop: asyncio.AbstractEventLoop) -> None:
        self._ws_loop = loop

    def register_ws(self, ws: Any) -> None:
        self._ws_clients.add(ws)

    def unregister_ws(self, ws: Any) -> None:
        self._ws_clients.discard(ws)

    def broadcast(self, event: Dict[str, Any]) -> None:
        loop = self._ws_loop
        if loop is None or not self._ws_clients:
            return
        payload = json.dumps(event, separators=(",", ":"))
        for ws in list(self._ws_clients):
            asyncio.run_coroutine_threadsafe(self._safe_send(ws, payload), loop)

    async def _safe_send(self, ws: Any, payload: str) -> None:
        try:
            await ws.send(payload)
        except Exception:
            self._ws_clients.discard(ws)

    def on_event(self, ev: Dict[str, Any]) -> None:
        kind = ev.get("kind")
        log_status_changed = False
        with self._state_lock:
            if kind == "fc_hb":
                self.last_fc_hb = float(ev["ts"])
            elif kind == "pi_hb":
                self.last_pi_hb = float(ev["ts"])
            elif kind == "tlm":
                self.telemetry = dict(ev["data"])
            elif kind == "status":
                st = ev["data"]
                self.scout_status = {
                    "running": bool(st["scout_running"]),
                    "code": st["scout_code"],
                    "known": True,
                }
                self.mission_status = {
                    "running": bool(st["mission_running"]),
                    "code": st["mission_code"],
                    "known": True,
                }
                self.survivor_count_pi = int(st.get("survivor_count", 0))
                log_status_changed = self.logger.record_process_status(
                    scout_running=bool(st["scout_running"]),
                    scout_code=st["scout_code"],
                    mission_running=bool(st["mission_running"]),
                    mission_code=st["mission_code"],
                    scout_script_hint=self._active_scout_script,
                    mission_script_hint=self._active_mission_script,
                )
            elif kind == "log":
                d = ev["data"]
                target = d["target"]
                hint = (
                    self._active_scout_script
                    if target == rc.TARGET_SCOUT
                    else self._active_mission_script
                    if target == rc.TARGET_MISSION
                    else None
                )
                closed_run = self.logger.record_log_line(target, d["line"], script_hint=hint)
                if closed_run is not None:
                    log_status_changed = True
            elif kind == "statustext":
                self.logger.record_statustext(str(ev.get("text", "")))
            elif kind == "ack":
                d = ev["data"]
                cid = int(d.get("cmd_id", 0))
                self.logger.record_ack(
                    cid, bool(d.get("ok")), str(d.get("note", "")), rc.CMD_NAMES.get(cid, str(cid))
                )
                if cid in (rc.CMD_START_SCOUT, rc.CMD_START_MISSION) and not d.get("ok"):
                    log_status_changed = True
            elif kind == "survivor":
                d = ev["data"]
                self.logger.record_survivor(
                    int(d["id"]), float(d["lat"]), float(d["lon"]), float(d.get("conf", 0.0))
                )
            elif kind == "servo_ack":
                tag = "SERVO OK" if ev.get("ok") else "SERVO ERR"
                self.logger.record_system(tag, str(ev.get("note", "")))
            elif kind == "servo_raw":
                self.servo_raw = {int(k): int(v) for k, v in ev["data"].items()}
            elif kind == "stats":
                self.stats = {
                    "ser_rx": int(ev["ser_rx"]),
                    "ser_tx": int(ev["ser_tx"]),
                    "udp_rx": int(ev["udp_rx"]),
                    "udp_tx": int(ev["udp_tx"]),
                }
            elif kind == "kml_done":
                tag = "KML OK" if ev.get("ok") else "KML ERR"
                self.logger.record_system(tag, f"{ev.get('filename', '')}: {ev.get('note', '')}")
                if ev.get("ok"):
                    self._uploaded_kml_files.add(str(ev["filename"]))
            elif kind == "targets_done":
                tag = "TARGETS OK" if ev.get("ok") else "TARGETS ERR"
                self.logger.record_system(tag, str(ev.get("note", "")))
            elif kind in ("error", "info"):
                text = str(ev.get("text", ""))
                self.active_note = text
                self.logger.record_system("ERROR" if kind == "error" else "INFO", text)
        self.broadcast(ev)
        if log_status_changed:
            self.broadcast({"kind": "log_status", "data": self.logger.get_status()})

    def snapshot(self) -> Dict[str, Any]:
        with self._state_lock:
            return {
                "connected": self.connected,
                "connection": dict(self.connection_cfg),
                "last_fc_hb": self.last_fc_hb,
                "last_pi_hb": self.last_pi_hb,
                "telemetry": dict(self.telemetry),
                "scout_status": dict(self.scout_status),
                "mission_status": dict(self.mission_status),
                "survivor_count_pi": self.survivor_count_pi,
                "servo_raw": {str(k): v for k, v in self.servo_raw.items()},
                "stats": dict(self.stats),
                "note": self.active_note,
                "video": self.video.get_status(),
                "logs": self.logger.get_status(),
                "server_time": time.time(),
            }

    def discover_kml_files(self) -> List[str]:
        found: Dict[str, str] = {}
        for d in (PI_SCRIPTS_DIR, REPO_ROOT, UPLOAD_CACHE_DIR):
            if not os.path.isdir(d):
                continue
            try:
                for entry in os.listdir(d):
                    if entry.lower().endswith(".kml") and os.path.isfile(os.path.join(d, entry)):
                        found.setdefault(entry.lower(), entry)
            except OSError:
                continue
        for name in self._uploaded_kml_files:
            clean = os.path.basename(name.strip())
            if clean.lower().endswith(".kml"):
                found.setdefault(clean.lower(), clean)
        return sorted(found.values(), key=str.lower)

    def resolve_kml_path(self, name: str) -> Optional[str]:
        clean = os.path.basename(name.strip())
        if not clean:
            return None
        for d in (UPLOAD_CACHE_DIR, PI_SCRIPTS_DIR, REPO_ROOT):
            candidate = os.path.join(d, clean)
            if os.path.isfile(candidate):
                return candidate
        return None

    def discover_target_files(self) -> List[str]:
        found: Dict[str, str] = {
            "staged_targets.json": "staged_targets.json",
            "scout_survivors.json": "scout_survivors.json",
        }
        if os.path.isdir(PI_SCRIPTS_DIR):
            try:
                for entry in os.listdir(PI_SCRIPTS_DIR):
                    if entry.lower().endswith((".json", ".kml")) and os.path.isfile(
                        os.path.join(PI_SCRIPTS_DIR, entry)
                    ):
                        found.setdefault(entry.lower(), entry)
            except OSError:
                pass
        ordered = ["staged_targets.json", "scout_survivors.json"]
        rest = sorted((v for k, v in found.items() if k not in ordered), key=str.lower)
        return ordered + rest

    def list_ports(self) -> List[Dict[str, str]]:
        return [
            {
                "device": p.device,
                "description": p.description or p.device,
            }
            for p in serial.tools.list_ports.comports()
        ]

    def get_bootstrap(self) -> Dict[str, Any]:
        initial_mission = (
            "scout_sweep.py" if "scout_sweep.py" in rc.MISSION_SCRIPTS else rc.DEFAULT_MISSION_SCRIPT
        )
        return {
            "version": "1.0.0",
            "platform": sys.platform,
            "scout_scripts": list(rc.SCOUT_SCRIPTS),
            "default_scout_script": rc.DEFAULT_SCOUT_SCRIPT,
            "mission_scripts": list(rc.MISSION_SCRIPTS),
            "default_mission_script": initial_mission,
            "scout_flag_specs": {
                s: spec_to_json(rc.get_scout_flag_spec(s)) for s in rc.SCOUT_SCRIPTS
            },
            "mission_flag_specs": {
                s: spec_to_json(rc.get_mission_flag_spec(s)) for s in rc.MISSION_SCRIPTS
            },
            "commands": {v: int(k) for k, v in rc.CMD_NAMES.items()},
            "targets": {
                "BRIDGE": rc.TARGET_BRIDGE,
                "SCOUT": rc.TARGET_SCOUT,
                "MISSION": rc.TARGET_MISSION,
                "SHELL": rc.TARGET_SHELL,
            },
            "cam_servo": {
                "default_ch": CAM_SERVO_DEFAULT_CH,
                "min_ch": CAM_SERVO_MIN_CH,
                "max_ch": CAM_SERVO_MAX_CH,
                "pwm_0deg": CAM_SERVO_PWM_0DEG,
                "pwm_90deg": CAM_SERVO_PWM_90DEG,
                "presets": CAM_SERVO_PRESETS,
            },
            "video": {
                "available": cv2 is not None,
                "default_source": "1" if sys.platform == "win32" else "0",
                "default_backend": "DirectShow (USB)" if sys.platform == "win32" else "Auto",
                "backends": ["DirectShow (USB)", "Auto"] if sys.platform == "win32" else ["Auto"],
                "resolutions": [
                    "Auto",
                    "640x480 (NTSC)",
                    "720x480 (NTSC)",
                    "720x576 (PAL)",
                    "1280x720",
                ],
            },
            "ports": self.list_ports(),
            "kml_files": self.discover_kml_files(),
            "target_files": self.discover_target_files(),
            "state": self.snapshot(),
        }

    def connect(self, port: str, baud: int, mp_udp_port: int, udp_mode: str) -> Dict[str, Any]:
        self.disconnect()
        if not port:
            raise ValueError("Select a COM port first.")
        mode = (
            SerialMavlinkBridge.UDP_MODE_HOST
            if str(udp_mode).lower().startswith("udp_host") or str(udp_mode).startswith("UDPCI")
            else SerialMavlinkBridge.UDP_MODE_PUSH
        )
        b = SerialMavlinkBridge(
            port=port,
            baud=int(baud),
            mp_udp_port=int(mp_udp_port),
            on_event=self.on_event,
            udp_mode=mode,
        )
        b.start()
        self.bridge = b
        with self._state_lock:
            self.connected = True
            self.connection_cfg = {
                "port": port,
                "baud": int(baud),
                "mp_udp_port": int(mp_udp_port),
                "udp_mode": mode,
            }
            self.scout_status = {"running": False, "code": None, "known": False}
            self.mission_status = {"running": False, "code": None, "known": False}
        note = (
            f"[GROUND] Connected {port} @ {baud} | Hosting UDP :{mp_udp_port} (MP -> UDPCI 127.0.0.1:{mp_udp_port})"
            if mode == SerialMavlinkBridge.UDP_MODE_HOST
            else f"[GROUND] Connected {port} @ {baud} (forwarding to UDP 127.0.0.1:{mp_udp_port})"
        )
        self.logger.record_connection(
            True,
            port=port,
            baud=int(baud),
            mp_udp_port=int(mp_udp_port),
            udp_mode=mode,
            note=note,
        )
        self.on_event({"kind": "connection", "connected": True, "connection": dict(self.connection_cfg)})
        self.on_event({"kind": "info", "text": note})
        self.broadcast({"kind": "log_status", "data": self.logger.get_status()})
        return {"ok": True, "note": note}

    def disconnect(self) -> Dict[str, Any]:
        was_connected = self.connected or self.bridge is not None
        if self.bridge is not None:
            self.bridge.stop()
            self.bridge = None
        with self._state_lock:
            self.connected = False
            self.last_fc_hb = 0.0
            self.last_pi_hb = 0.0
        if was_connected:
            self.logger.record_connection(False, note="[GROUND] Disconnected")
            self.broadcast({"kind": "log_status", "data": self.logger.get_status()})
        self.on_event({"kind": "connection", "connected": False, "connection": dict(self.connection_cfg)})
        self.on_event({"kind": "info", "text": "[GROUND] Disconnected"})
        return {"ok": True}

    def record_dispatched_command(self, cmd_id: int, args_dict: Optional[Dict[str, Any]]) -> None:
        if cmd_id == rc.CMD_START_SCOUT:
            script_name = rc.DEFAULT_SCOUT_SCRIPT
            if isinstance(args_dict, dict) and args_dict.get("script"):
                script_name = str(args_dict["script"]).strip()
            self._active_scout_script = script_name
            try:
                args_list = rc.build_flag_args(rc.get_scout_flag_spec(script_name), args_dict or {})
            except Exception:
                args_list = []
            self.logger.record_script_start("vision", script_name, args_list)
            self.broadcast({"kind": "log_status", "data": self.logger.get_status()})
        elif cmd_id == rc.CMD_START_MISSION:
            script_name = self._active_mission_script
            if isinstance(args_dict, dict) and args_dict.get("script"):
                script_name = str(args_dict["script"]).strip()
            self._active_mission_script = script_name
            try:
                args_list = rc.build_flag_args(rc.get_mission_flag_spec(script_name), args_dict or {})
            except Exception:
                args_list = []
            self.logger.record_script_start("mission", script_name, args_list)
            self.broadcast({"kind": "log_status", "data": self.logger.get_status()})
        elif cmd_id == rc.CMD_STOP_SCOUT:
            self.logger.record_script_stop_requested("vision")
        elif cmd_id == rc.CMD_STOP_MISSION:
            self.logger.record_script_stop_requested("mission")
        elif cmd_id == rc.CMD_SHELL_CANCEL:
            self.logger.record_system("SHELL", "Dispatched SHELL_CANCEL")

    def preview_kml(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        kml_name = str(payload.get("kml", "")).strip()
        flags = payload.get("flags") or {}
        if not kml_name:
            raise ValueError("No KML file selected")
        path = self.resolve_kml_path(kml_name)
        if not path:
            raise FileNotFoundError(f"KML file not found locally: {kml_name}")

        raw_pts, is_polygon = kml_coverage.parse_kml_boundary_with_kind(path)
        if not raw_pts:
            raise ValueError(f"No coordinates found in {kml_name}")

        alt_m = float(flags.get("--alt") or 10.0)
        plan_grid_flag = bool(flags.get("--plan-grid", False))
        raw_wp_flag = bool(flags.get("--raw-waypoints", False))
        use_planner = plan_grid_flag or (not raw_wp_flag and (is_polygon or len(raw_pts) >= 3))

        home_lat = payload.get("home_lat")
        home_lon = payload.get("home_lon")
        start_ll: Optional[Tuple[float, float]] = None
        if home_lat is not None and home_lon is not None:
            start_ll = (float(home_lat), float(home_lon))

        if use_planner and len(raw_pts) >= 3:
            def _opt_float(key: str) -> Optional[float]:
                v = flags.get(key)
                if v is None or str(v).strip() == "":
                    return None
                return float(v)

            def _opt_int(key: str) -> Optional[int]:
                v = flags.get(key)
                if v is None or str(v).strip() == "":
                    return None
                return int(v)

            sweep_angle_raw = str(flags.get("--sweep-angle") or "auto").strip().lower()
            sweep_angle = None if sweep_angle_raw in ("", "auto") else float(sweep_angle_raw)

            cam_cfg = kml_coverage.load_camera_settings()
            eff_center = float(flags.get("--center-circle-ratio") or 0.0)
            if eff_center <= 0.0:
                eff_center = cam_cfg.center_circle_ratio if cam_cfg.center_only else 1.0

            speed_v = float(flags.get("--speed") or 0.0)
            spacing_v = float(flags.get("--sweep-spacing") or 0.0)
            overlap_v = float(flags.get("--overlap") or 0.30)
            wp_spacing_v = float(flags.get("--wp-spacing") or 0.0)
            edge_margin_v = float(flags.get("--edge-margin") or 0.0)
            spacing_mode = str(flags.get("--spacing-mode") or "balanced").strip().lower()
            if spacing_mode not in ("balanced", "conservative"):
                spacing_mode = "balanced"
            end_caps = not bool(flags.get("--no-end-caps", False))

            plan = kml_coverage.generate_coverage_plan(
                kml_path=path,
                alt_m=alt_m,
                spacing_m=spacing_v,
                hfov_deg=_opt_float("--hfov"),
                overlap=overlap_v,
                sweep_angle_deg=sweep_angle,
                wp_spacing_m=wp_spacing_v,
                start_latlon=start_ll,
                edge_margin_m=edge_margin_v,
                center_circle_ratio=eff_center,
                mount_pitch_deg=_opt_float("--tilt"),
                min_grazing_angle_deg=_opt_float("--min-grazing-angle"),
                max_usable_range_m=_opt_float("--max-range"),
                spacing_mode=spacing_mode,
                speed_mps=speed_v if speed_v > 0 else None,
                fps=_opt_float("--vision-fps"),
                min_det=_opt_int("--min-det"),
                end_caps=end_caps,
                camera_settings=cam_cfg,
            )
            fp = plan.footprint
            return {
                "kml": os.path.basename(path),
                "is_grid": True,
                "is_polygon": bool(is_polygon),
                "boundary": [[lat, lon] for lat, lon in plan.boundary_latlon],
                "waypoints": [[lat, lon] for lat, lon in plan.waypoints_latlon],
                "area_m2": round(plan.area_m2, 1),
                "sweep_angle_deg": round(plan.sweep_angle_deg, 1),
                "spacing_m": round(plan.spacing_m, 2),
                "spacing_mode": plan.spacing_mode,
                "total_distance_m": round(plan.total_distance_m, 1),
                "strip_count": plan.strip_count,
                "end_cap_count": plan.end_cap_count,
                "all_waypoints_inside": bool(plan.all_waypoints_inside),
                "min_frames_in_view": round(plan.min_frames_in_view, 1),
                "footprint": (
                    {
                        "hfov_deg": round(fp.hfov_deg, 2),
                        "mount_pitch_deg": round(fp.mount_pitch_deg, 1),
                        "min_grazing_angle_deg": round(fp.min_grazing_angle_deg, 1),
                        "d_near_m": round(fp.d_near_m, 1),
                        "d_far_m": round(fp.d_far_m, 1),
                        "width_mid_m": round(fp.width_mid_m, 1),
                    }
                    if fp
                    else None
                ),
            }

        # Ordered raw waypoints fallback (e.g., 2-point KML or --raw-waypoints)
        prepared_poly = kml_coverage.prepare_boundary_polygon(raw_pts, is_ordered_polygon=is_polygon)
        ordered_boundary: List[List[float]] = []
        if prepared_poly is not None:
            lat0, lon0, m_lat, m_lon, poly_xy = prepared_poly
            ordered_boundary = [
                [lat0 + y / m_lat, lon0 + x / m_lon] for x, y in poly_xy
            ]
        total_dist = sum(
            haversine_m(raw_pts[i - 1][0], raw_pts[i - 1][1], raw_pts[i][0], raw_pts[i][1])
            for i in range(1, len(raw_pts))
        )
        return {
            "kml": os.path.basename(path),
            "is_grid": False,
            "is_polygon": bool(is_polygon),
            "boundary": ordered_boundary,
            "waypoints": [[lat, lon] for lat, lon in raw_pts],
            "area_m2": 0.0,
            "sweep_angle_deg": 0.0,
            "spacing_m": 0.0,
            "spacing_mode": "raw",
            "total_distance_m": round(total_dist, 1),
            "strip_count": 0,
            "end_cap_count": 0,
            "all_waypoints_inside": True,
            "min_frames_in_view": 0.0,
            "footprint": None,
        }

    def scan_video_sources(self, backend: str = "dshow") -> None:
        if cv2 is None:
            self.on_event({"kind": "video_scan", "sources": []})
            return

        def _worker() -> None:
            found: List[str] = []
            for idx in range(6):
                cap = None
                try:
                    cap = open_cv_capture(idx, backend)
                    if cap and cap.isOpened():
                        w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH) or 0)
                        h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT) or 0)
                        found.append(f"{idx} ({w}x{h})" if (w > 0 and h > 0) else str(idx))
                except Exception:
                    pass
                finally:
                    if cap is not None:
                        try:
                            cap.release()
                        except Exception:
                            pass
            self.on_event({"kind": "video_scan", "sources": found})

        threading.Thread(target=_worker, daemon=True).start()


APP = GroundBridgeApp()


class BridgeRequestHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, format: str, *args: Any) -> None:
        return  # Keep console clean

    def _cors_headers(self) -> None:
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")

    def _send_json(self, code: int, data: Any) -> None:
        raw = json.dumps(data, separators=(",", ":")).encode("utf-8")
        self.send_response(code)
        self._cors_headers()
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(raw)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(raw)

    def _read_json(self) -> Dict[str, Any]:
        length = int(self.headers.get("Content-Length") or "0")
        if length <= 0:
            return {}
        body = self.rfile.read(length)
        return json.loads(body.decode("utf-8"))

    def do_OPTIONS(self) -> None:
        self.send_response(204)
        self._cors_headers()
        self.send_header("Content-Length", "0")
        self.end_headers()

    def do_GET(self) -> None:
        parsed = urllib.parse.urlparse(self.path)
        path = parsed.path

        if path == "/api/health":
            self._send_json(200, {"ok": True, "connected": APP.connected, "ws_port": WS_PORT})
            return
        if path == "/api/bootstrap":
            self._send_json(200, APP.get_bootstrap())
            return
        if path == "/api/ports":
            self._send_json(200, {"ports": APP.list_ports()})
            return
        if path == "/api/files":
            self._send_json(200, {
                "kml_files": APP.discover_kml_files(),
                "target_files": APP.discover_target_files(),
            })
            return
        if path == "/api/state":
            self._send_json(200, APP.snapshot())
            return
        if path == "/api/logs/status":
            self._send_json(200, APP.logger.get_status())
            return
        if path == "/api/logs/file":
            qs = urllib.parse.parse_qs(parsed.query)
            rel_path = qs.get("path", [""])[0]
            full_path = APP.logger.resolve_safe_log_path(rel_path)
            if not full_path:
                self._send_json(404, {"ok": False, "error": "Log file not found"})
                return
            try:
                with open(full_path, "r", encoding="utf-8", errors="replace") as f:
                    content = f.read()
                self._send_json(200, {
                    "ok": True,
                    "rel_path": rel_path,
                    "size_bytes": os.path.getsize(full_path),
                    "content": content,
                })
            except OSError as exc:
                self._send_json(500, {"ok": False, "error": str(exc)})
            return
        if path == "/api/video/stream":
            self._handle_mjpeg_stream()
            return
        if path == "/api/tiles/cache_stats":
            self._send_json(200, APP.tiles.stats())
            return
        if path.startswith("/api/tiles/"):
            parts = path.strip("/").split("/")
            if len(parts) == 6 and parts[0] == "api" and parts[1] == "tiles":
                layer = parts[2]
                try:
                    z = int(parts[3])
                    x = int(parts[4])
                    y = int(parts[5].split(".")[0])
                except ValueError:
                    self._send_json(400, {"error": "Invalid tile coordinates"})
                    return
                qs = urllib.parse.parse_qs(parsed.query)
                offline_only = qs.get("offline_only", ["0"])[0] in ("1", "true", "yes")
                data, mime, source = APP.tiles.get_tile(layer, z, x, y, offline_only=offline_only)
                if data is None:
                    self.send_response(404)
                    self._cors_headers()
                    self.send_header("Content-Length", "0")
                    self.send_header("X-SARX-Tile-Source", source)
                    self.end_headers()
                    return
                self.send_response(200)
                self._cors_headers()
                self.send_header("Content-Type", mime)
                self.send_header("Content-Length", str(len(data)))
                self.send_header("Cache-Control", "public, max-age=604800")
                self.send_header("X-SARX-Tile-Source", source)
                self.end_headers()
                self.wfile.write(data)
                return
            self._send_json(404, {"error": f"Invalid tile path: {path}"})
            return

        # Serve built React app if present
        if os.path.isdir(STATIC_DIST_DIR):
            rel = path.lstrip("/") or "index.html"
            candidate = os.path.normpath(os.path.join(STATIC_DIST_DIR, rel))
            if not candidate.startswith(STATIC_DIST_DIR):
                self._send_json(403, {"error": "Forbidden"})
                return
            if not os.path.isfile(candidate):
                candidate = os.path.join(STATIC_DIST_DIR, "index.html")
            if os.path.isfile(candidate):
                with open(candidate, "rb") as f:
                    raw = f.read()
                ctype, _ = mimetypes.guess_type(candidate)
                self.send_response(200)
                self._cors_headers()
                self.send_header("Content-Type", ctype or "application/octet-stream")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)
                return

        self._send_json(404, {"error": f"Not found: {path}"})

    def _handle_mjpeg_stream(self) -> None:
        self.send_response(200)
        self._cors_headers()
        self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        seq = 0
        try:
            while APP.video.is_running():
                seq, jpeg = APP.video.wait_next_jpeg(seq, timeout=0.8)
                if not jpeg:
                    continue
                header = (
                    b"--frame\r\n"
                    b"Content-Type: image/jpeg\r\n"
                    + f"Content-Length: {len(jpeg)}\r\n\r\n".encode("ascii")
                )
                self.wfile.write(header + jpeg + b"\r\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, OSError):
            return

    def do_POST(self) -> None:
        parsed = urllib.parse.urlparse(self.path)
        path = parsed.path
        try:
            body = self._read_json()

            if path == "/api/connect":
                res = APP.connect(
                    port=str(body.get("port", "")).strip(),
                    baud=int(body.get("baud", 115200)),
                    mp_udp_port=int(body.get("mp_udp_port", 14550)),
                    udp_mode=str(body.get("udp_mode", "udp_push")),
                )
                self._send_json(200, res)
                return

            if path == "/api/disconnect":
                self._send_json(200, APP.disconnect())
                return

            if path == "/api/command":
                if not APP.bridge:
                    self._send_json(409, {"ok": False, "error": "Not connected"})
                    return
                cmd_id = int(body["cmd_id"])
                args_dict = body.get("args_dict")
                flags = int(body.get("flags", 0))
                arg_text = str(body.get("arg_text", ""))
                APP.record_dispatched_command(cmd_id, args_dict)
                APP.bridge.send_command(cmd_id, args_dict=args_dict, flags=flags, arg_text=arg_text)
                self._send_json(200, {"ok": True})
                return

            if path == "/api/shell":
                if not APP.bridge:
                    self._send_json(409, {"ok": False, "error": "Not connected"})
                    return
                cmd_text = str(body.get("cmd", "")).strip()
                if cmd_text:
                    APP.logger.record_shell_command(cmd_text)
                    APP.bridge.send_shell_exec(cmd_text)
                self._send_json(200, {"ok": True})
                return

            if path == "/api/logs/open_folder":
                ok, info = APP.logger.open_session_folder()
                if not ok:
                    self._send_json(500, {"ok": False, "error": info})
                    return
                self._send_json(200, {"ok": True, "path": info})
                return

            if path == "/api/servo":
                if not APP.bridge:
                    self._send_json(409, {"ok": False, "error": "Not connected"})
                    return
                ch = int(body["channel"])
                if "pwm" in body and body["pwm"] is not None:
                    pwm = int(body["pwm"])
                    label = str(body.get("label", f"{pwm} us"))
                else:
                    angle = float(body["angle"])
                    pwm = camera_angle_to_pwm(angle)
                    label = f"{angle:g}°"
                APP.on_event({"kind": "info", "text": f"[Cam Servo] Sending DO_SET_SERVO ch{ch} -> {pwm} us ({label})"})
                APP.bridge.set_servo(ch, pwm, label=label)
                self._send_json(200, {"ok": True, "channel": ch, "pwm": pwm})
                return

            if path == "/api/kml/preview":
                self._send_json(200, APP.preview_kml(body))
                return

            if path == "/api/kml/upload":
                filename = os.path.basename(str(body.get("filename", "")).strip())
                content_b64 = str(body.get("content_base64", ""))
                if not filename or not content_b64:
                    raise ValueError("filename and content_base64 are required")
                raw = base64.b64decode(content_b64)
                os.makedirs(UPLOAD_CACHE_DIR, exist_ok=True)
                with open(os.path.join(UPLOAD_CACHE_DIR, filename), "wb") as f:
                    f.write(raw)
                if APP.bridge:
                    APP.bridge.upload_kml_bytes(filename, raw)
                    self._send_json(200, {"ok": True, "filename": filename, "uploaded_to_pi": True})
                else:
                    APP._uploaded_kml_files.add(filename)
                    self._send_json(200, {"ok": True, "filename": filename, "uploaded_to_pi": False})
                return

            if path == "/api/targets/upload":
                if not APP.bridge:
                    self._send_json(409, {"ok": False, "error": "Not connected"})
                    return
                targets = body.get("targets") or []
                if not isinstance(targets, list) or not targets:
                    raise ValueError("targets must be a non-empty list")
                boundary_kml = str(body.get("boundary_kml") or "").strip()
                dropped_ids: List[int] = []
                if boundary_kml:
                    bpath = APP.resolve_kml_path(boundary_kml)
                    if bpath:
                        bpts, b_is_poly = kml_coverage.parse_kml_boundary_with_kind(bpath)
                        if len(bpts) >= 3:
                            targets, dropped = kml_coverage.filter_targets_by_boundary(
                                targets, bpts, is_ordered_polygon=b_is_poly
                            )
                            dropped_ids = [int(t.get("id", -1)) for t in dropped]
                            if dropped_ids:
                                APP.logger.record_system(
                                    "OUT OF BOUNDS",
                                    f"Dropped {len(dropped_ids)} target(s) {dropped_ids} outside {os.path.basename(bpath)}",
                                )
                            if not targets:
                                self._send_json(
                                    400,
                                    {
                                        "ok": False,
                                        "error": f"All targets lie outside boundary '{os.path.basename(bpath)}'",
                                        "dropped_ids": dropped_ids,
                                    },
                                )
                                return
                APP.bridge.upload_targets(targets)
                self._send_json(200, {"ok": True, "count": len(targets), "dropped_ids": dropped_ids})
                return

            if path == "/api/video/scan":
                backend = str(body.get("backend", "dshow"))
                APP.scan_video_sources(backend=backend)
                self._send_json(200, {"ok": True})
                return

            if path == "/api/video/start":
                src = parse_video_source(str(body.get("source", "0")))
                backend = str(body.get("backend", "dshow"))
                width = int(body.get("width", 0) or 0)
                height = int(body.get("height", 0) or 0)
                hud = bool(body.get("hud", True))
                APP.video.start(source=src, backend=backend, width=width, height=height, hud=hud)
                self._send_json(200, {"ok": True})
                return

            if path == "/api/video/hud":
                APP.video.set_hud(bool(body.get("hud", True)))
                self._send_json(200, {"ok": True})
                return

            if path == "/api/video/stop":
                APP.video.stop()
                self._send_json(200, {"ok": True})
                return

            if path == "/api/video/snapshot":
                out_path = APP.video.save_snapshot()
                if not out_path:
                    self._send_json(400, {"ok": False, "error": "No frame available yet for snapshot."})
                    return
                APP.on_event({"kind": "info", "text": f"[Video] Saved snapshot -> {out_path}"})
                self._send_json(200, {"ok": True, "path": out_path})
                return

            if path == "/api/tiles/estimate":
                res = APP.tiles.estimate_region(
                    min_lat=float(body["min_lat"]),
                    max_lat=float(body["max_lat"]),
                    min_lon=float(body["min_lon"]),
                    max_lon=float(body["max_lon"]),
                    min_zoom=int(body.get("min_zoom", 15)),
                    max_zoom=int(body.get("max_zoom", 19)),
                    layer=str(body.get("layer", "satellite")),
                )
                self._send_json(200, res)
                return

            if path == "/api/tiles/cache_region":
                res = APP.tiles.start_region_download(
                    layer=str(body.get("layer", "satellite")),
                    min_lat=float(body["min_lat"]),
                    max_lat=float(body["max_lat"]),
                    min_lon=float(body["min_lon"]),
                    max_lon=float(body["max_lon"]),
                    min_zoom=int(body.get("min_zoom", 15)),
                    max_zoom=int(body.get("max_zoom", 19)),
                    region_name=str(body.get("region_name", "Selected Region")),
                )
                self._send_json(200, res)
                return

            if path == "/api/tiles/cache_cancel":
                APP.tiles.cancel()
                self._send_json(200, {"ok": True})
                return

            if path == "/api/tiles/cache_clear":
                layer = body.get("layer")
                self._send_json(200, APP.tiles.clear(layer=str(layer) if layer else None))
                return

            self._send_json(404, {"error": f"Not found: {path}"})
        except Exception as exc:
            self._send_json(400, {"ok": False, "error": str(exc)})


WS_PORT = 8766


async def _ws_handler(ws: Any) -> None:
    APP.register_ws(ws)
    try:
        await ws.send(json.dumps({"kind": "snapshot", "data": APP.snapshot()}, separators=(",", ":")))
        async for _msg in ws:
            pass
    except Exception:
        pass
    finally:
        APP.unregister_ws(ws)


async def _run_ws_server(host: str, port: int) -> None:
    loop = asyncio.get_running_loop()
    APP.set_ws_loop(loop)
    async with websockets.serve(_ws_handler, host, port):
        await asyncio.Future()


def main() -> None:
    global WS_PORT
    parser = argparse.ArgumentParser(description="SARX Ground Station Web Bridge")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--ws-port", type=int, default=8766)
    args = parser.parse_args()
    WS_PORT = args.ws_port

    if websockets is None:
        print("[error] 'websockets' package is required. Install with: pip install websockets")
        sys.exit(1)

    httpd = ThreadingHTTPServer((args.host, args.port), BridgeRequestHandler)
    http_thread = threading.Thread(target=httpd.serve_forever, daemon=True)
    http_thread.start()

    print(f"[SARX Bridge] HTTP API : http://{args.host}:{args.port}")
    print(f"[SARX Bridge] WebSocket: ws://{args.host}:{args.ws_port}")
    print(f"[SARX Bridge] Logs Dir : {APP.logger.session_dir}")
    if os.path.isdir(STATIC_DIST_DIR):
        print(f"[SARX Bridge] Serving UI: http://{args.host}:{args.port}/")

    try:
        asyncio.run(_run_ws_server(args.host, args.ws_port))
    except KeyboardInterrupt:
        print("\n[SARX Bridge] Shutting down...")
    finally:
        APP.video.stop()
        APP.disconnect()
        APP.logger.close()
        httpd.shutdown()


if __name__ == "__main__":
    main()

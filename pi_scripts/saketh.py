#!/usr/bin/env python3
"""Standalone Raspberry Pi Person-Detect Test Mission Script.
THIS IS AN UPDATED VERSION RA BETA
Runs directly on the Pi (via SSH) with NO GCS link, NO ground_router, and NO
MAVLink TUNNEL chunks. Loads waypoints from a local .kml file, accepts optional
--launch and --land coordinates, waits for a 10-second countdown, and executes
the Person-Detect Test sequence:

  1. Pre-arm checks (GPS 3D fix, satellites, HDOP, battery) -> store takeoff GPS
  2. Switch to GUIDED -> ARM -> Takeoff & start vision (pi_scout_runner.py)
  3. Navigate through all KML waypoints in order
  4. On first human detection:
       - Mark the detected GPS coordinate
       - Navigate to that coordinate at current waypoint altitude
       - Perform a 360-degree yaw rotation
       - Resume remaining waypoints
  5. Return to the stored takeoff (launch) coordinate (or --land if given) and LAND

Safety:
  - Pilot RC mode switch always wins: leaving GUIDED immediately aborts
    setpoint streaming and exits cleanly.
  - Ctrl+C during countdown aborts before arming; Ctrl+C in flight stops
    setpoint streaming (leaving vehicle hovering in GUIDED) and stops vision.

Usage example:
    python3 standalone_person_test.py \\
        --kml mission.kml \\
        --launch 17.385044,78.486671 \\
        --land 17.385100,78.486700 \\
        --alt 15 \\
        --delay 10
"""

from __future__ import annotations

import argparse
import json
import math
import os
import socket
import sys
import threading
import time
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil


DIALECT = "ardupilotmega"


@dataclass
class Waypoint:
    lat: float
    lon: float
    alt: float  # relative altitude in meters


@dataclass
class Telemetry:
    connected: bool = False
    lat: float = 0.0
    lon: float = 0.0
    rel_alt: float = 0.0
    armed: bool = False
    mode: str = ""
    fix_type: int = 0
    satellites: int = 0
    hdop: float = 99.9
    voltage_v: float = 0.0
    battery_remaining: int = -1
    last_heartbeat: float = 0.0
    last_arm_ack_result: Optional[int] = None
    last_takeoff_ack_result: Optional[int] = None
    gps_seen: bool = False
    global_pos_seen: bool = False
    _lock: threading.Lock = field(default_factory=threading.Lock, repr=False)


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Great-circle distance in meters."""
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2.0 * r * math.asin(min(1.0, math.sqrt(a)))


def parse_lat_lon(text: str) -> Tuple[float, float]:
    """Parse 'lat,lon' string into (lat, lon) floats."""
    parts = [p.strip() for p in text.split(",")]
    if len(parts) != 2:
        raise ValueError(f"Expected 'lat,lon', got: {text!r}")
    lat = float(parts[0])
    lon = float(parts[1])
    if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
        raise ValueError(f"Coordinates out of range: lat={lat}, lon={lon}")
    return lat, lon


def parse_kml(kml_path: str, default_alt_m: float, use_kml_alt: bool = False) -> List[Waypoint]:
    """Parse a KML file into an ordered list of Waypoints.

    KML stores coordinates as 'lon,lat[,alt]'. By default, KML altitudes are
    ignored (Google Earth exports AMSL ground elevation, e.g. ~640m) and all
    waypoints use default_alt_m. Set use_kml_alt=True to honor positive KML
    altitudes, falling back to default_alt_m if missing or <= 0.
    Consecutive duplicate points are removed.
    """
    tree = ET.parse(kml_path)
    root = tree.getroot()

    raw_wps: List[Waypoint] = []
    for elem in root.iter():
        if elem.tag.split("}")[-1] != "coordinates":
            continue
        text = (elem.text or "").strip()
        if not text:
            continue
        for token in text.split():
            parts = token.split(",")
            if len(parts) < 2:
                continue
            try:
                lon = float(parts[0])
                lat = float(parts[1])
                alt = float(parts[2]) if len(parts) >= 3 else 0.0
            except ValueError:
                continue
            if not (math.isfinite(lat) and math.isfinite(lon)):
                continue
            wp_alt = alt if (use_kml_alt and math.isfinite(alt) and alt > 0.0) else default_alt_m
            raw_wps.append(Waypoint(lat=lat, lon=lon, alt=wp_alt))

    # Deduplicate consecutive identical points (common in closed KML paths)
    deduped: List[Waypoint] = []
    for wp in raw_wps:
        if deduped:
            prev = deduped[-1]
            if abs(prev.lat - wp.lat) < 1e-9 and abs(prev.lon - wp.lon) < 1e-9:
                continue
        deduped.append(wp)
    return deduped


class VisionClient:
    """Non-blocking localhost UDP client for pi_scout_runner.py control & survivor polling."""

    def __init__(self, port: int = 14560):
        self.addr = ("127.0.0.1", port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(0.1)
        self.active: Optional[bool] = None
        self.survivors: int = 0
        self.first_survivor: Optional[dict] = None
        self.confirmed_survivors: List[dict] = []
        self._last_ok: float = 0.0
        self._last_poll: float = 0.0
        self._lock = threading.Lock()

    def send_cmd_sync(self, cmd: str) -> bool:
        with self._lock:
            try:
                self.sock.sendto(json.dumps({"cmd": cmd}).encode("utf-8"), self.addr)
                data, _ = self.sock.recvfrom(4096)
                reply = json.loads(data.decode("utf-8"))
                self.active = bool(reply.get("active", False))
                self.survivors = int(reply.get("survivors", 0))
                self.first_survivor = reply.get("first_survivor")
                clist = reply.get("confirmed_survivors")
                if isinstance(clist, list):
                    self.confirmed_survivors = list(clist)
                elif self.first_survivor is not None:
                    self.confirmed_survivors = [self.first_survivor]
                else:
                    self.confirmed_survivors = []
                self._last_ok = time.time()
                return True
            except Exception:
                if self._last_ok == 0.0 or (time.time() - self._last_ok) > 3.5:
                    self.active = None
                    self.first_survivor = None
                    self.confirmed_survivors = []
                return False

    def snapshot_confirmed(self) -> List[dict]:
        with self._lock:
            return [dict(s) for s in self.confirmed_survivors]

    def start(self) -> None:
        with self._lock:
            self.first_survivor = None
            self.confirmed_survivors = []
        threading.Thread(target=self.send_cmd_sync, args=("start",), daemon=True).start()

    def stop(self) -> None:
        threading.Thread(target=self.send_cmd_sync, args=("stop",), daemon=True).start()

    def poll_if_due(self, interval_s: float = 0.5) -> None:
        now = time.time()
        if now - self._last_poll >= interval_s:
            self._last_poll = now
            threading.Thread(target=self.send_cmd_sync, args=("status",), daemon=True).start()


class MavClient:
    """Minimal pymavlink wrapper for direct GUIDED flight control on the Pi."""

    def __init__(self, conn_str: str, baud: int = 115200):
        self.conn_str = conn_str
        self.master = mavutil.mavlink_connection(
            conn_str, baud=baud, source_system=1, source_component=191, dialect=DIALECT
        )
        self.tlm = Telemetry()
        self._running = True
        self._target_sys = 1
        self._target_comp = 1
        self._gps1_seen = False

    def set_message_interval(self, msg_id: int, rate_hz: float) -> None:
        """Request a specific MAVLink message at rate_hz (0 to disable)."""
        interval_us = int(1e6 / rate_hz) if rate_hz > 0 else -1
        self.master.mav.command_long_send(
            self._target_sys,
            self._target_comp,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
            0,
            msg_id,
            interval_us,
            0, 0, 0, 0, 0,
        )

    def request_streams(self) -> None:
        """Request GPS, global position, and battery streams from ArduPilot."""
        self.set_message_interval(mavutil.mavlink.MAVLINK_MSG_ID_GPS_RAW_INT, 2.0)
        self.set_message_interval(mavutil.mavlink.MAVLINK_MSG_ID_GPS2_RAW, 2.0)
        self.set_message_interval(mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 5.0)
        self.set_message_interval(mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS, 2.0)
        # Fallback for links/firmware relying on legacy stream rate requests
        self.master.mav.request_data_stream_send(
            self._target_sys,
            self._target_comp,
            mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS,
            2,
            1,
        )
        self.master.mav.request_data_stream_send(
            self._target_sys,
            self._target_comp,
            mavutil.mavlink.MAV_DATA_STREAM_POSITION,
            5,
            1,
        )

    @staticmethod
    def _is_autopilot_heartbeat(hb) -> bool:
        """Accept only autopilot heartbeats (comp 1), ignoring GCS/companion bridges."""
        if hb is None or hb.get_type() != "HEARTBEAT":
            return False
        src_comp = hb.get_srcComponent()
        if src_comp != mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1:
            return False
        hb_type = getattr(hb, "type", None)
        if hb_type in (
            mavutil.mavlink.MAV_TYPE_GCS,
            mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
        ):
            return False
        return True

    def wait_heartbeat(self, timeout: float = 30.0) -> bool:
        print(f"[mav] Waiting for flight controller heartbeat on {self.conn_str} ...")
        deadline = time.time() + timeout
        while time.time() < deadline:
            hb = self.master.wait_heartbeat(timeout=1.0)
            if not self._is_autopilot_heartbeat(hb):
                continue
            self._target_sys = hb.get_srcSystem() or 1
            self._target_comp = hb.get_srcComponent() or 1
            with self.tlm._lock:
                self.tlm.connected = True
                self.tlm.last_heartbeat = time.time()
            print(f"[mav] Connected (sys={self._target_sys}, comp={self._target_comp})")
            self.request_streams()
            return True
        return False

    def start(self) -> None:
        threading.Thread(target=self._pump, daemon=True).start()

    def stop(self) -> None:
        self._running = False
        try:
            self.master.close()
        except Exception:
            pass

    def _pump(self) -> None:
        while self._running:
            try:
                msg = self.master.recv_match(blocking=True, timeout=0.5)
            except Exception:
                continue
            if msg is None or msg.get_type() == "BAD_DATA":
                continue
            src_sys = msg.get_srcSystem()
            src_comp = msg.get_srcComponent()
            is_vehicle = (
                src_sys == self._target_sys
                and src_comp == self._target_comp
                and getattr(msg, "type", None) != mavutil.mavlink.MAV_TYPE_GCS
            )
            if not is_vehicle:
                continue

            t = msg.get_type()
            if t == "STATUSTEXT":
                raw = msg.text
                text = raw.decode("utf-8", errors="replace") if isinstance(raw, bytes) else str(raw)
                print(f"[fc] {text.rstrip(chr(0))}")
                continue

            with self.tlm._lock:
                if t == "HEARTBEAT":
                    self.tlm.armed = bool(
                        msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                    )
                    self.tlm.mode = mavutil.mode_string_v10(msg)
                    self.tlm.last_heartbeat = time.time()
                elif t == "GLOBAL_POSITION_INT":
                    self.tlm.global_pos_seen = True
                    self.tlm.lat = msg.lat / 1e7
                    self.tlm.lon = msg.lon / 1e7
                    self.tlm.rel_alt = msg.relative_alt / 1000.0
                elif t in ("GPS_RAW_INT", "GPS2_RAW"):
                    if t == "GPS_RAW_INT":
                        self._gps1_seen = True
                    if t == "GPS_RAW_INT" or not self._gps1_seen or self.tlm.fix_type < 3:
                        self.tlm.gps_seen = True
                        self.tlm.fix_type = msg.fix_type
                        self.tlm.satellites = (
                            msg.satellites_visible if msg.satellites_visible != 255 else 0
                        )
                        self.tlm.hdop = msg.eph / 100.0 if msg.eph != 65535 else 99.9
                elif t == "SYS_STATUS":
                    self.tlm.voltage_v = (
                        msg.voltage_battery / 1000.0 if msg.voltage_battery != 65535 else 0.0
                    )
                    self.tlm.battery_remaining = msg.battery_remaining
                elif t == "COMMAND_ACK":
                    if msg.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                        self.tlm.last_arm_ack_result = msg.result
                    elif msg.command == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF:
                        self.tlm.last_takeoff_ack_result = msg.result

    def snapshot(self) -> Telemetry:
        with self.tlm._lock:
            return Telemetry(**{k: v for k, v in self.tlm.__dict__.items() if k != "_lock"})

    def set_mode(self, mode_name: str) -> None:
        mode_id = self.master.mode_mapping()[mode_name]
        self.master.mav.set_mode_send(
            self._target_sys, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode_id
        )

    def arm(self) -> None:
        with self.tlm._lock:
            self.tlm.last_arm_ack_result = None
        self.master.mav.command_long_send(
            self._target_sys,
            self._target_comp,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1, 0, 0, 0, 0, 0, 0,
        )

    def takeoff(self, alt_m: float) -> None:
        with self.tlm._lock:
            self.tlm.last_takeoff_ack_result = None
        self.master.mav.command_long_send(
            self._target_sys,
            self._target_comp,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0,
            0, 0, 0, 0, 0, 0, alt_m,
        )

    def goto(self, lat: float, lon: float, alt_m: float) -> None:
        """Stream one GUIDED position target (position-only type_mask)."""
        self.master.mav.set_position_target_global_int_send(
            0,
            self._target_sys,
            self._target_comp,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            0b0000110111111000,
            int(lat * 1e7),
            int(lon * 1e7),
            alt_m,
            0, 0, 0, 0, 0, 0, 0, 0,
        )

    def goto_yaw_rate(
        self, lat: float, lon: float, alt_m: float, yaw_rate_deg_s: float = 45.0
    ) -> None:
        """Hold position at (lat, lon, alt_m) while rotating at yaw_rate_deg_s."""
        self.master.mav.set_position_target_global_int_send(
            0,
            self._target_sys,
            self._target_comp,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            0b0000010111111000,
            int(lat * 1e7),
            int(lon * 1e7),
            alt_m,
            0, 0, 0, 0, 0, 0, 0, math.radians(yaw_rate_deg_s),
        )

    def play_tune(self, tune: bytes = b"MFT220L8GCG") -> None:
        """Ask ArduPilot to play an audible buzzer tune if a buzzer is fitted."""
        try:
            self.master.mav.play_tune_send(self._target_sys, self._target_comp, tune)
        except Exception:
            pass

    def rtl(self) -> None:
        """Command Return-To-Launch mode."""
        try:
            self.set_mode("RTL")
        except Exception:
            self.land()

    def land(self) -> None:
        self.master.mav.command_long_send(
            self._target_sys,
            self._target_comp,
            mavutil.mavlink.MAV_CMD_NAV_LAND,
            0,
            0, 0, 0, 0, 0, 0, 0,
        )
        try:
            self.set_mode("LAND")
        except Exception:
            pass


def check_guided_and_armed(tlm: Telemetry, guided_lost_count: int) -> Tuple[bool, int]:
    """Return (ok_to_continue, updated_guided_lost_count)."""
    if not tlm.armed:
        print("[abort] Vehicle disarmed -> stopping autonomy.")
        return False, guided_lost_count
    if tlm.mode.upper() != "GUIDED":
        guided_lost_count += 1
        if guided_lost_count >= 8:
            print(f"[abort] Mode changed to {tlm.mode} (pilot override) -> stopping autonomy.")
            return False, guided_lost_count
    else:
        guided_lost_count = 0
    return True, guided_lost_count


def _select_next_survivor(
    candidates: List[dict],
    handled_ids: set,
    takeoff_lat: float,
    takeoff_lon: float,
    launch_exclude_radius_m: float,
    max_wp_dist_m: float,
) -> Optional[dict]:
    """Return the first unhandled survivor outside the launch exclusion zone and range limits."""
    for s in candidates:
        try:
            sid = int(s["id"])
            lat = float(s["lat"])
            lon = float(s["lon"])
        except (KeyError, TypeError, ValueError):
            continue
        if sid in handled_ids:
            continue
        if s.get("using_defaults"):
            continue
        if not (math.isfinite(lat) and math.isfinite(lon)):
            continue
        d_from_launch = haversine_m(takeoff_lat, takeoff_lon, lat, lon)
        if d_from_launch <= launch_exclude_radius_m:
            print(
                f"[vision-filter] Ignoring survivor ID={sid} ({d_from_launch:.1f}m from launch <= {launch_exclude_radius_m:.1f}m)"
            )
            handled_ids.add(sid)
            continue
        if d_from_launch > max_wp_dist_m:
            print(
                f"[vision-filter] Ignoring out-of-range survivor ID={sid} ({d_from_launch:.0f}m > {max_wp_dist_m:.0f}m)"
            )
            handled_ids.add(sid)
            continue
        return s
    return None


def _is_low_battery(tlm: Telemetry, min_batt_pct: int, min_volt: float) -> bool:
    """Return True if battery percentage or voltage indicates low battery."""
    pct_low = min_batt_pct > 0 and 0 <= tlm.battery_remaining <= min_batt_pct
    volt_low = min_volt > 0.0 and 0.5 < tlm.voltage_v <= min_volt
    return pct_low or volt_low


def run_mission(args: argparse.Namespace) -> int:
    # 1. Parse KML waypoints
    if not os.path.exists(args.kml):
        print(f"[error] KML file not found: {args.kml}")
        return 1

    waypoints = parse_kml(args.kml, args.alt, use_kml_alt=args.use_kml_alt)
    if not waypoints:
        print(f"[error] No valid waypoints found in {args.kml}")
        return 1

    launch_pt: Optional[Tuple[float, float]] = (
        parse_lat_lon(args.launch) if args.launch else None
    )
    land_pt: Optional[Tuple[float, float]] = (
        parse_lat_lon(args.land) if args.land else None
    )

    if args.land_at_launch and land_pt is None:
        if launch_pt is None:
            print("[error] --land-at-launch requires --launch LAT,LON")
            return 1
        land_pt = launch_pt

    explore_wps = list(waypoints)

    # Print mission summary
    print("=" * 60)
    print("  STANDALONE PERSON-DETECT TEST MISSION")
    print("=" * 60)
    print(f"  KML file       : {args.kml}")
    print(f"  Cruise alt     : {args.alt:.1f} m")
    print(f"  Accept radius  : {args.accept_radius:.1f} m")
    print(f"  Launch coord   : {launch_pt if launch_pt else 'Current GPS position (captured at takeoff)'}")
    print(f"  Explore WPs    : {len(explore_wps)}")
    for i, wp in enumerate(explore_wps, 1):
        print(f"    WP {i:2d}: lat={wp.lat:.7f}, lon={wp.lon:.7f}, alt={wp.alt:.1f}m")
    if land_pt is not None:
        print(f"  Land coord     : lat={land_pt[0]:.7f}, lon={land_pt[1]:.7f} (--land)")
    else:
        print("  Land coord     : Return to stored takeoff/launch coordinate")
    print("=" * 60)

    # 2. Connect to flight controller & check vision service
    mav = MavClient(args.conn, baud=args.baud)
    if not mav.wait_heartbeat(timeout=30.0):
        print("[error] No MAVLink heartbeat received. Check connection and try again.")
        return 1
    mav.start()

    vision = VisionClient(args.vision_port)
    if vision.send_cmd_sync("status"):
        print(f"[vision] Connected to pi_scout_runner on UDP 127.0.0.1:{args.vision_port}")
    else:
        print(
            f"[warn] pi_scout_runner not responding on UDP 127.0.0.1:{args.vision_port}. "
            "Make sure pi_scout_runner.py is running if you want human detection!"
        )

    # Wait briefly for telemetry to populate
    time.sleep(1.0)
    tlm = mav.snapshot()
    print(
        f"[tlm] GPS fix={tlm.fix_type}, sats={tlm.satellites}, hdop={tlm.hdop:.2f}, "
        f"batt={tlm.battery_remaining}%, mode={tlm.mode}, armed={tlm.armed}"
    )

    if args.dry_run:
        print("[dry-run] Checks complete. Exiting without arming or countdown.")
        mav.stop()
        return 0

    # 3. 10-second launch countdown (Ctrl+C aborts safely)
    if args.delay > 0:
        print(f"\n[countdown] Starting sequence in {args.delay} seconds (Ctrl+C to abort)...")
        try:
            for sec in range(args.delay, 0, -1):
                print(f"  T-{sec:2d}s ...", flush=True)
                time.sleep(1.0)
        except KeyboardInterrupt:
            print("\n[abort] Countdown cancelled by operator.")
            mav.stop()
            return 0

    print("\n[launch] LAUNCH SEQUENCE STARTED")

    try:
        # 4. Pre-arm checks
        print("[prearm] Waiting for valid GPS 3D fix...")
        last_stream_req = time.time()
        while True:
            tlm = mav.snapshot()
            if (
                tlm.fix_type >= 3
                and tlm.satellites >= args.min_sats
                and tlm.hdop <= args.max_hdop
                and tlm.lat != 0.0
                and tlm.lon != 0.0
            ):
                break
            if (not tlm.gps_seen or not tlm.global_pos_seen) and time.time() - last_stream_req >= 4.0:
                last_stream_req = time.time()
                mav.request_streams()
            print(
                f"[prearm] Waiting GPS: fix={tlm.fix_type}, sats={tlm.satellites}/{args.min_sats}, "
                f"hdop={tlm.hdop:.2f}/{args.max_hdop:.2f} "
                f"(gps_msg={tlm.gps_seen}, global_pos={tlm.global_pos_seen}, "
                f"latlon_ok={tlm.lat != 0.0 and tlm.lon != 0.0})"
            )
            time.sleep(1.0)

        if 0 <= tlm.battery_remaining <= 15:
            print(f"[error] Battery too low ({tlm.battery_remaining}%). Aborting.")
            return 1

        # Capture stationary takeoff GPS coordinate (average 5 samples over ~0.8s)
        samples = []
        for _ in range(5):
            s = mav.snapshot()
            if s.lat != 0.0 and s.lon != 0.0:
                samples.append((s.lat, s.lon))
            time.sleep(0.2)
        if not samples:
            samples = [(tlm.lat, tlm.lon)]
        takeoff_lat = sum(p[0] for p in samples) / len(samples)
        takeoff_lon = sum(p[1] for p in samples) / len(samples)
        print(f"[takeoff] Stored takeoff coordinate: lat={takeoff_lat:.7f}, lon={takeoff_lon:.7f}")

        # Determine final landing waypoint: explicit --land, or --launch, or stored takeoff spot
        return_alt = max(args.alt, explore_wps[-1].alt)
        if land_pt is not None:
            land_wp = Waypoint(land_pt[0], land_pt[1], return_alt)
        elif launch_pt is not None:
            land_wp = Waypoint(launch_pt[0], launch_pt[1], return_alt)
        else:
            land_wp = Waypoint(takeoff_lat, takeoff_lon, return_alt)

        # Safety distance & altitude checks on all waypoints + launch/land
        if args.alt <= 0.0 or args.alt > args.max_alt:
            print(f"[error] Takeoff/cruise alt {args.alt:.1f}m out of range (0, {args.max_alt:.1f}m]. Aborting.")
            return 1

        if launch_pt is not None:
            d_launch = haversine_m(takeoff_lat, takeoff_lon, launch_pt[0], launch_pt[1])
            if d_launch > args.max_wp_dist:
                print(f"[error] Launch coord is {d_launch:.0f}m away (> max {args.max_wp_dist:.0f}m). Aborting.")
                return 1

        for i, wp in enumerate(explore_wps + [land_wp], 1):
            if wp.alt <= 0.0 or wp.alt > args.max_alt:
                print(
                    f"[error] Waypoint {i} altitude {wp.alt:.1f}m exceeds safety cap "
                    f"(0, {args.max_alt:.1f}m]. Aborting."
                )
                return 1
            d = haversine_m(takeoff_lat, takeoff_lon, wp.lat, wp.lon)
            if d > args.max_wp_dist:
                print(f"[error] Waypoint {i} is {d:.0f}m away (> max {args.max_wp_dist:.0f}m). Aborting.")
                return 1

        # 5. Switch to GUIDED and ARM
        if tlm.mode.upper() != "GUIDED":
            print("[prearm] Switching to GUIDED mode...")
            mav.set_mode("GUIDED")
            deadline = time.time() + 6.0
            while time.time() < deadline:
                tlm = mav.snapshot()
                if tlm.mode.upper() == "GUIDED":
                    break
                time.sleep(0.2)
            if tlm.mode.upper() != "GUIDED":
                print(f"[error] Failed to enter GUIDED mode (current={tlm.mode}). Aborting.")
                return 1

        if not tlm.armed:
            print("[prearm] Arming motors...")
            mav.arm()
            deadline = time.time() + 8.0
            while time.time() < deadline:
                tlm = mav.snapshot()
                if tlm.armed:
                    break
                if tlm.last_arm_ack_result not in (
                    None,
                    mavutil.mavlink.MAV_RESULT_ACCEPTED,
                    mavutil.mavlink.MAV_RESULT_IN_PROGRESS,
                ):
                    time.sleep(0.3)  # Allow any trailing STATUSTEXT PreArm reason to print
                    print(f"[error] Arm rejected (ACK result={tlm.last_arm_ack_result}). Aborting.")
                    return 1
                time.sleep(0.2)
            if not tlm.armed:
                print("[error] Arm timeout (check [fc] PreArm messages above). Aborting.")
                return 1

        # 6. Takeoff (start vision ONLY after reaching target altitude so launch crew isn't tagged!)
        print(f"[takeoff] Commanding takeoff to {args.alt:.1f} m...")
        mav.takeoff(args.alt)
        takeoff_start = time.time()
        guided_lost = 0
        low_batt_since: Optional[float] = None

        def _check_safety(cur_tlm: Telemetry) -> bool:
            nonlocal guided_lost, low_batt_since
            ok, guided_lost = check_guided_and_armed(cur_tlm, guided_lost)
            if not ok:
                return False
            if _is_low_battery(cur_tlm, args.rtl_batt, args.rtl_volt):
                if low_batt_since is None:
                    low_batt_since = time.monotonic()
                elif time.monotonic() - low_batt_since >= 2.0:
                    print(
                        f"\n[FAILSAFE] Low battery ({cur_tlm.battery_remaining}%, {cur_tlm.voltage_v:.2f}V) -> commanding RTL!"
                    )
                    vision.stop()
                    mav.rtl()
                    return False
            else:
                low_batt_since = None
            return True

        while True:
            tlm = mav.snapshot()
            if not _check_safety(tlm):
                return 1
            if tlm.last_takeoff_ack_result not in (
                None,
                mavutil.mavlink.MAV_RESULT_ACCEPTED,
                mavutil.mavlink.MAV_RESULT_IN_PROGRESS,
            ):
                time.sleep(0.3)
                print(f"[error] Takeoff rejected (ACK result={tlm.last_takeoff_ack_result}) -> commanding LAND.")
                mav.land()
                return 1
            if tlm.rel_alt >= 0.95 * args.alt:
                print(f"[takeoff] Reached {tlm.rel_alt:.1f} m.")
                break
            elapsed_takeoff = time.time() - takeoff_start
            if (elapsed_takeoff > 35.0 and tlm.rel_alt < 0.5 * args.alt) or elapsed_takeoff > 60.0:
                print("[error] Takeoff timeout without reaching target altitude -> commanding LAND.")
                mav.land()
                return 1
            time.sleep(0.1)

        # Optional: fly to explicit --launch coordinate if specified and > accept_radius away
        if launch_pt is not None:
            tlm = mav.snapshot()
            d_launch = haversine_m(tlm.lat, tlm.lon, launch_pt[0], launch_pt[1])
            if d_launch > args.accept_radius:
                print(f"[launch-wp] Moving to specified launch coordinate ({d_launch:.1f}m)...")
                while True:
                    tlm = mav.snapshot()
                    if not _check_safety(tlm):
                        return 1
                    mav.goto(launch_pt[0], launch_pt[1], args.alt)
                    if haversine_m(tlm.lat, tlm.lon, launch_pt[0], launch_pt[1]) <= args.accept_radius:
                        break
                    time.sleep(0.1)

        # Activate vision now that the drone is at survey altitude; ignore any stale/launch-area IDs.
        handled_survivor_ids: set = set()
        if vision.send_cmd_sync("status"):
            for pre in vision.snapshot_confirmed():
                if "id" in pre:
                    handled_survivor_ids.add(int(pre["id"]))
        vision.start()

        # 7. Navigate waypoints with multi-survivor detection, buzzer, hover/yaw & geotagging
        wp_idx = 0
        dwell_until = 0.0
        last_log = 0.0

        while wp_idx < len(explore_wps):
            tlm = mav.snapshot()
            if not _check_safety(tlm):
                return 1

            vision.poll_if_due(0.4)
            wp = explore_wps[wp_idx]

            # Check for any new valid survivor along the path
            candidate = _select_next_survivor(
                vision.snapshot_confirmed(),
                handled_survivor_ids,
                takeoff_lat,
                takeoff_lon,
                args.launch_exclude_radius,
                args.max_wp_dist,
            )
            if candidate is not None:
                p_lat = float(candidate["lat"])
                p_lon = float(candidate["lon"])
                p_alt = wp.alt
                p_id = int(candidate["id"])
                handled_survivor_ids.add(p_id)

                print(
                    f"\n[PERSON DETECTED] ID={p_id} at ({p_lat:.7f}, {p_lon:.7f}) -> sounding buzzer!"
                )
                mav.play_tune()

                if not args.buzzer_only:
                    print(
                        f"[person-nav] Moving to survivor #{p_id} ({p_lat:.7f}, {p_lon:.7f}) at alt={p_alt:.1f}m..."
                    )
                    nav_deadline = time.time() + 45.0
                    while time.time() < nav_deadline:
                        tlm = mav.snapshot()
                        if not _check_safety(tlm):
                            return 1
                        mav.goto(p_lat, p_lon, p_alt)
                        d_person = haversine_m(tlm.lat, tlm.lon, p_lat, p_lon)
                        if time.time() - last_log >= 1.0:
                            last_log = time.time()
                            print(f"[person-nav] Distance to survivor #{p_id}: {d_person:.1f} m")
                        if d_person <= args.accept_radius:
                            break
                        time.sleep(0.1)

                    # Hover briefly over the survivor so downward camera centers and refines the EMA geotag
                    if args.person_dwell > 0:
                        print(f"[person-hover] Holding over survivor #{p_id} for {args.person_dwell:.1f}s...")
                        hold_end = time.time() + args.person_dwell
                        while time.time() < hold_end:
                            tlm = mav.snapshot()
                            if not _check_safety(tlm):
                                return 1
                            mav.goto(p_lat, p_lon, p_alt)
                            vision.poll_if_due(0.3)
                            time.sleep(0.1)

                    # Optional 360-degree yaw rotation over the survivor
                    if not args.no_yaw:
                        yaw_duration = 360.0 / max(5.0, args.yaw_rate)
                        print(
                            f"[yaw-360] Rotating 360 deg over survivor #{p_id} "
                            f"({args.yaw_rate:.0f} deg/s for {yaw_duration:.1f}s)..."
                        )
                        yaw_start = time.time()
                        while True:
                            tlm = mav.snapshot()
                            if not _check_safety(tlm):
                                return 1
                            mav.goto_yaw_rate(p_lat, p_lon, p_alt, args.yaw_rate)
                            vision.poll_if_due(0.3)
                            if (time.time() - yaw_start) >= yaw_duration:
                                break
                            time.sleep(0.1)

                    # Refresh refined geotag from vision after centering/yawing
                    vision.send_cmd_sync("status")
                    for s in vision.snapshot_confirmed():
                        if int(s.get("id", -1)) == p_id and not s.get("using_defaults"):
                            p_lat = float(s["lat"])
                            p_lon = float(s["lon"])
                            break

                print(
                    f"[SURVIVOR GEOTAGGED] ID={p_id} exact=({p_lat:.7f}, {p_lon:.7f}) -> resuming WP {wp_idx + 1}!\n"
                )
                dwell_until = 0.0
                continue

            # Normal waypoint navigation
            mav.goto(wp.lat, wp.lon, wp.alt)
            d = haversine_m(tlm.lat, tlm.lon, wp.lat, wp.lon)
            alt_ok = abs(tlm.rel_alt - wp.alt) <= max(2.0, args.accept_radius)

            if time.time() - last_log >= 1.0:
                last_log = time.time()
                print(
                    f"[explore] WP {wp_idx + 1}/{len(explore_wps)} | "
                    f"d={d:.1f}m | alt={tlm.rel_alt:.1f}m"
                )

            if d <= args.accept_radius and alt_ok:
                if dwell_until == 0.0:
                    if args.dwell > 0:
                        dwell_until = time.time() + args.dwell
                        print(f"[explore] Reached WP {wp_idx + 1} -> dwelling {args.dwell:.1f}s")
                    else:
                        wp_idx += 1
                elif time.time() >= dwell_until:
                    dwell_until = 0.0
                    wp_idx += 1
            else:
                if dwell_until > 0.0 and d > args.accept_radius * 1.5:
                    dwell_until = 0.0

            time.sleep(0.1)

        # 8. Return to stored takeoff/launch coordinate (or --land) and LAND
        print(
            f"[rtl] All waypoints complete -> returning to launch/land point "
            f"({land_wp.lat:.7f}, {land_wp.lon:.7f}) at alt={land_wp.alt:.1f}m..."
        )
        settle_until = 0.0
        while True:
            tlm = mav.snapshot()
            if not _check_safety(tlm):
                return 1
            mav.goto(land_wp.lat, land_wp.lon, land_wp.alt)
            d_land = haversine_m(tlm.lat, tlm.lon, land_wp.lat, land_wp.lon)
            if time.time() - last_log >= 1.0:
                last_log = time.time()
                print(f"[rtl] Distance to launch/land point: {d_land:.1f} m")
            if d_land <= args.accept_radius:
                if settle_until == 0.0:
                    settle_until = time.time() + 1.5
                    print("[rtl] Arrived over landing point -> stabilizing for 1.5s before LAND...")
                elif time.time() >= settle_until:
                    break
            else:
                if settle_until > 0.0 and d_land > args.accept_radius * 1.5:
                    settle_until = 0.0
            time.sleep(0.1)

        print("[land] Arrived at landing point -> commanding LAND")
        mav.land()
        saw_land = False
        while True:
            tlm = mav.snapshot()
            mode_upper = tlm.mode.upper()
            if mode_upper == "LAND":
                saw_land = True
            elif saw_land and mode_upper:
                print(f"[land] Mode changed to {tlm.mode} (pilot override); exiting.")
                break
            if not tlm.armed:
                print("[land] Touchdown & disarmed! Mission complete.")
                break
            time.sleep(0.3)

        return 0

    except KeyboardInterrupt:
        print("\n[abort] Ctrl+C received! Stopping setpoint streaming (vehicle stays in current mode).")
        return 130
    finally:
        vision.stop()
        mav.stop()


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="Standalone Pi Person-Detect Test mission runner (KML + 10s SSH delay)"
    )
    p.add_argument("--kml", required=True, help="Path to .kml waypoint file on the Pi")
    p.add_argument("--launch", default=None, help="Optional launch coordinate 'lat,lon'")
    p.add_argument("--land", default=None, help="Optional land coordinate 'lat,lon'")
    p.add_argument(
        "--land-at-launch",
        action="store_true",
        help="Land at --launch coordinate after completing waypoints",
    )
    p.add_argument("--alt", type=float, default=15.0, help="Takeoff/cruise alt in meters (default 15)")
    p.add_argument(
        "--use-kml-alt",
        action="store_true",
        help="Use altitude values from KML instead of --alt (only if KML altitudes are relative AGL)",
    )
    p.add_argument(
        "--conn",
        default="udpin:127.0.0.1:14552",
        help="MAVLink connection (e.g. udpin:127.0.0.1:14552 or /dev/ttyACM0)",
    )
    p.add_argument("--baud", type=int, default=115200, help="Serial baudrate if using USB/UART")
    p.add_argument("--delay", type=int, default=5, help="Countdown seconds before launch (default 5)")
    p.add_argument("--accept-radius", type=float, default=2.5, help="Waypoint acceptance radius in m")
    p.add_argument("--dwell", type=float, default=0.5, help="Waypoint dwell time in seconds (default 0.5)")
    p.add_argument("--person-dwell", type=float, default=1.5, help="Hover dwell over survivor to refine geotag (s)")
    p.add_argument("--yaw-rate", type=float, default=60.0, help="360-deg yaw rate in deg/s (default 60)")
    p.add_argument("--no-yaw", action="store_true", help="Skip 360-deg yaw over survivor (hover + buzzer + geotag only)")
    p.add_argument("--buzzer-only", action="store_true", help="Sound buzzer and log survivor without pausing/diverting")
    p.add_argument(
        "--launch-exclude-radius",
        type=float,
        default=12.0,
        help="Ignore detections within this radius (m) of takeoff spot so launch crew is not tagged (default 12)",
    )
    p.add_argument("--rtl-batt", type=int, default=20, help="In-flight low-battery %% threshold to trigger RTL (0 disables)")
    p.add_argument("--rtl-volt", type=float, default=0.0, help="In-flight low-voltage (V) threshold to trigger RTL (0 disables)")
    p.add_argument("--vision-port", type=int, default=14560, help="pi_scout_runner UDP control port")
    p.add_argument("--min-sats", type=int, default=8, help="Minimum GPS satellites for prearm")
    p.add_argument("--max-hdop", type=float, default=2.0, help="Maximum GPS HDOP for prearm")
    p.add_argument("--max-wp-dist", type=float, default=2000.0, help="Max waypoint distance in m")
    p.add_argument("--max-alt", type=float, default=120.0, help="Max allowed altitude in m (default 120)")
    p.add_argument("--dry-run", action="store_true", help="Parse KML and check links without flying")
    return p.parse_args()


if __name__ == "__main__":
    sys.exit(run_mission(parse_args()))

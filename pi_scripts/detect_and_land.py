#!/usr/bin/env python3
"""Detect-and-Land Test Mission (single survivor).

Minimal test script for the Scout drone + vision/geotag stack:

  1. Pre-arm GPS/battery checks, switch to GUIDED, arm, and take off to --alt.
  2. Fly an ordered list of waypoints parsed from a .kml path.
  3. While flying, poll pi_scout_runner.py over UDP (same protocol as
     scout_sweep.py). On the FIRST confirmed + geotagged person, abort the
     path, fly to that survivor's estimated GPS coordinate, settle above it,
     and LAND exactly on it.
  4. If the whole path finishes with no detection, return to the launch
     coordinate and LAND there.

ASSUMPTIONS (matching scout_sweep.py):
  * pi_scout_runner.py is ALREADY running and listening on UDP
    127.0.0.1:<--vision-port> (default 14560). This script only sends
    'start'/'status'/'stop' and reads confirmed survivors; it does not launch
    the vision process itself.
  * MAVLink reaches the flight controller via --conn (default the local
    mavlink-router UDP endpoint, same default as scout_sweep.py).

SAFETY WARNING:
  --land-exact (the default) lands the drone ON the estimated survivor
  coordinate. The geotag has several meters of error, but you should only run
  this over a DUMMY / ground marker, never a real person. Use --land-offset-m
  to touch down a few meters away on the approach side instead.
"""

from __future__ import annotations

import argparse
import math
import os
import signal
import socket
import json
import sys
import threading
import time
from typing import List, Optional, Tuple

os.environ.setdefault("MAVLINK20", "1")

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from saketh_servo import (  # noqa: E402
    MavClient,
    Waypoint,
    check_guided_and_armed,
    haversine_m,
    mav_result_name,
    parse_kml,
    parse_lat_lon,
)


class ScoutVisionClient:
    """Non-blocking localhost UDP client for pi_scout_runner.py.

    Mirrors the proven client in scout_sweep.py: sends JSON {"cmd": ...} and
    reads back the confirmed-survivor list. All network calls are guarded so a
    vision hiccup never blocks or crashes the flight loop.
    """

    def __init__(self, port: int = 14560):
        self.addr = ("127.0.0.1", port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(0.15)
        self.active: Optional[bool] = None
        self.all_survivors: List[dict] = []
        self._last_ok: float = 0.0
        self._last_poll: float = 0.0
        self._lock = threading.Lock()

    def send_cmd_sync(self, cmd: str) -> bool:
        with self._lock:
            try:
                self.sock.sendto(json.dumps({"cmd": cmd}).encode("utf-8"), self.addr)
                data, _ = self.sock.recvfrom(16384)
                reply = json.loads(data.decode("utf-8"))
                self.active = bool(reply.get("active", False))
                raw_all = reply.get("all_survivors")
                if isinstance(raw_all, list):
                    self.all_survivors = [dict(s) for s in raw_all if isinstance(s, dict)]
                self._last_ok = time.time()
                return True
            except Exception:
                if self._last_ok == 0.0 or (time.time() - self._last_ok) > 3.5:
                    self.active = None
                return False

    def get_confirmed_survivors(self) -> List[dict]:
        with self._lock:
            return [dict(s) for s in self.all_survivors]

    def start(self) -> None:
        with self._lock:
            self.all_survivors = []
        threading.Thread(target=self.send_cmd_sync, args=("start",), daemon=True).start()

    def stop(self) -> None:
        self.send_cmd_sync("stop")

    def poll_if_due(self, interval_s: float = 0.4) -> None:
        now = time.time()
        if now - self._last_poll >= interval_s:
            self._last_poll = now
            threading.Thread(target=self.send_cmd_sync, args=("status",), daemon=True).start()


def _first_confirmed_survivor(survivors: List[dict]) -> Optional[dict]:
    """Return the first survivor that has a usable lat/lon, or None."""
    for s in survivors:
        try:
            lat = float(s["lat"])
            lon = float(s["lon"])
        except (KeyError, TypeError, ValueError):
            continue
        if -90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0 and (lat != 0.0 or lon != 0.0):
            return {"id": s.get("id"), "lat": lat, "lon": lon, "conf": s.get("conf")}
    return None


def _offset_latlon(
    from_lat: float, from_lon: float, to_lat: float, to_lon: float, back_off_m: float
) -> Tuple[float, float]:
    """Return a coordinate back_off_m metres short of (to_lat,to_lon) along the
    line from (from_lat,from_lon). Used for --land-offset-m so the drone touches
    down on the approach side of the target instead of on top of it."""
    n = haversine_m(from_lat, from_lon, to_lat, to_lon)
    if n <= 1e-6 or back_off_m <= 0.0:
        return to_lat, to_lon
    frac = max(0.0, (n - back_off_m) / n)
    return (
        from_lat + (to_lat - from_lat) * frac,
        from_lon + (to_lon - from_lon) * frac,
    )


def _land_here(mav: MavClient, land_alt_for_timeout: float) -> None:
    """Command LAND at the current horizontal position and monitor until the
    drone disarms (touchdown) or LAND is overridden. Same logic as scout_sweep.py."""
    print("[land] Commanding LAND...")
    mav.land()
    saw_land = False
    land_start = time.time()
    land_timeout_s = max(90.0, land_alt_for_timeout / 0.3 + 30.0)
    while True:
        tlm = mav.snapshot()
        now = time.time()
        mode_upper = tlm.mode.upper()
        if mode_upper == "LAND":
            saw_land = True
        elif (saw_land and mode_upper) or (
            mode_upper and mode_upper not in ("GUIDED", "LAND") and (now - land_start) >= 1.0
        ):
            print(f"[land] Mode changed to {tlm.mode}; exiting.")
            break
        if not tlm.armed:
            print("[land] Touchdown & disarmed! Mission complete.")
            break
        if tlm.last_heartbeat > 0 and (now - tlm.last_heartbeat) > 5.0:
            print("[land] Heartbeat lost during landing; exiting.")
            break
        if (now - land_start) >= land_timeout_s:
            print("[land] Landing wait timeout; exiting.")
            break
        time.sleep(0.3)


def run_mission(args: argparse.Namespace) -> int:
    if not os.path.exists(args.kml):
        print(f"[error] KML file not found: {args.kml}")
        return 1

    try:
        path_wps = parse_kml(args.kml, default_alt_m=args.alt)
    except Exception as exc:
        print(f"[error] Failed to parse KML {args.kml}: {exc}")
        return 1
    if not path_wps:
        print(f"[error] No waypoints found in {args.kml}")
        return 1

    launch_pt: Optional[Tuple[float, float]] = parse_lat_lon(args.launch) if args.launch else None

    print("=" * 64)
    print("  SCOUT DRONE — DETECT & LAND TEST MISSION")
    print("=" * 64)
    print(f"  Path KML       : {args.kml} ({len(path_wps)} waypoints)")
    print(f"  Cruise Alt     : {args.alt:.1f} m")
    print(f"  Accept Radius  : {args.accept_radius:.1f} m")
    print(f"  Vision Port    : udp:127.0.0.1:{args.vision_port}")
    if args.land_offset_m > 0.0:
        print(f"  Landing        : {args.land_offset_m:.1f} m SHORT of the geotag (safety offset)")
    else:
        print("  Landing        : EXACTLY on the geotagged coordinate  [!! dummy/marker only !!]")
    for i, wp in enumerate(path_wps, 1):
        print(f"    WP {i:2d}: lat={wp.lat:.7f}, lon={wp.lon:.7f}, alt={wp.alt:.1f}m")
    print("=" * 64)

    def _handle_sigterm(_signum, _frame) -> None:
        raise KeyboardInterrupt

    prev_sigterm = signal.getsignal(signal.SIGTERM)
    signal.signal(signal.SIGTERM, _handle_sigterm)

    mav = MavClient(args.conn, baud=args.baud)
    vision: Optional[ScoutVisionClient] = None

    try:
        if not mav.wait_heartbeat(timeout=30.0):
            print("[error] No MAVLink heartbeat received. Check connection.")
            return 1
        mav.start()

        vision = ScoutVisionClient(args.vision_port)
        if vision.send_cmd_sync("status"):
            print(f"[vision] Connected to pi_scout_runner on UDP 127.0.0.1:{args.vision_port}")
        else:
            print(
                f"[error] pi_scout_runner not responding on UDP 127.0.0.1:{args.vision_port}. "
                "Start the vision process before this mission."
            )
            if not args.allow_no_vision:
                return 1

        time.sleep(1.0)
        tlm = mav.snapshot()
        print(
            f"[tlm] GPS fix={tlm.fix_type}, sats={tlm.satellites}, hdop={tlm.hdop:.2f}, "
            f"batt={tlm.battery_remaining}%, mode={tlm.mode}, armed={tlm.armed}"
        )

        if args.dry_run:
            print("[dry-run] KML path & vision link verified. Exiting without arming.")
            return 0

        if args.delay > 0:
            print(f"\n[countdown] Starting mission in {args.delay} seconds (Ctrl+C to abort)...")
            try:
                for sec in range(args.delay, 0, -1):
                    print(f"  T-{sec:2d}s ...", flush=True)
                    time.sleep(1.0)
            except KeyboardInterrupt:
                print("\n[abort] Countdown cancelled by operator.")
                return 0

        # ---- Pre-arm GPS gate ----
        print("\n[prearm] Waiting for GPS lock...")
        last_stream_req = time.time()
        while True:
            tlm = mav.snapshot()
            if tlm.last_heartbeat > 0 and (time.time() - tlm.last_heartbeat) > 5.0:
                print("[error] FC heartbeat lost. Aborting.")
                return 1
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
                f"hdop={tlm.hdop:.2f}/{args.max_hdop:.2f}"
            )
            time.sleep(1.0)

        if 0 <= tlm.battery_remaining <= args.min_battery:
            print(f"[error] Battery too low ({tlm.battery_remaining}%). Aborting.")
            return 1

        # ---- Store takeoff coordinate (averaged) ----
        samples: List[Tuple[float, float]] = []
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

        return_pt = launch_pt if launch_pt is not None else (takeoff_lat, takeoff_lon)

        # ---- Safety checks: altitude + waypoint distances ----
        if args.alt <= 0.0 or args.alt > args.max_alt:
            print(f"[error] Cruise alt {args.alt:.1f}m out of range (0, {args.max_alt:.1f}m].")
            return 1
        for i, wp in enumerate(path_wps, 1):
            d = haversine_m(takeoff_lat, takeoff_lon, wp.lat, wp.lon)
            if d > args.max_wp_dist:
                print(f"[error] Waypoint {i} is {d:.0f}m away (> max {args.max_wp_dist:.0f}m). Aborting.")
                return 1

        # ---- GUIDED + ARM ----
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
                print(f"[error] Failed to enter GUIDED (current={tlm.mode}). Aborting.")
                return 1

        if not tlm.armed:
            print("[prearm] Arming motors...")
            mav.arm()
            deadline = time.time() + 8.0
            while time.time() < deadline:
                tlm = mav.snapshot()
                if tlm.armed:
                    break
                if tlm.last_arm_ack_result not in (None, 0, 5):
                    time.sleep(0.3)
                    print(f"[error] Arm rejected ({mav_result_name(tlm.last_arm_ack_result)}).")
                    return 1
                time.sleep(0.2)
            if not tlm.armed:
                print("[error] Arm timeout. Aborting.")
                return 1

        # ---- Takeoff + start vision ----
        print(f"[takeoff] Commanding takeoff to {args.alt:.1f} m...")
        if vision is not None:
            vision.start()
        mav.takeoff(args.alt)
        takeoff_start = time.time()
        guided_lost = 0
        while True:
            tlm = mav.snapshot()
            ok, guided_lost = check_guided_and_armed(tlm, guided_lost)
            if not ok:
                return 1
            if tlm.last_takeoff_ack_result not in (None, 0, 5):
                time.sleep(0.3)
                print(f"[error] Takeoff rejected ({mav_result_name(tlm.last_takeoff_ack_result)}) -> LAND.")
                mav.land()
                return 1
            if tlm.rel_alt >= 0.95 * args.alt:
                print(f"[takeoff] Reached {tlm.rel_alt:.1f} m.")
                break
            elapsed = time.time() - takeoff_start
            if (elapsed > 35.0 and tlm.rel_alt < 0.5 * args.alt) or elapsed > 60.0:
                print("[error] Takeoff timeout -> LAND.")
                mav.land()
                return 1
            time.sleep(0.1)

        # ---- Fly the path, watching for the first confirmed survivor ----
        survivor: Optional[dict] = None
        wp_idx = 0
        dwell_until = 0.0
        last_log = 0.0

        while wp_idx < len(path_wps) and survivor is None:
            tlm = mav.snapshot()
            ok, guided_lost = check_guided_and_armed(tlm, guided_lost)
            if not ok:
                return 1

            # Vision check first — a detection anywhere on the path aborts the sweep
            if vision is not None:
                vision.poll_if_due(0.4)
                survivor = _first_confirmed_survivor(vision.get_confirmed_survivors())
                if survivor is not None:
                    print(
                        f"\033[92m[SURVIVOR DETECTED] ID=#{survivor['id']} | "
                        f"Lat={survivor['lat']:.7f}, Lon={survivor['lon']:.7f} | "
                        f"conf={survivor['conf']} -> breaking off to land\033[0m"
                    )
                    break

            wp = path_wps[wp_idx]
            mav.goto(wp.lat, wp.lon, wp.alt)
            d = haversine_m(tlm.lat, tlm.lon, wp.lat, wp.lon)
            alt_ok = abs(tlm.rel_alt - wp.alt) <= max(2.0, args.accept_radius)

            if time.time() - last_log >= 1.5:
                last_log = time.time()
                print(f"[path] WP {wp_idx + 1}/{len(path_wps)} | d={d:.1f}m | alt={tlm.rel_alt:.1f}m")

            if d <= args.accept_radius and alt_ok:
                if dwell_until == 0.0:
                    if args.dwell > 0:
                        dwell_until = time.time() + args.dwell
                    else:
                        wp_idx += 1
                elif time.time() >= dwell_until:
                    dwell_until = 0.0
                    wp_idx += 1
            elif dwell_until > 0.0 and d > args.accept_radius * 1.5:
                dwell_until = 0.0

            time.sleep(0.1)

        # ---- Decide landing target ----
        if survivor is not None:
            tlm = mav.snapshot()
            if args.land_offset_m > 0.0:
                tgt_lat, tgt_lon = _offset_latlon(
                    tlm.lat, tlm.lon, survivor["lat"], survivor["lon"], args.land_offset_m
                )
                print(
                    f"[approach] Landing {args.land_offset_m:.1f} m short of geotag at "
                    f"({tgt_lat:.7f}, {tgt_lon:.7f})"
                )
            else:
                tgt_lat, tgt_lon = survivor["lat"], survivor["lon"]
                print(f"[approach] Flying to geotag ({tgt_lat:.7f}, {tgt_lon:.7f}) to land on it")
        else:
            tgt_lat, tgt_lon = return_pt
            print(
                f"[path] Path complete with no detection. Returning to "
                f"({tgt_lat:.7f}, {tgt_lon:.7f}) to land."
            )

        # ---- Fly to the landing coordinate at cruise alt, settle, then LAND ----
        settle_until = 0.0
        while True:
            tlm = mav.snapshot()
            ok, guided_lost = check_guided_and_armed(tlm, guided_lost)
            if not ok:
                return 1
            mav.goto(tgt_lat, tgt_lon, args.alt)
            d_tgt = haversine_m(tlm.lat, tlm.lon, tgt_lat, tgt_lon)
            if time.time() - last_log >= 1.5:
                last_log = time.time()
                print(f"[approach] Distance to landing point: {d_tgt:.1f} m | alt={tlm.rel_alt:.1f}m")
            if d_tgt <= args.accept_radius:
                if settle_until == 0.0:
                    settle_until = time.time() + args.settle
                elif time.time() >= settle_until:
                    break
            elif settle_until > 0.0 and d_tgt > args.accept_radius * 1.5:
                settle_until = 0.0
            time.sleep(0.1)

        _land_here(mav, land_alt_for_timeout=args.alt)
        return 0

    except KeyboardInterrupt:
        print("\n[abort] Ctrl+C / stop received!")
        return 130
    finally:
        signal.signal(signal.SIGTERM, prev_sigterm)
        if vision is not None:
            vision.stop()
        mav.stop()


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Scout drone detect-and-land test mission")
    p.add_argument("--kml", required=True, help="Path .kml with the ordered search waypoints")
    p.add_argument("--alt", type=float, default=15.0, help="Cruise/search altitude in meters (default 15)")
    p.add_argument("--conn", default="udpin:127.0.0.1:14552", help="MAVLink connection string")
    p.add_argument("--baud", type=int, default=115200, help="Serial baudrate if --conn is a serial port")
    p.add_argument("--vision-port", type=int, default=14560, help="pi_scout_runner UDP control port")
    p.add_argument("--launch", default=None, help="Optional launch 'lat,lon' used as the no-detection land point")
    p.add_argument("--land-offset-m", type=float, default=0.0,
                   help="Land this many meters SHORT of the geotag (0 = land exactly on it)")
    p.add_argument("--accept-radius", type=float, default=2.5, help="Waypoint/landing acceptance radius in m")
    p.add_argument("--dwell", type=float, default=0.0, help="Pause at each path waypoint in s (default 0)")
    p.add_argument("--settle", type=float, default=2.0, help="Hover-settle time over landing point before LAND (s)")
    p.add_argument("--delay", type=int, default=10, help="Countdown seconds before launch (default 10)")
    p.add_argument("--min-sats", type=int, default=8, help="Min GPS satellites for prearm")
    p.add_argument("--max-hdop", type=float, default=2.0, help="Max GPS HDOP for prearm")
    p.add_argument("--min-battery", type=int, default=15, help="Abort if battery <= this percent")
    p.add_argument("--max-wp-dist", type=float, default=2000.0, help="Max waypoint distance from takeoff in m")
    p.add_argument("--max-alt", type=float, default=120.0, help="Max allowed altitude in m")
    p.add_argument("--dry-run", action="store_true", help="Verify KML path & vision link without arming")
    p.add_argument("--allow-no-vision", action="store_true",
                   help="Continue even if the vision process is not responding (path only, no detection)")
    return p.parse_args()


if __name__ == "__main__":
    sys.exit(run_mission(parse_args()))

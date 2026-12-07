import argparse
import json
import math
import sys
import threading
import time
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import List, Optional
from pymavlink import mavutil

# Connection settings matching test_motors_seq.py (Raspberry Pi -> Pixhawk)
SERIAL_PORT = "/dev/ttyACM0"
BAUD_RATE = 115200
HEARTBEAT_TIMEOUT = 10
AUTOPILOT_COMPONENT = mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1
ACK_TIMEOUT = 5.0
DEFAULT_WAYPOINT_FILE = "path.kml"

# Flight altitude configuration
ALTITUDE_M = 5.0                # Takeoff & default mission altitude in meters
OVERRIDE_WAYPOINT_ALT = True   # Set True to force all waypoints to ALTITUDE_M


@dataclass
class Waypoint:
    """Represents a single navigation waypoint."""
    lat: float
    lon: float
    alt: float
    hold_time: float = 0.0          # Seconds to loiter at waypoint
    accept_radius: float = 2.5      # Acceptance radius in meters
    yaw: float = float("nan")       # Desired yaw in degrees (NaN = unchanged)
    command: int = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT

# Position-only bitmask for SET_POSITION_TARGET_GLOBAL_INT
# Ignores velocity (vx, vy, vz), acceleration (afx, afy, afz), yaw, yaw_rate
POSITION_ONLY_MASK = 0b0000111111111000  # 0x0FF8
SETPOINT_RATE_HZ = 5.0
EARTH_RADIUS_M = 6371000.0


def haversine_distance_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Calculate horizontal distance in meters between two GPS coordinates."""
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlambda = math.radians(lon2 - lon1)
    a = math.sin(dphi / 2.0) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda / 2.0) ** 2
    return 2.0 * EARTH_RADIUS_M * math.atan2(math.sqrt(a), math.sqrt(1.0 - a))


class PixhawkGuidedController:
    """
    Point-by-point (GUIDED / OFFBOARD) controller for Raspberry Pi -> Pixhawk.
    Instead of uploading a mission to Pixhawk EEPROM, the Pi holds the waypoint
    list and feeds one target coordinate at a time over MAVLink, advancing only
    when each waypoint is reached.
    """

    def __init__(self, connection_str: str = SERIAL_PORT, baud: int = BAUD_RATE):
        self.connection_str = connection_str
        self.baud = baud
        self.master = None
        self.target_sys: int = 1
        self.target_comp: int = AUTOPILOT_COMPONENT
        self.is_ardupilot: bool = False
        self.is_px4: bool = False

        self._mav_lock = threading.Lock()
        self._state_lock = threading.Lock()

        # Live telemetry state
        self.current_lat: Optional[float] = None
        self.current_lon: Optional[float] = None
        self.current_rel_alt: Optional[float] = None
        self.current_mode: str = ""
        self.armed: bool = False

        # Point-by-point mission state
        self.waypoints: List[Waypoint] = []
        self.current_index: int = 0
        self._running: bool = False
        self._paused: bool = False
        self._flight_thread: Optional[threading.Thread] = None

    def connect(self, timeout: float = HEARTBEAT_TIMEOUT) -> None:
        """Open MAVLink connection and wait for autopilot heartbeat."""
        print(f"[*] Connecting to {self.connection_str} @ {self.baud} baud...")
        if self.connection_str.startswith(("udp:", "tcp:", "udpin:", "udpout:")):
            self.master = mavutil.mavlink_connection(self.connection_str)
        else:
            self.master = mavutil.mavlink_connection(self.connection_str, baud=self.baud)

        print("[*] Waiting for autopilot heartbeat...")
        deadline = time.time() + timeout
        hb = None
        while time.time() < deadline:
            msg = self.master.recv_match(type="HEARTBEAT", blocking=True, timeout=1.0)
            if msg is None:
                continue
            if (
                msg.get_srcComponent() == AUTOPILOT_COMPONENT
                and msg.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID
            ):
                hb = msg
                break

        if hb is None:
            self.close()
            raise TimeoutError("Autopilot heartbeat timeout. Check Pixhawk connection and baud rate.")

        self.target_sys = hb.get_srcSystem()
        self.target_comp = AUTOPILOT_COMPONENT
        self.is_ardupilot = hb.autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA
        self.is_px4 = hb.autopilot == mavutil.mavlink.MAV_AUTOPILOT_PX4

        ap_name = "ArduPilot" if self.is_ardupilot else ("PX4" if self.is_px4 else f"Other({hb.autopilot})")
        print(f"[+] Connected! System ID: {self.target_sys}, Component ID: {self.target_comp}, Autopilot: {ap_name}")

    def close(self) -> None:
        """Stop flight loop and close MAVLink connection."""
        self.stop_flight_loop()
        if self.master is not None:
            self.master.close()
            self.master = None
            print("[+] MAVLink connection closed.")

    # ------------------------------------------------------------------
    # Telemetry & Low-Level MAVLink Helpers
    # ------------------------------------------------------------------

    def _poll_telemetry(self) -> None:
        """Drain available HEARTBEAT and GLOBAL_POSITION_INT messages."""
        with self._mav_lock:
            while True:
                msg = self.master.recv_match(
                    type=["HEARTBEAT", "GLOBAL_POSITION_INT", "STATUSTEXT"],
                    blocking=False,
                )
                if msg is None:
                    break
                t = msg.get_type()
                if t == "HEARTBEAT" and msg.get_srcSystem() == self.target_sys:
                    with self._state_lock:
                        self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                        self.current_mode = mavutil.mode_string_v10(msg)
                elif t == "GLOBAL_POSITION_INT":
                    with self._state_lock:
                        self.current_lat = msg.lat / 1e7
                        self.current_lon = msg.lon / 1e7
                        self.current_rel_alt = msg.relative_alt / 1000.0
                elif t == "STATUSTEXT":
                    print(f"\n[FC] {msg.text}")

    def _send_command_long(
        self,
        command: int,
        p1: float = 0,
        p2: float = 0,
        p3: float = 0,
        p4: float = 0,
        p5: float = 0,
        p6: float = 0,
        p7: float = 0,
        wait_ack: bool = True,
    ) -> bool:
        """Send MAV_CMD via COMMAND_LONG and optionally wait for COMMAND_ACK."""
        with self._mav_lock:
            self.master.mav.command_long_send(
                self.target_sys,
                self.target_comp,
                command,
                0,
                p1, p2, p3, p4, p5, p6, p7,
            )

        if not wait_ack:
            return True

        deadline = time.time() + ACK_TIMEOUT
        while time.time() < deadline:
            with self._mav_lock:
                ack = self.master.recv_match(type="COMMAND_ACK", blocking=True, timeout=0.2)
            if ack and ack.command == command:
                if ack.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                    return True
                print(f"[-] Command {command} rejected (result={ack.result})")
                return False
        print(f"[-] Timeout waiting for COMMAND_ACK (cmd={command})")
        return False

    def is_armed(self) -> bool:
        """Return current armed state from HEARTBEAT."""
        self._poll_telemetry()
        with self._state_lock:
            return self.armed

    def arm(self, force: bool = False) -> bool:
        """Arm the vehicle motors and confirm via HEARTBEAT."""
        if self.is_armed():
            print("[+] Vehicle is already ARMED.")
            return True

        print("[*] Arming vehicle (ensure kill/safety switch is disabled)...")
        p2 = 21196 if force else 0
        if not self._send_command_long(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, p1=1, p2=p2):
            print("[-] Arm command rejected. Check pre-arm checks or safety/kill switch.")
            return False

        deadline = time.time() + ACK_TIMEOUT
        while time.time() < deadline:
            if self.is_armed():
                print("[+] Vehicle ARMED and confirmed.")
                return True
            time.sleep(0.2)

        print("[-] Arm command accepted, but HEARTBEAT did not report ARMED.")
        return False

    def disarm(self, force: bool = False) -> bool:
        """Disarm the vehicle motors."""
        self.stop_flight_loop()
        print("[*] Disarming vehicle...")
        p2 = 21196 if force else 0
        ok = self._send_command_long(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, p1=0, p2=p2)
        if ok:
            print("[+] Vehicle DISARMED.")
        return ok

    def set_mode(self, mode_name: str) -> bool:
        """Switch flight mode (e.g. 'GUIDED', 'LOITER', 'RTL', 'LAND')."""
        with self._mav_lock:
            mode_map = self.master.mode_mapping()
        if not mode_map:
            print("[-] Could not retrieve mode mapping from autopilot.")
            return False

        aliases = {
            "GUIDED": "OFFBOARD" if self.is_px4 else "GUIDED",
            "OFFBOARD": "OFFBOARD" if self.is_px4 else "GUIDED",
            "HOLD": "AUTO.LOITER" if self.is_px4 else "LOITER",
            "PAUSE": "AUTO.LOITER" if self.is_px4 else "LOITER",
            "LOITER": "AUTO.LOITER" if self.is_px4 else "LOITER",
            "RTL": "AUTO.RTL" if self.is_px4 else "RTL",
            "LAND": "AUTO.LAND" if self.is_px4 else "LAND",
        }
        target_mode = aliases.get(mode_name.upper(), mode_name.upper())
        if target_mode not in mode_map:
            print(f"[-] Unknown mode '{target_mode}'. Available: {list(mode_map.keys())}")
            return False

        mode_id = mode_map[target_mode]
        print(f"[*] Setting mode to {target_mode}...")
        with self._mav_lock:
            if isinstance(mode_id, tuple):
                self.master.set_mode_px4(target_mode, mode_id[1], mode_id[2])
            else:
                self.master.set_mode(mode_id)

        deadline = time.time() + ACK_TIMEOUT
        while time.time() < deadline:
            self._poll_telemetry()
            with self._state_lock:
                if target_mode in self.current_mode.upper():
                    print(f"[+] Mode changed to {target_mode}.")
                    return True
            time.sleep(0.2)
        print(f"[!] Mode command sent for {target_mode} (reported: {self.current_mode}).")
        return True

    def takeoff(self, altitude_m: float, wait_reached: bool = True) -> bool:
        """Take off to target relative altitude in GUIDED mode."""
        self._poll_telemetry()
        with self._state_lock:
            rel_alt = self.current_rel_alt or 0.0
        if rel_alt >= altitude_m * 0.85 and rel_alt > 1.5:
            print(f"[+] Already airborne at {rel_alt:.1f}m, skipping takeoff.")
            return True

        print(f"[*] Commanding takeoff to {altitude_m:.1f}m...")
        if not self._send_command_long(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, p7=float(altitude_m)):
            return False

        if not wait_reached:
            return True

        print("[*] Climbing to takeoff altitude...")
        deadline = time.time() + 45.0
        while time.time() < deadline and self._running:
            self._poll_telemetry()
            with self._state_lock:
                rel_alt = self.current_rel_alt or 0.0
            if rel_alt >= altitude_m * 0.92:
                print(f"[+] Reached takeoff altitude ({rel_alt:.1f}m).")
                return True
            time.sleep(0.5)
        return True

    def send_global_target(self, lat: float, lon: float, rel_alt: float) -> None:
        """Send a single SET_POSITION_TARGET_GLOBAL_INT coordinate to Pixhawk."""
        with self._mav_lock:
            self.master.mav.set_position_target_global_int_send(
                0,  # time_boot_ms
                self.target_sys,
                self.target_comp,
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                POSITION_ONLY_MASK,
                int(round(lat * 1e7)),
                int(round(lon * 1e7)),
                float(rel_alt),
                0, 0, 0,  # vx, vy, vz
                0, 0, 0,  # afx, afy, afz
                0, 0,     # yaw, yaw_rate
            )

    # ------------------------------------------------------------------
    # Point-by-Point Flight Management
    # ------------------------------------------------------------------

    def load_waypoints(self, waypoints: List[Waypoint]) -> None:
        """Store waypoints on the Pi for point-by-point feeding."""
        if not waypoints:
            raise ValueError("Waypoint list cannot be empty.")
        self.waypoints = [
            Waypoint(
                lat=wp.lat,
                lon=wp.lon,
                alt=ALTITUDE_M if OVERRIDE_WAYPOINT_ALT else wp.alt,
                hold_time=wp.hold_time,
                accept_radius=wp.accept_radius,
                yaw=wp.yaw,
                command=wp.command,
            )
            for wp in waypoints
        ]
        self.current_index = 0
        print(f"[+] Loaded {len(self.waypoints)} waypoints onto Raspberry Pi (point-by-point mode).")

    def _flight_loop(self, rtl_at_end: bool) -> None:
        """Background loop that feeds one waypoint at a time and advances on arrival."""
        period = 1.0 / SETPOINT_RATE_HZ
        expected_mode = "OFFBOARD" if self.is_px4 else "GUIDED"
        hold_until: Optional[float] = None

        while self._running:
            if self._paused:
                self._poll_telemetry()
                time.sleep(0.2)
                continue

            self._poll_telemetry()
            with self._state_lock:
                idx = self.current_index
                cur_lat = self.current_lat
                cur_lon = self.current_lon
                cur_alt = self.current_rel_alt
                mode = self.current_mode.upper()

            if idx >= len(self.waypoints):
                print("\n[+] All waypoints reached!")
                if rtl_at_end:
                    self.return_to_launch()
                self._running = False
                break

            # Respect manual RC override (e.g. pilot flips switch to LOITER)
            if mode and expected_mode not in mode:
                print(f"\n[!] Flight mode changed to '{mode}' (RC/external). Pausing Pi point-by-point guidance.")
                self._paused = True
                hold_until = None
                continue

            wp = self.waypoints[idx]
            self.send_global_target(wp.lat, wp.lon, wp.alt)

            if cur_lat is not None and cur_lon is not None and cur_alt is not None:
                dist = haversine_distance_m(cur_lat, cur_lon, wp.lat, wp.lon)
                alt_err = abs(cur_alt - wp.alt)
                if dist <= wp.accept_radius and alt_err <= max(1.5, wp.accept_radius):
                    if hold_until is None:
                        print(f"\n[+] Reached WP {idx + 1}/{len(self.waypoints)} (dist={dist:.1f}m, alt={cur_alt:.1f}m)")
                        if wp.hold_time > 0:
                            print(f"[*] Holding for {wp.hold_time:.1f}s...")
                            hold_until = time.time() + wp.hold_time
                        else:
                            with self._state_lock:
                                self.current_index += 1
                            hold_until = None
                    elif time.time() >= hold_until:
                        with self._state_lock:
                            self.current_index += 1
                        hold_until = None

            time.sleep(period)

    def start_mission(self, auto_arm: bool = True, rtl_at_end: bool = True, takeoff_alt: float = ALTITUDE_M) -> bool:
        """Arm, take off, and start feeding waypoints point-by-point from index 0."""
        if not self.waypoints:
            print("[-] No waypoints loaded. Use 'load <file>' first.")
            return False

        self.stop_flight_loop()
        self.current_index = 0
        self._paused = False

        if not self.set_mode("GUIDED"):
            return False

        if auto_arm and not self.arm():
            return False

        # For PX4 OFFBOARD, stream a few setpoints before takeoff/offboard if needed
        self._running = True
        if not self.takeoff(takeoff_alt, wait_reached=True):
            self._running = False
            return False

        print(f"[*] Feeding WP 1/{len(self.waypoints)}: ({self.waypoints[0].lat:.6f}, {self.waypoints[0].lon:.6f}, {self.waypoints[0].alt}m)")
        self._flight_thread = threading.Thread(target=self._flight_loop, args=(rtl_at_end,), daemon=True)
        self._flight_thread.start()
        return True

    def pause_mission(self) -> bool:
        """Pause point-by-point feeding and hold position in LOITER."""
        print("[*] Pausing point-by-point mission...")
        self._paused = True
        return self.set_mode("LOITER")

    def resume_mission(self, from_index: Optional[int] = None, rtl_at_end: bool = True) -> bool:
        """Resume point-by-point feeding from current or specified 0-based waypoint index."""
        if not self.waypoints:
            print("[-] No waypoints loaded.")
            return False

        if from_index is not None:
            if not self.goto_waypoint(from_index):
                return False

        if not self.set_mode("GUIDED"):
            return False

        self._paused = False
        if not self._running or (self._flight_thread and not self._flight_thread.is_alive()):
            self._running = True
            self._flight_thread = threading.Thread(target=self._flight_loop, args=(rtl_at_end,), daemon=True)
            self._flight_thread.start()

        with self._state_lock:
            idx = self.current_index
        if idx < len(self.waypoints):
            wp = self.waypoints[idx]
            print(f"[+] Resumed at WP {idx + 1}/{len(self.waypoints)} ({wp.lat:.6f}, {wp.lon:.6f}, {wp.alt}m)")
        return True

    def goto_waypoint(self, index: int) -> bool:
        """Jump to a specific 0-based waypoint index."""
        if index < 0 or index >= len(self.waypoints):
            print(f"[-] Invalid waypoint index {index}. Valid range: 0..{len(self.waypoints) - 1}")
            return False
        with self._state_lock:
            self.current_index = index
        wp = self.waypoints[index]
        print(f"[*] Jumping to WP {index + 1}/{len(self.waypoints)} ({wp.lat:.6f}, {wp.lon:.6f}, {wp.alt}m)")
        return True

    def stop_flight_loop(self) -> None:
        """Stop the background waypoint-feeding thread."""
        self._running = False
        if self._flight_thread and self._flight_thread.is_alive():
            self._flight_thread.join(timeout=2.0)

    def return_to_launch(self) -> bool:
        """Stop feeding waypoints and switch to RTL."""
        self.stop_flight_loop()
        print("[*] Commanding Return To Launch (RTL)...")
        return self.set_mode("RTL")

    def print_status(self) -> None:
        """Display current GPS position, mode, armed state, and waypoint progress."""
        self._poll_telemetry()
        with self._state_lock:
            print(
                f"Mode={self.current_mode or '?'} | Armed={self.armed} | "
                f"Pos=({self.current_lat}, {self.current_lon}, rel_alt={self.current_rel_alt}m) | "
                f"WP={self.current_index + 1}/{len(self.waypoints)} | Paused={self._paused}"
            )


def interactive_cli(ctrl: PixhawkGuidedController, waypoint_file: Optional[str] = None) -> None:
    """Interactive CLI for point-by-point Pixhawk control from Raspberry Pi."""
    print("\n--- Pixhawk Point-by-Point Guided CLI ---")
    print("Commands: load <file> | start | pause | resume [idx] | goto <idx> | send <lat> <lon> <alt> | rtl | land | arm | disarm | status | quit")

    if waypoint_file:
        wps = load_waypoints_from_file(waypoint_file, default_alt=ALTITUDE_M)
        ctrl.load_waypoints(wps)

    while True:
        try:
            raw = input("\npixhawk-guided> ").strip()
        except (EOFError, KeyboardInterrupt):
            break

        if not raw:
            continue
        parts = raw.split()
        cmd = parts[0].lower()

        try:
            if cmd in ("quit", "exit", "q"):
                break
            elif cmd == "load":
                path = parts[1] if len(parts) > 1 else (waypoint_file or DEFAULT_WAYPOINT_FILE)
                ctrl.load_waypoints(load_waypoints_from_file(path, default_alt=ALTITUDE_M))
            elif cmd == "start":
                ctrl.start_mission(auto_arm=True, rtl_at_end=True)
            elif cmd == "pause":
                ctrl.pause_mission()
            elif cmd == "resume":
                idx = int(parts[1]) if len(parts) > 1 else None
                ctrl.resume_mission(from_index=idx)
            elif cmd == "goto" and len(parts) > 1:
                ctrl.goto_waypoint(int(parts[1]))
            elif cmd == "send" and len(parts) >= 4:
                lat, lon, alt = float(parts[1]), float(parts[2]), float(parts[3])
                ctrl.set_mode("GUIDED")
                ctrl.send_global_target(lat, lon, alt)
                print(f"[+] Sent live target ({lat}, {lon}, {alt}m)")
            elif cmd == "rtl":
                ctrl.return_to_launch()
            elif cmd == "land":
                ctrl.stop_flight_loop()
                ctrl.set_mode("LAND")
            elif cmd == "arm":
                ctrl.arm()
            elif cmd == "disarm":
                ctrl.disarm()
            elif cmd == "status":
                ctrl.print_status()
            else:
                print("Unknown command. Try: load <file>, start, pause, resume [idx], goto <idx>, send <lat> <lon> <alt>, rtl, land, arm, disarm, status, quit")
        except Exception as exc:
            print(f"[-] Error: {exc}")


def load_waypoints_from_kml(path: str, default_alt: float = ALTITUDE_M) -> List[Waypoint]:
    """
    Load waypoints from a KML file (e.g. Google Earth path.kml).
    Supports <LineString>/<Polygon> paths and <Point> placemarks.
    Note: KML stores coordinates as lon,lat[,alt]. If alt is missing or <= 0, default_alt is used.
    """
    tree = ET.parse(path)
    root = tree.getroot()

    waypoints: List[Waypoint] = []
    for elem in root.iter():
        if elem.tag.split("}")[-1] != "coordinates" or not elem.text:
            continue

        for token in elem.text.strip().split():
            parts = token.split(",")
            if len(parts) < 2:
                continue
            lon = float(parts[0])
            lat = float(parts[1])
            alt = float(parts[2]) if len(parts) >= 3 and parts[2] else default_alt
            if alt <= 0:
                alt = default_alt
            waypoints.append(Waypoint(lat=lat, lon=lon, alt=alt))

    if not waypoints:
        raise ValueError(f"No valid <coordinates> found in KML file: {path}")
    return waypoints


def load_waypoints_from_file(path: str, default_alt: float = ALTITUDE_M) -> List[Waypoint]:
    """
    Load waypoints from:
      1. KML file (.kml)
      2. Simple JSON: [{"lat": ..., "lon": ..., "alt": ...}, ...]
      3. QGroundControl .plan JSON file
    """
    if path.lower().endswith(".kml"):
        return load_waypoints_from_kml(path, default_alt=default_alt)

    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)

    waypoints: List[Waypoint] = []
    if isinstance(data, list):
        for wp in data:
            waypoints.append(
                Waypoint(
                    lat=float(wp["lat"]),
                    lon=float(wp["lon"]),
                    alt=float(wp["alt"]),
                    hold_time=float(wp.get("hold_time", 0.0)),
                    accept_radius=float(wp.get("accept_radius", 2.0)),
                )
            )
        return waypoints

    if isinstance(data, dict) and "mission" in data:
        for item in data["mission"].get("items", []):
            cmd = int(item.get("command", mavutil.mavlink.MAV_CMD_NAV_WAYPOINT))
            params = item.get("params", [])
            if len(params) >= 7 and params[4] is not None and params[5] is not None:
                waypoints.append(
                    Waypoint(
                        lat=float(params[4]),
                        lon=float(params[5]),
                        alt=float(params[6] or default_alt),
                        hold_time=float(params[0] or 0.0),
                        accept_radius=float(params[1] or 2.0),
                        command=cmd,
                    )
                )
        return waypoints

    raise ValueError("Unrecognized waypoint file format.")


def parse_cli_args(default_port: str, default_baud: int):
    """Parse --auto, --port, --baud, and positional port/waypoint_file arguments."""
    parser = argparse.ArgumentParser(description="Pixhawk Point-by-Point Guided Controller")
    parser.add_argument("targets", nargs="*", help="[waypoint_file] or [port waypoint_file]")
    parser.add_argument("--port", default=default_port, help=f"Serial/UDP port (default: {default_port})")
    parser.add_argument("--baud", type=int, default=default_baud, help=f"Baud rate (default: {default_baud})")
    parser.add_argument("--auto", action="store_true", help="Automatically arm, take off, and fly point-by-point without CLI prompt")
    args = parser.parse_args()

    port = args.port
    wp_file = None
    if len(args.targets) == 1:
        val = args.targets[0]
        if val.lower().endswith((".kml", ".json", ".plan")):
            wp_file = val
        else:
            port = val
    elif len(args.targets) >= 2:
        port, wp_file = args.targets[0], args.targets[1]

    return port, args.baud, wp_file, args.auto


def main():
    port, baud, wp_file, auto = parse_cli_args(SERIAL_PORT, BAUD_RATE)

    if auto and not wp_file:
        wp_file = DEFAULT_WAYPOINT_FILE

    ctrl = PixhawkGuidedController(connection_str=port, baud=baud)
    try:
        ctrl.connect()
        if auto:
            wps = load_waypoints_from_file(wp_file, default_alt=ALTITUDE_M)
            ctrl.load_waypoints(wps)
            if not ctrl.start_mission(auto_arm=True, rtl_at_end=True):
                sys.exit("[-] Failed to start guided mission.")
            try:
                while ctrl._flight_thread and ctrl._flight_thread.is_alive():
                    ctrl._flight_thread.join(timeout=0.5)
            except KeyboardInterrupt:
                print("\n[!] Interrupted by user. Switching to LOITER...")
                ctrl.pause_mission()
        else:
            interactive_cli(ctrl, waypoint_file=wp_file)
    except Exception as exc:
        sys.exit(f"[-] Fatal error: {exc}")
    finally:
        ctrl.close()


if __name__ == "__main__":
    main()

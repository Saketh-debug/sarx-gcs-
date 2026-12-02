"""Deterministic autonomy FSM: fly an uploaded waypoint list in GUIDED mode.

States: BOOT -> IDLE -> PREARM -> TAKEOFF -> EXPLORE -> NAV_LAND -> LAND -> IDLE.

The FSM never bypasses ArduPilot safety: the pilot's RC mode switch, the Cube's
failsafes, and the GUIDED setpoint watchdog all remain authoritative. On ABORT
(or losing GUIDED) the FSM drops back to IDLE and stops streaming setpoints,
leaving the vehicle hovering / under pilot control.
"""

from __future__ import annotations

import json
import os
import socket
import sys
import threading
import time
from dataclasses import dataclass
from enum import Enum, auto
from typing import List, Optional

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "common"))
import mission_codec as mc  # noqa: E402

from mav_interface import MavInterface, Telemetry, haversine_m  # noqa: E402
from mission_rx import MissionReceiver  # noqa: E402
import status_tx  # noqa: E402


class State(Enum):
    BOOT = auto()
    IDLE = auto()
    PREARM = auto()
    TAKEOFF = auto()
    HOVER = auto()
    EXPLORE = auto()
    DIVERT_TO_PERSON = auto()
    YAW_360 = auto()
    NAV_LAND = auto()
    LAND = auto()


@dataclass
class FsmConfig:
    takeoff_alt_m: float = 15.0
    accept_radius_m: float = 2.5
    dwell_s: float = 2.0
    land_on_last_wp: bool = True   # treat final waypoint as the landing point
    min_satellites: int = 8
    max_hdop: float = 2.0
    min_battery_pct: int = 15
    max_alt_m: float = 120.0
    max_wp_dist_m: float = 2000.0
    status_hz: float = 2.0
    vision_ctrl_port: int = 14560


class VisionClient:
    """Non-blocking localhost UDP client for pi_scout_runner.py standby/record control."""

    def __init__(self, port: int = 14560):
        self.addr = ("127.0.0.1", port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(0.05)
        self.active: Optional[bool] = None
        self.survivors: Optional[int] = None
        self.first_survivor: Optional[dict] = None
        self._last_ok: float = 0.0
        self._last_poll: float = 0.0
        self._lock = threading.Lock()

    def _send_cmd(self, cmd: str) -> None:
        with self._lock:
            try:
                self.sock.sendto(json.dumps({"cmd": cmd}).encode("utf-8"), self.addr)
                data, _ = self.sock.recvfrom(1024)
                reply = json.loads(data.decode("utf-8"))
                self.active = bool(reply.get("active", False))
                self.survivors = int(reply.get("survivors", 0))
                self.first_survivor = reply.get("first_survivor")
                self._last_ok = time.time()
            except Exception:
                if self._last_ok == 0.0 or (time.time() - self._last_ok) > 3.5:
                    self.active = None
                    self.survivors = None
                    self.first_survivor = None

    def start(self) -> None:
        self.first_survivor = None
        threading.Thread(target=self._send_cmd, args=("start",), daemon=True).start()

    def stop(self) -> None:
        threading.Thread(target=self._send_cmd, args=("stop",), daemon=True).start()

    def poll_if_due(self, interval_s: float = 1.0) -> None:
        now = time.time()
        if now - self._last_poll >= interval_s:
            self._last_poll = now
            threading.Thread(target=self._send_cmd, args=("status",), daemon=True).start()


class AutonomyFSM:
    def __init__(self, mav: MavInterface, rx: MissionReceiver, cfg: FsmConfig):
        self.mav = mav
        self.rx = rx
        self.cfg = cfg
        self.state = State.BOOT
        self.mission: List[mc.Waypoint] = []
        self.wp_index = 0
        self._dwell_until = 0.0
        self._start_requested = False
        self._start_person_test = False
        self._start_alt = cfg.takeoff_alt_m
        self._person_test_mode = False
        self._person_handled = False
        self._person_target: Optional[mc.Waypoint] = None
        self._person_stage: Optional[str] = None
        self._person_done_until = 0.0
        self._yaw_started_at = 0.0
        self._yaw_duration_s = 8.0  # 360 deg at 45 deg/s
        self._abort_requested = False
        self._takeoff_requested = False
        self._takeoff_alt = cfg.takeoff_alt_m
        self._land_requested = False
        self._arm_requested = False
        self._disarm_requested = False
        self._active_takeoff_alt = cfg.takeoff_alt_m
        self._next_after_takeoff = State.HOVER
        self._lock = threading.Lock()
        self._last_status = 0.0
        self._guided_lost_count = 0
        self._prearm_phase = "WAIT_GPS"
        self._prearm_deadline = 0.0
        self._state_entered_at = time.time()
        self.vision = VisionClient(cfg.vision_ctrl_port)

    # ---- operator commands (called from the MAVLink pump thread) -----------
    def handle_command(self, cmd_id: int, param: float = 0.0) -> None:
        with self._lock:
            if cmd_id == mc.CMD_START:
                self._start_requested = True
                self._start_person_test = False
                self._start_alt = param if param > 0 else self.cfg.takeoff_alt_m
                print(f"[fsm] START requested (alt={self._start_alt:.1f}m)")
            elif cmd_id == mc.CMD_START_PERSON_TEST:
                self._start_requested = True
                self._start_person_test = True
                self._start_alt = param if param > 0 else self.cfg.takeoff_alt_m
                print(f"[fsm] START PERSON-DETECT TEST requested (alt={self._start_alt:.1f}m)")
            elif cmd_id == mc.CMD_ABORT:
                self._abort_requested = True
                print("[fsm] ABORT requested")
            elif cmd_id == mc.CMD_TAKEOFF:
                self._takeoff_requested = True
                self._takeoff_alt = param if param > 0 else self.cfg.takeoff_alt_m
                print(f"[fsm] TAKEOFF requested (alt={self._takeoff_alt:.1f}m)")
            elif cmd_id == mc.CMD_LAND:
                self._land_requested = True
                print("[fsm] LAND requested")
            elif cmd_id == mc.CMD_ARM:
                self._arm_requested = True
                print("[fsm] ARM test requested")
            elif cmd_id == mc.CMD_DISARM:
                self._disarm_requested = True
                print("[fsm] DISARM requested")
            elif cmd_id == mc.CMD_VISION_START:
                print("[fsm] VISION_START requested -> starting detection & recording")
                self.vision.start()
            elif cmd_id == mc.CMD_VISION_STOP:
                print("[fsm] VISION_STOP requested -> pausing detection & saving video")
                self.vision.stop()

    def _consume_start(self) -> tuple[bool, float, bool]:
        with self._lock:
            v, self._start_requested = self._start_requested, False
            return v, self._start_alt, self._start_person_test

    def _consume_abort(self) -> bool:
        with self._lock:
            v, self._abort_requested = self._abort_requested, False
            return v

    def _consume_takeoff(self) -> tuple[bool, float]:
        with self._lock:
            v, self._takeoff_requested = self._takeoff_requested, False
            return v, self._takeoff_alt

    def _consume_land(self) -> bool:
        with self._lock:
            v, self._land_requested = self._land_requested, False
            return v

    def _consume_arm(self) -> bool:
        with self._lock:
            v, self._arm_requested = self._arm_requested, False
            return v

    def _consume_disarm(self) -> bool:
        with self._lock:
            v, self._disarm_requested = self._disarm_requested, False
            return v

    def _set_state(self, new_state: State) -> None:
        if self.state != new_state:
            old_state = self.state
            self.state = new_state
            self._state_entered_at = time.time()
            self._guided_lost_count = 0

            # Auto-arm vision detection & recording with mission flight states
            if new_state in (State.TAKEOFF, State.EXPLORE) and not self.vision.active:
                print(f"[fsm] entering {new_state.name} -> auto-starting vision & recording")
                self.vision.start()
            elif new_state == State.IDLE and old_state in (
                State.TAKEOFF, State.HOVER, State.EXPLORE, State.DIVERT_TO_PERSON, State.YAW_360, State.NAV_LAND, State.LAND
            ):
                print("[fsm] returned to IDLE -> stopping vision & finalizing video")
                self.vision.stop()

    def _validate_mission(self, tlm: Telemetry) -> Optional[str]:
        if not self.mission:
            return "empty mission"
        for i, wp in enumerate(self.mission):
            if wp.alt > self.cfg.max_alt_m:
                return f"wp{i+1} alt {wp.alt:.0f}m > max {self.cfg.max_alt_m:.0f}m"
            if tlm.lat != 0.0 and tlm.lon != 0.0:
                d = self._dist_to(tlm, wp)
                if d > self.cfg.max_wp_dist_m:
                    return f"wp{i+1} {d:.0f}m > max {self.cfg.max_wp_dist_m:.0f}m"
        return None

    # ---- helpers -----------------------------------------------------------
    def _emit_status(self, note: str = "") -> None:
        self.vision.poll_if_due(1.0)
        now = time.time()
        if self._person_stage == "done" and now >= self._person_done_until:
            self._person_stage = None
        if now - self._last_status >= 1.0 / self.cfg.status_hz:
            self._last_status = now
            status_tx.send_status(
                self.mav,
                self.state.name,
                self.wp_index,
                len(self.mission),
                note,
                vision_active=self.vision.active,
                survivor_count=self.vision.survivors,
                person_stage=self._person_stage,
                person_lat=self._person_target.lat if self._person_target else None,
                person_lon=self._person_target.lon if self._person_target else None,
            )

    def _goto(self, wp: mc.Waypoint) -> None:
        self.mav.goto(wp.lat, wp.lon, wp.alt if wp.alt > 0 else self.cfg.takeoff_alt_m)

    def _dist_to(self, tlm: Telemetry, wp: mc.Waypoint) -> float:
        return haversine_m(tlm.lat, tlm.lon, wp.lat, wp.lon)

    def _in_guided(self, tlm: Telemetry) -> bool:
        return tlm.mode.upper() == "GUIDED"

    def _advance_waypoint(self) -> None:
        old_idx = self.wp_index
        self.wp_index += 1
        self._dwell_until = 0.0
        last_idx = len(self.mission) - 1
        explore_end = last_idx - 1 if self.cfg.land_on_last_wp else last_idx
        if self.wp_index <= explore_end:
            next_wp = self.mission[self.wp_index]
            print(f"[fsm] WP {old_idx + 1} complete -> commanding WP {self.wp_index + 1}/{len(self.mission)}: lat={next_wp.lat}, lon={next_wp.lon}, alt={next_wp.alt}")
            self._goto(next_wp)
        else:
            print(f"[fsm] Completed all exploration waypoints (0..{explore_end}) -> transitioning to NAV_LAND")
            self._set_state(State.NAV_LAND)
            land_wp = self.mission[-1]
            print(f"[fsm] Commanding landing point: lat={land_wp.lat}, lon={land_wp.lon}, alt={land_wp.alt}")
            self._goto(land_wp)

    # ---- main loop ---------------------------------------------------------
    def run(self) -> None:
        print("[fsm] running")
        self._set_state(State.IDLE)
        while True:
            tlm = self.mav.snapshot()

            # Failsafe 1: FC heartbeat loss (>3.0s) -> drop to IDLE so FC failsafe owns vehicle
            hb_lost = (tlm.last_heartbeat > 0 and (time.time() - tlm.last_heartbeat) > 3.0)
            if hb_lost:
                if self.state not in (State.BOOT, State.IDLE):
                    print("[fsm] FAILSAFE: FC heartbeat lost -> dropping to IDLE")
                    self._set_state(State.IDLE)
                self._emit_status("FC heartbeat lost!")
                time.sleep(0.1)
                continue

            # a freshly uploaded mission always returns us to a clean IDLE
            new = self.rx.take_new_mission()
            if new is not None:
                self.mission = new
                self.wp_index = 0
                if self.state not in (State.IDLE,):
                    print("[fsm] new mission mid-flight -> returning to IDLE")
                self._set_state(State.IDLE)

            # global abort: stop autonomy, hold in HOVER if airborne else IDLE
            if self._consume_abort():
                if tlm.armed and tlm.rel_alt >= 1.5:
                    print("[fsm] abort -> holding in HOVER")
                    self._set_state(State.HOVER)
                else:
                    self._set_state(State.IDLE)

            # global land command
            if self._consume_land():
                print("[fsm] LAND command received -> commanding land")
                self.mav.land()
                self._set_state(State.LAND)

            # global disarm command (ground-only safety guard)
            if self._consume_disarm():
                if tlm.rel_alt < 1.5:
                    print("[fsm] DISARM command received on ground -> disarming")
                    self.mav.disarm()
                    self._set_state(State.IDLE)
                    self._emit_status("disarm sent")
                else:
                    print("[fsm] DISARM refused: vehicle airborne!")
                    self._emit_status("disarm refused: airborne")

            # Failsafe 2: Low battery while airborne in HOVER/EXPLORE -> auto LAND
            if (self.state in (State.HOVER, State.EXPLORE, State.DIVERT_TO_PERSON, State.YAW_360, State.NAV_LAND)
                    and tlm.armed and tlm.rel_alt >= 1.5
                    and 0 <= tlm.battery_remaining <= self.cfg.min_battery_pct):
                print(f"[fsm] FAILSAFE: Low battery ({tlm.battery_remaining}%) -> commanding LAND")
                self.mav.land()
                self._set_state(State.LAND)
                self._emit_status(f"low batt {tlm.battery_remaining}% -> LAND")

            self._tick(tlm)
            self._emit_status()
            time.sleep(0.1)  # 10 Hz

    def _tick(self, tlm: Telemetry) -> None:
        if self.state == State.IDLE:
            if self._consume_arm():
                if tlm.rel_alt >= 1.5:
                    self._emit_status("arm test refused: airborne")
                else:
                    print("[fsm] bench ARM test (no flight) -> sending arm")
                    self.mav.arm()
                    self._emit_status("arm test sent")
                return

            req_takeoff, to_alt = self._consume_takeoff()
            if req_takeoff:
                if to_alt <= 0 or to_alt > self.cfg.max_alt_m:
                    self._emit_status(f"takeoff alt {to_alt:.0f}m invalid")
                    return
                if tlm.armed and tlm.rel_alt >= 2.0:
                    print("[fsm] TAKEOFF requested while already airborne -> ensuring GUIDED -> HOVER")
                    if not self._in_guided(tlm):
                        self.mav.set_mode("GUIDED")
                    self._set_state(State.HOVER)
                else:
                    self._active_takeoff_alt = to_alt
                    self._next_after_takeoff = State.HOVER
                    self._prearm_phase = "WAIT_GPS"
                    self._set_state(State.PREARM)
            elif self.mission:
                req_start, start_alt, is_person_test = self._consume_start()
                if req_start:
                    err = self._validate_mission(tlm)
                    if err:
                        print(f"[fsm] Mission rejected: {err}")
                        self._emit_status(f"rejected: {err}")
                        return
                    self._person_test_mode = is_person_test
                    self._person_handled = False
                    self._person_target = None
                    self._person_stage = None
                    self._person_done_until = 0.0
                    if tlm.armed and tlm.rel_alt >= 2.0:
                        print("[fsm] START requested while already airborne -> ensuring GUIDED -> EXPLORE")
                        if not self._in_guided(tlm):
                            self.mav.set_mode("GUIDED")
                        self.wp_index = 0
                        self._dwell_until = 0.0
                        self._goto(self.mission[0])
                        self._set_state(State.EXPLORE)
                    else:
                        self._active_takeoff_alt = min(start_alt, self.cfg.max_alt_m) if start_alt > 0 else self.cfg.takeoff_alt_m
                        self._next_after_takeoff = State.EXPLORE
                        self._prearm_phase = "WAIT_GPS"
                        self._set_state(State.PREARM)

        elif self.state == State.PREARM:
            if self._prearm_phase == "WAIT_GPS":
                if tlm.fix_type < 3 or tlm.satellites < self.cfg.min_satellites \
                        or tlm.hdop > self.cfg.max_hdop:
                    self._emit_status(f"prearm wait fix={tlm.fix_type} sat={tlm.satellites}")
                    return
                if 0 <= tlm.battery_remaining <= self.cfg.min_battery_pct:
                    print(f"[fsm] prearm aborted: low battery {tlm.battery_remaining}%")
                    self._emit_status(f"prearm fail: batt {tlm.battery_remaining}%")
                    self._set_state(State.IDLE)
                    return
                print("[fsm] prearm GPS OK -> switching to GUIDED")
                self.mav.set_mode("GUIDED")
                self._prearm_phase = "WAIT_GUIDED"
                self._prearm_deadline = time.time() + 5.0
                return

            if self._prearm_phase == "WAIT_GUIDED":
                if self._in_guided(tlm):
                    if tlm.armed:
                        target_alt = getattr(self, "_active_takeoff_alt", self.cfg.takeoff_alt_m)
                        print(f"[fsm] GUIDED & already ARMED -> commanding takeoff ({target_alt:.1f}m)")
                        self.mav.takeoff(target_alt)
                        self._set_state(State.TAKEOFF)
                    else:
                        print("[fsm] GUIDED confirmed -> arming")
                        self.mav.arm()
                        self._prearm_phase = "WAIT_ARM"
                        self._prearm_deadline = time.time() + 5.0
                elif time.time() > self._prearm_deadline:
                    print("[fsm] prearm failed: GUIDED mode timeout")
                    self._emit_status("prearm fail: GUIDED timeout")
                    self._set_state(State.IDLE)
                return

            if self._prearm_phase == "WAIT_ARM":
                if tlm.armed:
                    target_alt = getattr(self, "_active_takeoff_alt", self.cfg.takeoff_alt_m)
                    print(f"[fsm] ARMED confirmed -> commanding takeoff ({target_alt:.1f}m)")
                    self.mav.takeoff(target_alt)
                    self._set_state(State.TAKEOFF)
                elif tlm.last_arm_ack_result not in (None, 0):
                    print(f"[fsm] prearm failed: arm rejected (result={tlm.last_arm_ack_result})")
                    self._emit_status(f"arm rejected ({tlm.last_arm_ack_result})")
                    self._set_state(State.IDLE)
                elif time.time() > self._prearm_deadline:
                    print("[fsm] prearm failed: arm timeout")
                    self._emit_status("prearm fail: arm timeout")
                    self._set_state(State.IDLE)
                return

        elif self.state == State.TAKEOFF:
            if not tlm.armed and (time.time() - self._state_entered_at) > 2.0:
                print("[fsm] disarmed during takeoff -> IDLE")
                self._set_state(State.IDLE)
                return

            if not self._in_guided(tlm):
                self._guided_lost_count += 1
                if self._guided_lost_count >= 8:
                    print(f"[fsm] left GUIDED during takeoff (mode={tlm.mode}) -> IDLE")
                    self._set_state(State.IDLE)
                    return
            else:
                self._guided_lost_count = 0

            target_alt = getattr(self, "_active_takeoff_alt", self.cfg.takeoff_alt_m)
            if (time.time() - self._state_entered_at) > 30.0 and tlm.rel_alt < 0.5 * target_alt:
                print("[fsm] takeoff timeout without climbing -> IDLE")
                self._emit_status("takeoff timeout")
                if tlm.rel_alt >= 1.5:
                    self.mav.land()
                    self._set_state(State.LAND)
                else:
                    self._set_state(State.IDLE)
                return

            if tlm.rel_alt >= 0.95 * target_alt:
                next_state = getattr(self, "_next_after_takeoff", State.HOVER)
                if next_state == State.EXPLORE and self.mission:
                    print(f"[fsm] reached takeoff alt {tlm.rel_alt:.1f} m -> EXPLORE ({len(self.mission)} waypoints)")
                    self.wp_index = 0
                    self._dwell_until = 0.0
                    self._goto(self.mission[0])
                    self._set_state(State.EXPLORE)
                else:
                    print(f"[fsm] reached takeoff alt {tlm.rel_alt:.1f} m -> HOVER (awaiting operator)")
                    self._set_state(State.HOVER)

        elif self.state == State.HOVER:
            if not tlm.armed:
                print("[fsm] disarmed during HOVER -> IDLE")
                self._set_state(State.IDLE)
                return
            if not self._in_guided(tlm):
                self._guided_lost_count += 1
                if self._guided_lost_count >= 8:
                    print(f"[fsm] left GUIDED during hover (mode={tlm.mode}) -> IDLE")
                    self._set_state(State.IDLE)
                    return
            else:
                self._guided_lost_count = 0

            self._emit_status("hovering in GUIDED")
            if self.mission:
                req_start, _, is_person_test = self._consume_start()
                if req_start:
                    err = self._validate_mission(tlm)
                    if err:
                        print(f"[fsm] Mission rejected: {err}")
                        self._emit_status(f"rejected: {err}")
                        return
                    self._person_test_mode = is_person_test
                    self._person_handled = False
                    self._person_target = None
                    self._person_stage = None
                    self._person_done_until = 0.0
                    print(f"[fsm] START requested from HOVER -> EXPLORE ({len(self.mission)} waypoints)")
                    self.wp_index = 0
                    self._dwell_until = 0.0
                    self._goto(self.mission[0])
                    self._set_state(State.EXPLORE)

        elif self.state == State.EXPLORE:
            if not tlm.armed:
                print("[fsm] disarmed during EXPLORE -> IDLE")
                self._set_state(State.IDLE)
                return
            if not self._in_guided(tlm):
                self._guided_lost_count += 1
                if self._guided_lost_count >= 8:
                    print(f"[fsm] left GUIDED during EXPLORE (mode={tlm.mode}) -> IDLE")
                    self._set_state(State.IDLE)
                    return
            else:
                self._guided_lost_count = 0

            last_idx = len(self.mission) - 1
            # With land_on_last_wp, EXPLORE covers waypoints 0..last-1 and the
            # final descent happens at the last waypoint in NAV_LAND. Otherwise
            # EXPLORE covers all waypoints and NAV_LAND re-targets the last one.
            explore_end = last_idx - 1 if self.cfg.land_on_last_wp else last_idx
            if self.wp_index > explore_end:
                print(f"[fsm] Exploration waypoints complete -> transitioning to NAV_LAND")
                self._set_state(State.NAV_LAND)
                self._dwell_until = 0.0
                land_wp = self.mission[-1]
                print(f"[fsm] Commanding landing point: lat={land_wp.lat}, lon={land_wp.lon}, alt={land_wp.alt}")
                self._goto(land_wp)
                return

            wp = self.mission[self.wp_index]

            if self._person_test_mode and not self._person_handled and self.vision.first_survivor:
                fs = self.vision.first_survivor
                cur_alt = wp.alt if wp.alt > 0 else self.cfg.takeoff_alt_m
                self._person_target = mc.Waypoint(float(fs["lat"]), float(fs["lon"]), cur_alt)
                self._person_stage = "nav"
                self._dwell_until = 0.0
                print(
                    f"[fsm] PERSON DETECTED (#{fs.get('id', '?')}) -> navigating to "
                    f"({self._person_target.lat:.6f}, {self._person_target.lon:.6f}) at alt={cur_alt:.1f}m"
                )
                self._goto(self._person_target)
                self._set_state(State.DIVERT_TO_PERSON)
                return

            self._goto(wp)
            d = self._dist_to(tlm, wp)
            wp_alt = wp.alt if wp.alt > 0 else self.cfg.takeoff_alt_m
            alt_ok = abs(tlm.rel_alt - wp_alt) <= max(2.0, self.cfg.accept_radius_m)
            if d > 2000.0:
                self._emit_status(f"wp{self.wp_index + 1}/{len(self.mission)} {d/1000:.1f}km away!")
            else:
                self._emit_status(f"wp{self.wp_index + 1}/{len(self.mission)} d={d:.1f}m")

            if d <= self.cfg.accept_radius_m and alt_ok:
                if self._dwell_until == 0.0:
                    if self.cfg.dwell_s > 0:
                        self._dwell_until = time.time() + self.cfg.dwell_s
                        print(f"[fsm] Arrived at WP {self.wp_index + 1}/{len(self.mission)} (d={d:.1f}m) -> dwelling {self.cfg.dwell_s:.1f}s")
                    else:
                        self._advance_waypoint()
                elif time.time() >= self._dwell_until:
                    self._dwell_until = 0.0
                    self._advance_waypoint()
            else:
                # If dwelling, allow hysteresis up to accept_radius * 1.5 so GPS jitter doesn't reset dwell
                if self._dwell_until > 0.0 and d > self.cfg.accept_radius_m * 1.5:
                    print(f"[fsm] Drifted from WP {self.wp_index + 1} (d={d:.1f}m) -> resetting dwell")
                    self._dwell_until = 0.0

        elif self.state == State.DIVERT_TO_PERSON:
            if not tlm.armed:
                print("[fsm] disarmed during DIVERT_TO_PERSON -> IDLE")
                self._set_state(State.IDLE)
                return
            if not self._in_guided(tlm):
                self._guided_lost_count += 1
                if self._guided_lost_count >= 8:
                    print(f"[fsm] left GUIDED during DIVERT_TO_PERSON (mode={tlm.mode}) -> IDLE")
                    self._set_state(State.IDLE)
                    return
            else:
                self._guided_lost_count = 0

            target = self._person_target
            if target is None:
                self._set_state(State.EXPLORE)
                return

            self._goto(target)
            d = self._dist_to(tlm, target)
            self._emit_status(f"person nav d={d:.1f}m")
            if d <= self.cfg.accept_radius_m:
                print(f"[fsm] Arrived at detected person (d={d:.1f}m) -> starting 360 deg yaw rotation")
                self._person_stage = "yaw"
                self._yaw_started_at = time.time()
                self.mav.goto_yaw_rate(target.lat, target.lon, target.alt, 45.0)
                self._set_state(State.YAW_360)

        elif self.state == State.YAW_360:
            if not tlm.armed:
                print("[fsm] disarmed during YAW_360 -> IDLE")
                self._set_state(State.IDLE)
                return
            if not self._in_guided(tlm):
                self._guided_lost_count += 1
                if self._guided_lost_count >= 8:
                    print(f"[fsm] left GUIDED during YAW_360 (mode={tlm.mode}) -> IDLE")
                    self._set_state(State.IDLE)
                    return
            else:
                self._guided_lost_count = 0

            target = self._person_target
            if target is None:
                self._set_state(State.EXPLORE)
                return

            self.mav.goto_yaw_rate(target.lat, target.lon, target.alt, 45.0)
            elapsed = time.time() - self._yaw_started_at
            self._emit_status(f"yaw 360 {min(360, int(elapsed * 45))}deg")
            if elapsed >= self._yaw_duration_s:
                print("[fsm] 360 deg yaw rotation complete -> resuming waypoints")
                self._person_handled = True
                self._person_stage = "done"
                self._person_done_until = time.time() + 3.5
                self._set_state(State.EXPLORE)
                if self.wp_index < len(self.mission):
                    self._goto(self.mission[self.wp_index])

        elif self.state == State.NAV_LAND:
            if not tlm.armed:
                print("[fsm] disarmed during NAV_LAND -> IDLE")
                self._set_state(State.IDLE)
                return
            if not self._in_guided(tlm):
                self._guided_lost_count += 1
                if self._guided_lost_count >= 8:
                    print(f"[fsm] left GUIDED during NAV_LAND (mode={tlm.mode}) -> IDLE")
                    self._set_state(State.IDLE)
                    return
            else:
                self._guided_lost_count = 0

            land_wp = self.mission[-1]
            self._goto(land_wp)
            d = self._dist_to(tlm, land_wp)
            self._emit_status(f"to-land d={d:.1f}m")
            if d <= self.cfg.accept_radius_m:
                print(f"[fsm] Arrived at landing point (d={d:.1f}m) -> commanding LAND")
                self.mav.land()
                self._set_state(State.LAND)

        elif self.state == State.LAND:
            self._emit_status("landing")
            if not tlm.armed:  # ArduPilot auto-disarms on touchdown
                print("[fsm] Disarmed after touchdown -> mission completed successfully, returning to IDLE")
                self.wp_index = 0
                self._set_state(State.IDLE)

"""
Native Desktop Mission-Control Simulator for NIDAR RescueSwarm
Includes:
- Interactive click-to-place survivors with exact pixel-to-meter mapping
- Adjustable Deduplication / Clustering Radius ([+] / [-] buttons and hotkeys) with visual cluster circles
- Full Survivor Target Registry table showing estimated Lat/Lon, True Lat/Lon, Error in meters, and Status
- Real-time 2D Tactical Map and 3D FPV Drone Camera Viewport (YOLO11 bounding boxes and HUD)
"""

import sys
import os
import math
import time
from typing import List, Dict, Optional, Tuple
import numpy as np
import cv2

# Add project root to sys.path
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from src.core.types import Telemetry, BoundingBox, Detection
from src.geometry.camera import CameraModel
from src.geometry.raycast import (
    RayCastEngine,
    metric_offsets_to_latlon,
    latlon_to_metric_offsets,
)
from src.telemetry.synthetic import SyntheticFlightSimulator
from src.tracking.tracker import MultiObjectTracker
from src.geotagging.dedup_table import GlobalSurvivorTable, distance_between_latlon_m


class DesktopSimulator:
    def __init__(self):
        self.origin_lat = 17.385044
        self.origin_lon = 78.486671
        self.altitude_m = 25.0
        self.camera_tilt_deg = -45.0
        self.flight_speed_mps = 6.0
        self.dedup_radius_m = 16.0
        self.min_track_frames = 5
        self.is_running = False

        # Survivors on ground: list of dicts
        self.survivors: List[Dict] = []
        self._init_default_survivors()

        # Camera Model: 1080p full resolution for sub-pixel raycast precision
        self.camera = CameraModel(width=1920, height=1080, hfov_deg=120.0)
        self.engine = RayCastEngine(
            camera=self.camera,
            mount_pitch_deg=self.camera_tilt_deg,
            max_usable_range_m=65.0,
            min_grazing_angle_deg=12.0,
        )

        # Multi-Object Tracker & Deduplication Registry
        self.tracker = MultiObjectTracker(iou_threshold=0.2, min_hits_to_confirm=self.min_track_frames)
        self.survivor_table = GlobalSurvivorTable(
            dedup_radius_m=self.dedup_radius_m,
            min_detections_to_confirm=self.min_track_frames,
            alpha_ema=0.25,
        )

        # Flight Trajectory
        self._init_trajectory()

        # Overall UI Layout
        self.win_w = 1580
        self.win_h = 860

        # Tactical Map Bounds
        self.map_x0 = 30
        self.map_y0 = 60
        self.map_sz = 640
        self.map_scale = self.map_sz / 300.0  # Pixels per meter

        # Clickable button bounding boxes (x1, y1, x2, y2, action_name, label)
        self.buttons = [
            (30, 720, 150, 760, "toggle_run", "START / PAUSE"),
            (160, 720, 260, 760, "reset", "RESET"),
            (270, 720, 370, 760, "clear", "CLEAR"),
            (380, 720, 480, 760, "tilt", "TILT"),
            (490, 720, 535, 760, "dedup_dec", "- 1m"),
            (625, 720, 670, 760, "dedup_inc", "+ 1m"),
        ]

    def _init_default_survivors(self):
        default_pts = [(50, 50), (210, 90), (120, 160), (260, 200), (70, 240), (170, 270)]
        self.survivors = []
        for i, (n, e) in enumerate(default_pts):
            lat, lon = metric_offsets_to_latlon(self.origin_lat, self.origin_lon, float(n), float(e))
            self.survivors.append({
                "id": i + 1,
                "north_m": float(n),
                "east_m": float(e),
                "lat": lat,
                "lon": lon,
            })

    def _init_trajectory(self):
        self.sim_flight = SyntheticFlightSimulator(
            origin_lat=self.origin_lat,
            origin_lon=self.origin_lon,
            altitude_agl_m=self.altitude_m,
            flight_speed_mps=self.flight_speed_mps,
            swath_spacing_m=35.0,
            area_width_m=300.0,
            area_length_m=300.0,
            fps=15.0,
        )
        self.telemetry = self.sim_flight.get_all_telemetry()
        self.step_idx = 0

    def add_survivor_exact(self, north_m: float, east_m: float):
        """Adds a survivor at exact ground coordinates with zero offset error."""
        lat, lon = metric_offsets_to_latlon(self.origin_lat, self.origin_lon, north_m, east_m)
        self.survivors.append({
            "id": len(self.survivors) + 1,
            "north_m": north_m,
            "east_m": east_m,
            "lat": lat,
            "lon": lon,
        })

    def reset(self):
        self.is_running = False
        self.step_idx = 0
        self.tracker = MultiObjectTracker(iou_threshold=0.2, min_hits_to_confirm=self.min_track_frames)
        self.survivor_table = GlobalSurvivorTable(
            dedup_radius_m=self.dedup_radius_m,
            min_detections_to_confirm=self.min_track_frames,
            alpha_ema=0.25,
        )

    def change_dedup_radius(self, delta: float):
        self.dedup_radius_m = max(5.0, min(35.0, self.dedup_radius_m + delta))
        self.survivor_table.dedup_radius_m = self.dedup_radius_m

    def mouse_callback(self, event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            # 1. Check Button Clicks
            for (bx1, by1, bx2, by2, action, label) in self.buttons:
                if bx1 <= x <= bx2 and by1 <= y <= by2:
                    if action == "toggle_run":
                        self.is_running = not self.is_running
                    elif action == "reset":
                        self.reset()
                    elif action == "clear":
                        self.survivors = []
                        self.reset()
                    elif action == "tilt":
                        tilt_opts = [-30.0, -45.0, -60.0]
                        cur = tilt_opts.index(self.camera_tilt_deg) if self.camera_tilt_deg in tilt_opts else 1
                        self.camera_tilt_deg = tilt_opts[(cur + 1) % len(tilt_opts)]
                        self.engine.mount_pitch_deg = self.camera_tilt_deg
                    elif action == "dedup_dec":
                        self.change_dedup_radius(-1.0)
                    elif action == "dedup_inc":
                        self.change_dedup_radius(+1.0)
                    return

            # 2. Check Map Click: Exact mathematical inverse of the 2D drawing projection
            if self.map_x0 <= x <= self.map_x0 + self.map_sz and self.map_y0 <= y <= self.map_y0 + self.map_sz:
                east_m = (x - self.map_x0) / self.map_scale
                north_m = (self.map_y0 + self.map_sz - y) / self.map_scale
                if 0 <= east_m <= 300 and 0 <= north_m <= 300:
                    self.add_survivor_exact(north_m, east_m)

    def run(self):
        window_name = "NIDAR RescueSwarm - Scout Drone Mission Control"
        cv2.namedWindow(window_name, cv2.WINDOW_AUTOSIZE)
        cv2.setMouseCallback(window_name, self.mouse_callback)

        print("\n" + "=" * 80)
        print(" NIDAR SCOUT DRONE MISSION CONTROL (Desktop OpenCV Interface)")
        print(" Controls:")
        print("   [Space] : Start / Pause Mission")
        print("   [+] / [-] or Click Buttons : Increase / Decrease Deduplication Radius")
        print("   [T]     : Cycle Camera Tilt Angle (-30°, -45°, -60°)")
        print("   [R]     : Reset Flight")
        print("   [C]     : Clear All Humans")
        print("   [Click] : Click anywhere on the left map to drop a human")
        print("   [Q]     : Quit")
        print("=" * 80 + "\n")

        while True:
            # Advance simulation if running
            if self.is_running and self.step_idx < len(self.telemetry) - 1:
                self.step_idx += 1

            telem = self.telemetry[self.step_idx]

            # 1. Detection and Tracking
            # Turn Guard: During sharp high-bank turns at the end of survey lanes,
            # rapid angular rate causes image smearing and cross-heading phantom tracks.
            is_turning = abs(telem.roll_deg) > 2.5

            detections: List[Detection] = []
            fpv_detections: List[Tuple] = []

            if not is_turning:
                for s in self.survivors:
                    pixel = self.engine.ground_point_to_pixel(
                        s["lat"], s["lon"], telem, custom_mount_pitch_deg=self.camera_tilt_deg
                    )
                    if pixel is not None:
                        u, v = pixel
                        if 0 <= u < self.camera.width and 0 <= v < self.camera.height:
                            slant_range = math.sqrt(telem.altitude_agl**2 + max(5.0, abs(u - self.camera.cx)*0.015)**2)
                            px_h = max(18.0, min(140.0, (1.7 * self.camera.fy) / max(10.0, slant_range * 0.5)))
                            px_w = px_h * 0.38
                            bbox = BoundingBox(
                                xmin=u - px_w/2.0, ymin=v - px_h, xmax=u + px_w/2.0, ymax=v,
                                confidence=0.89,
                            )
                            detections.append(Detection(bbox=bbox, frame_idx=self.step_idx, timestamp=telem.timestamp))
                            fpv_detections.append((u, v, px_w, px_h, s["id"]))
            else:
                # Clear active 2D pixel tracks during 90-degree turns to avoid phantom rotation artifacts
                self.tracker.active_tracks.clear()

            # Update Tracker & Geotagging
            active_tracks = self.tracker.update(detections, self.step_idx)
            for track in active_tracks:
                geotag = self.engine.pixel_to_geotag(
                    track.smooth_u, track.smooth_v, telem, custom_mount_pitch_deg=self.camera_tilt_deg
                )
                if geotag:
                    self.survivor_table.process_geotag(
                        geotag, telem.timestamp, track.track_id, track.total_frames
                    )

            # 2. Main Canvas Assembly
            canvas = np.zeros((self.win_h, self.win_w, 3), dtype=np.uint8)
            canvas[:] = (18, 24, 34)  # Professional dark background

            # =========================================================
            # LEFT PANEL: TACTICAL 2D MAP (300m x 300m)
            # =========================================================
            cv2.rectangle(canvas, (self.map_x0, self.map_y0), (self.map_x0 + self.map_sz, self.map_y0 + self.map_sz), (30, 40, 54), -1)
            cv2.rectangle(canvas, (self.map_x0, self.map_y0), (self.map_x0 + self.map_sz, self.map_y0 + self.map_sz), (70, 90, 120), 2)

            # Grid lines (50m intervals)
            for g in range(0, 350, 50):
                gx = int(self.map_x0 + g * self.map_scale)
                gy = int(self.map_y0 + self.map_sz - g * self.map_scale)
                cv2.line(canvas, (gx, self.map_y0), (gx, self.map_y0 + self.map_sz), (40, 52, 70), 1)
                cv2.line(canvas, (self.map_x0, gy), (self.map_x0 + self.map_sz, gy), (40, 52, 70), 1)
                if g <= 300:
                    cv2.putText(canvas, f"{g}m", (gx - 10, self.map_y0 + self.map_sz + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (120, 140, 160), 1)
                    cv2.putText(canvas, f"{g}m", (self.map_x0 - 28, gy + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (120, 140, 160), 1)

            # Draw Lawnmower Survey Trajectory
            path_pts = []
            for t in self.telemetry[:self.step_idx + 1:6]:
                dn, de = latlon_to_metric_offsets(self.origin_lat, self.origin_lon, t.latitude, t.longitude)
                px = int(self.map_x0 + de * self.map_scale)
                py = int(self.map_y0 + self.map_sz - dn * self.map_scale)
                path_pts.append((px, py))
            if len(path_pts) > 1:
                cv2.polylines(canvas, [np.array(path_pts)], False, (85, 95, 110), 1)

            # Draw Ground Truth Survivors (Blue) with Clustering Radius Circle
            dedup_px = int(self.dedup_radius_m * self.map_scale)
            for s in self.survivors:
                sx = int(self.map_x0 + s["east_m"] * self.map_scale)
                sy = int(self.map_y0 + self.map_sz - s["north_m"] * self.map_scale)

                # Deduplication cluster radius circle (faint)
                cv2.circle(canvas, (sx, sy), dedup_px, (50, 70, 95), 1)

                # Ground Truth Marker
                cv2.circle(canvas, (sx, sy), 8, (240, 140, 30), -1)
                cv2.circle(canvas, (sx, sy), 10, (255, 210, 50), 2)
                cv2.putText(canvas, f"GT-{s['id']}", (sx + 12, sy + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 210, 50), 1)

            # Draw Confirmed Survivors (Red/Green crosshair)
            confirmed = self.survivor_table.get_confirmed_survivors()
            for c in confirmed:
                dn, de = latlon_to_metric_offsets(self.origin_lat, self.origin_lon, c.latitude, c.longitude)
                cx = int(self.map_x0 + de * self.map_scale)
                cy = int(self.map_y0 + self.map_sz - dn * self.map_scale)
                cv2.drawMarker(canvas, (cx, cy), (40, 40, 240), cv2.MARKER_TILTED_CROSS, 16, 2)
                cv2.putText(canvas, f"EST #{c.survivor_id}", (cx + 8, cy - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (80, 80, 255), 1)

            # Draw Drone Position & Heading
            drone_n, drone_e = latlon_to_metric_offsets(self.origin_lat, self.origin_lon, telem.latitude, telem.longitude)
            dx = int(self.map_x0 + drone_e * self.map_scale)
            dy = int(self.map_y0 + self.map_sz - drone_n * self.map_scale)

            # Camera Frustum on Ground (Yellow/Cyan polygon)
            corners = [(0, self.camera.height - 1), (self.camera.width - 1, self.camera.height - 1), (self.camera.width - 1, 0), (0, 0)]
            frustum_poly = []
            for u, v in corners:
                gt = self.engine.pixel_to_geotag(u, v, telem, custom_mount_pitch_deg=self.camera_tilt_deg)
                if gt:
                    fx = int(self.map_x0 + gt.east_offset_m * self.map_scale)
                    fy = int(self.map_y0 + self.map_sz - gt.north_offset_m * self.map_scale)
                    frustum_poly.append((fx, fy))
            if len(frustum_poly) == 4:
                overlay = canvas.copy()
                cv2.fillPoly(overlay, [np.array(frustum_poly)], (240, 180, 50))
                cv2.addWeighted(overlay, 0.22, canvas, 0.78, 0, canvas)
                cv2.polylines(canvas, [np.array(frustum_poly)], True, (240, 180, 50), 1)

            # Drone Icon & Heading Vector
            cv2.circle(canvas, (dx, dy), 10, (250, 200, 40), -1)
            yaw_rad = math.radians(telem.yaw_deg)
            hx = int(dx + 26 * math.sin(yaw_rad))
            hy = int(dy - 26 * math.cos(yaw_rad))
            cv2.arrowedLine(canvas, (dx, dy), (hx, hy), (50, 240, 240), 2, tipLength=0.35)

            # Map Headers
            cv2.putText(canvas, "TACTICAL 2D SURVEY MAP (10 Hectares: 300m x 300m)", (self.map_x0, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (230, 230, 230), 2)
            cv2.putText(canvas, "* Click on the map to place human survivors", (self.map_x0 + 340, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (100, 210, 255), 1)

            # =========================================================
            # LEFT CONTROLS BAR (Under Map)
            # =========================================================
            for (bx1, by1, bx2, by2, action, label) in self.buttons:
                col = (40, 120, 200) if action == "toggle_run" and not self.is_running else (
                    (50, 50, 200) if action == "toggle_run" else (50, 65, 85)
                )
                txt = "PAUSE" if action == "toggle_run" and self.is_running else label
                cv2.rectangle(canvas, (bx1, by1), (bx2, by2), col, -1)
                cv2.rectangle(canvas, (bx1, by1), (bx2, by2), (90, 115, 145), 1)
                cv2.putText(canvas, txt, (bx1 + 8, by1 + 25), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1)

            # Dedup Radius Value Box between [-] and [+]
            cv2.rectangle(canvas, (540, 720, 620, 760), (30, 40, 55), -1)
            cv2.rectangle(canvas, (540, 720, 620, 760), (70, 90, 120), 1)
            cv2.putText(canvas, f"R: {self.dedup_radius_m:.0f}m", (548, 745), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (50, 220, 255), 2)

            # Instructions footer under buttons
            cv2.putText(canvas, f"Tilt: {self.camera_tilt_deg:.0f}' | Alt: {self.altitude_m:.0f}m | Dedup Radius: {self.dedup_radius_m:.1f}m (Keys: [+] / [-])",
                        (self.map_x0, 790), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (180, 195, 215), 1)
            cv2.putText(canvas, "Hotkeys: [Space] Start/Pause | [R] Reset | [C] Clear | [T] Tilt Angle | [Q] Quit",
                        (self.map_x0, 815), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (140, 155, 175), 1)

            # =========================================================
            # RIGHT TOP: SCOUT FPV CAMERA VIEWPORT (YOLO11n ONBOARD)
            # =========================================================
            fpv_x0, fpv_y0, fpv_w, fpv_h = 710, 50, 840, 390
            fpv = np.zeros((fpv_h, fpv_w, 3), dtype=np.uint8)
            fpv[:] = (22, 32, 46)

            # Perspective terrain grid
            for gx in range(0, fpv_w, 70):
                cv2.line(fpv, (gx, int(fpv_h * 0.35)), (int((gx - fpv_w/2)*1.9 + fpv_w/2), fpv_h), (35, 50, 70), 1)

            # Render Visible Humans in FPV
            scale_x = fpv_w / self.camera.width
            scale_y = fpv_h / self.camera.height
            for (u, v, pw, ph, gtid) in fpv_detections:
                fu = int(u * scale_x)
                fv = int(v * scale_y)
                fpw = max(12, int(pw * scale_x))
                fph = max(18, int(ph * scale_y))

                # Human Stick Figure
                cv2.circle(fpv, (fu, fv - int(fph * 0.85)), max(3, int(fph * 0.12)), (0, 210, 255), -1)
                cv2.line(fpv, (fu, fv - int(fph * 0.73)), (fu, fv - int(fph * 0.35)), (0, 210, 255), 2)
                cv2.line(fpv, (fu - int(fpw * 0.4), fv - int(fph * 0.55)), (fu + int(fpw * 0.4), fv - int(fph * 0.55)), (0, 210, 255), 2)
                cv2.line(fpv, (fu, fv - int(fph * 0.35)), (fu - int(fpw * 0.3), fv), (0, 210, 255), 2)
                cv2.line(fpv, (fu, fv - int(fph * 0.35)), (fu + int(fpw * 0.3), fv), (0, 210, 255), 2)

                # YOLO Bounding Box & Foot Contact Point
                cv2.rectangle(fpv, (fu - fpw//2, fv - fph), (fu + fpw//2, fv), (50, 220, 50), 2)
                cv2.circle(fpv, (fu, fv), 4, (0, 0, 255), -1)
                cv2.rectangle(fpv, (fu - fpw//2, fv - fph - 18), (fu + fpw//2 + 35, fv - fph), (50, 220, 50), -1)
                cv2.putText(fpv, "person 0.89", (fu - fpw//2 + 2, fv - fph - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 0, 0), 1)

            # FPV HUD Overlay
            cv2.rectangle(fpv, (0, 0), (fpv_w, 28), (14, 20, 28), -1)
            cv2.putText(fpv, f"ALT: {telem.altitude_agl:.1f}m AGL | SPD: {telem.ground_speed:.1f}m/s | YAW: {telem.yaw_deg:.0f}' | CAM TILT: {self.camera_tilt_deg:.0f}'",
                        (12, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (50, 240, 50), 1)
            cv2.putText(fpv, f"TARGETS IN VIEW: {len(fpv_detections)}", (fpv_w - 185, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (50, 240, 240), 1)

            # Center Crosshair
            cx, cy = fpv_w // 2, fpv_h // 2
            cv2.line(fpv, (cx - 15, cy), (cx + 15, cy), (180, 180, 180), 1)
            cv2.line(fpv, (cx, cy - 15), (cx, cy + 15), (180, 180, 180), 1)

            canvas[fpv_y0:fpv_y0 + fpv_h, fpv_x0:fpv_x0 + fpv_w] = fpv
            cv2.rectangle(canvas, (fpv_x0, fpv_y0), (fpv_x0 + fpv_w, fpv_y0 + fpv_h), (70, 90, 120), 2)
            cv2.putText(canvas, "SCOUT ONBOARD FPV CAMERA (YOLO11n DETECTOR)", (fpv_x0, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (230, 230, 230), 2)

            # =========================================================
            # RIGHT BOTTOM: SURVIVOR TARGET REGISTRY & TELEMETRY TABLE
            # =========================================================
            tab_x0, tab_y0, tab_w, tab_h = 710, 460, 840, 375
            cv2.rectangle(canvas, (tab_x0, tab_y0), (tab_x0 + tab_w, tab_y0 + tab_h), (22, 28, 38), -1)
            cv2.rectangle(canvas, (tab_x0, tab_y0), (tab_x0 + tab_w, tab_y0 + tab_h), (70, 90, 120), 2)

            # Table Header
            cv2.rectangle(canvas, (tab_x0, tab_y0), (tab_x0 + tab_w, tab_y0 + 36), (32, 42, 58), -1)
            cv2.putText(canvas, "SURVIVOR TARGET REGISTRY & GEOTAG TELEMETRY (GLOBAL DEDUPLICATION TABLE)", (tab_x0 + 15, tab_y0 + 24), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 215, 60), 2)

            # Column Headers
            headers = [
                ("ID", tab_x0 + 15),
                ("ESTIMATED LAT / LON", tab_x0 + 75),
                ("GROUND TRUTH (GT)", tab_x0 + 345),
                ("ERROR", tab_x0 + 535),
                ("DETECTIONS", tab_x0 + 625),
                ("STATUS", tab_x0 + 740),
            ]
            col_y = tab_y0 + 60
            cv2.rectangle(canvas, (tab_x0 + 5, col_y - 18), (tab_x0 + tab_w - 5, col_y + 8), (28, 36, 50), -1)
            for title, hx in headers:
                cv2.putText(canvas, title, (hx, col_y), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (150, 175, 205), 1)

            # Render Table Rows
            row_y = col_y + 28
            errors_list = []
            matched_gt_ids = set()

            if not confirmed:
                cv2.putText(canvas, "No survivors confirmed yet. Click 'START / PAUSE' or [Space] to begin scout scan.",
                            (tab_x0 + 140, row_y + 40), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (110, 130, 155), 1)
            else:
                for idx, c in enumerate(confirmed[:8]):  # Show up to 8 confirmed in table
                    # Find closest ground truth
                    best_gt = None
                    min_d = float('inf')
                    for gt in self.survivors:
                        d = distance_between_latlon_m(c.latitude, c.longitude, gt["lat"], gt["lon"])
                        if d < min_d:
                            min_d = d
                            best_gt = gt

                    err_str = f"{min_d:.2f} m" if min_d < 35.0 else "N/A"
                    if min_d < 35.0:
                        errors_list.append(min_d)
                        if best_gt:
                            matched_gt_ids.add(best_gt["id"])

                    # Alternating row background
                    bg_col = (25, 33, 46) if idx % 2 == 0 else (20, 27, 38)
                    cv2.rectangle(canvas, (tab_x0 + 5, row_y - 16), (tab_x0 + tab_w - 5, row_y + 8), bg_col, -1)

                    # ID
                    cv2.putText(canvas, f"#{c.survivor_id}", (headers[0][1], row_y), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1)
                    # Estimated Lat/Lon
                    cv2.putText(canvas, f"{c.latitude:.6f}, {c.longitude:.6f}", (headers[1][1], row_y), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (100, 220, 255), 1)
                    # Ground Truth
                    if best_gt:
                        cv2.putText(canvas, f"GT-{best_gt['id']} ({best_gt['lat']:.6f}, {best_gt['lon']:.6f})", (headers[2][1], row_y), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (200, 200, 200), 1)
                    else:
                        cv2.putText(canvas, "None (False Positive)", (headers[2][1], row_y), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (120, 120, 120), 1)

                    # Error (color-coded)
                    err_col = (50, 230, 50) if min_d < 5.0 else ((50, 220, 240) if min_d < 10.0 else (50, 70, 240))
                    cv2.putText(canvas, err_str, (headers[3][1], row_y), cv2.FONT_HERSHEY_SIMPLEX, 0.42, err_col, 2)
                    # Detections
                    cv2.putText(canvas, f"{c.detection_count} frames", (headers[4][1], row_y), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (200, 200, 200), 1)
                    # Status Badge
                    cv2.putText(canvas, "CONFIRMED", (headers[5][1], row_y), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (50, 240, 50), 1)

                    row_y += 26

            # Bottom KPI Summary Bar
            cv2.line(canvas, (tab_x0 + 10, tab_y0 + tab_h - 45), (tab_x0 + tab_w - 10, tab_y0 + tab_h - 45), (55, 70, 95), 1)
            mean_err = np.mean(errors_list) if errors_list else 0.0
            duplicates = max(0, len(confirmed) - len(matched_gt_ids))
            recall = (len(matched_gt_ids) / max(1, len(self.survivors))) * 100.0

            kpi_text = f"SURVIVORS (GT): {len(self.survivors)}  |  CONFIRMED: {len(confirmed)}  |  RECALL: {recall:.1f}%  |  DUPLICATES: {duplicates}  |  MEAN ERROR: {mean_err:.2f}m"
            cv2.putText(canvas, kpi_text, (tab_x0 + 15, tab_y0 + tab_h - 18), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (255, 215, 60), 2)

            cv2.imshow(window_name, canvas)
            key = cv2.waitKey(20) & 0xFF
            if key == ord('q') or key == 27:
                break
            elif key == ord(' '):
                self.is_running = not self.is_running
            elif key == ord('r'):
                self.reset()
            elif key == ord('c'):
                self.survivors = []
                self.reset()
            elif key == ord('t'):
                tilt_opts = [-30.0, -45.0, -60.0]
                cur = tilt_opts.index(self.camera_tilt_deg) if self.camera_tilt_deg in tilt_opts else 1
                self.camera_tilt_deg = tilt_opts[(cur + 1) % len(tilt_opts)]
                self.engine.mount_pitch_deg = self.camera_tilt_deg
            elif key == ord('+') or key == ord('='):
                self.change_dedup_radius(+1.0)
            elif key == ord('-') or key == ord('_'):
                self.change_dedup_radius(-1.0)

        cv2.destroyAllWindows()


if __name__ == "__main__":
    sim = DesktopSimulator()
    sim.run()

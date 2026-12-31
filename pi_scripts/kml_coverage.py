#!/usr/bin/env python3
"""KML Polygon / N-Point Region Coverage (Lawnmower) Path Generator.

Parses a KML file containing >=3 boundary vertices (either a <Polygon> ring or
<Placemark><Point> entries), preserves or repairs perimeter vertex ordering into
a non-self-intersecting closed polygon in local North/East meters, and
generates a back-and-forth (boustrophedon) sweep path covering the entire
enclosed region — including convex and concave N-point boundaries.

Reads camera/geotagging settings from geotag_vid_detection/config/scout_config.yaml
by default so sweep planning and vision raycasting share a single source of truth.
For oblique forward-looking cameras (e.g. -45 deg tilt), computes the exact
grazing-angle- and range-clipped ground footprint trapezoid, chooses balanced
(or conservative) strip spacing that guarantees minimum frames-in-view, and keeps
every generated waypoint strictly inside the KML boundary (with optional inside
end-cap passes to close forward-offset edge pockets).

Can also be run standalone from the CLI to export an ordered waypoint .kml
file for visual inspection in Google Earth / Mission Planner or direct flight
with scout_sweep.py.
"""

from __future__ import annotations

import argparse
import math
import os
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple


EARTH_RADIUS_M = 6371000.0
GEO_DIR = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    "geotag_vid_detection",
)
# Used only if scout_config.yaml cannot be read.
FALLBACK_HFOV_DEG = 54.95
FALLBACK_TILT_DEG = -45.0
FALLBACK_MIN_GRAZING_DEG = 25.0
FALLBACK_MAX_RANGE_M = 75.0
FALLBACK_WIDTH_PX = 1280
FALLBACK_HEIGHT_PX = 720
FALLBACK_ALT_M = 10.0
FALLBACK_SPEED_MPS = 3.0
FALLBACK_FPS = 6.0
FALLBACK_MIN_DET = 3


@dataclass
class CameraSettings:
    """Camera, geotagging, and flight defaults shared with pi_scout_runner.py."""

    width: int = FALLBACK_WIDTH_PX
    height: int = FALLBACK_HEIGHT_PX
    hfov_deg: float = FALLBACK_HFOV_DEG
    mount_pitch_deg: float = FALLBACK_TILT_DEG
    mount_roll_deg: float = 0.0
    mount_yaw_deg: float = 0.0
    min_grazing_angle_deg: float = FALLBACK_MIN_GRAZING_DEG
    max_usable_range_m: float = FALLBACK_MAX_RANGE_M
    default_alt_m: float = FALLBACK_ALT_M
    default_speed_mps: float = FALLBACK_SPEED_MPS
    target_fps: float = FALLBACK_FPS
    min_detections_to_confirm: int = FALLBACK_MIN_DET
    center_circle_ratio: float = 0.35
    center_only: bool = False
    calibration_file: Optional[str] = None
    calibration_fx: Optional[float] = None
    calibration_fy: Optional[float] = None
    calibration_cx: Optional[float] = None
    calibration_cy: Optional[float] = None
    source: str = "fallback"


@dataclass
class GroundFootprint:
    """Clipped ground footprint trapezoid projected at level drone attitude."""

    alt_m: float
    hfov_deg: float
    vfov_deg: float
    mount_pitch_deg: float
    min_grazing_angle_deg: float
    max_usable_range_m: float
    center_circle_ratio: float
    d_near_m: float
    d_mid_m: float
    d_far_m: float
    width_near_m: float
    width_mid_m: float
    width_far_m: float
    depth_m: float
    is_nadir: bool
    # Sorted list of (forward_dist_m, half_width_m) samples for exact lateral queries
    profile: List[Tuple[float, float]] = field(default_factory=list)

    def along_track_view_m(self, lateral_offset_m: float) -> float:
        """Estimate continuous along-track distance where |y| <= lateral_offset_m is inside."""
        y = abs(float(lateral_offset_m))
        if not self.profile:
            return self.depth_m if y <= 0.5 * self.width_mid_m else 0.0
        inside_ds = [d for d, hw in self.profile if hw >= y - 1e-6]
        if len(inside_ds) < 2:
            return 0.0
        return max(inside_ds) - min(inside_ds)


@dataclass
class CoveragePlan:
    boundary_latlon: List[Tuple[float, float]]
    waypoints_latlon: List[Tuple[float, float]]
    area_m2: float
    sweep_angle_deg: float
    spacing_m: float
    total_distance_m: float
    strip_count: int = 0
    end_cap_count: int = 0
    all_waypoints_inside: bool = True
    spacing_mode: str = "balanced"
    min_frames_in_view: float = 0.0
    footprint: Optional[GroundFootprint] = None
    camera_settings: Optional[CameraSettings] = None


def _meters_per_deg(lat_deg: float) -> Tuple[float, float]:
    lat_rad = math.radians(lat_deg)
    m_per_deg_lat = (
        111132.92 - 559.82 * math.cos(2 * lat_rad) + 1.175 * math.cos(4 * lat_rad)
    )
    m_per_deg_lon = 111412.84 * math.cos(lat_rad) - 93.5 * math.cos(3 * lat_rad)
    return m_per_deg_lat, max(1.0, m_per_deg_lon)


def _parse_coord_text(text: str) -> List[Tuple[float, float]]:
    pts: List[Tuple[float, float]] = []
    for token in (text or "").strip().split():
        parts = token.split(",")
        if len(parts) < 2:
            continue
        try:
            lon = float(parts[0])
            lat = float(parts[1])
        except ValueError:
            continue
        if not (math.isfinite(lat) and math.isfinite(lon)):
            continue
        if not any(abs(lat - p[0]) < 1e-8 and abs(lon - p[1]) < 1e-8 for p in pts):
            pts.append((lat, lon))
    return pts


def parse_kml_boundary_with_kind(
    kml_path: str,
) -> Tuple[List[Tuple[float, float]], bool]:
    """Extract boundary vertices and whether they came from an ordered <Polygon>.

    Returns:
        (vertices_latlon, is_ordered_polygon)
    """
    tree = ET.parse(kml_path)
    root = tree.getroot()

    # 1. Prefer an explicit <Polygon> boundary (preserves concave/N-gon perimeter order)
    for elem in root.iter():
        if elem.tag.split("}")[-1] == "Polygon":
            for child in elem.iter():
                if child.tag.split("}")[-1] == "coordinates" and (child.text or "").strip():
                    pts = _parse_coord_text(child.text or "")
                    if len(pts) >= 3:
                        return pts, True

    # 2. Fall back to <Point> placemarks (e.g., 4+ boundary pins dropped in Google Earth)
    point_pts: List[Tuple[float, float]] = []
    for elem in root.iter():
        if elem.tag.split("}")[-1] == "Point":
            for child in elem.iter():
                if child.tag.split("}")[-1] == "coordinates" and (child.text or "").strip():
                    for lat, lon in _parse_coord_text(child.text or ""):
                        if not any(
                            abs(lat - p[0]) < 1e-8 and abs(lon - p[1]) < 1e-8
                            for p in point_pts
                        ):
                            point_pts.append((lat, lon))
    if len(point_pts) >= 3:
        return point_pts, False

    # 3. Last resort: collect all <coordinates>
    all_pts: List[Tuple[float, float]] = []
    for elem in root.iter():
        if elem.tag.split("}")[-1] != "coordinates":
            continue
        for lat, lon in _parse_coord_text(elem.text or ""):
            if not any(
                abs(lat - p[0]) < 1e-8 and abs(lon - p[1]) < 1e-8 for p in all_pts
            ):
                all_pts.append((lat, lon))
    return all_pts, False


def parse_kml_boundary(kml_path: str) -> List[Tuple[float, float]]:
    """Extract unique (lat, lon) boundary vertices from a KML file.

    Supports both:
      - <Polygon>...<coordinates>lon,lat[,alt] ...</coordinates>
      - Separate <Placemark><Point><coordinates>lon,lat[,alt]</coordinates>
    """
    pts, _ = parse_kml_boundary_with_kind(kml_path)
    return pts


def order_polygon_ccw(points_xy: List[Tuple[float, float]]) -> List[Tuple[float, float]]:
    """Order polygon vertices counter-clockwise around their centroid."""
    if len(points_xy) <= 2:
        return list(points_xy)
    cx = sum(p[0] for p in points_xy) / len(points_xy)
    cy = sum(p[1] for p in points_xy) / len(points_xy)
    return sorted(points_xy, key=lambda p: math.atan2(p[1] - cy, p[0] - cx))


def _segments_intersect(
    a: Tuple[float, float],
    b: Tuple[float, float],
    c: Tuple[float, float],
    d: Tuple[float, float],
) -> bool:
    """Return True if closed segments AB and CD properly intersect."""
    def orient(p: Tuple[float, float], q: Tuple[float, float], r: Tuple[float, float]) -> float:
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])

    def on_seg(p: Tuple[float, float], q: Tuple[float, float], r: Tuple[float, float]) -> bool:
        return (
            min(p[0], r[0]) - 1e-9 <= q[0] <= max(p[0], r[0]) + 1e-9
            and min(p[1], r[1]) - 1e-9 <= q[1] <= max(p[1], r[1]) + 1e-9
        )

    o1 = orient(a, b, c)
    o2 = orient(a, b, d)
    o3 = orient(c, d, a)
    o4 = orient(c, d, b)

    if ((o1 > 1e-9 and o2 < -1e-9) or (o1 < -1e-9 and o2 > 1e-9)) and (
        (o3 > 1e-9 and o4 < -1e-9) or (o3 < -1e-9 and o4 > 1e-9)
    ):
        return True
    if abs(o1) <= 1e-9 and on_seg(a, c, b):
        return True
    if abs(o2) <= 1e-9 and on_seg(a, d, b):
        return True
    if abs(o3) <= 1e-9 and on_seg(c, a, d):
        return True
    if abs(o4) <= 1e-9 and on_seg(c, b, d):
        return True
    return False


def _is_simple_polygon(poly_xy: List[Tuple[float, float]]) -> bool:
    """Check that no non-adjacent polygon edges intersect."""
    n = len(poly_xy)
    if n < 3:
        return False
    for i in range(n):
        a = poly_xy[i]
        b = poly_xy[(i + 1) % n]
        for j in range(i + 1, n):
            if j == i or (j + 1) % n == i or (i + 1) % n == j:
                continue
            c = poly_xy[j]
            d = poly_xy[(j + 1) % n]
            if _segments_intersect(a, b, c, d):
                return False
    return True


def _point_on_segment(
    pt: Tuple[float, float],
    a: Tuple[float, float],
    b: Tuple[float, float],
    tol: float = 1e-6,
) -> bool:
    px, py = pt
    ax, ay = a
    bx, by = b
    cross = abs((bx - ax) * (py - ay) - (by - ay) * (px - ax))
    seg_len = math.hypot(bx - ax, by - ay)
    if seg_len <= 1e-12:
        return math.hypot(px - ax, py - ay) <= tol
    if cross / seg_len > tol:
        return False
    dot = (px - ax) * (bx - ax) + (py - ay) * (by - ay)
    return -tol * seg_len <= dot <= seg_len * seg_len + tol * seg_len


def _point_in_polygon(
    pt: Tuple[float, float],
    poly_xy: List[Tuple[float, float]],
    tol: float = 1e-6,
) -> bool:
    """Return True if pt is inside or on the boundary of poly_xy."""
    px, py = pt
    n = len(poly_xy)
    inside = False
    for i in range(n):
        a = poly_xy[i]
        b = poly_xy[(i + 1) % n]
        if _point_on_segment(pt, a, b, tol=tol):
            return True
        x1, y1 = a
        x2, y2 = b
        if (y1 > py) != (y2 > py):
            x_int = x1 + (py - y1) * (x2 - x1) / (y2 - y1)
            if px < x_int:
                inside = not inside
    return inside


def prepare_boundary_polygon(
    raw_pts: List[Tuple[float, float]],
    is_ordered_polygon: bool = False,
) -> Optional[Tuple[float, float, float, float, List[Tuple[float, float]]]]:
    """Build a local-meter CCW simple polygon from >=3 (lat, lon) boundary vertices.

    Returns (lat0, lon0, m_per_deg_lat, m_per_deg_lon, poly_xy), or None if fewer
    than 3 vertices are provided.
    """
    if len(raw_pts) < 3:
        return None
    lat0 = sum(p[0] for p in raw_pts) / len(raw_pts)
    lon0 = sum(p[1] for p in raw_pts) / len(raw_pts)
    m_lat, m_lon = _meters_per_deg(lat0)
    raw_xy = [((lon - lon0) * m_lon, (lat - lat0) * m_lat) for lat, lon in raw_pts]
    if is_ordered_polygon or _is_simple_polygon(raw_xy):
        poly_xy = _ensure_ccw(raw_xy)
    else:
        poly_xy = order_polygon_ccw(raw_xy)
    if polygon_area_m2(poly_xy) < 1e-3:
        return None
    return lat0, lon0, m_lat, m_lon, poly_xy


def is_point_in_boundary_latlon(
    lat: float,
    lon: float,
    boundary_latlon: List[Tuple[float, float]],
    is_ordered_polygon: bool = True,
    tol_m: float = 1e-6,
) -> bool:
    """Strictly check whether (lat, lon) lies inside or on the boundary polygon.

    When fewer than 3 vertices are supplied (no closed polygon), returns True so
    ordered line KMLs do not falsely reject points.
    """
    prepared = prepare_boundary_polygon(boundary_latlon, is_ordered_polygon=is_ordered_polygon)
    if prepared is None:
        return True
    lat0, lon0, m_lat, m_lon, poly_xy = prepared
    px = (float(lon) - lon0) * m_lon
    py = (float(lat) - lat0) * m_lat
    return _point_in_polygon((px, py), poly_xy, tol=tol_m)


def filter_targets_by_boundary(
    targets: List[dict],
    boundary_latlon: List[Tuple[float, float]],
    is_ordered_polygon: bool = True,
    tol_m: float = 1e-6,
) -> Tuple[List[dict], List[dict]]:
    """Split targets into (inside, outside) using a strict boundary polygon check."""
    prepared = prepare_boundary_polygon(boundary_latlon, is_ordered_polygon=is_ordered_polygon)
    if prepared is None:
        return list(targets), []
    lat0, lon0, m_lat, m_lon, poly_xy = prepared
    inside: List[dict] = []
    outside: List[dict] = []
    for t in targets:
        lat = float(t.get("lat", t.get("latitude")))
        lon = float(t.get("lon", t.get("longitude")))
        px = (lon - lon0) * m_lon
        py = (lat - lat0) * m_lat
        if _point_in_polygon((px, py), poly_xy, tol=tol_m):
            inside.append(t)
        else:
            outside.append(t)
    return inside, outside


def _segment_inside_polygon(
    a: Tuple[float, float],
    b: Tuple[float, float],
    poly_xy: List[Tuple[float, float]],
    samples: int = 9,
) -> bool:
    """Return True if both endpoints and sampled interior points lie inside poly_xy."""
    for s in range(samples):
        t = s / max(1, samples - 1)
        pt = (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
        if not _point_in_polygon(pt, poly_xy):
            return False
    return True


def _signed_area_m2(poly_xy: List[Tuple[float, float]]) -> float:
    n = len(poly_xy)
    if n < 3:
        return 0.0
    area2 = 0.0
    for i in range(n):
        x1, y1 = poly_xy[i]
        x2, y2 = poly_xy[(i + 1) % n]
        area2 += x1 * y2 - x2 * y1
    return area2 * 0.5


def polygon_area_m2(poly_xy: List[Tuple[float, float]]) -> float:
    """Shoelace formula for polygon area in square meters."""
    return abs(_signed_area_m2(poly_xy))


def _ensure_ccw(poly_xy: List[Tuple[float, float]]) -> List[Tuple[float, float]]:
    return list(reversed(poly_xy)) if _signed_area_m2(poly_xy) < 0.0 else list(poly_xy)


def _resolve_min_grazing_angle(geo: dict, mount_pitch_deg: float) -> float:
    """Select min_grazing_angle_deg using the same logic as PiScoutPipeline."""
    if geo.get("min_grazing_angle_override") and geo.get("min_grazing_angle_deg") is not None:
        return float(geo["min_grazing_angle_deg"])
    by_tilt = geo.get("min_grazing_angle_by_tilt")
    if isinstance(by_tilt, dict) and by_tilt:
        for tilt_key, angle in by_tilt.items():
            try:
                if abs(float(tilt_key) - mount_pitch_deg) <= 2.0:
                    return float(angle)
            except (TypeError, ValueError):
                continue
    raw = geo.get("min_grazing_angle_deg", FALLBACK_MIN_GRAZING_DEG)
    if raw is None or str(raw).strip().lower() == "auto":
        if mount_pitch_deg <= -75.0:
            return 45.0
        if mount_pitch_deg <= -45.0:
            return 30.0
        return 25.0
    return float(raw)


def load_camera_settings(geo_dir: str = GEO_DIR) -> CameraSettings:
    """Load camera, geotagging, and flight defaults from scout_config.yaml.

    Matches PiScoutPipeline resolution order: if calibration_file is set and
    exists, K/image_width/image_height define the intrinsics; otherwise
    camera.hfov_deg is used.
    """
    cfg_path = os.path.join(geo_dir, "config", "scout_config.yaml")
    try:
        import yaml

        with open(cfg_path, encoding="utf-8") as f:
            cfg = yaml.safe_load(f) or {}
    except Exception as exc:
        print(
            f"[warn] Could not read scout_config.yaml ({exc}); "
            f"planning with fallback hfov={FALLBACK_HFOV_DEG} deg, tilt={FALLBACK_TILT_DEG} deg"
        )
        return CameraSettings()

    cam = cfg.get("camera") or {}
    geo = cfg.get("geotagging") or {}
    flt = cfg.get("flight") or {}
    det = cfg.get("detection") or {}

    width = int(cam.get("width", FALLBACK_WIDTH_PX))
    height = int(cam.get("height", FALLBACK_HEIGHT_PX))
    mount_pitch = float(cam.get("mount_pitch_deg", FALLBACK_TILT_DEG))
    mount_roll = float(cam.get("mount_roll_deg", 0.0))
    mount_yaw = float(cam.get("mount_yaw_deg", 0.0))
    min_grazing = _resolve_min_grazing_angle(geo, mount_pitch)
    max_range = float(geo.get("max_usable_range_m", FALLBACK_MAX_RANGE_M))
    default_alt = float(flt.get("default_altitude_agl_m", FALLBACK_ALT_M))
    default_speed = float(flt.get("default_speed_mps", FALLBACK_SPEED_MPS))
    target_fps = float(det.get("target_fps", FALLBACK_FPS))
    min_det = int(geo.get("min_detections_to_confirm", FALLBACK_MIN_DET))
    center_ratio = max(0.0, min(1.0, float(geo.get("center_circle_ratio", 0.35))))
    center_only = bool(geo.get("center_only", False))

    cal_fx: Optional[float] = None
    cal_fy: Optional[float] = None
    cal_cx: Optional[float] = None
    cal_cy: Optional[float] = None
    cal_name = cam.get("calibration_file")
    hfov = float(cam.get("hfov_deg", FALLBACK_HFOV_DEG))
    source = "scout_config.yaml"

    if cal_name:
        cal_path = cal_name if os.path.isabs(str(cal_name)) else os.path.join(geo_dir, str(cal_name))
        if os.path.isfile(cal_path):
            try:
                import yaml

                with open(cal_path, encoding="utf-8") as f:
                    cal = yaml.safe_load(f) or {}
                k_mat = cal.get("K")
                if k_mat is not None:
                    width = int(cal.get("image_width") or width)
                    height = int(cal.get("image_height") or height)
                    cal_fx = float(k_mat[0][0])
                    cal_fy = float(k_mat[1][1])
                    cal_cx = float(k_mat[0][2])
                    cal_cy = float(k_mat[1][2])
                    hfov = 2.0 * math.degrees(math.atan((width / 2.0) / cal_fx))
                    source = os.path.basename(cal_path)
            except Exception as exc:
                print(
                    f"[warn] Could not read calibration file '{cal_path}' ({exc}); "
                    f"falling back to scout_config.yaml hfov={hfov:.2f} deg"
                )

    return CameraSettings(
        width=width,
        height=height,
        hfov_deg=hfov,
        mount_pitch_deg=mount_pitch,
        mount_roll_deg=mount_roll,
        mount_yaw_deg=mount_yaw,
        min_grazing_angle_deg=min_grazing,
        max_usable_range_m=max_range,
        default_alt_m=default_alt,
        default_speed_mps=default_speed,
        target_fps=target_fps,
        min_detections_to_confirm=min_det,
        center_circle_ratio=center_ratio,
        center_only=center_only,
        calibration_file=str(cal_name) if cal_name else None,
        calibration_fx=cal_fx,
        calibration_fy=cal_fy,
        calibration_cx=cal_cx,
        calibration_cy=cal_cy,
        source=source,
    )


def default_hfov_deg(geo_dir: str = GEO_DIR) -> Tuple[float, str]:
    """Camera HFOV to plan with when none is given, and where it came from.

    Same order as the vision runner: the calibration file named in
    scout_config.yaml (if set), then that config's camera.hfov_deg.
    """
    settings = load_camera_settings(geo_dir=geo_dir)
    return settings.hfov_deg, settings.source


def _mat3_mul_vec(m: Tuple[Tuple[float, float, float], ...], v: Tuple[float, float, float]) -> Tuple[float, float, float]:
    return (
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    )


def _mat3_mul(
    a: Tuple[Tuple[float, float, float], ...],
    b: Tuple[Tuple[float, float, float], ...],
) -> Tuple[Tuple[float, float, float], ...]:
    return tuple(
        tuple(a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c] for c in range(3))
        for r in range(3)
    )


def _camera_to_body_mat(
    mount_pitch_deg: float,
    mount_roll_deg: float = 0.0,
    mount_yaw_deg: float = 0.0,
) -> Tuple[Tuple[float, float, float], ...]:
    """Exact pure-Python equivalent of geotag_vid_detection/src/geometry/transform.py."""
    r_base = (
        (0.0, 0.0, 1.0),
        (1.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
    )
    p = math.radians(-mount_pitch_deg)
    cp, sp = math.cos(p), math.sin(p)
    r_pitch = (
        (cp, 0.0, -sp),
        (0.0, 1.0, 0.0),
        (sp, 0.0, cp),
    )
    r = math.radians(mount_roll_deg)
    cr, sr = math.cos(r), math.sin(r)
    r_roll = (
        (1.0, 0.0, 0.0),
        (0.0, cr, -sr),
        (0.0, sr, cr),
    )
    y = math.radians(mount_yaw_deg)
    cy, sy = math.cos(y), math.sin(y)
    r_yaw = (
        (cy, -sy, 0.0),
        (sy, cy, 0.0),
        (0.0, 0.0, 1.0),
    )
    return _mat3_mul(_mat3_mul(_mat3_mul(r_yaw, r_pitch), r_roll), r_base)


def compute_ground_footprint(
    alt_m: float,
    hfov_deg: Optional[float] = None,
    mount_pitch_deg: Optional[float] = None,
    min_grazing_angle_deg: Optional[float] = None,
    max_usable_range_m: Optional[float] = None,
    width_px: Optional[int] = None,
    height_px: Optional[int] = None,
    center_circle_ratio: float = 1.0,
    mount_roll_deg: float = 0.0,
    mount_yaw_deg: float = 0.0,
    camera_settings: Optional[CameraSettings] = None,
    row_samples: int = 73,
    col_samples: int = 65,
) -> GroundFootprint:
    """Project the camera frame onto flat ground at level attitude (roll=0, pitch=0, yaw=0).

    Applies the same grazing-angle and max-usable-range gates as RayCastEngine.
    """
    alt = max(1.0, float(alt_m))
    cfg = camera_settings or load_camera_settings()
    w = int(width_px if width_px is not None else cfg.width)
    h = int(height_px if height_px is not None else cfg.height)
    pitch = float(mount_pitch_deg if mount_pitch_deg is not None else cfg.mount_pitch_deg)
    pitch = max(-90.0, min(-5.0, pitch))
    min_g = float(
        min_grazing_angle_deg if min_grazing_angle_deg is not None else cfg.min_grazing_angle_deg
    )
    max_r = float(max_usable_range_m if max_usable_range_m is not None else cfg.max_usable_range_m)
    ratio = max(0.15, min(1.0, float(center_circle_ratio)))

    # Use explicit hfov_deg override when provided; else calibration K if loaded; else cfg.hfov_deg
    use_cal = (
        hfov_deg is None
        and cfg.calibration_fx is not None
        and cfg.calibration_fy is not None
        and cfg.calibration_cx is not None
        and cfg.calibration_cy is not None
        and w == cfg.width
        and h == cfg.height
    )
    if use_cal:
        fx = float(cfg.calibration_fx)
        fy = float(cfg.calibration_fy)
        cx = float(cfg.calibration_cx)
        cy = float(cfg.calibration_cy)
        eff_hfov = 2.0 * math.degrees(math.atan((w / 2.0) / fx))
        eff_vfov = 2.0 * math.degrees(math.atan((h / 2.0) / fy))
    else:
        eff_hfov = max(10.0, min(170.0, float(hfov_deg if hfov_deg is not None else cfg.hfov_deg)))
        fx = (w / 2.0) / math.tan(math.radians(eff_hfov / 2.0))
        fy = fx
        cx = w / 2.0
        cy = h / 2.0
        eff_vfov = 2.0 * math.degrees(math.atan((h / 2.0) / fy))

    r_ned_c = _camera_to_body_mat(pitch, mount_roll_deg, mount_yaw_deg)
    circle_r_px = ratio * min(w, h) / 2.0 if ratio < 0.999 else 0.0
    half_w_px = w / 2.0
    half_h_px = h / 2.0

    def project(u: float, v: float) -> Optional[Tuple[float, float]]:
        if circle_r_px > 0.0:
            if (u - half_w_px) ** 2 + (v - half_h_px) ** 2 > circle_r_px ** 2:
                return None
        rx = (u - cx) / fx
        ry = (v - cy) / fy
        rz = 1.0
        inv_n = 1.0 / math.sqrt(rx * rx + ry * ry + rz * rz)
        rn, re, rd = _mat3_mul_vec(r_ned_c, (rx * inv_n, ry * inv_n, rz * inv_n))
        if rd <= 1e-4:
            return None
        grazing = math.degrees(math.asin(min(1.0, max(0.0, rd))))
        if grazing < min_g:
            return None
        s = alt / rd
        dn = s * rn
        de = s * re
        if math.hypot(dn, de) > max_r:
            return None
        return dn, de

    # Scan rows from bottom (near) to top (far) to build valid (forward_d, half_width) profile
    profile: List[Tuple[float, float]] = []
    for ri in range(row_samples):
        v = (h - 1) * (1.0 - ri / max(1, row_samples - 1))
        valid_es: List[float] = []
        valid_ns: List[float] = []
        for ci in range(col_samples):
            u = (w - 1) * (ci / max(1, col_samples - 1))
            hit = project(u, v)
            if hit is not None:
                valid_ns.append(hit[0])
                valid_es.append(hit[1])
        if len(valid_es) < 2:
            continue
        ctr_hit = project(cx, v)
        d_row = ctr_hit[0] if ctr_hit is not None else (sum(valid_ns) / len(valid_ns))
        hw = 0.5 * (max(valid_es) - min(valid_es))
        profile.append((d_row, hw))

    is_nadir = abs(pitch + 90.0) <= 5.0
    if not profile:
        # Fallback to analytical nadir swath if aggressive grazing gate clipped everything
        nadir_w = 2.0 * alt * math.tan(math.radians(eff_hfov / 2.0)) * ratio
        nadir_d = 2.0 * alt * math.tan(math.radians(eff_vfov / 2.0)) * ratio
        return GroundFootprint(
            alt_m=alt,
            hfov_deg=eff_hfov,
            vfov_deg=eff_vfov,
            mount_pitch_deg=pitch,
            min_grazing_angle_deg=min_g,
            max_usable_range_m=max_r,
            center_circle_ratio=ratio,
            d_near_m=-0.5 * nadir_d,
            d_mid_m=0.0,
            d_far_m=0.5 * nadir_d,
            width_near_m=nadir_w,
            width_mid_m=nadir_w,
            width_far_m=nadir_w,
            depth_m=nadir_d,
            is_nadir=is_nadir,
            profile=[(-0.5 * nadir_d, 0.5 * nadir_w), (0.5 * nadir_d, 0.5 * nadir_w)],
        )

    profile.sort(key=lambda item: item[0])
    d_near, hw_near = profile[0]
    d_far, hw_far = profile[-1]
    opt_hit = project(cx, cy)
    if opt_hit is not None and d_near <= opt_hit[0] <= d_far:
        d_mid = opt_hit[0]
    else:
        d_mid = 0.5 * (d_near + d_far)
    mid_sample = min(profile, key=lambda item: abs(item[0] - d_mid))
    hw_mid = mid_sample[1]

    return GroundFootprint(
        alt_m=alt,
        hfov_deg=eff_hfov,
        vfov_deg=eff_vfov,
        mount_pitch_deg=pitch,
        min_grazing_angle_deg=min_g,
        max_usable_range_m=max_r,
        center_circle_ratio=ratio,
        d_near_m=d_near,
        d_mid_m=d_mid,
        d_far_m=d_far,
        width_near_m=2.0 * hw_near,
        width_mid_m=2.0 * hw_mid,
        width_far_m=2.0 * hw_far,
        depth_m=max(0.0, d_far - d_near),
        is_nadir=is_nadir,
        profile=profile,
    )


def _max_half_width_for_min_view(footprint: GroundFootprint, min_along_track_m: float) -> float:
    """Largest lateral half-width staying inside the footprint for >= min_along_track_m."""
    if min_along_track_m <= 0.0 or not footprint.profile:
        return 0.5 * footprint.width_far_m
    max_hw = max(hw for _, hw in footprint.profile)
    # Binary search on lateral offset y in [0, max_hw]
    if footprint.along_track_view_m(max_hw) >= min_along_track_m:
        return max_hw
    lo, hi = 0.0, max_hw
    for _ in range(20):
        mid = 0.5 * (lo + hi)
        if footprint.along_track_view_m(mid) >= min_along_track_m:
            lo = mid
        else:
            hi = mid
    return lo


def compute_auto_spacing_m(
    alt_m: float,
    hfov_deg: Optional[float] = None,
    overlap: float = 0.30,
    min_spacing_m: float = 2.0,
    max_spacing_m: float = 60.0,
    center_circle_ratio: float = 1.0,
    *,
    mount_pitch_deg: Optional[float] = None,
    min_grazing_angle_deg: Optional[float] = None,
    max_usable_range_m: Optional[float] = None,
    width_px: Optional[int] = None,
    height_px: Optional[int] = None,
    spacing_mode: str = "balanced",
    speed_mps: Optional[float] = None,
    fps: Optional[float] = None,
    min_det: Optional[int] = None,
    frame_safety_factor: float = 2.0,
    footprint: Optional[GroundFootprint] = None,
    camera_settings: Optional[CameraSettings] = None,
) -> float:
    """Compute sweep line spacing from altitude, camera tilt/FOV, grazing angle, and overlap.

    - Nadir (-90 deg): uses exact horizontal swath width * (1 - overlap).
    - Oblique (e.g. -45 deg):
        * 'balanced' (default): uses W_mid * (1 - overlap), clamped so even the
          worst-case point midway between strips stays inside the trapezoid for
          at least (frame_safety_factor * min_det / fps) * speed_mps along-track.
        * 'conservative': uses W_near * (1 - overlap).
    """
    alt_m = max(1.0, float(alt_m))
    cfg = camera_settings or load_camera_settings()
    fp = footprint or compute_ground_footprint(
        alt_m=alt_m,
        hfov_deg=hfov_deg,
        mount_pitch_deg=mount_pitch_deg,
        min_grazing_angle_deg=min_grazing_angle_deg,
        max_usable_range_m=max_usable_range_m,
        width_px=width_px,
        height_px=height_px,
        center_circle_ratio=center_circle_ratio,
        camera_settings=cfg,
    )
    ov = max(0.0, min(0.75, float(overlap)))
    mode = str(spacing_mode or "balanced").strip().lower()
    if mode not in ("balanced", "conservative"):
        raise ValueError(f"spacing_mode must be 'balanced' or 'conservative', got {spacing_mode!r}")

    if fp.is_nadir:
        swath = fp.width_mid_m
        spacing = swath * (1.0 - ov)
    elif mode == "conservative":
        spacing = fp.width_near_m * (1.0 - ov)
    else:
        spacing = fp.width_mid_m * (1.0 - ov)
        eff_speed = float(speed_mps if speed_mps is not None and speed_mps > 0 else cfg.default_speed_mps)
        eff_fps = float(fps if fps is not None and fps > 0 else cfg.target_fps)
        eff_min_det = int(min_det if min_det is not None and min_det > 0 else cfg.min_detections_to_confirm)
        if eff_speed > 0.0 and eff_fps > 0.0 and eff_min_det > 0:
            min_along_track = eff_speed * (max(1.0, frame_safety_factor) * eff_min_det / eff_fps)
            max_hw = _max_half_width_for_min_view(fp, min_along_track)
            if max_hw > 0.0:
                spacing = min(spacing, 2.0 * max_hw)

    return max(min_spacing_m, min(max_spacing_m, spacing))


def _rotate_pts(
    pts: List[Tuple[float, float]], angle_rad: float
) -> List[Tuple[float, float]]:
    ca = math.cos(angle_rad)
    sa = math.sin(angle_rad)
    return [(x * ca - y * sa, x * sa + y * ca) for x, y in pts]


def _choose_best_sweep_angle_rad(poly_xy: List[Tuple[float, float]]) -> float:
    """Pick an edge direction that minimizes perpendicular span (fewest turns)."""
    n = len(poly_xy)
    best_score: Optional[Tuple[float, float]] = None
    best_ang = 0.0
    for i in range(n):
        x1, y1 = poly_xy[i]
        x2, y2 = poly_xy[(i + 1) % n]
        dx = x2 - x1
        dy = y2 - y1
        edge_len = math.hypot(dx, dy)
        if edge_len < 1e-6:
            continue
        ang = math.atan2(dy, dx)
        rot = _rotate_pts(poly_xy, -ang)
        ys = [p[1] for p in rot]
        perp_span = max(ys) - min(ys)
        score = (round(perp_span, 3), -edge_len)
        if best_score is None or score < best_score:
            best_score = score
            best_ang = ang
    return best_ang


def _scanline_x_intersections(
    poly: List[Tuple[float, float]], y: float
) -> List[float]:
    """Return sorted X intersections of horizontal line Y=y with polygon edges."""
    xs: List[float] = []
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 <= y < y2) or (y2 <= y < y1):
            t = (y - y1) / (y2 - y1)
            xs.append(x1 + t * (x2 - x1))
    xs.sort()
    return xs


def _scanline_intervals(
    poly: List[Tuple[float, float]], y: float, min_seg_len: float = 0.25
) -> List[Tuple[float, float]]:
    """Return sorted interior [x_left, x_right] intervals at scanline Y=y."""
    xs = _scanline_x_intersections(poly, y)
    if len(xs) % 2 == 1:
        xs = _scanline_x_intersections(poly, y + 1e-3)
    intervals: List[Tuple[float, float]] = []
    for k in range(0, len(xs) - 1, 2):
        xa, xb = xs[k], xs[k + 1]
        if xb - xa >= min_seg_len:
            intervals.append((xa, xb))
    return intervals


def _build_boustrophedon_chains(
    row_intervals: List[Tuple[float, List[Tuple[float, float]]]],
) -> List[List[Tuple[float, float, float]]]:
    """Group per-row intervals into connected boustrophedon sub-region chains."""
    active_chains: List[List[Tuple[float, float, float]]] = []  # (y, x0, x1)
    finished_chains: List[List[Tuple[float, float, float]]] = []

    for y, ivs in row_intervals:
        if not ivs:
            finished_chains.extend(active_chains)
            active_chains = []
            continue

        used_iv = [False] * len(ivs)
        next_active: List[List[Tuple[float, float, float]]] = []

        chain_matches: List[List[int]] = []
        for chain in active_chains:
            _, cx0, cx1 = chain[-1]
            matches = [
                idx
                for idx, (ix0, ix1) in enumerate(ivs)
                if min(cx1, ix1) - max(cx0, ix0) > -0.2
            ]
            chain_matches.append(matches)

        iv_claimers: List[List[int]] = [[] for _ in ivs]
        for c_idx, matches in enumerate(chain_matches):
            for i_idx in matches:
                iv_claimers[i_idx].append(c_idx)

        for c_idx, chain in enumerate(active_chains):
            matches = chain_matches[c_idx]
            if len(matches) == 1 and len(iv_claimers[matches[0]]) == 1:
                i_idx = matches[0]
                if not used_iv[i_idx]:
                    used_iv[i_idx] = True
                    ix0, ix1 = ivs[i_idx]
                    chain.append((y, ix0, ix1))
                    next_active.append(chain)
                    continue
            finished_chains.append(chain)

        for i_idx, (ix0, ix1) in enumerate(ivs):
            if not used_iv[i_idx]:
                next_active.append([(y, ix0, ix1)])

        active_chains = next_active

    finished_chains.extend(active_chains)
    return finished_chains


def _order_legs_from_chains(
    chains: List[List[Tuple[float, float, float]]],
) -> List[Tuple[Tuple[float, float], Tuple[float, float]]]:
    """Connect chains into continuous boustrophedon legs using nearest-neighbor ordering."""
    if not chains:
        return []

    def chain_legs(
        chain: List[Tuple[float, float, float]], start_left: bool
    ) -> List[Tuple[Tuple[float, float], Tuple[float, float]]]:
        legs: List[Tuple[Tuple[float, float], Tuple[float, float]]] = []
        for idx, (y, x0, x1) in enumerate(chain):
            go_right = (idx % 2 == 0) if start_left else (idx % 2 == 1)
            if go_right:
                legs.append(((x0, y), (x1, y)))
            else:
                legs.append(((x1, y), (x0, y)))
        return legs

    remaining = list(chains)
    ordered_legs: List[Tuple[Tuple[float, float], Tuple[float, float]]] = []

    first = remaining.pop(0)
    ordered_legs.extend(chain_legs(first, start_left=True))

    while remaining:
        cur = ordered_legs[-1][1]
        best_idx = 0
        best_rev = False
        best_start_left = True
        best_dist = float("inf")
        for idx, ch in enumerate(remaining):
            for rev in (False, True):
                top_row = ch[-1] if rev else ch[0]
                for sl in (True, False):
                    entry_x = top_row[1] if sl else top_row[2]
                    d = math.hypot(entry_x - cur[0], top_row[0] - cur[1])
                    if d < best_dist:
                        best_dist = d
                        best_idx = idx
                        best_rev = rev
                        best_start_left = sl
        nxt = remaining.pop(best_idx)
        if best_rev:
            nxt = list(reversed(nxt))
        ordered_legs.extend(chain_legs(nxt, start_left=best_start_left))

    return ordered_legs


def _build_boustrophedon_legs(
    row_intervals: List[Tuple[float, List[Tuple[float, float]]]],
) -> List[Tuple[Tuple[float, float], Tuple[float, float]]]:
    """Connect per-row intervals into continuous sub-region boustrophedon legs."""
    return _order_legs_from_chains(_build_boustrophedon_chains(row_intervals))


def _build_inside_end_cap_legs(
    chains: List[List[Tuple[float, float, float]]],
    rot_poly: List[Tuple[float, float]],
    footprint: GroundFootprint,
    last_point: Tuple[float, float],
) -> List[Tuple[Tuple[float, float], Tuple[float, float]]]:
    """Build strictly-inside end-cap legs to close forward-tilt edge blind pockets.

    For each multi-strip chain whose average leg exceeds d_near_m, creates a
    short pass along the left (x_min) and right (x_max) ends of the chain,
    inset slightly inward so the missed [0, d_near] strip at the start of main
    legs sweeps cleanly through the camera's near/center swath while every
    waypoint remains strictly inside rot_poly.
    """
    if footprint.is_nadir or footprint.d_near_m <= 0.5:
        return []

    raw_caps: List[Tuple[Tuple[float, float], Tuple[float, float]]] = []
    for chain in chains:
        if len(chain) < 2:
            continue
        avg_len = sum(x1 - x0 for _, x0, x1 in chain) / len(chain)
        if avg_len < max(4.0, footprint.d_near_m * 1.1):
            continue
        inset_x = min(
            0.35 * footprint.width_near_m,
            0.5 * footprint.d_near_m,
            0.25 * avg_len,
        )
        inset_x = max(0.3, inset_x)

        y_lo, x0_lo, x1_lo = chain[0]
        y_hi, x0_hi, x1_hi = chain[-1]
        if abs(y_hi - y_lo) < 2.0:
            continue

        # Left end-cap (follows left edge from y_lo to y_hi)
        p_l0 = (x0_lo + inset_x, y_lo)
        p_l1 = (x0_hi + inset_x, y_hi)
        if (
            p_l0[0] < x1_lo - 0.5
            and p_l1[0] < x1_hi - 0.5
            and _segment_inside_polygon(p_l0, p_l1, rot_poly)
        ):
            raw_caps.append((p_l0, p_l1))

        # Right end-cap (follows right edge from y_lo to y_hi)
        p_r0 = (x1_lo - inset_x, y_lo)
        p_r1 = (x1_hi - inset_x, y_hi)
        if (
            p_r0[0] > x0_lo + 0.5
            and p_r1[0] > x0_hi + 0.5
            and _segment_inside_polygon(p_r0, p_r1, rot_poly)
        ):
            raw_caps.append((p_r0, p_r1))

    # Chain end-caps by nearest endpoint from the end of the main sweep
    ordered_caps: List[Tuple[Tuple[float, float], Tuple[float, float]]] = []
    remaining = list(raw_caps)
    cur = last_point
    while remaining:
        best_idx = 0
        best_rev = False
        best_d = float("inf")
        for idx, (pa, pb) in enumerate(remaining):
            da = math.hypot(pa[0] - cur[0], pa[1] - cur[1])
            db = math.hypot(pb[0] - cur[0], pb[1] - cur[1])
            if da < best_d:
                best_d = da
                best_idx = idx
                best_rev = False
            if db < best_d:
                best_d = db
                best_idx = idx
                best_rev = True
        pa, pb = remaining.pop(best_idx)
        leg = (pb, pa) if best_rev else (pa, pb)
        ordered_caps.append(leg)
        cur = leg[1]

    return ordered_caps


def _flatten_legs(
    legs_rot: List[Tuple[Tuple[float, float], Tuple[float, float]]],
    wp_spacing_m: float = 0.0,
) -> List[Tuple[float, float]]:
    """Flatten ordered (p_a, p_b) legs into a waypoint sequence."""
    flat_rot: List[Tuple[float, float]] = []
    for p_a, p_b in legs_rot:
        if wp_spacing_m > 0.0:
            seg_len = math.hypot(p_b[0] - p_a[0], p_b[1] - p_a[1])
            steps = max(1, int(math.ceil(seg_len / wp_spacing_m)))
            for s in range(steps + 1):
                if (
                    s == 0
                    and flat_rot
                    and math.hypot(flat_rot[-1][0] - p_a[0], flat_rot[-1][1] - p_a[1]) < 0.2
                ):
                    continue
                t = s / steps
                flat_rot.append(
                    (p_a[0] + t * (p_b[0] - p_a[0]), p_a[1] + t * (p_b[1] - p_a[1]))
                )
        else:
            if (
                not flat_rot
                or math.hypot(flat_rot[-1][0] - p_a[0], flat_rot[-1][1] - p_a[1]) >= 0.25
            ):
                flat_rot.append(p_a)
            if math.hypot(p_b[0] - p_a[0], p_b[1] - p_a[1]) >= 0.25:
                flat_rot.append(p_b)
    return flat_rot


def generate_coverage_plan(
    kml_path: str,
    alt_m: float,
    spacing_m: float = 0.0,
    hfov_deg: Optional[float] = None,
    overlap: float = 0.30,
    sweep_angle_deg: Optional[float] = None,
    wp_spacing_m: float = 0.0,
    start_latlon: Optional[Tuple[float, float]] = None,
    edge_margin_m: float = 0.0,
    center_circle_ratio: float = 1.0,
    *,
    mount_pitch_deg: Optional[float] = None,
    min_grazing_angle_deg: Optional[float] = None,
    max_usable_range_m: Optional[float] = None,
    width_px: Optional[int] = None,
    height_px: Optional[int] = None,
    spacing_mode: str = "balanced",
    speed_mps: Optional[float] = None,
    fps: Optional[float] = None,
    min_det: Optional[int] = None,
    end_caps: bool = True,
    camera_settings: Optional[CameraSettings] = None,
) -> CoveragePlan:
    """Generate a full-area lawnmower coverage plan strictly inside an N-point KML boundary.

    Args:
        kml_path: Path to KML file containing >=3 boundary vertices (convex or concave).
        alt_m: Flight altitude (used for auto spacing and ground footprint projection).
        spacing_m: Distance between sweep lines in meters (<= 0 triggers auto).
        hfov_deg: Camera horizontal FOV override (None reads scout_config.yaml).
        overlap: Desired swath overlap fraction [0..0.75].
        sweep_angle_deg: Explicit sweep direction in degrees (0=East, 90=North),
            or None to pick the polygon edge direction minimizing turns.
        wp_spacing_m: Optional intermediate waypoint subdivision along each leg.
        start_latlon: Optional start/home GPS point to choose the closest sweep end.
        edge_margin_m: Optional inward inset from top/bottom edges (0 = auto safe inset for oblique).
        center_circle_ratio: Optional detection circle ratio (0..1) scaling footprint/spacing.
        mount_pitch_deg: Camera mount pitch in deg (None reads scout_config.yaml).
        min_grazing_angle_deg: Min ray grazing angle in deg (None reads scout_config.yaml).
        max_usable_range_m: Max usable ground range in m (None reads scout_config.yaml).
        spacing_mode: 'balanced' (W_mid * (1-overlap), default) or 'conservative' (W_near).
        speed_mps: Expected cruise speed for min-frames-in-view check.
        fps: Vision target FPS for min-frames-in-view check.
        min_det: Minimum confirmation detections for min-frames-in-view check.
        end_caps: For oblique forward cameras, append strictly-inside end-cap passes
            to cover the forward-offset missed bands along strip start/end edges.
        camera_settings: Optional pre-loaded CameraSettings instance.
    """
    raw_pts, is_ordered_polygon = parse_kml_boundary_with_kind(kml_path)
    if len(raw_pts) < 3:
        raise ValueError(
            f"KML '{kml_path}' must contain at least 3 boundary points (got {len(raw_pts)})"
        )

    lat0 = sum(p[0] for p in raw_pts) / len(raw_pts)
    lon0 = sum(p[1] for p in raw_pts) / len(raw_pts)
    m_lat, m_lon = _meters_per_deg(lat0)

    raw_xy = [((lon - lon0) * m_lon, (lat - lat0) * m_lat) for lat, lon in raw_pts]
    if is_ordered_polygon or _is_simple_polygon(raw_xy):
        poly_xy = _ensure_ccw(raw_xy)
    else:
        poly_xy = order_polygon_ccw(raw_xy)

    area = polygon_area_m2(poly_xy)
    if area < 1.0:
        raise ValueError(f"Enclosed KML area is degenerate ({area:.2f} m^2)")

    cfg = camera_settings or load_camera_settings()
    footprint = compute_ground_footprint(
        alt_m=alt_m,
        hfov_deg=hfov_deg,
        mount_pitch_deg=mount_pitch_deg,
        min_grazing_angle_deg=min_grazing_angle_deg,
        max_usable_range_m=max_usable_range_m,
        width_px=width_px,
        height_px=height_px,
        center_circle_ratio=center_circle_ratio,
        camera_settings=cfg,
    )

    eff_spacing = (
        float(spacing_m)
        if spacing_m > 0.0
        else compute_auto_spacing_m(
            alt_m=alt_m,
            hfov_deg=hfov_deg,
            overlap=overlap,
            center_circle_ratio=center_circle_ratio,
            mount_pitch_deg=mount_pitch_deg,
            min_grazing_angle_deg=min_grazing_angle_deg,
            max_usable_range_m=max_usable_range_m,
            width_px=width_px,
            height_px=height_px,
            spacing_mode=spacing_mode,
            speed_mps=speed_mps,
            fps=fps,
            min_det=min_det,
            footprint=footprint,
            camera_settings=cfg,
        )
    )

    eff_speed = float(speed_mps if speed_mps is not None and speed_mps > 0 else cfg.default_speed_mps)
    eff_fps = float(fps if fps is not None and fps > 0 else cfg.target_fps)
    worst_view_m = footprint.along_track_view_m(0.5 * eff_spacing)
    min_frames = (worst_view_m / eff_speed) * eff_fps if (eff_speed > 0 and eff_fps > 0) else 0.0

    if sweep_angle_deg is None:
        angle_rad = _choose_best_sweep_angle_rad(poly_xy)
    else:
        angle_rad = math.radians(float(sweep_angle_deg))

    rot_poly = _rotate_pts(poly_xy, -angle_rad)
    ys = [p[1] for p in rot_poly]
    y_min, y_max = min(ys), max(ys)
    height_m = y_max - y_min

    # Strictly inside polygon; for oblique sweeps with no explicit edge_margin,
    # apply a gentle inward margin so outer strips don't hug fences/trees while
    # keeping the side boundary well inside the near-edge half-width.
    eps_edge = min(0.25, max(0.02, height_m * 0.02))
    if edge_margin_m > 0.0:
        margin = max(eps_edge, min(float(edge_margin_m), height_m * 0.25))
    elif not footprint.is_nadir:
        auto_inset = min(0.25 * footprint.width_near_m, 0.25 * eff_spacing, height_m * 0.20)
        margin = max(eps_edge, auto_inset)
    else:
        margin = eps_edge

    y_start = y_min + margin
    y_end = y_max - margin

    scan_ys: List[float] = []
    if y_end <= y_start:
        scan_ys = [(y_min + y_max) * 0.5]
    else:
        span = y_end - y_start
        num_lines = max(2, int(math.ceil(span / eff_spacing)) + 1)
        step = span / max(1, num_lines - 1)
        for i in range(num_lines):
            y_val = y_start + i * step
            if abs(y_val - y_min) < 1e-3:
                y_val += 1e-2
            if abs(y_val - y_max) < 1e-3:
                y_val -= 1e-2
            scan_ys.append(y_val)

    row_intervals: List[Tuple[float, List[Tuple[float, float]]]] = []
    for y in scan_ys:
        ivs = _scanline_intervals(rot_poly, y)
        row_intervals.append((y, ivs))

    chains = _build_boustrophedon_chains(row_intervals)
    main_legs_rot = _order_legs_from_chains(chains)

    cap_legs_rot: List[Tuple[Tuple[float, float], Tuple[float, float]]] = []
    if end_caps and main_legs_rot and not footprint.is_nadir:
        cap_legs_rot = _build_inside_end_cap_legs(
            chains=chains,
            rot_poly=rot_poly,
            footprint=footprint,
            last_point=main_legs_rot[-1][1],
        )

    legs_rot = main_legs_rot + cap_legs_rot

    if not legs_rot:
        cx = sum(p[0] for p in poly_xy) / len(poly_xy)
        cy = sum(p[1] for p in poly_xy) / len(poly_xy)
        wps_xy = [(cx, cy)]
    else:
        flat_rot = _flatten_legs(legs_rot, wp_spacing_m=wp_spacing_m)
        wps_xy = _rotate_pts(flat_rot, angle_rad)

    # Optionally reverse path if the end is closer to start_latlon than the start
    if start_latlon is not None and len(wps_xy) >= 2:
        sx = (start_latlon[1] - lon0) * m_lon
        sy = (start_latlon[0] - lat0) * m_lat
        d_first = math.hypot(wps_xy[0][0] - sx, wps_xy[0][1] - sy)
        d_last = math.hypot(wps_xy[-1][0] - sx, wps_xy[-1][1] - sy)
        if d_last < d_first:
            wps_xy.reverse()

    all_inside = all(_point_in_polygon(pt, poly_xy, tol=0.05) for pt in wps_xy)

    boundary_latlon = [(lat0 + y / m_lat, lon0 + x / m_lon) for x, y in poly_xy]
    waypoints_latlon = [(lat0 + y / m_lat, lon0 + x / m_lon) for x, y in wps_xy]

    total_dist = 0.0
    for i in range(1, len(wps_xy)):
        total_dist += math.hypot(
            wps_xy[i][0] - wps_xy[i - 1][0], wps_xy[i][1] - wps_xy[i - 1][1]
        )

    return CoveragePlan(
        boundary_latlon=boundary_latlon,
        waypoints_latlon=waypoints_latlon,
        area_m2=area,
        sweep_angle_deg=math.degrees(angle_rad) % 360.0,
        spacing_m=eff_spacing,
        total_distance_m=total_dist,
        strip_count=len(main_legs_rot),
        end_cap_count=len(cap_legs_rot),
        all_waypoints_inside=all_inside,
        spacing_mode=spacing_mode,
        min_frames_in_view=min_frames,
        footprint=footprint,
        camera_settings=cfg,
    )


def export_waypoints_kml(
    waypoints_latlon: List[Tuple[float, float]],
    out_path: str,
    alt_m: float = 10.0,
    doc_name: str = "Scout Sweep Waypoints",
) -> str:
    """Export ordered sweep waypoints as a clean KML compatible with parse_kml().

    Emits only ordered <Placemark><Point> entries so Mission Planner, Google Earth,
    and saketh_servo.parse_kml() read the exact waypoint sequence without duplicate
    Polygon/LineString coordinates.
    """
    lines = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<kml xmlns="http://www.opengis.net/kml/2.2">',
        "<Document>",
        f"  <name>{_xml_escape(doc_name)}</name>",
    ]
    for idx, (lat, lon) in enumerate(waypoints_latlon, 1):
        lines.extend(
            [
                "  <Placemark>",
                f"    <name>WP{idx}</name>",
                "    <Point>",
                f"      <coordinates>{lon:.8f},{lat:.8f},{alt_m:.2f}</coordinates>",
                "    </Point>",
                "  </Placemark>",
            ]
        )
    lines.extend(["</Document>", "</kml>", ""])

    parent = os.path.dirname(os.path.abspath(out_path))
    if parent:
        os.makedirs(parent, exist_ok=True)
    with open(out_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))
    return out_path


def _xml_escape(text: str) -> str:
    return (
        text.replace("&", "&amp;")
        .replace("<", "&lt;")
        .replace(">", "&gt;")
        .replace('"', "&quot;")
    )


def _haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2.0 * EARTH_RADIUS_M * math.asin(min(1.0, math.sqrt(a)))


def _bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return (math.degrees(math.atan2(y, x)) + 360.0) % 360.0


def main() -> int:
    cfg = load_camera_settings()
    p = argparse.ArgumentParser(
        description="Generate and export an ordered lawnmower sweep KML from an N-point boundary KML."
    )
    p.add_argument("--kml", required=True, help="Input boundary .kml file (>=3 points)")
    p.add_argument("--out", default="", help="Optional output waypoint .kml path")
    p.add_argument(
        "--alt",
        type=float,
        default=cfg.default_alt_m,
        help=f"Survey altitude in m (default from config: {cfg.default_alt_m})",
    )
    p.add_argument(
        "--spacing",
        type=float,
        default=0.0,
        help="Strip spacing in meters (0 = auto from alt, camera tilt/HFOV, grazing, overlap)",
    )
    p.add_argument(
        "--spacing-mode",
        choices=("balanced", "conservative"),
        default="balanced",
        help="Auto spacing rule for oblique cameras: balanced (W_mid) or conservative (W_near)",
    )
    p.add_argument(
        "--hfov",
        type=float,
        default=None,
        help="Camera HFOV in degrees (default: from scout_config.yaml)",
    )
    p.add_argument(
        "--tilt",
        type=float,
        default=None,
        help="Camera mount pitch in degrees, e.g. -45 or -90 (default: from scout_config.yaml)",
    )
    p.add_argument(
        "--min-grazing-angle",
        type=float,
        default=None,
        help="Minimum ray grazing angle in degrees (default: from scout_config.yaml)",
    )
    p.add_argument(
        "--max-range",
        type=float,
        default=None,
        help="Maximum usable ground range in meters (default: from scout_config.yaml)",
    )
    p.add_argument(
        "--speed",
        type=float,
        default=None,
        help="Expected groundspeed in m/s for min-frames check (default: from scout_config.yaml)",
    )
    p.add_argument(
        "--fps",
        type=float,
        default=None,
        help="Expected vision FPS for min-frames check (default: from scout_config.yaml)",
    )
    p.add_argument(
        "--min-det",
        type=int,
        default=None,
        help="Minimum confirmation frames (default: from scout_config.yaml)",
    )
    p.add_argument("--overlap", type=float, default=0.30, help="Swath overlap 0..0.75")
    p.add_argument(
        "--center-circle-ratio",
        type=float,
        default=1.0,
        help="Active center circle ratio 0.15..1.0 for auto spacing (e.g. 0.35 if --center-only)",
    )
    p.add_argument(
        "--edge-margin",
        type=float,
        default=0.0,
        help="Inward side edge margin in m (0 = auto safe inset for oblique)",
    )
    p.add_argument(
        "--end-caps",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Add strictly-inside end-cap passes for forward-tilted cameras (default: on)",
    )
    p.add_argument("--sweep-angle", default="auto", help="Sweep heading deg or 'auto'")
    p.add_argument("--wp-spacing", type=float, default=0.0, help="Mid-leg WP spacing in m (0=corners)")
    args = p.parse_args()

    angle: Optional[float] = None
    if str(args.sweep_angle).strip().lower() not in ("", "auto"):
        angle = float(args.sweep_angle)

    plan = generate_coverage_plan(
        kml_path=args.kml,
        alt_m=args.alt,
        spacing_m=args.spacing,
        hfov_deg=args.hfov,
        overlap=args.overlap,
        sweep_angle_deg=angle,
        wp_spacing_m=args.wp_spacing,
        edge_margin_m=args.edge_margin,
        center_circle_ratio=args.center_circle_ratio,
        mount_pitch_deg=args.tilt,
        min_grazing_angle_deg=args.min_grazing_angle,
        max_usable_range_m=args.max_range,
        spacing_mode=args.spacing_mode,
        speed_mps=args.speed,
        fps=args.fps,
        min_det=args.min_det,
        end_caps=args.end_caps,
        camera_settings=cfg,
    )

    fp = plan.footprint
    hfov_src = "--hfov" if args.hfov is not None else cfg.source
    tilt_src = "--tilt" if args.tilt is not None else cfg.source
    grz_src = "--min-grazing-angle" if args.min_grazing_angle is not None else cfg.source

    print("=" * 68)
    print("  KML COVERAGE PLANNER (DYNAMIC TILT-AWARE)")
    print("=" * 68)
    print(f"  Input Boundary : {args.kml} ({len(plan.boundary_latlon)} vertices)")
    print(f"  Enclosed Area  : {plan.area_m2:.1f} m^2")
    print(f"  Survey Alt     : {args.alt:.1f} m | Sweep Angle: {plan.sweep_angle_deg:.1f} deg")
    if fp is not None:
        print(
            f"  Camera Model   : HFOV={fp.hfov_deg:.2f} deg ({hfov_src}) | "
            f"Tilt={fp.mount_pitch_deg:.1f} deg ({tilt_src}) | "
            f"MinGrazing={fp.min_grazing_angle_deg:.1f} deg ({grz_src})"
        )
        print(
            f"  Footprint      : ahead {fp.d_near_m:.2f}..{fp.d_far_m:.2f} m "
            f"(depth {fp.depth_m:.2f} m) | width near={fp.width_near_m:.2f} m, "
            f"mid={fp.width_mid_m:.2f} m, far={fp.width_far_m:.2f} m"
        )
    print(
        f"  Strip Spacing  : {plan.spacing_m:.2f} m ({plan.spacing_mode}, "
        f"worst-case ~{plan.min_frames_in_view:.1f} frames in view)"
    )
    print(
        f"  Strips / Caps  : {plan.strip_count} strips + {plan.end_cap_count} inside end-caps "
        f"-> {len(plan.waypoints_latlon)} waypoints"
    )
    print(f"  Total Distance : {plan.total_distance_m:.1f} m")
    print(f"  All Inside KML : {'YES' if plan.all_waypoints_inside else 'NO (CHECK!)'}")
    print("-" * 68)
    for i, (lat, lon) in enumerate(plan.waypoints_latlon, 1):
        extra = ""
        if i > 1:
            plat, plon = plan.waypoints_latlon[i - 2]
            d = _haversine_m(plat, plon, lat, lon)
            brg = _bearing_deg(plat, plon, lat, lon)
            extra = f" | leg={d:5.1f}m @ {brg:5.1f} deg"
        print(f"  WP {i:2d}: lat={lat:.7f}, lon={lon:.7f}{extra}")
    print("=" * 68)

    if args.out:
        out_path = export_waypoints_kml(
            plan.waypoints_latlon,
            args.out,
            alt_m=args.alt,
            doc_name=f"Sweep ({os.path.basename(args.kml)})",
        )
        print(f"[ok] Exported {len(plan.waypoints_latlon)} waypoints -> {out_path}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())

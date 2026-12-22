"""Estimate the camera mount angle from a flight that watched one motionless person.

Fly straight up and down (or around) near one standing person, then:
    python tools/fit_mount_angle.py --detections output/model_compare/yolo26m_1280.json \
        --flight 2026-12-18_11-13-59 --frames 198-265 416-588

With the right mount angle and field of view, every frame puts the person at the
same ground position. This searches for the values with the smallest scatter.
Telemetry comes from the flight's *.jsonl logs, one row per recorded frame.
"""

import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from src.geometry.raycast import latlon_to_metric_offsets  # noqa: E402
from src.geometry.transform import camera_to_ned_matrix  # noqa: E402

WIDTH, HEIGHT = 1280, 720


def load_frames(flight_dir, detections, ranges, min_conf):
    logs = {}
    for name in ("altitude", "attitude", "gps"):
        with open(os.path.join(flight_dir, name + ".jsonl")) as f:
            logs[name] = [json.loads(line) for line in f]
    origin = logs["gps"][0]
    rows = []
    for lo, hi in ranges:
        for i in range(lo, hi + 1):
            boxes = [b for b in detections.get(str(i), []) if b[4] >= min_conf]
            if len(boxes) != 1 or logs["attitude"][i]["using_defaults"]:
                continue
            x1, y1, x2, y2, _ = boxes[0]
            if y2 > HEIGHT - 4 or y1 < 4:
                continue  # cut off at the frame edge, so the feet are not where the box ends
            gps, att = logs["gps"][i], logs["attitude"][i]
            north, east = latlon_to_metric_offsets(
                origin["lat_deg"], origin["lon_deg"], gps["lat_deg"], gps["lon_deg"]
            )
            rows.append((
                (x1 + x2) / 2, y2, logs["altitude"][i]["altitude_agl_m"], north, east,
                att["yaw_deg"], att["pitch_deg"], att["roll_deg"],
            ))
    return np.array(rows)


def scatter(rows, tilt, hfov, alt_offset):
    """RMS distance (m) of the per-frame person positions from their median."""
    focal = (WIDTH / 2) / np.tan(np.radians(hfov) / 2)
    points = []
    for u, v, alt, north, east, yaw, pitch, roll in rows:
        ray = np.array([(u - WIDTH / 2) / focal, (v - HEIGHT / 2) / focal, 1.0])
        ned = camera_to_ned_matrix(yaw, pitch, roll, tilt) @ ray
        if ned[2] <= 0.05:
            return np.inf, None
        s = (alt + alt_offset) / ned[2]
        points.append((north + s * ned[0], east + s * ned[1]))
    points = np.array(points)
    centre = np.median(points, axis=0)
    return float(np.sqrt(((points - centre) ** 2).sum(axis=1).mean())), points


def best(rows, tilts, hfovs, offsets):
    return min(
        ((scatter(rows, t, h, o)[0], t, h, o) for t in tilts for h in hfovs for o in offsets),
        key=lambda r: r[0],
    )


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--detections", required=True, help="JSON written by compare_models.py")
    ap.add_argument("--flight", required=True, help="folder name under output/")
    ap.add_argument("--frames", nargs="+", required=True, help="ranges such as 198-265")
    ap.add_argument("--hfov", type=float, help="fix the field of view instead of fitting it")
    ap.add_argument("--min-conf", type=float, default=0.4)
    args = ap.parse_args()

    with open(args.detections) as f:
        detections = json.load(f)[args.flight]
    ranges = [tuple(map(int, r.split("-"))) for r in args.frames]
    rows = load_frames(os.path.join("output", args.flight), detections, ranges, args.min_conf)
    if len(rows) < 20:
        sys.exit(f"Only {len(rows)} usable frames; need at least 20.")
    print(f"{len(rows)} frames, altitude {rows[:, 2].min():.1f} to {rows[:, 2].max():.1f} m")

    hfovs = [args.hfov] if args.hfov else np.arange(56, 111, 3)
    _, t, h, o = best(rows, np.arange(-90, -4, 3), hfovs, np.arange(-2, 2.1, 0.5))
    hfovs = [args.hfov] if args.hfov else np.arange(h - 3, h + 3.1, 0.5)
    rms, t, h, o = best(rows, np.arange(t - 3, t + 3.1, 0.5), hfovs, np.arange(o - 0.5, o + 0.51, 0.1))

    print(f"best fit : tilt {t:.1f} deg, hfov {h:.1f} deg, altitude offset {o:+.1f} m, scatter {rms:.2f} m")
    for label, tilt in (("straight down (-90)", -90.0), ("fitted tilt", t)):
        print(f"  {label:<20} scatter {scatter(rows, tilt, h, 0.0)[0]:.2f} m (no altitude offset)")


if __name__ == "__main__":
    main()

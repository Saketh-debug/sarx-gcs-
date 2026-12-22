"""Summarise one run folder: how much the tags, GPS and height scatter, and the error.

    python3 tools/tag_report.py output/<run>                        # tag scatter by heading
    python3 tools/tag_report.py output/<run> --truth LAT,LON        # error against a surveyed point
    python3 tools/tag_report.py output/<run> --still                # drone not moving: GPS and height
    python3 tools/tag_report.py output/<run> --heights              # height over the run

--truth keeps only tags within --near metres of the point, so use it with one person.
Uses detections.jsonl for tags and gps.jsonl / altitude.jsonl for --still.
"""

import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from src.geometry.raycast import latlon_to_metric_offsets  # noqa: E402

COMPASS = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"]


def read(path):
    if not os.path.isfile(path):
        sys.exit(f"Missing {path}")
    with open(path) as f:
        return [json.loads(line) for line in f]


def offsets(origin, lats, lons):
    return np.array([latlon_to_metric_offsets(*origin, a, o) for a, o in zip(lats, lons)])


def summarise(label, ne, truth_given):
    centre = ne.mean(axis=0)
    spread = np.hypot(*(ne - centre).T)
    line = f"  {label:<14} n={len(ne):4d}  scatter median {np.median(spread):.2f} m, 95% {np.percentile(spread, 95):.2f} m"
    if truth_given:
        err = np.hypot(*ne.T)
        line += (f" | mean offset N {centre[0]:+.2f} E {centre[1]:+.2f}"
                 f" | error median {np.median(err):.2f} m, 95% {np.percentile(err, 95):.2f} m")
    else:
        line += f" | centre N {centre[0]:+.2f} E {centre[1]:+.2f}"
    print(line)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", help="run folder, e.g. output/2026-12-23_10-00-00")
    ap.add_argument("--truth", help="surveyed position as LAT,LON")
    ap.add_argument("--near", type=float, default=5.0, help="with --truth, ignore tags further than this (m)")
    ap.add_argument("--still", action="store_true", help="report GPS and height scatter for a parked drone")
    ap.add_argument("--heights", action="store_true", help="list the height over the run")
    args = ap.parse_args()
    if args.heights:
        rows = read(os.path.join(args.run, "altitude.jsonl"))
        step = max(1, len(rows) // 40)
        print(f"{len(rows)} height rows, showing every {step}:")
        for i in range(0, len(rows), step):
            note = "  (default, not measured)" if rows[i]["using_defaults"] else ""
            print(f"  row {i:6d}: {rows[i]['altitude_agl_m']:6.2f} m{note}")
        return
    truth = tuple(map(float, args.truth.split(","))) if args.truth else None

    if args.still:
        gps = [r for r in read(os.path.join(args.run, "gps.jsonl")) if not r["using_defaults"]]
        if not gps:
            sys.exit("No rows with a real GPS fix.")
        lats, lons = [r["lat_deg"] for r in gps], [r["lon_deg"] for r in gps]
        origin = truth or (float(np.mean(lats)), float(np.mean(lons)))
        summarise("GPS", offsets(origin, lats, lons), truth is not None)
        alt = [r["altitude_agl_m"] for r in read(os.path.join(args.run, "altitude.jsonl")) if not r["using_defaults"]]
        if alt:
            print(f"  height         mean {np.mean(alt):.2f} m, min {min(alt):.2f}, max {max(alt):.2f}, std {np.std(alt):.2f}")
        return

    rows = [r for r in read(os.path.join(args.run, "detections.jsonl")) if r["human_lat_deg"] is not None]
    if not rows:
        sys.exit("No tagged detections in this run.")
    origin = truth or (rows[0]["human_lat_deg"], rows[0]["human_lon_deg"])
    ne = offsets(origin, [r["human_lat_deg"] for r in rows], [r["human_lon_deg"] for r in rows])
    if truth:
        keep = np.hypot(*ne.T) <= args.near
        rows, ne = [r for r, k in zip(rows, keep) if k], ne[keep]
        if not rows:
            sys.exit(f"No tags within {args.near} m of the surveyed point.")
    else:
        print("Without --truth every tag is pooled, so this is only meaningful with one still person.")

    summarise("all", ne, truth is not None)
    sector = np.array([int(((r["yaw_deg"] + 22.5) % 360) // 45) for r in rows])
    print("By drone heading:")
    for s in sorted(set(sector)):
        summarise(f"heading {COMPASS[s]}", ne[sector == s], truth is not None)
    alt = np.array([r["altitude_agl_m"] for r in rows])
    print("By height:")
    for lo, hi in ((0, 10), (10, 15), (15, 25), (25, 200)):
        band = (alt >= lo) & (alt < hi)
        if band.any():
            summarise(f"{lo}-{hi} m", ne[band], truth is not None)


if __name__ == "__main__":
    main()

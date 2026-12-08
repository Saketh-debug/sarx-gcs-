"""
End-to-End Synthetic Simulation and Benchmark
Simulates a scout drone lawnmower flight over a 10-hectare disaster zone
with 8 virtual survivors at known ground-truth locations, measuring
localization RMSE, duplicate rate, and detection recall.
"""

import os
import math
import argparse
from typing import List, Dict, Tuple
import numpy as np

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


def generate_virtual_survivors(
    origin_lat: float,
    origin_lon: float,
    num_survivors: int = 8,
    area_size_m: float = 280.0,
) -> List[Dict[str, float]]:
    """Places virtual survivors across the disaster field."""
    np.random.seed(101)
    survivors = []
    # Pre-determined spatial spread across lawnmower lanes
    x_offsets = np.linspace(25.0, area_size_m - 25.0, num_survivors)
    y_offsets = [50.0, 220.0, 110.0, 260.0, 75.0, 180.0, 240.0, 130.0]

    for i in range(num_survivors):
        x_m = float(x_offsets[i])
        y_m = float(y_offsets[i % len(y_offsets)])
        lat, lon = metric_offsets_to_latlon(origin_lat, origin_lon, y_m, x_m)
        survivors.append({
            "id": i + 1,
            "north_m": y_m,
            "east_m": x_m,
            "latitude": lat,
            "longitude": lon,
        })
    return survivors


def run_simulation(
    camera_tilt_deg: float = -45.0,
    altitude_m: float = 25.0,
    dedup_radius_m: float = 10.0,
    min_track_frames: int = 5,
    pixel_noise_std: float = 1.5,
    output_dir: str = "output",
):
    os.makedirs(output_dir, exist_ok=True)

    origin_lat = 17.385044
    origin_lon = 78.486671

    # 1. Initialize Drone & Camera
    camera = CameraModel(width=1920, height=1080, hfov_deg=120.0)
    engine = RayCastEngine(
        camera=camera,
        mount_pitch_deg=camera_tilt_deg,
        max_usable_range_m=65.0,  # Filter out extreme long-range detections with high GDOP
        min_grazing_angle_deg=15.0, # Require at least 15 deg grazing angle
    )

    # 2. Setup Trajectory & Ground Truth
    sim_flight = SyntheticFlightSimulator(
        origin_lat=origin_lat,
        origin_lon=origin_lon,
        altitude_agl_m=altitude_m,
        flight_speed_mps=6.0,
        swath_spacing_m=35.0,
        area_width_m=300.0,
        area_length_m=300.0,
        fps=10.0,
    )
    telemetry_stream = sim_flight.get_all_telemetry()
    ground_truth = generate_virtual_survivors(origin_lat, origin_lon, num_survivors=8)

    # 3. Initialize Tracker & Deduplication Registry
    tracker = MultiObjectTracker(iou_threshold=0.2, min_hits_to_confirm=min_track_frames, anchor_mode="bottom_center")
    survivor_table = GlobalSurvivorTable(
        dedup_radius_m=16.0,  # Tuned to measured localization error threshold
        min_detections_to_confirm=min_track_frames,
        alpha_ema=0.25,
    )

    print("\n" + "=" * 80)
    print(" NIDAR SCOUT DRONE SIMULATION BENCHMARK")
    print(f" Area: 10 Hectares (300m x 300m) | Altitude: {altitude_m}m | Tilt: {camera_tilt_deg}°")
    print(f" Flight Steps: {len(telemetry_stream)} frames (~{len(telemetry_stream)/10:.1f}s)")
    print(f" Ground Truth Survivors: {len(ground_truth)}")
    print("=" * 80)

    # 4. Step-by-Step Flight Simulation
    for frame_idx, telem in enumerate(telemetry_stream):
        detections: List[Detection] = []

        # Check visibility for each virtual survivor
        for person in ground_truth:
            pixel = engine.ground_point_to_pixel(
                target_lat=person["latitude"],
                target_lon=person["longitude"],
                telemetry=telem,
                custom_mount_pitch_deg=camera_tilt_deg,
            )
            if pixel is None:
                continue

            u, v = pixel
            # Check inside camera field of view with margin
            if 0 <= u <= camera.width and 0 <= v <= camera.height:
                # Approximate person height in pixels based on slant distance
                slant_range = math.sqrt(telem.altitude_agl**2 + (u - camera.cx)**2 * 0.01)
                px_height = max(15.0, min(80.0, (1.7 * camera.fy) / max(10.0, slant_range * 0.5)))
                px_width = px_height * 0.35

                # Add sensor pixel noise
                u_noisy = u + np.random.normal(0, pixel_noise_std)
                v_noisy = v + np.random.normal(0, pixel_noise_std)

                bbox = BoundingBox(
                    xmin=u_noisy - px_width / 2.0,
                    ymin=v_noisy - px_height,
                    xmax=u_noisy + px_width / 2.0,
                    ymax=v_noisy,  # Feet at (u, v)
                    confidence=0.85 + np.random.uniform(-0.1, 0.1),
                )
                detections.append(Detection(
                    bbox=bbox,
                    frame_idx=frame_idx,
                    timestamp=telem.timestamp,
                ))

        # Update multi-object tracker
        active_tracks = tracker.update(detections, frame_idx)

        # For confirmed tracks, estimate ground geotag and update deduplication registry
        for track in active_tracks:
            # Use smoothed foot coordinates
            foot_u, foot_v = track.smooth_u, track.smooth_v
            geotag = engine.pixel_to_geotag(
                u=foot_u,
                v=foot_v,
                telemetry=telem,
                custom_mount_pitch_deg=camera_tilt_deg,
            )
            if geotag:
                survivor_table.process_geotag(
                    geotag=geotag,
                    timestamp=telem.timestamp,
                    track_id=track.track_id,
                    track_length=track.total_frames,
                )

    # 5. Evaluate Metrics
    confirmed_survivors = survivor_table.get_confirmed_survivors()
    num_gt = len(ground_truth)
    num_detected = len(confirmed_survivors)

    errors_m = []
    matched_gt = set()

    for est in confirmed_survivors:
        # Find closest ground truth survivor
        best_dist = float('inf')
        best_gt_id = None
        for gt in ground_truth:
            d = distance_between_latlon_m(est.latitude, est.longitude, gt["latitude"], gt["longitude"])
            if d < best_dist:
                best_dist = d
                best_gt_id = gt["id"]

        if best_dist < 25.0:  # Valid match threshold
            matched_gt.add(best_gt_id)
            errors_m.append(best_dist)

    rmse = math.sqrt(np.mean([e**2 for e in errors_m])) if errors_m else float('nan')
    mean_error = float(np.mean(errors_m)) if errors_m else float('nan')
    max_error = float(np.max(errors_m)) if errors_m else float('nan')
    duplicate_count = max(0, num_detected - len(matched_gt))
    duplicate_rate = (duplicate_count / num_detected * 100.0) if num_detected > 0 else 0.0
    missed_count = num_gt - len(matched_gt)

    print("\n" + "=" * 80)
    print(" SIMULATION BENCHMARK RESULTS")
    print("=" * 80)
    print(f" True Survivors in Field    : {num_gt}")
    print(f" Confirmed Targets Detected : {num_detected}")
    print(f" Correct Matches            : {len(matched_gt)} / {num_gt} ({len(matched_gt)/num_gt*100:.1f}%)")
    print(f" Missed Survivors           : {missed_count}")
    print(f" Duplicate Targets Flagged  : {duplicate_count} ({duplicate_rate:.1f}%)")
    print(f" Mean Localization Error    : {mean_error:.2f} meters")
    print(f" RMSE Localization Error    : {rmse:.2f} meters")
    print(f" Maximum Error              : {max_error:.2f} meters")
    print("=" * 80)

    # Save summary report & GeoJSON
    geojson_data = survivor_table.export_geojson()
    geojson_path = os.path.join(output_dir, "survivors_detected.geojson")
    with open(geojson_path, "w") as f:
        f.write(geojson_data)
    print(f"[+] Exported confirmed survivor GeoJSON to: {geojson_path}")

    # Generate 2D Map Visualization
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        fig, ax = plt.subplots(figsize=(10, 10))
        # Plot flight trajectory
        flight_e = [latlon_to_metric_offsets(origin_lat, origin_lon, t.latitude, t.longitude)[1] for t in telemetry_stream]
        flight_n = [latlon_to_metric_offsets(origin_lat, origin_lon, t.latitude, t.longitude)[0] for t in telemetry_stream]
        ax.plot(flight_e, flight_n, color="#7f7f7f", linestyle="--", alpha=0.5, label="Scout Flight Path")

        # Plot ground truth survivors
        gt_e = [gt["east_m"] for gt in ground_truth]
        gt_n = [gt["north_m"] for gt in ground_truth]
        ax.scatter(gt_e, gt_n, color="blue", marker="o", s=120, edgecolors="black", label="True Survivors (Ground Truth)", zorder=5)

        for gt in ground_truth:
            ax.annotate(f"GT-{gt['id']}", (gt["east_m"] + 3, gt["north_m"] + 3), fontsize=9, color="blue", fontweight="bold")

        # Plot estimated survivor locations
        est_e = [latlon_to_metric_offsets(origin_lat, origin_lon, s.latitude, s.longitude)[1] for s in confirmed_survivors]
        est_n = [latlon_to_metric_offsets(origin_lat, origin_lon, s.latitude, s.longitude)[0] for s in confirmed_survivors]
        ax.scatter(est_e, est_n, color="red", marker="x", s=140, linewidths=2.5, label="Scout Geotag Estimate", zorder=6)

        for s in confirmed_survivors:
            dn, de = latlon_to_metric_offsets(origin_lat, origin_lon, s.latitude, s.longitude)
            ax.annotate(f"S-{s.survivor_id} ({s.detection_count}f)", (de + 3, dn - 7), fontsize=9, color="red", fontweight="bold")

        ax.set_title(f"NIDAR RescueSwarm: Scout Survey Benchmark\nMean Error: {mean_error:.2f}m | Duplicates: {duplicate_count}", fontsize=13, fontweight="bold")
        ax.set_xlabel("Relative East Offset (meters)", fontsize=11)
        ax.set_ylabel("Relative North Offset (meters)", fontsize=11)
        ax.set_xlim(-20, 320)
        ax.set_ylim(-20, 320)
        ax.grid(True, linestyle=":", alpha=0.6)
        ax.legend(loc="upper right", frameon=True)

        map_path = os.path.join(output_dir, "survey_simulation_map.png")
        plt.savefig(map_path, dpi=200, bbox_inches="tight")
        print(f"[+] 2D Survey Map plot saved to: {map_path}")
    except Exception as e:
        print(f"[!] Map visualization skipped: {e}")

    return {
        "num_gt": num_gt,
        "num_detected": num_detected,
        "matched": len(matched_gt),
        "mean_error_m": mean_error,
        "rmse_m": rmse,
        "duplicate_count": duplicate_count,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Run synthetic geotagging simulation")
    parser.add_argument("--tilt", type=float, default=-45.0, help="Camera tilt angle in degrees")
    parser.add_argument("--alt", type=float, default=25.0, help="Flight altitude AGL in meters")
    parser.add_argument("--out", type=str, default="output", help="Output directory")
    args = parser.parse_args()

    run_simulation(camera_tilt_deg=args.tilt, altitude_m=args.alt, output_dir=args.out)

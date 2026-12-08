"""
Camera Tilt Angle Optimization & Trade-off Analyzer

Evaluates camera mount pitch angles from -15° (shallow forward) to -90° (nadir)
across multiple altitudes, measuring:
1. Ground Footprint Area (m²) and survey swath width
2. Error Sensitivity (meters shifted per degree of drone pitch jitter)
3. Ground Sampling Distance (GSD) & Person Pixel Height (for YOLO26n detection recall)
4. Time-in-View (seconds a survivor remains in frame at cruise speed)
"""

import os
import sys
import math
import argparse
from typing import Dict, List, Tuple
import numpy as np

# Add project root to sys.path
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from src.core.types import Telemetry
from src.geometry.camera import CameraModel
from src.geometry.raycast import RayCastEngine


def analyze_angle(
    engine: RayCastEngine,
    mount_pitch_deg: float,
    altitude_m: float = 25.0,
    flight_speed_mps: float = 6.0,
    fps: float = 15.0,
    human_height_m: float = 1.7,
) -> Dict[str, float]:
    """
    Computes geometric metrics for a single camera mount angle at a given altitude.
    """
    cam = engine.camera
    telem = Telemetry(
        timestamp=0.0,
        latitude=12.9716,
        longitude=77.5946,
        altitude_agl=altitude_m,
        yaw_deg=0.0,
        pitch_deg=0.0,
        roll_deg=0.0,
    )

    # 1. Intersect center ray
    center_tag = engine.pixel_to_geotag(cam.cx, cam.cy, telem, custom_mount_pitch_deg=mount_pitch_deg)
    d_center = center_tag.distance_from_drone_m if center_tag else float('nan')

    # 2. Intersect bottom ray (near edge of view)
    bottom_tag = engine.pixel_to_geotag(cam.cx, cam.height - 1, telem, custom_mount_pitch_deg=mount_pitch_deg)
    d_near = bottom_tag.distance_from_drone_m if bottom_tag else float('nan')

    # 3. Intersect top ray (far edge of view)
    top_tag = engine.pixel_to_geotag(cam.cx, 0, telem, custom_mount_pitch_deg=mount_pitch_deg)
    d_far = top_tag.distance_from_drone_m if top_tag else engine.max_usable_range_m

    # Ground longitudinal coverage (along flight path)
    longitudinal_coverage = d_far - d_near if not (math.isnan(d_far) or math.isnan(d_near)) else float('nan')

    # 4. Swath width (lateral coverage across flight path at center distance)
    # Project left-center and right-center pixels
    left_tag = engine.pixel_to_geotag(0, cam.cy, telem, custom_mount_pitch_deg=mount_pitch_deg)
    right_tag = engine.pixel_to_geotag(cam.width - 1, cam.cy, telem, custom_mount_pitch_deg=mount_pitch_deg)
    if left_tag and right_tag:
        swath_width = abs(right_tag.east_offset_m - left_tag.east_offset_m)
    else:
        swath_width = 2.0 * d_center * math.tan(cam.hfov_rad / 2.0) if not math.isnan(d_center) else float('nan')

    # Approximate ground footprint area
    footprint_area = longitudinal_coverage * swath_width if not (math.isnan(longitudinal_coverage) or math.isnan(swath_width)) else float('nan')

    # 5. Error sensitivity: Shift in center ground position for a 1.0 deg drone pitch jitter
    telem_pitch_perturbed = Telemetry(
        timestamp=0.0,
        latitude=telem.latitude,
        longitude=telem.longitude,
        altitude_agl=altitude_m,
        yaw_deg=0.0,
        pitch_deg=1.0,  # 1 degree pitch perturbation
        roll_deg=0.0,
    )
    center_tag_perturbed = engine.pixel_to_geotag(cam.cx, cam.cy, telem_pitch_perturbed, custom_mount_pitch_deg=mount_pitch_deg)
    if center_tag and center_tag_perturbed:
        error_per_deg_pitch = abs(center_tag_perturbed.north_offset_m - center_tag.north_offset_m)
    else:
        error_per_deg_pitch = float('nan')

    # 6. Person pixel height at center distance
    # GSD_y = (d_slant / fy)
    slant_range = math.sqrt(altitude_m**2 + d_center**2) if not math.isnan(d_center) else float('nan')
    if not math.isnan(slant_range) and slant_range > 0:
        grazing_rad = math.asin(altitude_m / slant_range)
        # Projected height in pixels
        person_pixel_height = (human_height_m * math.sin(grazing_rad) * cam.fy) / slant_range
    else:
        person_pixel_height = float('nan')

    # 7. Time in view at flight speed
    if not math.isnan(longitudinal_coverage) and longitudinal_coverage > 0:
        time_in_view_sec = longitudinal_coverage / flight_speed_mps
        frames_in_view = time_in_view_sec * fps
    else:
        time_in_view_sec = float('nan')
        frames_in_view = float('nan')

    return {
        "mount_pitch_deg": mount_pitch_deg,
        "d_center_m": d_center,
        "d_near_m": d_near,
        "d_far_m": d_far,
        "swath_width_m": swath_width,
        "footprint_area_m2": footprint_area,
        "error_per_deg_pitch_m": error_per_deg_pitch,
        "person_pixel_height": person_pixel_height,
        "time_in_view_sec": time_in_view_sec,
        "frames_in_view": frames_in_view,
    }


def run_angle_analysis(
    angles: List[float] = [-15.0, -25.0, -30.0, -45.0, -60.0, -75.0, -90.0],
    altitudes: List[float] = [20.0, 25.0, 35.0],
    output_dir: str = "output",
):
    os.makedirs(output_dir, exist_ok=True)
    cam = CameraModel(width=1920, height=1080, hfov_deg=120.0)
    engine = RayCastEngine(camera=cam, max_usable_range_m=120.0, min_grazing_angle_deg=8.0)

    print("\n" + "=" * 90)
    print(" CAMERA TILT ANGLE TRADE-OFF ANALYSIS (120° HFOV, 1080p, Drone Speed = 6.0 m/s)")
    print("=" * 90)

    for alt in altitudes:
        print(f"\n---> FLIGHT ALTITUDE AGL: {alt:.1f} meters")
        print("-" * 90)
        print(f"{'Tilt (deg)':<10} | {'Center Dist':<11} | {'Swath W':<9} | {'Area (m²)':<10} | {'Pitch Err/°':<11} | {'Person H (px)':<13} | {'Time in View'}")
        print("-" * 90)

        for ang in angles:
            res = analyze_angle(engine, mount_pitch_deg=ang, altitude_m=alt)
            area_str = f"{res['footprint_area_m2']:>8.0f}" if not math.isnan(res['footprint_area_m2']) else "   LIMIT"
            err_str = f"{res['error_per_deg_pitch_m']:>8.2f} m" if not math.isnan(res['error_per_deg_pitch_m']) else "   LIMIT"
            px_str = f"{res['person_pixel_height']:>8.1f} px" if not math.isnan(res['person_pixel_height']) else "     N/A"
            time_str = f"{res['time_in_view_sec']:>5.1f} s ({res['frames_in_view']:>4.0f} f)" if not math.isnan(res['time_in_view_sec']) else "    N/A"

            print(f"{ang:>8.1f}° | {res['d_center_m']:>8.1f} m  | {res['swath_width_m']:>6.1f} m | {area_str}   | {err_str}   | {px_str}   | {time_str}")

    # Generate Matplotlib plots if available
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        plt.style.use("seaborn-v0_8-whitegrid" if "seaborn-v0_8-whitegrid" in plt.style.available else "default")
        fig, axs = plt.subplots(2, 2, figsize=(14, 10))
        fig.suptitle("Camera Mount Angle Trade-offs (120° FOV, 1080p, Speed = 6 m/s)", fontsize=16, fontweight="bold")

        sweep_angles = np.linspace(-15.0, -90.0, 31)
        colors = {20.0: "#1f77b4", 25.0: "#2ca02c", 35.0: "#d62728"}

        for alt in altitudes:
            c_dists, errs, pxs, times = [], [], [], []
            for ang in sweep_angles:
                r = analyze_angle(engine, mount_pitch_deg=ang, altitude_m=alt)
                c_dists.append(r["d_center_m"])
                errs.append(r["error_per_deg_pitch_m"])
                pxs.append(r["person_pixel_height"])
                times.append(r["time_in_view_sec"])

            # 1. Error Sensitivity
            axs[0, 0].plot(sweep_angles, errs, label=f"Alt = {alt}m", color=colors[alt], linewidth=2)
            # 2. Person Pixel Height
            axs[0, 1].plot(sweep_angles, pxs, label=f"Alt = {alt}m", color=colors[alt], linewidth=2)
            # 3. Time in View
            axs[1, 0].plot(sweep_angles, times, label=f"Alt = {alt}m", color=colors[alt], linewidth=2)
            # 4. Center Ground Distance
            axs[1, 1].plot(sweep_angles, c_dists, label=f"Alt = {alt}m", color=colors[alt], linewidth=2)

        # Plot formatting
        axs[0, 0].set_title("Localization Error Sensitivity (m per 1° pitch jitter)")
        axs[0, 0].set_xlabel("Camera Mount Tilt (deg, -90° = Nadir)")
        axs[0, 0].set_ylabel("Error Shift (meters)")
        axs[0, 0].legend()
        axs[0, 0].grid(True)

        axs[0, 1].set_title("Person Height in Frame (pixels)")
        axs[0, 1].axhline(y=20, color='r', linestyle='--', label='YOLO26n Min Reliable Threshold (20px)')
        axs[0, 1].set_xlabel("Camera Mount Tilt (deg)")
        axs[0, 1].set_ylabel("Height (px)")
        axs[0, 1].legend()
        axs[0, 1].grid(True)

        axs[1, 0].set_title("Target Time-in-View at 6 m/s (seconds)")
        axs[1, 0].set_xlabel("Camera Mount Tilt (deg)")
        axs[1, 0].set_ylabel("Seconds")
        axs[1, 0].legend()
        axs[1, 0].grid(True)

        axs[1, 1].set_title("Lookahead Center Distance (meters)")
        axs[1, 1].set_xlabel("Camera Mount Tilt (deg)")
        axs[1, 1].set_ylabel("Ground Distance (meters)")
        axs[1, 1].legend()
        axs[1, 1].grid(True)

        plt.tight_layout()
        plot_path = os.path.join(output_dir, "camera_angle_tradeoffs.png")
        plt.savefig(plot_path, dpi=200)
        print(f"\n[+] Visualization chart saved to: {plot_path}")
    except Exception as e:
        print(f"\n[!] Plot generation skipped: {e}")

    print("\n" + "=" * 90)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Analyze camera angle trade-offs")
    parser.add_argument("--out", type=str, default="output", help="Directory for output chart")
    args = parser.parse_args()
    run_angle_analysis(output_dir=args.out)

"""The sweep planner must use the camera's lens angle when --hfov is not given."""

import os
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "pi_scripts"))
sys.path.insert(0, os.path.join(ROOT, "common"))

import remote_cmd_codec as rc  # noqa: E402
from kml_coverage import (  # noqa: E402
    FALLBACK_HFOV_DEG,
    _point_in_polygon,
    _meters_per_deg,
    compute_auto_spacing_m,
    compute_ground_footprint,
    default_hfov_deg,
    generate_coverage_plan,
    load_camera_settings,
)

# fx = 640 on a 1280 px wide image is exactly 90 degrees
CALIBRATION = "image_width: 1280\nK: [[640.0, 0, 640], [0, 640.0, 360], [0, 0, 1]]\n"


def make_geo_dir(root, calibration_file, write_calibration=True):
    os.makedirs(os.path.join(root, "config"))
    with open(os.path.join(root, "config", "scout_config.yaml"), "w") as f:
        f.write(f"camera:\n  width: 1280\n  hfov_deg: 70.0\n  calibration_file: {calibration_file}\n")
    if write_calibration:
        with open(os.path.join(root, "cal.yaml"), "w") as f:
            f.write(CALIBRATION)
    return root


class TestSweepHfov(unittest.TestCase):
    def test_calibration_file_comes_first(self):
        with tempfile.TemporaryDirectory() as tmp:
            hfov, source = default_hfov_deg(make_geo_dir(tmp, "cal.yaml"))
        self.assertAlmostEqual(hfov, 90.0)
        self.assertEqual(source, "cal.yaml")

    def test_config_value_without_calibration(self):
        with tempfile.TemporaryDirectory() as tmp:
            result = default_hfov_deg(make_geo_dir(tmp, "null", write_calibration=False))
        self.assertEqual(result, (70.0, "scout_config.yaml"))

    def test_fallback_when_nothing_is_readable(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertEqual(default_hfov_deg(tmp), (FALLBACK_HFOV_DEG, "fallback"))

    def test_repo_camera_is_picked_up(self):
        cfg = load_camera_settings()
        self.assertEqual(cfg.source, "scout_config.yaml")
        self.assertAlmostEqual(cfg.hfov_deg, 54.95)
        self.assertAlmostEqual(cfg.mount_pitch_deg, -45.0)
        self.assertAlmostEqual(cfg.min_grazing_angle_deg, 25.0)
        self.assertEqual(compute_auto_spacing_m(10.0), compute_auto_spacing_m(10.0, hfov_deg=cfg.hfov_deg))

    def test_oblique_footprint_matches_raycast_engine(self):
        sys.path.insert(0, os.path.join(ROOT, "geotag_vid_detection"))
        try:
            from src.core.types import Telemetry
            from src.geometry.camera import CameraModel
            from src.geometry.raycast import RayCastEngine
        except ImportError:
            self.skipTest("geometry dependencies not installed")

        cam = CameraModel(width=1280, height=720, hfov_deg=54.95)
        eng = RayCastEngine(camera=cam, mount_pitch_deg=-45.0, max_usable_range_m=75.0, min_grazing_angle_deg=25.0)
        telem = Telemetry(0.0, 17.5194, 78.3665, 10.0, yaw_deg=0.0, pitch_deg=0.0, roll_deg=0.0)
        near = eng.pixel_to_geotag(cam.cx, cam.height - 1, telem)
        mid = eng.pixel_to_geotag(cam.cx, cam.cy, telem)
        far = eng.pixel_to_geotag(cam.cx, 0, telem)
        bl = eng.pixel_to_geotag(0, cam.height - 1, telem)
        br = eng.pixel_to_geotag(cam.width - 1, cam.height - 1, telem)

        fp = compute_ground_footprint(
            alt_m=10.0, hfov_deg=54.95, mount_pitch_deg=-45.0,
            min_grazing_angle_deg=25.0, max_usable_range_m=75.0,
            width_px=1280, height_px=720,
        )
        self.assertAlmostEqual(fp.d_near_m, near.north_offset_m, delta=0.1)
        self.assertAlmostEqual(fp.d_mid_m, mid.north_offset_m, delta=0.1)
        self.assertAlmostEqual(fp.d_far_m, far.north_offset_m, delta=0.1)
        self.assertAlmostEqual(fp.width_near_m, abs(br.east_offset_m - bl.east_offset_m), delta=0.2)
        self.assertFalse(fp.is_nadir)

    def test_dynamic_spacing_modes_and_frames_guarantee(self):
        bal = compute_auto_spacing_m(
            10.0, hfov_deg=54.95, mount_pitch_deg=-45.0,
            min_grazing_angle_deg=25.0, overlap=0.25, spacing_mode="balanced",
            speed_mps=3.0, fps=6.0, min_det=3,
        )
        cons = compute_auto_spacing_m(
            10.0, hfov_deg=54.95, mount_pitch_deg=-45.0,
            min_grazing_angle_deg=25.0, overlap=0.25, spacing_mode="conservative",
            speed_mps=3.0, fps=6.0, min_det=3,
        )
        nadir = compute_auto_spacing_m(
            10.0, hfov_deg=54.95, mount_pitch_deg=-90.0,
            min_grazing_angle_deg=45.0, overlap=0.25,
        )
        self.assertGreater(bal, cons)
        self.assertGreater(cons, nadir)
        # Linear scaling with altitude
        bal_20 = compute_auto_spacing_m(
            20.0, hfov_deg=54.95, mount_pitch_deg=-45.0,
            min_grazing_angle_deg=25.0, overlap=0.25, spacing_mode="balanced",
            speed_mps=3.0, fps=6.0, min_det=3,
        )
        self.assertAlmostEqual(bal_20, 2.0 * bal, delta=0.2)

    def test_all_waypoints_strictly_inside_and_end_caps(self):
        # 100m x 80m rectangle
        kml = """<?xml version="1.0" encoding="UTF-8"?>
<kml xmlns="http://www.opengis.net/kml/2.2"><Document><Placemark><Polygon>
<outerBoundaryIs><LinearRing><coordinates>
78.3660,17.5190,0 78.36694,17.5190,0 78.36694,17.51972,0 78.3660,17.51972,0 78.3660,17.5190,0
</coordinates></LinearRing></outerBoundaryIs></Polygon></Placemark></Document></kml>"""
        # Concave U-shape polygon
        u_kml = """<?xml version="1.0" encoding="UTF-8"?>
<kml xmlns="http://www.opengis.net/kml/2.2"><Document><Placemark><Polygon>
<outerBoundaryIs><LinearRing><coordinates>
78.3660,17.5190,0 78.3670,17.5190,0 78.3670,17.5199,0 78.3667,17.5199,0
78.3667,17.5193,0 78.3663,17.5193,0 78.3663,17.5199,0 78.3660,17.5199,0 78.3660,17.5190,0
</coordinates></LinearRing></outerBoundaryIs></Polygon></Placemark></Document></kml>"""
        for label, content in (("rect", kml), ("concave_u", u_kml)):
            with tempfile.NamedTemporaryFile("w", suffix=".kml", delete=False) as tf:
                tf.write(content)
                path = tf.name
            try:
                plan_obl = generate_coverage_plan(path, alt_m=10.0, overlap=0.25)
                self.assertTrue(plan_obl.all_waypoints_inside, f"{label} oblique waypoint outside")
                self.assertGreaterEqual(plan_obl.end_cap_count, 2, f"{label} should add inside end-caps")
                self.assertGreaterEqual(plan_obl.min_frames_in_view, 6.0)

                plan_nad = generate_coverage_plan(path, alt_m=10.0, overlap=0.25, mount_pitch_deg=-90.0)
                self.assertTrue(plan_nad.all_waypoints_inside, f"{label} nadir waypoint outside")
                self.assertEqual(plan_nad.end_cap_count, 0)
            finally:
                os.remove(path)

    def test_explicit_hfov_still_wins(self):
        self.assertLess(compute_auto_spacing_m(10.0, hfov_deg=50.0), compute_auto_spacing_m(10.0, hfov_deg=90.0))

    def test_launcher_defaults_do_not_force_an_hfov(self):
        for spec in (rc.SCOUT_SWEEP_FLAG_SPEC, rc.PAYLOAD_DELIVERY_FLAG_SPEC):
            default = next(item[3] for item in spec if item[0] == "--hfov")
            self.assertEqual(rc.build_flag_args(spec, {"--hfov": default}), [])
        for flag in ("--tilt", "--min-grazing-angle", "--max-range", "--center-circle-ratio"):
            default = next(item[3] for item in rc.SCOUT_SWEEP_FLAG_SPEC if item[0] == flag)
            self.assertEqual(rc.build_flag_args(rc.SCOUT_SWEEP_FLAG_SPEC, {flag: default}), [])


if __name__ == "__main__":
    unittest.main()

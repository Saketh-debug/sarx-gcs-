"""
Unit Tests for 3D Geometry and Ray-Casting Engine
"""

import unittest
import math
import numpy as np

from src.core.types import Telemetry
from src.geometry.camera import CameraModel
from src.geometry.transform import (
    camera_to_body_matrix,
    body_to_ned_matrix,
    camera_to_ned_matrix,
)
from src.geometry.raycast import (
    RayCastEngine,
    metric_offsets_to_latlon,
    latlon_to_metric_offsets,
)


class TestGeometryMath(unittest.TestCase):

    def setUp(self):
        # 1080p camera with 120 deg HFOV
        self.camera = CameraModel(width=1920, height=1080, hfov_deg=120.0)
        self.engine = RayCastEngine(
            camera=self.camera,
            mount_pitch_deg=-30.0,
            mount_roll_deg=0.0,
            mount_yaw_deg=0.0,
            max_usable_range_m=150.0,
            min_grazing_angle_deg=5.0,
        )

    def test_camera_intrinsics(self):
        self.assertAlmostEqual(self.camera.cx, 960.0)
        self.assertAlmostEqual(self.camera.cy, 540.0)
        # For 120 deg HFOV: tan(60 deg) = sqrt(3) ~= 1.73205
        # fx = (1920 / 2) / sqrt(3) ~= 960 / 1.73205 ~= 554.256
        expected_fx = 960.0 / math.tan(math.radians(60.0))
        self.assertAlmostEqual(self.camera.fx, expected_fx, places=4)
        self.assertAlmostEqual(self.camera.fy, expected_fx, places=4)

    def test_nadir_projection(self):
        """At -90 deg mount tilt (nadir), optical center must point directly below the drone."""
        telemetry = Telemetry(
            timestamp=0.0,
            latitude=17.385044,
            longitude=78.486671,
            altitude_agl=30.0,
            yaw_deg=0.0,     # Heading North
            pitch_deg=0.0,   # Level
            roll_deg=0.0,    # Level
        )
        geotag = self.engine.pixel_to_geotag(
            u=self.camera.cx,
            v=self.camera.cy,
            telemetry=telemetry,
            custom_mount_pitch_deg=-90.0,
        )
        self.assertIsNotNone(geotag)
        self.assertAlmostEqual(geotag.north_offset_m, 0.0, places=4)
        self.assertAlmostEqual(geotag.east_offset_m, 0.0, places=4)
        self.assertAlmostEqual(geotag.latitude, telemetry.latitude, places=6)
        self.assertAlmostEqual(geotag.longitude, telemetry.longitude, places=6)

    def test_30deg_tilt_forward_offset(self):
        """At -30 deg mount tilt, looking North, center pixel should hit ground at alt / tan(30 deg)."""
        alt = 25.0
        telemetry = Telemetry(
            timestamp=0.0,
            latitude=12.9716,
            longitude=77.5946,
            altitude_agl=alt,
            yaw_deg=0.0,
            pitch_deg=0.0,
            roll_deg=0.0,
        )
        geotag = self.engine.pixel_to_geotag(
            u=self.camera.cx,
            v=self.camera.cy,
            telemetry=telemetry,
            custom_mount_pitch_deg=-30.0,
        )
        self.assertIsNotNone(geotag)
        # Expected North distance: 25.0 / tan(30 deg) = 25.0 * sqrt(3) ~= 43.30127 m
        expected_north = alt / math.tan(math.radians(30.0))
        self.assertAlmostEqual(geotag.north_offset_m, expected_north, places=2)
        self.assertAlmostEqual(geotag.east_offset_m, 0.0, places=2)

    def test_heading_rotation(self):
        """When drone heads East (yaw=90 deg), 30 deg forward tilt should project target to the East."""
        alt = 20.0
        telemetry = Telemetry(
            timestamp=0.0,
            latitude=12.9716,
            longitude=77.5946,
            altitude_agl=alt,
            yaw_deg=90.0,    # Heading East
            pitch_deg=0.0,
            roll_deg=0.0,
        )
        geotag = self.engine.pixel_to_geotag(
            u=self.camera.cx,
            v=self.camera.cy,
            telemetry=telemetry,
            custom_mount_pitch_deg=-30.0,
        )
        self.assertIsNotNone(geotag)
        expected_east = alt / math.tan(math.radians(30.0))
        self.assertAlmostEqual(geotag.north_offset_m, 0.0, places=2)
        self.assertAlmostEqual(geotag.east_offset_m, expected_east, places=2)

    def test_round_trip_projection(self):
        """
        Ground Point -> Camera Pixel -> Raycast Ground Point
        Verifies sub-millimeter mathematical consistency.
        """
        drone_telem = Telemetry(
            timestamp=10.0,
            latitude=13.0827,
            longitude=80.2707,
            altitude_agl=35.0,
            yaw_deg=45.0,     # Heading NE
            pitch_deg=-2.5,   # Drone pitching down 2.5 deg
            roll_deg=3.2,     # Drone rolling 3.2 deg
        )

        # Place target 20m North, 15m East of drone
        target_lat, target_lon = metric_offsets_to_latlon(
            origin_lat=drone_telem.latitude,
            origin_lon=drone_telem.longitude,
            north_offset_m=20.0,
            east_offset_m=15.0,
        )

        # 1. Project ground point to camera pixel
        pixel = self.engine.ground_point_to_pixel(
            target_lat=target_lat,
            target_lon=target_lon,
            telemetry=drone_telem,
            custom_mount_pitch_deg=-45.0,
        )
        self.assertIsNotNone(pixel)
        u, v = pixel

        # Verify pixel is inside image frame
        self.assertTrue(0 <= u <= self.camera.width)
        self.assertTrue(0 <= v <= self.camera.height)

        # 2. Back-project pixel to ground geotag
        geotag = self.engine.pixel_to_geotag(
            u=u,
            v=v,
            telemetry=drone_telem,
            custom_mount_pitch_deg=-45.0,
        )
        self.assertIsNotNone(geotag)

        # 3. Assert recovered ground location matches original within 1 mm (0.001 m)
        dist_north = abs(geotag.north_offset_m - 20.0)
        dist_east = abs(geotag.east_offset_m - 15.0)
        self.assertLess(dist_north, 0.001)
        self.assertLess(dist_east, 0.001)

    def test_horizon_cutoff(self):
        """Looking horizontally forward (mount pitch = 0), top half of image is sky."""
        telemetry = Telemetry(
            timestamp=0.0,
            latitude=0.0,
            longitude=0.0,
            altitude_agl=20.0,
            yaw_deg=0.0,
            pitch_deg=0.0,
            roll_deg=0.0,
        )
        # Top-center pixel (v = 100) points up into sky
        geotag = self.engine.pixel_to_geotag(
            u=self.camera.cx,
            v=100.0,
            telemetry=telemetry,
            custom_mount_pitch_deg=0.0,
        )
        self.assertIsNone(geotag, "Top pixel looking forward should be rejected as sky/horizon")


if __name__ == "__main__":
    unittest.main()

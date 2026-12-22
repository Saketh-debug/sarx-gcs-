"""Tests for calibration loading, ground-distance tracking and detection logging."""

import json
import math
import tempfile
import time
import unittest
from pathlib import Path

import numpy as np
import yaml

from pi_scout_runner import PiScoutPipeline
from src.camera.threaded_capture import ThreadedCamera
from src.core.types import BoundingBox, Detection, Geotag, Telemetry
from src.geometry.camera import CameraModel
from src.geometry.raycast import metric_offsets_to_latlon
from src.geotagging.dedup_table import GlobalSurvivorTable
from src.geotagging.uncertainty import ErrorModel
from src.telemetry.mavlink_reader import PixhawkMavlinkReader
from src.telemetry.param_logger import TelemetryParameterLogger
from src.tracking.tracker import MultiObjectTracker

CAL = {
    "image_width": 1280,
    "image_height": 720,
    "K": [[1050.0, 0.0, 614.0], [0.0, 1050.0, 367.0], [0.0, 0.0, 1.0]],
    "D": [-0.03, 0.13, -0.004, 0.0015, -0.15],
}


def det(x, frame, north=None):
    d = Detection(BoundingBox(x, 100, x + 20, 150, 0.8), frame_idx=frame, timestamp=frame / 6.0)
    if north is not None:
        d.ground_latlon = metric_offsets_to_latlon(17.0, 78.0, north, 0.0)
    return d


class TestCalibrationLoading(unittest.TestCase):
    def load(self, width, height, **kw):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "c.yaml"
            path.write_text(yaml.safe_dump(CAL), encoding="utf-8")
            return CameraModel.from_calibration_file(path, width=width, height=height, **kw)

    def test_rescales_same_aspect_and_rejects_other(self):
        self.assertAlmostEqual(self.load(1920, 1080).fx, 1575.0)
        with self.assertRaises(ValueError):
            self.load(640, 480)

    def test_flipped_frames_give_mirrored_rays(self):
        ray = self.load(1280, 720).pixel_to_ray(900.0, 600.0)
        flipped = self.load(1280, 720, flip_vertical=True).pixel_to_ray(900.0, 719.0 - 600.0)
        np.testing.assert_allclose(flipped, ray * [1, -1, 1], atol=1e-6)


class TestGroundTracking(unittest.TestCase):
    def test_keeps_track_when_boxes_do_not_overlap(self):
        tracker = MultiObjectTracker(min_hits_to_confirm=2)
        tracker.update([det(100, 1, north=0.0)], 1)
        matched = tracker.update([det(400, 2, north=0.4)], 2)
        self.assertEqual([t.track_id for t in matched], [1])

    def test_splits_track_when_far_apart_on_ground(self):
        tracker = MultiObjectTracker(min_hits_to_confirm=2)
        tracker.update([det(100, 1, north=0.0)], 1)
        self.assertEqual(tracker.update([det(100, 2, north=10.0)], 2), [])
        self.assertEqual(len(tracker.active_tracks), 2)

    def test_falls_back_to_iou_without_ground_position(self):
        tracker = MultiObjectTracker(min_hits_to_confirm=2)
        tracker.update([det(100, 1)], 1)
        self.assertEqual(len(tracker.update([det(102, 2)], 2)), 1)


class TestDetectionLog(unittest.TestCase):
    def test_untagged_detection_is_logged_with_reason(self):
        with tempfile.TemporaryDirectory() as tmp:
            pipeline = PiScoutPipeline({"geotagging": {"anchor_mode": "center"}})
            pipeline.param_logger = TelemetryParameterLogger(tmp)
            telem = Telemetry(1.0, 17.0, 78.0, 20.0, 0.0, 0.0, 0.0, using_defaults=True)
            pipeline._log_detections([det(100, 1)], 1, 1.0, "utc", telem, {}, "default_telemetry")
            pipeline.param_logger.close()
            row = json.loads((Path(tmp) / "detections.jsonl").read_text().splitlines()[0])
        self.assertEqual((row["anchor_u"], row["anchor_v"]), (110.0, 125.0))
        self.assertIsNone(row["human_lat_deg"])
        self.assertEqual(row["skip_reason"], "default_telemetry")


class TestFrameTiming(unittest.TestCase):
    def test_sensor_timestamp_gives_mid_exposure_time(self):
        meta = {"SensorTimestamp": int(49.9e9), "ExposureTime": 10000}
        self.assertAlmostEqual(ThreadedCamera._exposure_time(meta, 1000.0, 50.0), 999.905)
        # A stamp from some other clock is ignored
        self.assertEqual(ThreadedCamera._exposure_time(meta, 1000.0, 5000.0), 1000.0)

    def test_telemetry_is_interpolated_and_yaw_wraps(self):
        reader = PixhawkMavlinkReader(stale_timeout_s=2.0)
        now = time.time()
        reader._telemetry_history.append(Telemetry(now, 17.0, 78.0, 20.0, 0.0, 0.0, 0.0))
        reader._attitude_history.extend([(now - 0.2, 0.0, 2.0, 350.0), (now, 4.0, 4.0, 10.0)])
        reader._position_history.extend([
            (now - 0.2, 17.0, 78.0, 10.0, 1.0, 0.0, 0.0),
            (now, 17.0002, 78.0, 12.0, 3.0, 0.0, 0.0),
        ])
        got = reader.get_telemetry_at(now - 0.1)
        self.assertAlmostEqual(got.yaw_deg % 360.0, 0.0, places=3)
        self.assertAlmostEqual(got.roll_deg, 2.0, places=3)
        self.assertAlmostEqual(got.altitude_agl, 11.0, places=3)
        self.assertAlmostEqual(got.latitude, 17.0001, places=7)
        self.assertAlmostEqual(got.ground_speed, 2.0, places=3)


class TestErrorEstimate(unittest.TestCase):
    def telem(self):
        return Telemetry(1.0, 17.0, 78.0, 20.0, 0.0, 0.0, 0.0, ground_speed=5.0, gps_hdop=0.8)

    def tag(self, grazing, error=None, lat=17.0):
        ground = 20.0 / math.tan(math.radians(grazing))
        return Geotag(lat, 78.0, ground, 0.0, ground, ray_grazing_angle_deg=grazing, error_m=error)

    def test_shallow_view_means_larger_error(self):
        model = ErrorModel()
        self.assertGreater(model.estimate(self.tag(40), self.telem()), model.estimate(self.tag(70), self.telem()))

    def test_survivor_position_favours_the_more_accurate_tag(self):
        table = GlobalSurvivorTable(dedup_radius_m=50.0, min_detections_to_confirm=1)
        table.process_geotag(self.tag(60, error=1.0, lat=17.0), 1.0, track_id=1)
        survivor = table.process_geotag(self.tag(60, error=3.0, lat=17.0001), 2.0, track_id=1)
        self.assertAlmostEqual(survivor.latitude, 17.00001, places=7)
        self.assertAlmostEqual(survivor.estimated_error_m, math.sqrt(2 / (1 + 1 / 9)))


if __name__ == "__main__":
    unittest.main()

"""
Unit Tests for Global Survivor Deduplication & Multi-Pass Clustering
"""

import unittest
from src.core.types import Geotag
from src.geotagging.dedup_table import GlobalSurvivorTable, distance_between_latlon_m
from src.geometry.raycast import metric_offsets_to_latlon


class TestSurvivorDeduplication(unittest.TestCase):

    def setUp(self):
        self.table = GlobalSurvivorTable(
            dedup_radius_m=10.0,
            min_detections_to_confirm=4,
            alpha_ema=0.3,
        )
        self.base_lat = 17.385044
        self.base_lon = 78.486671

    def test_single_frame_noise_rejected(self):
        """Single-frame detection should not immediately create a confirmed survivor."""
        geotag = Geotag(
            latitude=self.base_lat,
            longitude=self.base_lon,
            distance_from_drone_m=20.0,
            east_offset_m=10.0,
            north_offset_m=15.0,
        )
        res = self.table.process_geotag(geotag, timestamp=1.0, track_id=1, track_length=1)
        self.assertIsNone(res, "Single detection should not confirm target")
        self.assertEqual(len(self.table.get_confirmed_survivors()), 0)

    def test_multi_frame_confirmation(self):
        """Once track reaches min_detections_to_confirm, it should register as Survivor #1."""
        for frame in range(1, 5):
            geotag = Geotag(
                latitude=self.base_lat + 0.00001,
                longitude=self.base_lon + 0.00001,
                distance_from_drone_m=20.0,
                east_offset_m=1.0,
                north_offset_m=1.0,
            )
            res = self.table.process_geotag(geotag, timestamp=frame * 0.1, track_id=1, track_length=frame)

        self.assertIsNotNone(res)
        self.assertEqual(res.survivor_id, 1)
        self.assertEqual(len(self.table.get_confirmed_survivors()), 1)

    def test_multi_pass_deduplication(self):
        """
        When the drone flies a return sweep 90 seconds later and re-detects the survivor
        (under a new track ID), it MUST NOT create a duplicate survivor.
        """
        # First pass (Track 1)
        for frame in range(1, 6):
            gt1 = Geotag(
                latitude=self.base_lat,
                longitude=self.base_lon,
                distance_from_drone_m=25.0,
                east_offset_m=0.0,
                north_offset_m=20.0,
            )
            self.table.process_geotag(gt1, timestamp=frame * 0.1, track_id=1, track_length=frame)

        self.assertEqual(len(self.table.get_confirmed_survivors()), 1)

        # Second pass (Track 8, 90 seconds later, 3 meters away due to sensor noise)
        p2_lat, p2_lon = metric_offsets_to_latlon(self.base_lat, self.base_lon, north_offset_m=3.0, east_offset_m=0.0)
        for frame in range(1, 6):
            gt2 = Geotag(
                latitude=p2_lat,
                longitude=p2_lon,
                distance_from_drone_m=30.0,
                east_offset_m=0.0,
                north_offset_m=23.0,
            )
            res = self.table.process_geotag(gt2, timestamp=90.0 + frame * 0.1, track_id=8, track_length=frame)

        # Must still have EXACTLY 1 unique confirmed survivor
        survivors = self.table.get_confirmed_survivors()
        self.assertEqual(len(survivors), 1, "Return sweep must merge into existing survivor without duplicate!")
        self.assertEqual(survivors[0].survivor_id, 1)
        self.assertEqual(survivors[0].detection_count, 7)

    def test_distinct_survivors(self):
        """Two persons separated by 25 meters (> dedup_radius) must be registered as two distinct survivors."""
        # Survivor 1 at origin
        for frame in range(1, 5):
            gt1 = Geotag(latitude=self.base_lat, longitude=self.base_lon, distance_from_drone_m=20.0, east_offset_m=0.0, north_offset_m=0.0)
            self.table.process_geotag(gt1, timestamp=frame * 0.1, track_id=1, track_length=frame)

        # Survivor 2 at 25m North
        p2_lat, p2_lon = metric_offsets_to_latlon(self.base_lat, self.base_lon, north_offset_m=25.0, east_offset_m=0.0)
        for frame in range(1, 5):
            gt2 = Geotag(latitude=p2_lat, longitude=p2_lon, distance_from_drone_m=20.0, east_offset_m=0.0, north_offset_m=25.0)
            self.table.process_geotag(gt2, timestamp=frame * 0.1, track_id=2, track_length=frame)

        survivors = self.table.get_confirmed_survivors()
        self.assertEqual(len(survivors), 2)
        self.assertEqual({s.survivor_id for s in survivors}, {1, 2})


if __name__ == "__main__":
    unittest.main()

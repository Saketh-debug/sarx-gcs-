"""Unit tests for strict KML boundary filtering and staged_targets.json protection."""

import json
import os
import sys
import tempfile
import time
import unittest
import zlib
from types import SimpleNamespace

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
for _p in (
    os.path.join(ROOT, "common"),
    os.path.join(ROOT, "pi_scripts"),
    os.path.join(ROOT, "geotag_vid_detection"),
):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import remote_cmd_codec as rc  # noqa: E402
from kml_coverage import (  # noqa: E402
    filter_targets_by_boundary,
    is_point_in_boundary_latlon,
)
from payload_delivery import apply_boundary_filter, load_targets  # noqa: E402
from pi_cmd_bridge import TargetsReceiver  # noqa: E402


SQUARE_KML = """<?xml version="1.0" encoding="UTF-8"?>
<kml xmlns="http://www.opengis.net/kml/2.2"><Document><Placemark><Polygon>
<outerBoundaryIs><LinearRing><coordinates>
78.486000,17.385000,0
78.487000,17.385000,0
78.487000,17.386000,0
78.486000,17.386000,0
78.486000,17.385000,0
</coordinates></LinearRing></outerBoundaryIs></Polygon></Placemark></Document></kml>"""


class TestBoundaryFiltering(unittest.TestCase):
    def test_point_in_boundary_strict(self):
        poly = [
            (17.385000, 78.486000),
            (17.385000, 78.487000),
            (17.386000, 78.487000),
            (17.386000, 78.486000),
        ]
        # Clearly inside
        self.assertTrue(is_point_in_boundary_latlon(17.385500, 78.486500, poly))
        # On boundary edge
        self.assertTrue(is_point_in_boundary_latlon(17.385000, 78.486500, poly))
        # Just outside (~0.5 m north of 17.386000 -> ~0.000005 deg)
        self.assertFalse(is_point_in_boundary_latlon(17.386005, 78.486500, poly))
        # Clearly outside
        self.assertFalse(is_point_in_boundary_latlon(17.387000, 78.486500, poly))

    def test_less_than_three_vertices_does_not_drop_targets(self):
        line = [(17.385000, 78.486000), (17.386000, 78.487000)]
        targets = [{"id": 1, "lat": 17.390000, "lon": 78.490000}]
        inside, outside = filter_targets_by_boundary(targets, line, is_ordered_polygon=False)
        self.assertEqual(len(inside), 1)
        self.assertEqual(outside, [])

    def test_concave_l_shape_polygon(self):
        l_shape = [
            (17.385000, 78.486000),
            (17.385000, 78.487000),
            (17.385500, 78.487000),
            (17.385500, 78.486500),
            (17.386000, 78.486500),
            (17.386000, 78.486000),
        ]
        # Inside lower arm
        self.assertTrue(is_point_in_boundary_latlon(17.385200, 78.486800, l_shape))
        # Inside notch (outside concave polygon, though inside bounding box!)
        self.assertFalse(is_point_in_boundary_latlon(17.385800, 78.486800, l_shape))

    def test_payload_delivery_apply_boundary_filter(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            kml_path = os.path.join(tmpdir, "bound.kml")
            with open(kml_path, "w", encoding="utf-8") as f:
                f.write(SQUARE_KML)
            targets = [
                {"id": 1, "lat": 17.385500, "lon": 78.486500, "alt": 12.0},
                {"id": 2, "lat": 17.386005, "lon": 78.486500, "alt": 12.0},
                {"id": 3, "lat": 17.385100, "lon": 78.486100, "alt": 12.0},
            ]
            kept = apply_boundary_filter(targets, kml_path)
            self.assertEqual([t["id"] for t in kept], [1, 3])

    def test_boundary_kml_flag_spec_uses_path_resolver(self):
        args = rc.build_flag_args(
            rc.PAYLOAD_DELIVERY_FLAG_SPEC,
            {"--targets": "staged_targets.json", "--boundary-kml": "bound.kml"},
            path_resolver=lambda p: f"/pi/scripts/{p}",
        )
        self.assertIn("--boundary-kml", args)
        idx = args.index("--boundary-kml")
        self.assertEqual(args[idx + 1], "/pi/scripts/bound.kml")

    def test_targets_receiver_stamps_gcs_source_and_loads(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            rx = TargetsReceiver(tmpdir)
            payload = {"targets": [{"id": 7, "lat": 17.3855, "lon": 78.4865}]}
            raw = json.dumps(payload).encode("utf-8")
            comp = zlib.compress(raw)
            crc = zlib.crc32(raw) & 0xFFFFFFFF
            ok, _ = rx.on_meta({"total_chunks": 1, "crc32": crc})
            self.assertTrue(ok)
            done, ok, _ = rx.on_chunk({"chunk_idx": 0, "data": comp})
            self.assertTrue(done)
            self.assertTrue(ok)

            staged_path = os.path.join(tmpdir, "staged_targets.json")
            with open(staged_path, "r", encoding="utf-8") as f:
                saved = json.load(f)
            self.assertEqual(saved.get("source"), "gcs")
            self.assertIn("updated_at", saved)
            loaded = load_targets(staged_path, None, default_alt=12.0)
            self.assertEqual(len(loaded), 1)
            self.assertEqual(loaded[0]["id"], 7)

    def test_scout_export_does_not_overwrite_external_staged_targets(self):
        from pi_scout_runner import PiScoutPipeline

        with tempfile.TemporaryDirectory() as tmpdir:
            staged_path = os.path.join(tmpdir, "staged_targets.json")
            with open(staged_path, "w", encoding="utf-8") as f:
                json.dump({"targets": [{"id": 1, "lat": 17.3851, "lon": 78.4861}]}, f)
            init_mtime = os.stat(staged_path).st_mtime_ns

            pipeline = PiScoutPipeline.__new__(PiScoutPipeline)
            pipeline.live_json_path = os.path.join(tmpdir, "out.json")
            pipeline.live_csv_path = os.path.join(tmpdir, "out.csv")
            pipeline.staged_targets_path = staged_path
            pipeline._staged_targets_mtime_ns = init_mtime
            pipeline._staged_targets_existed_at_start = True
            pipeline._staged_targets_written_by_scout = False
            pipeline._staged_targets_locked_external = False

            # Simulate GCS uploading manual targets during active scout session
            time.sleep(0.02)
            gcs_payload = {"targets": [{"id": 99, "lat": 17.3855, "lon": 78.4865}], "source": "gcs"}
            with open(staged_path, "w", encoding="utf-8") as f:
                json.dump(gcs_payload, f)

            surv = SimpleNamespace(
                survivor_id=2,
                latitude=17.3999,
                longitude=78.4999,
                confidence=0.9,
                detection_count=5,
                first_detected_ts=1.0,
                last_detected_ts=2.0,
                using_defaults=False,
                detection_records=[],
            )
            pipeline._export_live_survivors([surv])

            with open(staged_path, "r", encoding="utf-8") as f:
                after = json.load(f)
            self.assertEqual(after, gcs_payload)
            self.assertTrue(pipeline._staged_targets_locked_external)
            # Session JSON/CSV still saved the scout survivor
            with open(pipeline.live_json_path, "r", encoding="utf-8") as f:
                out_json = json.load(f)
            self.assertEqual(len(out_json["survivors"]), 1)
            self.assertEqual(out_json["survivors"][0]["survivor_id"], 2)


if __name__ == "__main__":
    unittest.main()

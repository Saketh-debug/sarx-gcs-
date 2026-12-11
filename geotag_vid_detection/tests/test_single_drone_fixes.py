"""Unit tests for single-drone telemetry, vision, autonomy, and GCS fixes."""

import os
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

import numpy as np

from pi_scout_runner import PiScoutPipeline
from src.core.types import Geotag, Telemetry
from src.detection.ncnn_detector import NcnnPersonDetector
from src.telemetry.mavlink_reader import PixhawkMavlinkReader

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "pi_scripts"))
sys.path.insert(0, str(REPO_ROOT / "ground_station"))
sys.path.insert(0, str(REPO_ROOT / "common"))

import saketh  # noqa: E402
import ground_cli_web  # noqa: E402
import remote_cmd_codec as rc  # noqa: E402


class TestSingleDroneFixes(unittest.TestCase):
    def test_mavlink_reader_filters_autopilot_heartbeat_only(self):
        hb_ap = types.SimpleNamespace(get_type=lambda: "HEARTBEAT", get_srcComponent=lambda: 1, type=2)
        hb_bridge = types.SimpleNamespace(get_type=lambda: "HEARTBEAT", get_srcComponent=lambda: 192, type=18)
        hb_gcs = types.SimpleNamespace(get_type=lambda: "HEARTBEAT", get_srcComponent=lambda: 1, type=6)
        other_msg = types.SimpleNamespace(get_type=lambda: "ATTITUDE", get_srcComponent=lambda: 1, type=2)

        self.assertTrue(PixhawkMavlinkReader._is_autopilot_heartbeat(hb_ap))
        self.assertFalse(PixhawkMavlinkReader._is_autopilot_heartbeat(hb_bridge))
        self.assertFalse(PixhawkMavlinkReader._is_autopilot_heartbeat(hb_gcs))
        self.assertFalse(PixhawkMavlinkReader._is_autopilot_heartbeat(other_msg))

    def test_saketh_filters_autopilot_heartbeat_only(self):
        hb_ap = types.SimpleNamespace(get_type=lambda: "HEARTBEAT", get_srcComponent=lambda: 1, type=2)
        hb_bridge = types.SimpleNamespace(get_type=lambda: "HEARTBEAT", get_srcComponent=lambda: 192, type=18)
        hb_gcs = types.SimpleNamespace(get_type=lambda: "HEARTBEAT", get_srcComponent=lambda: 1, type=6)

        self.assertTrue(saketh.MavClient._is_autopilot_heartbeat(hb_ap))
        self.assertFalse(saketh.MavClient._is_autopilot_heartbeat(hb_bridge))
        self.assertFalse(saketh.MavClient._is_autopilot_heartbeat(hb_gcs))

    def test_select_next_survivor_skips_launch_area_and_defaults(self):
        takeoff_lat, takeoff_lon = 17.5195260, 78.3665613
        handled = {1}
        candidates = [
            {"id": 1, "lat": 17.5193000, "lon": 78.3663000, "using_defaults": False},
            # ~2.8m from takeoff (launch crew) -> must be ignored & added to handled
            {"id": 2, "lat": 17.5195434, "lon": 78.3665378, "using_defaults": False},
            # Default origin lat/lon -> must be ignored
            {"id": 3, "lat": 17.3850440, "lon": 78.4866710, "using_defaults": True},
            # Valid survivor ~35m west along KML route
            {"id": 4, "lat": 17.5195300, "lon": 78.3662300, "using_defaults": False},
        ]
        chosen = saketh._select_next_survivor(
            candidates,
            handled,
            takeoff_lat,
            takeoff_lon,
            launch_exclude_radius_m=12.0,
            max_wp_dist_m=2000.0,
        )
        self.assertIsNotNone(chosen)
        self.assertEqual(chosen["id"], 4)
        self.assertIn(2, handled)

    def test_saketh_low_battery_check(self):
        t_ok = saketh.Telemetry(battery_remaining=65, voltage_v=15.4)
        t_low_pct = saketh.Telemetry(battery_remaining=18, voltage_v=14.8)
        t_low_volt = saketh.Telemetry(battery_remaining=-1, voltage_v=13.9)

        self.assertFalse(saketh._is_low_battery(t_ok, 20, 14.0))
        self.assertTrue(saketh._is_low_battery(t_low_pct, 20, 0.0))
        self.assertTrue(saketh._is_low_battery(t_low_volt, 20, 14.0))

    def test_ncnn_detector_syncs_imgsz_from_metadata(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            d = Path(tmpdir)
            (d / "model.ncnn.param").write_text("", encoding="utf-8")
            (d / "model.ncnn.bin").write_text("", encoding="utf-8")
            (d / "metadata.yaml").write_text("imgsz:\n- 480\n- 480\n", encoding="utf-8")

            fake_net = MagicMock()
            fake_net.load_param.return_value = 0
            fake_net.load_model.return_value = 0
            fake_net.opt = types.SimpleNamespace(use_vulkan_compute=False, num_threads=4)
            fake_ncnn = types.SimpleNamespace(Net=MagicMock(return_value=fake_net))

            with patch.dict(sys.modules, {"ncnn": fake_ncnn}):
                det = NcnnPersonDetector(model_path=str(d), imgsz=640)
            self.assertEqual(det.imgsz, 480)

    def test_pi_scout_pipeline_record_raw_video_toggle(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            p = PiScoutPipeline({
                "output": {
                    "directory": tmpdir,
                    "record_video": True,
                    "record_raw_video": False,
                    "video_codec": "MJPG",
                    "video_extension": ".mkv",
                }
            })
            p._start_session()
            try:
                self.assertIsNotNone(p.video_writer)
                self.assertIsNone(p.raw_video_writer)
            finally:
                p._stop_session()

    def test_ground_hub_parses_survivor_logs_and_kml(self):
        dummy_bridge = MagicMock()
        hub = ground_cli_web.GroundControlHub(dummy_bridge)
        hub.on_event({
            "kind": "log",
            "data": {
                "target": rc.TARGET_SCOUT,
                "line": "[SURVIVOR CONFIRMED] ID: #02 | GPS: (17.5195300, 78.3662300) | Conf: 0.88 | Detections: 12 | Defaults: False",
            },
        })
        hub.on_event({
            "kind": "log",
            "data": {
                "target": rc.TARGET_MISSION,
                "line": "[SURVIVOR GEOTAGGED] ID=2 exact=(17.5195310, 78.3662310) -> resuming WP 2!",
            },
        })
        st = hub.get_state_dict()
        self.assertEqual(len(st["detected_survivors"]), 1)
        s = st["detected_survivors"][0]
        self.assertEqual(s["id"], 2)
        self.assertAlmostEqual(s["lat"], 17.5195310)
        self.assertEqual(s["status"], "GEOTAGGED")
        self.assertGreater(len(st["kml_waypoints"]), 0)

    def test_build_kml_bytes_roundtrips_with_saketh_parse_kml(self):
        wps = [
            {"name": "WP1", "lat": 17.519526, "lon": 78.366561, "alt": 12.0},
            {"name": "WP2", "lat": 17.519800, "lon": 78.366900, "alt": 18.0},
        ]
        fname, raw = ground_cli_web.build_kml_bytes("test_survey", wps, default_alt_m=15.0)
        self.assertEqual(fname, "test_survey.kml")
        with tempfile.TemporaryDirectory() as tmpdir:
            kml_file = Path(tmpdir) / fname
            kml_file.write_bytes(raw)
            parsed = saketh.parse_kml(str(kml_file), default_alt_m=15.0, use_kml_alt=True)
        self.assertEqual(len(parsed), 2)
        self.assertAlmostEqual(parsed[0].lat, 17.519526, places=6)
        self.assertAlmostEqual(parsed[1].lon, 78.366900, places=6)
        self.assertAlmostEqual(parsed[1].alt, 18.0, places=1)

    def test_ground_hub_params_filter_set_and_mode(self):
        import threading

        dummy_bridge = MagicMock()
        dummy_bridge.offline = False
        dummy_bridge.set_flight_mode.return_value = (True, "Sent mode change -> RTL")
        hub = ground_cli_web.GroundControlHub(dummy_bridge)
        hub.on_event({
            "kind": "param_value",
            "data": {"id": "RTL_ALT", "value": 1500.0, "type": 6, "index": 0, "count": 2},
        })
        hub.on_event({
            "kind": "param_value",
            "data": {"id": "BATT_LOW_VOLT", "value": 14.2, "type": 9, "index": 1, "count": 2},
        })

        filtered = hub.get_params_dict(query="RTL")
        self.assertEqual(len(filtered["params"]), 1)
        self.assertEqual(filtered["params"][0]["value"], 1500)
        self.assertEqual(filtered["params"][0]["type_name"], "INT32")

        def _confirm_set(pid, val, param_type=9):
            threading.Timer(
                0.02,
                hub.on_event,
                args=[{
                    "kind": "param_value",
                    "data": {"id": pid, "value": float(val), "type": param_type, "index": 0, "count": 2},
                }],
            ).start()

        dummy_bridge.send_param_set.side_effect = _confirm_set
        ok, msg, updated = hub.set_param("RTL_ALT", 1800.0)
        self.assertTrue(ok, msg)
        self.assertIsNotNone(updated)
        self.assertEqual(updated["value"], 1800)
        dummy_bridge.send_param_set.assert_called_once_with("RTL_ALT", 1800.0, param_type=6)

        ok_m, _ = hub.set_mode("RTL")
        self.assertTrue(ok_m)
        dummy_bridge.set_flight_mode.assert_called_once_with("RTL")

    def test_ground_web_server_plan_and_params_endpoints(self):
        import json
        import urllib.request

        dummy_bridge = MagicMock()
        dummy_bridge.offline = True
        dummy_bridge.set_flight_mode.return_value = (False, "Offline")
        hub = ground_cli_web.GroundControlHub(dummy_bridge)
        hub.on_event({
            "kind": "param_value",
            "data": {"id": "BATT_CAPACITY", "value": 5000.0, "type": 6, "index": 0, "count": 1},
        })

        server = ground_cli_web.start_web_server(hub, "127.0.0.1", 0)
        port = server.server_address[1]
        base_url = f"http://127.0.0.1:{port}"
        saved_kml = REPO_ROOT / "pi_scripts" / "unit_test_tmp_plan.kml"
        try:
            with urllib.request.urlopen(f"{base_url}/") as r:
                html = r.read().decode("utf-8")
            self.assertIn("Path Planner (Draw KML)", html)
            self.assertIn("Full Parameter List", html)

            with urllib.request.urlopen(f"{base_url}/api/params?q=BATT") as r:
                pdata = json.loads(r.read().decode("utf-8"))
            self.assertEqual(pdata["params"][0]["id"], "BATT_CAPACITY")

            req = urllib.request.Request(
                f"{base_url}/api/plan_kml",
                data=json.dumps({
                    "filename": "unit_test_tmp_plan.kml",
                    "waypoints": [{"lat": 17.5195, "lon": 78.3665, "alt": 14}],
                    "alt": 14,
                    "upload": False,
                }).encode("utf-8"),
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib.request.urlopen(req) as r:
                pres = json.loads(r.read().decode("utf-8"))
            self.assertTrue(pres["ok"])
            self.assertTrue(saved_kml.is_file())

            with urllib.request.urlopen(f"{base_url}/api/export_kml") as r:
                kml_xml = r.read().decode("utf-8")
            self.assertIn("<LineString>", kml_xml)
        finally:
            server.shutdown()
            server.server_close()
            if saved_kml.exists():
                saved_kml.unlink()


if __name__ == "__main__":
    unittest.main()

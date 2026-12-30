#!/usr/bin/env python3
"""Unit & integration tests for ground_station/terminal_logger.py."""

import os
import sys
import tempfile
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "ground_station"))
sys.path.insert(0, os.path.join(ROOT, "common"))

import remote_cmd_codec as rc
from terminal_logger import TerminalSessionLogger


class TestTerminalSessionLogger(unittest.TestCase):
    def test_full_script_lifecycle_and_formatting(self):
        with tempfile.TemporaryDirectory() as tmp:
            logger = TerminalSessionLogger(mode="web", base_dir=tmp, auto_register_atexit=False)
            try:
                logger.record_connection(True, port="COM5", baud=115200, mp_udp_port=14550, udp_mode="udp_push")

                # Start Vision run #1
                run_v1 = logger.record_script_start(
                    "vision",
                    "pi_scout_runner.py",
                    ["--model", "models/yolo26n_ncnn_model", "--fps", "6"],
                )
                self.assertIsNotNone(run_v1)
                logger.record_ack(rc.CMD_START_SCOUT, True, "Started pi_scout_runner (pid=123)", "START_SCOUT")
                logger.record_log_line(rc.TARGET_SCOUT, "\x1b[32mDetector ready @ 6.0 fps → OK\x1b[0m")
                logger.record_survivor(1, 17.5195261, 78.3665613, conf=0.87)
                # Duplicate survivor ignored
                logger.record_survivor(1, 17.5195261, 78.3665613, conf=0.87)
                logger.record_log_line(rc.TARGET_SCOUT, "[pi_scout_runner exited with code 0]")

                # Start Mission run #1 with Unicode symbols
                run_m1 = logger.record_script_start(
                    "mission",
                    "scout_sweep.py",
                    ["--kml", "cricket_ground.kml", "--alt", "12.0"],
                )
                self.assertIsNotNone(run_m1)
                # Simulate Pi sending MSG_STATUS(running=False, code=0) BEFORE trailing rate-limited logs
                logger.record_process_status(False, 0, True, None)
                logger.record_process_status(False, 0, False, 0)
                logger.record_log_line(rc.TARGET_MISSION, "Camera tilt -90° | Servo 1880 µs")
                logger.record_log_line(rc.TARGET_MISSION, "[saketh exited with code 0]")

                # Start Mission run #2 to verify sequential numbering and start-failed ACK finalization
                run_m2 = logger.record_script_start("mission", "payload_delivery.py", ["--targets", "staged_targets.json"])
                self.assertEqual(run_m2["run_index"], 2)
                logger.record_ack(rc.CMD_START_MISSION, False, "UDP port 14552 busy", "START_MISSION")

                # Shell + STATUSTEXT
                logger.record_shell_command("ls -la pi_scripts/")
                logger.record_log_line(rc.TARGET_SHELL, "scout_sweep.py")
                logger.record_log_line(rc.TARGET_SHELL, "[shell exit 0]")
                logger.record_statustext("31-12-2026 03:45:10 : ArduCopter V4.5.7")

                # Check Vision log file
                with open(run_v1["path"], "r", encoding="utf-8") as f:
                    v_txt = f.read()
                self.assertIn("Script      : pi_scout_runner.py", v_txt)
                self.assertIn("Detector ready @ 6.0 fps → OK", v_txt)
                self.assertNotIn("\x1b[32m", v_txt)
                self.assertEqual(v_txt.count("[SURVIVOR #01]"), 1)
                self.assertIn("Exit Code   : 0", v_txt)

                # Check Mission log file captured trailing lines AFTER status=stopped
                with open(run_m1["path"], "r", encoding="utf-8") as f:
                    m_txt = f.read()
                self.assertIn("Camera tilt -90° | Servo 1880 µs", m_txt)
                self.assertIn("Exit Code   : 0", m_txt)

                # Check failed run was finalized
                with open(run_m2["path"], "r", encoding="utf-8") as f:
                    m2_txt = f.read()
                self.assertIn("start failed: UDP port 14552 busy", m2_txt)

                # Check Shell log
                with open(logger.shell_path, "r", encoding="utf-8") as f:
                    sh_txt = f.read()
                self.assertIn("$ ls -la pi_scripts/", sh_txt)
                self.assertIn("scout_sweep.py", sh_txt)

                # Check STATUSTEXT log
                with open(logger.statustext_path, "r", encoding="utf-8") as f:
                    st_txt = f.read()
                self.assertIn("ArduCopter V4.5.7", st_txt)

                # Check combined timeline
                with open(logger.combined_path, "r", encoding="utf-8") as f:
                    c_txt = f.read()
                for token in ("CONNECT", "VISION", "MISSION", "SHELL", "STATUSTEXT", "SURVIVOR #01"):
                    self.assertIn(token, c_txt)

                # Check safe path traversal blocking
                self.assertIsNotNone(logger.resolve_safe_log_path("combined_session.log"))
                self.assertIsNone(logger.resolve_safe_log_path("../../etc/passwd"))
                self.assertIsNone(logger.resolve_safe_log_path("../outside.log"))

                # Status summary
                status = logger.get_status()
                self.assertTrue(status["enabled"])
                self.assertEqual(len(status["runs"]), 3)
                self.assertGreaterEqual(status["file_count"], 6)
            finally:
                logger.close()

            with open(logger.info_path, "r", encoding="utf-8") as f:
                info_txt = f.read()
            self.assertIn("Status       : CLOSED", info_txt)

    def test_lazy_external_stream_logging(self):
        with tempfile.TemporaryDirectory() as tmp:
            logger = TerminalSessionLogger(mode="desktop", base_dir=tmp, auto_register_atexit=False)
            try:
                # Lines arriving without clicking Start in Ground Station
                logger.record_log_line(rc.TARGET_MISSION, "External run line 1", script_hint="scout_sweep.py")
                logger.record_log_line(rc.TARGET_MISSION, "External run line 2", script_hint="scout_sweep.py")
                status = logger.get_status()
                self.assertEqual(len(status["runs"]), 1)
                run_path = status["runs"][0]["path"]
                self.assertEqual(status["runs"][0]["trigger"], "live_stream")
                self.assertIn("scout_sweep", os.path.basename(run_path))
                # Disconnect finalizes active run
                logger.record_connection(False)
                with open(run_path, "r", encoding="utf-8") as f:
                    txt = f.read()
                self.assertIn("External run line 1", txt)
                self.assertIn("link disconnected", txt)
            finally:
                logger.close()


if __name__ == "__main__":
    unittest.main(verbosity=2)

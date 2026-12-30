#!/usr/bin/env python3
"""Unit tests for the remote shell runner over MAVLink 2 TUNNEL."""

import json
import os
import queue
import sys
import tempfile
import threading
import time
import unittest
import zlib

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "common"))
sys.path.insert(0, os.path.join(ROOT, "pi_scripts"))

import remote_cmd_codec as rc
from pi_cmd_bridge import ArgsReceiver, PiCommandBridge, ShellRunner, _split_utf8_chunks


def _drain_queue(q: "queue.Queue") -> list:
    items = []
    while True:
        try:
            items.append(q.get_nowait())
        except queue.Empty:
            return items


class TestRemoteShell(unittest.TestCase):
    def test_codec_ids_unique_and_roundtrip(self):
        targets = [rc.TARGET_BRIDGE, rc.TARGET_SCOUT, rc.TARGET_MISSION, rc.TARGET_SHELL]
        self.assertEqual(len(targets), len(set(targets)))

        cmds = [
            rc.CMD_START_SCOUT,
            rc.CMD_STOP_SCOUT,
            rc.CMD_START_MISSION,
            rc.CMD_STOP_MISSION,
            rc.CMD_GET_STATUS,
            rc.CMD_KML_UPLOAD,
            rc.CMD_ARGS_UPLOAD,
            rc.CMD_SYNC_SURVIVORS,
            rc.CMD_TARGETS_UPLOAD,
            rc.CMD_SHELL_EXEC,
            rc.CMD_SHELL_CANCEL,
        ]
        self.assertEqual(len(cmds), len(set(cmds)))
        self.assertIn(rc.CMD_SHELL_EXEC, rc.CMD_NAMES)
        self.assertIn(rc.CMD_SHELL_CANCEL, rc.CMD_NAMES)

        raw = rc.make_cmd_ex(rc.CMD_SHELL_EXEC, seq=9, arg_text="echo hello")
        frame = rc.unpack_frame(raw)
        self.assertIsNotNone(frame)
        parsed = rc.parse_cmd_ex(frame["body"])
        self.assertEqual(parsed, {"cmd_id": rc.CMD_SHELL_EXEC, "arg": "echo hello"})

        log_raw = rc.make_log(rc.TARGET_SHELL, "hello world", seq=10)
        log_frame = rc.unpack_frame(log_raw)
        self.assertEqual(
            rc.parse_log(log_frame["body"]),
            {"target": rc.TARGET_SHELL, "line": "hello world"},
        )

    def test_split_utf8_chunks_respects_byte_limit(self):
        text = "abc" * 90 + "héllo🚀" * 15
        parts = _split_utf8_chunks(text, max_bytes=rc.MAX_BODY_SIZE - 1)
        self.assertGreater(len(parts), 1)
        for p in parts:
            self.assertLessEqual(len(p.encode("utf-8")), rc.MAX_BODY_SIZE - 1)
        self.assertEqual("".join(parts), text)

    def test_shell_runner_exec_and_cd(self):
        q: "queue.Queue" = queue.Queue(maxsize=200)
        with tempfile.TemporaryDirectory() as tmpdir:
            sub = os.path.join(tmpdir, "sub")
            os.makedirs(sub)
            runner = ShellRunner(default_cwd=tmpdir, log_queue=q, timeout_s=10.0, max_lines=50)

            ok, note = runner.start("cd sub")
            self.assertTrue(ok, note)
            self.assertEqual(runner._cwd, os.path.normpath(sub))

            py = f'"{sys.executable}" -c "import os; print(os.getcwd())"'
            ok, note = runner.start(py)
            self.assertTrue(ok, note)
            deadline = time.time() + 5.0
            while runner.is_running() and time.time() < deadline:
                time.sleep(0.05)
            time.sleep(0.1)

            lines = [line for target, line in _drain_queue(q) if target == rc.TARGET_SHELL]
            self.assertTrue(any(os.path.normpath(sub).lower() in l.lower() for l in lines), lines)
            self.assertTrue(any("exit 0" in l for l in lines), lines)

    def test_shell_runner_line_cap_and_concurrent_reject(self):
        q: "queue.Queue" = queue.Queue(maxsize=200)
        runner = ShellRunner(default_cwd=ROOT, log_queue=q, timeout_s=10.0, max_lines=10)

        spam = f'"{sys.executable}" -c "import time; [print(i, flush=True) for i in range(500)]"'
        ok, _ = runner.start(spam)
        self.assertTrue(ok)
        deadline = time.time() + 5.0
        while runner.is_running() and time.time() < deadline:
            time.sleep(0.05)
        time.sleep(0.1)

        lines = [line for _t, line in _drain_queue(q)]
        self.assertTrue(any("truncated at 10 lines" in l for l in lines), lines)

        sleeper = f'"{sys.executable}" -c "import time; time.sleep(5)"'
        ok, _ = runner.start(sleeper)
        self.assertTrue(ok)
        ok2, note2 = runner.start("echo second")
        self.assertFalse(ok2)
        self.assertIn("already running", note2)

        ok_c, _ = runner.cancel()
        self.assertTrue(ok_c)
        deadline = time.time() + 5.0
        while runner.is_running() and time.time() < deadline:
            time.sleep(0.05)
        self.assertFalse(runner.is_running())

    def test_shell_runner_timeout(self):
        q: "queue.Queue" = queue.Queue(maxsize=200)
        runner = ShellRunner(default_cwd=ROOT, log_queue=q, timeout_s=1.0, max_lines=50)
        sleeper = f'"{sys.executable}" -c "import time; time.sleep(10)"'
        ok, _ = runner.start(sleeper)
        self.assertTrue(ok)
        deadline = time.time() + 5.0
        while runner.is_running() and time.time() < deadline:
            time.sleep(0.05)
        time.sleep(0.1)
        lines = [line for _t, line in _drain_queue(q)]
        self.assertTrue(any("timed out" in l for l in lines), lines)

    def test_log_sender_prioritizes_flight_logs_over_shell(self):
        sent = []
        bridge = object.__new__(PiCommandBridge)
        bridge._running = True
        bridge._seq_out = 0
        bridge._log_queue = queue.Queue(maxsize=200)
        bridge._shell_log_queue = queue.Queue(maxsize=200)
        bridge._log_queue.put((rc.TARGET_SCOUT, "scout-1"))
        bridge._log_queue.put((rc.TARGET_MISSION, "mission-1"))
        bridge._shell_log_queue.put((rc.TARGET_SHELL, "shell-1"))

        def _fake_send(payload: bytes) -> None:
            frame = rc.unpack_frame(payload)
            entry = rc.parse_log(frame["body"])
            sent.append((entry["target"], entry["line"]))
            if len(sent) >= 3:
                bridge._running = False

        bridge.send_tunnel = _fake_send
        t = threading.Thread(target=bridge._log_sender_loop, daemon=True)
        t.start()
        t.join(timeout=2.0)

        self.assertEqual(
            sent,
            [
                (rc.TARGET_SCOUT, "scout-1"),
                (rc.TARGET_MISSION, "mission-1"),
                (rc.TARGET_SHELL, "shell-1"),
            ],
        )

    def test_handle_tunnel_shell_inline_staged_and_disabled(self):
        bridge = object.__new__(PiCommandBridge)
        bridge.shell_enabled = True
        bridge.args_rx = ArgsReceiver()
        bridge._recent_cmds = {}
        bridge._shell_log_queue = queue.Queue(maxsize=200)
        bridge.shell = ShellRunner(default_cwd=ROOT, log_queue=bridge._shell_log_queue, timeout_s=5.0, max_lines=50)
        acks = []
        bridge.send_tunnel = lambda payload: acks.append(rc.unpack_frame(payload))
        bridge.send_status = lambda: None

        # Inline short command
        cmd = f'"{sys.executable}" -c "print(42)"'
        bridge._handle_tunnel(rc.make_cmd_ex(rc.CMD_SHELL_EXEC, seq=1, arg_text=cmd))
        self.assertEqual(len(acks), 1)
        ack1 = rc.parse_ack(acks[0]["body"])
        self.assertTrue(ack1["ok"], ack1)
        deadline = time.time() + 5.0
        while bridge.shell.is_running() and time.time() < deadline:
            time.sleep(0.05)

        # Staged > 123 byte command via MSG_ARGS_META / MSG_ARGS_CHUNK
        long_cmd = f'"{sys.executable}" -c "print(\'X\' * 20)" # ' + ("pad" * 45)
        self.assertGreater(len(long_cmd.encode("utf-8")), rc.MAX_BODY_SIZE - 1)
        raw_json = json.dumps({"cmd": long_cmd}, separators=(",", ":")).encode("utf-8")
        comp = zlib.compress(raw_json, level=9)
        crc = zlib.crc32(raw_json) & 0xFFFFFFFF
        chunks = [comp[i : i + rc.MAX_BODY_SIZE] for i in range(0, len(comp), rc.MAX_BODY_SIZE)]
        bridge._handle_tunnel(rc.make_args_meta(rc.CMD_SHELL_EXEC, len(chunks), crc, seq=2))
        for idx, ch in enumerate(chunks):
            bridge._handle_tunnel(rc.make_args_chunk(idx, ch, seq=3 + idx))
        bridge._handle_tunnel(
            rc.make_cmd_ex(rc.CMD_SHELL_EXEC, seq=20, flags=rc.FLAG_USE_STAGED_ARGS)
        )
        ack_staged = rc.parse_ack(acks[-1]["body"])
        self.assertTrue(ack_staged["ok"], ack_staged)
        deadline = time.time() + 5.0
        while bridge.shell.is_running() and time.time() < deadline:
            time.sleep(0.05)

        # Disabled mode rejects command
        bridge.shell_enabled = False
        bridge._handle_tunnel(rc.make_cmd_ex(rc.CMD_SHELL_EXEC, seq=21, arg_text="echo nope"))
        ack_off = rc.parse_ack(acks[-1]["body"])
        self.assertFalse(ack_off["ok"])
        self.assertIn("disabled", ack_off["note"])


if __name__ == "__main__":
    unittest.main(verbosity=2)

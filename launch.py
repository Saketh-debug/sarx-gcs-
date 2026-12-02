#!/usr/bin/env python3
"""Common Launch Terminal for SARX Companion Drone (GCS + Live Video Detection).

Unifies all GCS, simulation, onboard autonomy, and live human-detection services
into a single terminal with tagged output and clean shutdown.

Modes:
  sim     Mock ArduCopter + Ground Router + Autonomy + Web UI + Video Detection
  ground  Real ESP32 Ground Router + Web UI (+ optional local Video Detection)
  sitl    Mission Planner SITL Bridge + Ground Router + Autonomy + Web UI + Video Detection
  pi      Onboard Raspberry Pi stack (Autonomy Daemon + Video Detection)
  detect  Live Video Human Detection only (pi_scout_runner.py)

Examples:
  python launch.py
  python launch.py --mode sim --source 0 --gui
  python launch.py --mode sim --source data/test_people.mp4 --gui
  python launch.py --mode ground --com COM5 --no-detect
  python launch.py --mode pi --source 0 --headless
"""

from __future__ import annotations

import argparse
import importlib.util
import os
import signal
import subprocess
import sys
import threading
import time
import webbrowser
from dataclasses import dataclass
from typing import List, Optional

ROOT = os.path.dirname(os.path.abspath(__file__))
VISION_DIR = os.path.join(ROOT, "Drone-human-detection-model")
WEB_DIR = os.path.join(ROOT, "ground", "web_ui")

VENV_PYTHON = os.path.join(ROOT, ".venv", "Scripts", "python.exe")
if not os.path.exists(VENV_PYTHON):
    VENV_PYTHON = os.path.join(ROOT, ".venv", "bin", "python")
if not os.path.exists(VENV_PYTHON):
    VENV_PYTHON = sys.executable

ANSI_COLORS = {
    "vehicle": "\033[96m",   # Cyan
    "sitl": "\033[96m",      # Cyan
    "router": "\033[94m",    # Blue
    "autonomy": "\033[93m",  # Yellow
    "web-ui": "\033[95m",    # Magenta
    "vision": "\033[92m",    # Green
}
RESET = "\033[0m"


@dataclass
class ManagedProcess:
    tag: str
    proc: subprocess.Popen
    critical: bool = True


PROCS: List[ManagedProcess] = []
STOP_EVENT = threading.Event()


def _enable_windows_ansi() -> None:
    if sys.platform == "win32":
        os.system("")  # Enables VT100 ANSI escapes in modern Windows terminals


def _stream_output(tag: str, pipe) -> None:
    color = ANSI_COLORS.get(tag, "")
    prefix = f"{color}[{tag:<8}]{RESET} "
    try:
        for raw_line in iter(pipe.readline, ""):
            if STOP_EVENT.is_set():
                break
            line = raw_line.rstrip("\r\n")
            if line:
                print(f"{prefix}{line}", flush=True)
    except Exception:
        pass
    finally:
        try:
            pipe.close()
        except Exception:
            pass


def _spawn(tag: str, cmd: List[str], cwd: str = ROOT, critical: bool = True) -> ManagedProcess:
    env = os.environ.copy()
    env["PYTHONUNBUFFERED"] = "1"

    popen_kwargs: dict = {
        "cwd": cwd,
        "stdout": subprocess.PIPE,
        "stderr": subprocess.STDOUT,
        "text": True,
        "encoding": "utf-8",
        "errors": "replace",
        "bufsize": 1,
        "env": env,
    }
    if sys.platform == "win32":
        popen_kwargs["creationflags"] = subprocess.CREATE_NEW_PROCESS_GROUP

    proc = subprocess.Popen(cmd, **popen_kwargs)
    mp = ManagedProcess(tag=tag, proc=proc, critical=critical)
    PROCS.append(mp)

    t = threading.Thread(target=_stream_output, args=(tag, proc.stdout), daemon=True)
    t.start()
    return mp


def cleanup(*_args) -> None:
    if STOP_EVENT.is_set():
        return
    STOP_EVENT.set()
    print("\n[launcher] Shutting down all services...", flush=True)

    for mp in reversed(PROCS):
        p = mp.proc
        if p.poll() is not None:
            continue
        try:
            if sys.platform == "win32":
                subprocess.run(
                    ["taskkill", "/F", "/T", "/PID", str(p.pid)],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    timeout=5,
                )
            else:
                p.terminate()
        except Exception:
            pass

    for mp in reversed(PROCS):
        p = mp.proc
        if p.poll() is None:
            try:
                p.wait(timeout=2)
            except Exception:
                try:
                    p.kill()
                except Exception:
                    pass

    print("[launcher] All services stopped.", flush=True)


def _check_vision_deps() -> bool:
    missing = []
    for mod, pkg in (("cv2", "opencv-python"), ("onnxruntime", "onnxruntime"), ("yaml", "pyyaml"), ("numpy", "numpy")):
        if importlib.util.find_spec(mod) is None:
            missing.append(pkg)
    if missing:
        print(
            f"[launcher] WARNING: Missing video detection packages ({', '.join(missing)}).\n"
            f"           Run: \"{VENV_PYTHON}\" -m pip install -r requirements.txt",
            flush=True,
        )
        return False
    return True


def _check_web_ui_ready() -> bool:
    node_modules = os.path.join(WEB_DIR, "node_modules")
    if not os.path.isdir(node_modules):
        print(
            "[launcher] WARNING: ground/web_ui/node_modules not found.\n"
            "           Run: cd ground/web_ui && npm install",
            flush=True,
        )
        return False
    return True


def _build_vision_cmd(args: argparse.Namespace, default_port: str, standby: bool = False) -> List[str]:
    port = args.vision_port or default_port
    cmd = [
        VENV_PYTHON,
        "-u",
        os.path.join(VISION_DIR, "pi_scout_runner.py"),
        "--port",
        port,
        "--source",
        str(args.source),
    ]
    if standby:
        cmd.append("--standby")
    if args.headless:
        cmd.append("--headless")
    else:
        cmd.append("--gui")

    if args.no_record:
        cmd.append("--no-record")
    if args.tilt is not None:
        cmd.extend(["--tilt", str(args.tilt)])
    if args.fps is not None:
        cmd.extend(["--fps", str(args.fps)])
    if args.conf is not None:
        cmd.extend(["--conf", str(args.conf)])
    return cmd


def _prompt_interactive(args: argparse.Namespace) -> argparse.Namespace:
    print("=" * 68)
    print("   SARX COMPANION DRONE — COMMON LAUNCH TERMINAL (GCS + VISION)")
    print("=" * 68)
    print("  1) Simulation + Live Video Detection  (Mock Vehicle + GCS + Vision)")
    print("  2) Ground Station + Video Detection   (ESP32 COM + Web UI)")
    print("  3) Mission Planner SITL + Detection   (SITL + GCS + Vision)")
    print("  4) Pi Onboard Stack                   (Autonomy + Live Detection)")
    print("  5) Video Detection Only               (pi_scout_runner.py)")
    print("=" * 68)

    choice = input("Select launch mode [1-5, default=1]: ").strip() or "1"
    mode_map = {"1": "sim", "2": "ground", "3": "sitl", "4": "pi", "5": "detect"}
    args.mode = mode_map.get(choice, "sim")

    if args.mode == "ground":
        com = input("Enter ESP32 COM/Serial port [default=COM5]: ").strip()
        if com:
            args.com = com
        run_vis = input("Also launch local Video Detection on this machine? [y/N]: ").strip().lower()
        args.no_detect = run_vis not in ("y", "yes")

    if not args.no_detect:
        src = input(f"Camera/Video source (0=webcam/CSI, or path like data/test_people.mp4) [default={args.source}]: ").strip()
        if src:
            args.source = src

        default_gui = "n" if args.headless else "y"
        gui_ans = input(f"Show live OpenCV detection window? [Y/n, default={default_gui.upper()}]: ").strip().lower()
        if gui_ans in ("y", "yes"):
            args.headless = False
        elif gui_ans in ("n", "no"):
            args.headless = True

    return args


def launch_stack(args: argparse.Namespace) -> None:
    mode = args.mode
    npm_cmd = "npm.cmd" if sys.platform == "win32" else "npm"
    launch_web = mode in ("sim", "ground", "sitl")
    launch_vision = not args.no_detect

    if launch_vision and not _check_vision_deps():
        if mode == "detect":
            sys.exit(1)
        print("[launcher] Skipping video detection until dependencies are installed.", flush=True)
        launch_vision = False

    if launch_web and not _check_web_ui_ready():
        launch_web = False

    print("\n" + "=" * 68)
    print(f"  LAUNCHING MODE: {mode.upper()}")
    print("=" * 68, flush=True)

    # 1. Vehicle / Bridge (sim or sitl)
    if mode == "sim":
        print("[launcher] Starting Mock ArduCopter Vehicle...", flush=True)
        _spawn("vehicle", [VENV_PYTHON, "-u", os.path.join(ROOT, "simulation", "mock_vehicle.py")])
        time.sleep(1.0)
    elif mode == "sitl":
        print("[launcher] Starting Mission Planner SITL Bridge (tcp:127.0.0.1:5762)...", flush=True)
        _spawn("sitl", [VENV_PYTHON, "-u", os.path.join(ROOT, "simulation", "sitl_bridge.py")])
        time.sleep(1.5)

    # 2. Ground Router
    if mode in ("sim", "sitl"):
        print("[launcher] Starting Ground Router (udpin:127.0.0.1:14551 -> WS:8080)...", flush=True)
        _spawn(
            "router",
            [
                VENV_PYTHON,
                "-u",
                os.path.join(ROOT, "ground", "router", "ground_router.py"),
                "--link",
                "udpin:127.0.0.1:14551",
                "--mp-udp",
                "127.0.0.1:14559",
            ],
        )
        time.sleep(0.8)
    elif mode == "ground":
        print(f"[launcher] Starting Ground Router ({args.com} @ {args.baud} baud -> WS:8080)...", flush=True)
        _spawn(
            "router",
            [
                VENV_PYTHON,
                "-u",
                os.path.join(ROOT, "ground", "router", "ground_router.py"),
                "--link",
                args.com,
                "--baud",
                str(args.baud),
            ],
        )
        time.sleep(0.8)

    # 3. Pi Autonomy Daemon
    if mode in ("sim", "sitl"):
        print("[launcher] Starting Pi Autonomy Daemon (udpin:127.0.0.1:14553)...", flush=True)
        _spawn(
            "autonomy",
            [
                VENV_PYTHON,
                "-u",
                os.path.join(ROOT, "onboard_pi", "autonomy", "main.py"),
                "--conn",
                "udpin:127.0.0.1:14553",
                "--takeoff-alt",
                "15",
                "--accept-radius",
                "2.5",
            ],
        )
        time.sleep(0.8)
    elif mode == "pi":
        print(f"[launcher] Starting Pi Autonomy Daemon ({args.pi_conn})...", flush=True)
        _spawn(
            "autonomy",
            [
                VENV_PYTHON,
                "-u",
                os.path.join(ROOT, "onboard_pi", "autonomy", "main.py"),
                "--conn",
                args.pi_conn,
                "--takeoff-alt",
                "15",
                "--accept-radius",
                "2.5",
            ],
        )
        time.sleep(0.8)

    # 4. React Web UI
    if launch_web:
        print("[launcher] Starting React Web UI (http://127.0.0.1:5173)...", flush=True)
        _spawn("web-ui", [npm_cmd, "run", "dev"], cwd=WEB_DIR)
        time.sleep(1.8)

    # 5. Human Detection & Geotagging Pipeline
    if launch_vision:
        default_vport = "udpin:127.0.0.1:14550" if mode == "sim" else "auto"
        use_standby = mode in ("sim", "sitl", "pi")
        print(
            f"[launcher] Starting Live Human Detection (source={args.source}, "
            f"port={args.vision_port or default_vport}, standby={use_standby})...",
            flush=True,
        )
        _spawn(
            "vision",
            _build_vision_cmd(args, default_vport, standby=use_standby),
            cwd=VISION_DIR,
            critical=(mode == "detect"),
        )

    print("\n" + "=" * 68)
    print("  ALL SELECTED SERVICES ARE RUNNING")
    if launch_web:
        print("  Web GCS UI:        http://127.0.0.1:5173")
        print("  Ground WebSocket:  ws://127.0.0.1:8080")
    if launch_vision:
        print(f"  Video Detection:   source={args.source} ({'headless' if args.headless else 'GUI window'})")
        print("  Detection Outputs: Drone-human-detection-model/output/")
    print("  Press Ctrl+C in this terminal to stop all services cleanly.")
    print("=" * 68 + "\n", flush=True)

    if launch_web and not args.no_browser:
        try:
            webbrowser.open("http://127.0.0.1:5173")
        except Exception:
            pass

    try:
        while not STOP_EVENT.is_set():
            for mp in PROCS:
                code = mp.proc.poll()
                if code is not None:
                    print(f"[launcher] [{mp.tag}] exited with code {code}", flush=True)
                    if mp.critical:
                        cleanup()
                        return
            time.sleep(0.5)
    except KeyboardInterrupt:
        cleanup()


def parse_args() -> argparse.Namespace:
    default_headless = sys.platform.startswith("linux") and not os.environ.get("DISPLAY")
    parser = argparse.ArgumentParser(description="SARX Companion Drone Common Launch Terminal")
    parser.add_argument(
        "--mode",
        choices=["sim", "ground", "sitl", "pi", "detect"],
        default=None,
        help="Launch mode (omit for interactive menu)",
    )
    parser.add_argument("--source", default="0", help="Camera index (0, 1), /dev/video0, or video path")
    parser.add_argument("--gui", dest="headless", action="store_false", default=default_headless, help="Show live OpenCV window")
    parser.add_argument("--headless", dest="headless", action="store_true", help="Run video detection without GUI window")
    parser.add_argument("--no-detect", action="store_true", help="Skip launching video human detection")
    parser.add_argument("--no-record", action="store_true", help="Disable MP4 video recording in detection pipeline")
    parser.add_argument("--com", default="COM5", help="ESP32 COM/serial port for ground mode (default: COM5)")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate for ground mode (default: 115200)")
    parser.add_argument("--pi-conn", default="udpin:127.0.0.1:14552", help="Autonomy MAVLink conn string in pi mode")
    parser.add_argument("--vision-port", default=None, help="Override MAVLink port passed to pi_scout_runner.py")
    parser.add_argument("--tilt", type=float, default=None, help="Camera mount tilt deg override")
    parser.add_argument("--fps", type=float, default=None, help="Target detection FPS override")
    parser.add_argument("--conf", type=float, default=None, help="Detection confidence threshold override")
    parser.add_argument("--no-browser", action="store_true", help="Do not auto-open browser")
    return parser.parse_args()


def main() -> None:
    _enable_windows_ansi()
    signal.signal(signal.SIGINT, cleanup)
    if hasattr(signal, "SIGBREAK"):
        signal.signal(signal.SIGBREAK, cleanup)

    args = parse_args()
    if args.mode is None:
        args = _prompt_interactive(args)

    launch_stack(args)


if __name__ == "__main__":
    main()

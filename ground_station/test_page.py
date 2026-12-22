"""Second page of the ground launcher: the field tests from GEOTAGGING_AUDIT.md.

Only the vision runner starts on the drone (the bridge's normal START_SCOUT command).
Every test script runs on this laptop, on run folders copied into geotag_vid_detection/output.
"""

from __future__ import annotations

import glob
import json
import os
import statistics
import subprocess
import sys
import threading
import tkinter as tk
from tkinter import ttk, scrolledtext
from typing import Any, Dict, List, Optional

import remote_cmd_codec as rc

GEOTAG_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "geotag_vid_detection"))
EVAL_PYTHON = r"C:\NIDAR\eval-venv\Scripts\python.exe"  # has torch and ultralytics
WEIGHTS = "C:/NIDAR/eval-venv/weights"
MODELS = (
    "models/yolo26s_640_ncnn_model",
    "models/yolo26n_640_ncnn_model",
    "models/yolo26n_960_ncnn_model",
    "models/yolo26n_1280_ncnn_model",
)
# Saves the middle frame of a video, for test 4.
GRAB_FRAME = (
    "import cv2, sys\n"
    "c = cv2.VideoCapture(sys.argv[1])\n"
    "c.set(cv2.CAP_PROP_POS_FRAMES, c.get(cv2.CAP_PROP_FRAME_COUNT) // 2)\n"
    "ok, frame = c.read()\n"
    "sys.exit(0 if ok and cv2.imwrite(sys.argv[2], frame) else 'Could not read ' + sys.argv[1])\n"
)


def run_attitude(run_dir: str) -> Optional[tuple]:
    """Median pitch and roll logged during a run."""
    try:
        with open(os.path.join(run_dir, "attitude.jsonl"), encoding="utf-8") as f:
            rows = [json.loads(line) for line in f]
        return (statistics.median(r["pitch_deg"] for r in rows),
                statistics.median(r["roll_deg"] for r in rows))
    except (OSError, ValueError, KeyError):  # missing, unreadable or empty
        return None


def local_runs() -> List[str]:
    out = os.path.join(GEOTAG_DIR, "output")
    if not os.path.isdir(out):
        return []
    return sorted(
        (n for n in os.listdir(out)
         if not n.startswith("model_compare") and os.path.isdir(os.path.join(out, n))),
        reverse=True,
    )


class TestPage(ttk.Frame):
    def __init__(self, parent: tk.Misc, app: Any) -> None:
        super().__init__(parent)
        self.app = app
        self._drone_buttons: List[ttk.Button] = []
        self._proc: Optional[subprocess.Popen] = None
        self._local_busy = False
        self._local_cancel = False
        self._build()

    # ---------- layout ----------

    def _build(self) -> None:
        self.columnconfigure(2, weight=1)
        self.rowconfigure(0, weight=1)
        controls = self._scrollable()
        col_a, col_b, col_log = ttk.Frame(controls), ttk.Frame(controls), ttk.Frame(self)
        col_a.pack(side="left", anchor="n", fill="y", padx=(0, 6), pady=4)
        col_b.pack(side="left", anchor="n", fill="y", padx=(0, 6), pady=4)
        col_log.grid(row=0, column=2, sticky="nsew", pady=4)

        # Tests 1, 3 and the flights: the vision runner
        box = self._box(col_a, "On the drone: start the Vision runner")
        self.model_var = tk.StringVar(value=MODELS[0])
        self._row(box, "Model", ttk.Combobox(box, textvariable=self.model_var, values=MODELS, width=28))
        self._drone_button(box, "Test 1: orientation (records video)", lambda: self._start_vision({}))
        self._drone_button(
            box, "Test 3: bench, props off (no recording)",
            lambda: self._start_vision({"--no-record": True}),
        )
        self._drone_button(
            box, "Flight run: tests 5-11 (dedup 4, min-det 3)",
            lambda: self._start_vision({"--dedup": "4", "--min-det": "3"}),
        )
        self._drone_button(box, "Stop Vision", lambda: self.app._send_cmd(rc.CMD_STOP_SCOUT))
        self.vision_status = ttk.Label(box, text="Vision: UNKNOWN")
        self.vision_status.pack(anchor="w")

        box = self._box(col_a, "On this laptop: which run")
        runs = local_runs()
        self.run_var = tk.StringVar(value=runs[0] if runs else "")
        self.run_combo = ttk.Combobox(
            box, textvariable=self.run_var, width=24,
            postcommand=lambda: self.run_combo.configure(values=local_runs()),
        )
        self._row(box, "Run folder", self.run_combo)
        self.python_var = tk.StringVar(value=EVAL_PYTHON if os.path.isfile(EVAL_PYTHON) else sys.executable)
        self._row(box, "Python", ttk.Entry(box, textvariable=self.python_var, width=28))
        self._button(box, "Open run folder", self._open_run)
        self._note(box, "Copy the run folder from the Pi into geotag_vid_detection/output first.")
        self._button(box, "Stop laptop script", self.stop_local)
        self._button(box, "Unit tests", lambda: self._run_local([["-m", "unittest", "discover", "-s", "tests"]]))
        self.local_status = ttk.Label(box, text="Laptop: idle")
        self.local_status.pack(anchor="w")

        # Test 4
        box = self._box(col_b, "Test 4: ground projection")
        self.height_var = tk.StringVar(value="3.2")
        self._row(box, "Lens height (m)", ttk.Entry(box, textvariable=self.height_var, width=8))
        self.markers_var = tk.StringVar(value="1.0,0 2.0,0 3.0,0 2.0,-1.0 2.0,1.0")
        self._row(box, "Markers fwd,right", ttk.Entry(box, textvariable=self.markers_var, width=28))
        self._button(box, "Show where markers will be visible", self._marker_area)
        self._button(box, "Click markers in the run's video", self._ground_test)
        self._note(box, "Record a run with the markers in view (Test 1 button), then pick its folder.")

        # Result reports
        box = self._box(col_b, "Tests 5-8 and 10: reports")
        self._button(box, "Tags by heading (tests 5, 8)", lambda: self._report([]))
        self._button(box, "GPS scatter, drone still (test 6)", lambda: self._report(["--still"]))
        self._button(box, "Height over the run (test 7)", lambda: self._report(["--heights"]))
        self.truth_var = tk.StringVar()
        self._row(box, "Surveyed LAT,LON", ttk.Entry(box, textvariable=self.truth_var, width=24))
        self._button(box, "Error against surveyed point (test 10)", self._report_truth)

        box = self._box(col_b, "Tests 9 and 11 (slow, run the large models)")
        self.frames_var = tk.StringVar()
        self._row(box, "Frames (test 9)", ttk.Entry(box, textvariable=self.frames_var, width=24))
        self._button(box, "Test 9: fit camera mount angle", self._test9)
        self._note(box, "Frames where only the one person is visible, e.g. 200-300 450-550.")
        self._button(box, "Test 11: detect and count people", self._test11)

        # Outputs
        col_log.rowconfigure(0, weight=3)
        col_log.rowconfigure(1, weight=2)
        col_log.columnconfigure(0, weight=1)
        self.result_log = self._log(col_log, 0, "Test script output (laptop)")
        self.vision_log = self._log(col_log, 1, "Vision output (drone)")

    def _scrollable(self) -> ttk.Frame:
        """A frame for the controls that scrolls when the window is short."""
        canvas = tk.Canvas(self, highlightthickness=0,
                           background=ttk.Style().lookup("TFrame", "background"))
        bar = ttk.Scrollbar(self, orient="vertical", command=canvas.yview)
        inner = ttk.Frame(canvas)
        canvas.create_window((0, 0), window=inner, anchor="nw")
        canvas.configure(yscrollcommand=bar.set)
        canvas.grid(row=0, column=0, sticky="ns")
        bar.grid(row=0, column=1, sticky="ns", padx=(0, 6))
        inner.bind("<Configure>", lambda _e: canvas.configure(
            width=inner.winfo_reqwidth(), scrollregion=canvas.bbox("all")))

        def wheel(event: Any) -> None:
            if inner.winfo_reqheight() > canvas.winfo_height():
                canvas.yview_scroll(-1 if event.delta > 0 else 1, "units")

        canvas.bind("<Enter>", lambda _e: canvas.bind_all("<MouseWheel>", wheel))
        canvas.bind("<Leave>", lambda _e: canvas.unbind_all("<MouseWheel>"))
        return inner

    @staticmethod
    def _box(parent: ttk.Frame, title: str) -> ttk.Frame:
        frame = ttk.LabelFrame(parent, text=title, padding=(8, 4))
        frame.pack(fill="x", pady=(0, 6))
        return frame

    @staticmethod
    def _row(parent: ttk.Frame, label: str, widget: tk.Widget) -> None:
        row = ttk.Frame(parent)
        row.pack(fill="x", pady=1)
        ttk.Label(row, text=label, width=15).pack(side="left")
        widget.pack(in_=row, side="left")
        widget.lift()  # created before `row`, so raise it above

    @staticmethod
    def _button(parent: ttk.Frame, text: str, command: Any) -> ttk.Button:
        btn = ttk.Button(parent, text=text, command=command)
        btn.pack(fill="x", pady=1)
        return btn

    def _drone_button(self, parent: ttk.Frame, text: str, command: Any) -> None:
        self._drone_buttons.append(self._button(parent, text, command))

    @staticmethod
    def _note(parent: ttk.Frame, text: str) -> None:
        ttk.Label(parent, text=text, foreground="#555555", wraplength=270,
                  justify="left").pack(anchor="w", pady=(0, 2))

    def _log(self, parent: ttk.Frame, row: int, title: str) -> scrolledtext.ScrolledText:
        frame = ttk.LabelFrame(parent, text=title)
        frame.grid(row=row, column=0, sticky="nsew", pady=(0, 4))
        text = scrolledtext.ScrolledText(
            frame, wrap="word", font=("Consolas", 9), width=40, height=6,
            state="disabled", bg="#111418", fg="#e6edf3",
        )
        ttk.Button(frame, text="Clear", command=lambda: self.app._clear_widget(text)).pack(
            side="bottom", anchor="e", padx=6, pady=(0, 4))
        text.pack(fill="both", expand=True, padx=6, pady=(4, 2))
        return text

    # ---------- called by the launcher ----------

    def set_connected(self, connected: bool) -> None:
        for btn in self._drone_buttons:
            btn.configure(state="normal" if connected else "disabled")

    def add_result(self, line: str) -> None:
        self.app._append_widget(self.result_log, line)

    def add_vision(self, line: str) -> None:
        self.app._append_widget(self.vision_log, line)

    def show_status(self, st: Dict[str, Any]) -> None:
        def word(running: bool, code: Optional[int]) -> str:
            if running:
                return "RUNNING"
            return "STOPPED" if code is None else f"STOPPED (exit {code})"

        self.vision_status.configure(text=f"Vision: {word(st['scout_running'], st['scout_code'])}")

    # ---------- actions ----------

    def _start_vision(self, extra: Dict[str, Any]) -> None:
        if not self.app.bridge:
            return
        flags = {"--model": self.model_var.get().strip(), "--fps": "6", **extra}
        args = rc.build_flag_args(rc.SCOUT_FLAG_SPEC, flags)
        self.add_vision("> pi_scout_runner.py " + " ".join(args))
        self.app.bridge.send_command(rc.CMD_START_SCOUT, args_dict=flags)

    def _run_dir(self) -> Optional[str]:
        """'output/<run>' for the chosen folder."""
        run = self.run_var.get().strip()
        if not run or not os.path.isdir(os.path.join(GEOTAG_DIR, "output", run)):
            self.add_result("Pick a run folder (copy it from the Pi into geotag_vid_detection/output).")
            return None
        return f"output/{run}"

    def _open_run(self) -> None:
        run_dir = self._run_dir()
        if run_dir and hasattr(os, "startfile"):
            os.startfile(os.path.join(GEOTAG_DIR, os.path.normpath(run_dir)))

    def _height(self) -> Optional[str]:
        try:
            height = float(self.height_var.get())
        except ValueError:
            height = 0.0
        if height <= 0:
            self.add_result("Lens height must be a number above 0.")
            return None
        return str(height)

    def _marker_area(self) -> None:
        height = self._height()
        if height:
            self._run_local([["tools/ground_test.py", "--height", height]])

    def _ground_test(self) -> None:
        height, run_dir = self._height(), self._run_dir()
        if not height or not run_dir:
            return
        markers = self.markers_var.get().split()
        try:
            valid = bool(markers) and all(len([float(x) for x in m.split(",")]) == 2 for m in markers)
        except ValueError:
            valid = False
        if not valid:
            self.add_result("Markers must be FORWARD,RIGHT pairs such as 1.0,0 2.0,-1.0")
            return
        videos = glob.glob(os.path.join(GEOTAG_DIR, run_dir, "*_raw.mp4"))
        if not videos:
            self.add_result("That run has no *_raw.mp4 video (was it started without recording?).")
            return
        attitude = run_attitude(os.path.join(GEOTAG_DIR, run_dir))
        if attitude is None:
            self.add_result("No attitude log in that run; assuming the drone was level.")
            attitude = (0.0, 0.0)
        frame = f"{run_dir}/ground_test_frame.png"
        self._run_local([
            ["-c", GRAB_FRAME, videos[0], frame],
            ["tools/ground_test.py", "--height", height, "--image", frame,
             "--pitch", f"{attitude[0]:.2f}", "--roll", f"{attitude[1]:.2f}",
             "--markers", *markers],
        ])

    def _report(self, extra: List[str]) -> None:
        run_dir = self._run_dir()
        if run_dir:
            self._run_local([["tools/tag_report.py", run_dir, *extra]])

    def _report_truth(self) -> None:
        parts = self.truth_var.get().replace(" ", "").split(",")
        try:
            lat, lon = (float(p) for p in parts)
        except ValueError:
            self.add_result("Enter the surveyed point as LAT,LON.")
            return
        # "=" keeps argparse from reading a negative latitude as a flag.
        self._report([f"--truth={lat},{lon}"])

    def _compare(self, run_dir: str, model: str, size: int) -> List[str]:
        out = f"output/model_compare_{os.path.basename(run_dir)}"
        return [
            "tools/compare_models.py", "--models", f"{WEIGHTS}/{model}.pt", "--sizes", str(size),
            "--videos", f"{run_dir}/*_raw.mp4", "--out", out,
        ]

    def _test9(self) -> None:
        run_dir = self._run_dir()
        if not run_dir:
            return
        frames = self.frames_var.get().split()
        if not frames or not all(
            len(f.split("-")) == 2 and all(p.isdigit() for p in f.split("-")) for f in frames
        ):
            self.add_result("Enter frame ranges such as 200-300 450-550.")
            return
        run = os.path.basename(run_dir)
        self._run_local([
            self._compare(run_dir, "yolo26m", 1280),
            ["tools/fit_mount_angle.py", "--detections", f"output/model_compare_{run}/yolo26m_1280.json",
             "--flight", run, "--frames", *frames, "--hfov", "62.7"],
        ])

    def _test11(self) -> None:
        run_dir = self._run_dir()
        if not run_dir:
            return
        run = os.path.basename(run_dir)
        self._run_local([
            self._compare(run_dir, "yolo26s", 640),
            ["tools/replay_flight.py", "--flight", run, "--detections",
             f"output/model_compare_{run}/yolo26s_640.json", "--dedup", "4", "--min-det", "3"],
        ])

    # ---------- local processes ----------

    def _run_local(self, commands: List[List[str]]) -> None:
        """Run scripts one after another, stopping at the first failure."""
        if self._local_busy:
            self.add_result("A laptop script is already running.")
            return
        python = self.python_var.get().strip()
        self._local_busy, self._local_cancel = True, False
        self.local_status.configure(text="Laptop: RUNNING")

        def emit(line: str) -> None:
            self.app.events.put({"kind": "local_log", "line": line})

        def worker() -> None:
            env = dict(os.environ, PYTHONUNBUFFERED="1", PYTHONIOENCODING="utf-8", PYTHONPATH=GEOTAG_DIR)
            code = 0
            try:
                for args in commands:
                    if self._local_cancel:
                        break
                    emit("> grab a frame from the video" if args[0] == "-c" else "> laptop: " + " ".join(args))
                    self._proc = subprocess.Popen(
                        [python, "-u", *args], cwd=GEOTAG_DIR, env=env,
                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                        text=True, encoding="utf-8", errors="replace",
                        creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
                    )
                    for line in self._proc.stdout:
                        emit(line.rstrip())
                    code = self._proc.wait()
                    if code != 0:
                        break
                if self._local_cancel:
                    emit("[stopped]")
                else:
                    emit("[finished]" if code == 0 else f"[failed, exit code {code}]")
            except OSError as exc:
                emit(f"Could not run {python}: {exc}")
            finally:
                self._proc = None
                self._local_busy = False
                self.app.events.put({"kind": "local_done"})

        threading.Thread(target=worker, daemon=True).start()

    def local_finished(self) -> None:
        self.local_status.configure(text="Laptop: idle")

    def stop_local(self) -> None:
        self._local_cancel = True
        proc = self._proc
        if proc is not None and proc.poll() is None:
            proc.terminate()

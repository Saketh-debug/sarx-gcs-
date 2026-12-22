"""Replay a recorded flight through the real PiScoutPipeline loop (laptop, no Pi needed).

The camera, Pixhawk and detector are replaced by the recorded raw video frame count,
the *.jsonl telemetry logs and a detections file written by compare_models.py:

    python tools/replay_flight.py --flight 2026-12-18_11-13-59 \
        --detections output/model_compare/ncnn_yolo26s_640.json --dedup 4 --min-det 3

Settings not given here come from config/scout_config.yaml. Telemetry is matched to
frames by row number, so this cannot test camera-to-telemetry timing.
"""

import argparse
import contextlib
import io
import json
import os
import sys
import tempfile
import time

import cv2
import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, ROOT)

import pi_scout_runner as runner  # noqa: E402
from src.core.types import BoundingBox, Detection, Telemetry  # noqa: E402

FPS = 10.0  # spacing given to replayed frames; only the tracker's time gap depends on it


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--flight", required=True, help="folder name under output/")
    ap.add_argument("--detections", required=True, help="JSON written by compare_models.py")
    ap.add_argument("--tilt", type=float)
    ap.add_argument("--dedup", type=float)
    ap.add_argument("--min-det", type=int)
    ap.add_argument("--conf", type=float, default=0.25)
    args = ap.parse_args()

    flight_dir = os.path.abspath(os.path.join("output", args.flight))
    with open(os.path.abspath(args.detections)) as f:
        detections = json.load(f)[args.flight]
    logs = {}
    for name in ("altitude", "attitude", "gps"):
        with open(os.path.join(flight_dir, name + ".jsonl")) as f:
            logs[name] = [json.loads(line) for line in f]
    video = cv2.VideoCapture(os.path.join(flight_dir, args.flight + "_raw.mp4"))
    total = min(int(video.get(cv2.CAP_PROP_FRAME_COUNT)), len(logs["gps"]))
    if total <= 0:
        sys.exit(f"No raw video frames or telemetry in {flight_dir}")

    start = time.time()
    index = [0]
    blank = np.zeros((720, 1280, 3), np.uint8)

    class Camera:
        is_video_file, actual_width, actual_height, actual_fps = True, 1280, 720, FPS
        sensor_mode_applied = None

        def __init__(self, **kwargs):
            self.next, self.warm = 0, False

        def start(self):
            pass

        def stop(self):
            pass

        def is_alive(self):
            return self.next < total

        def read_latest(self):
            if not self.warm:  # initialize() reads one frame before the loop starts
                self.warm = True
                return True, blank.copy(), 0, start
            if self.next >= total:
                return False, None, self.next, start
            index[0] = self.next
            self.next += 1
            return True, blank.copy(), index[0], start + index[0] / FPS

    class Pixhawk:
        def __init__(self, **kwargs):
            pass

        def start(self):
            pass

        def stop(self):
            pass

        def get_telemetry_at(self, when):
            alt, att, gps = (logs[n][index[0]] for n in ("altitude", "attitude", "gps"))
            return Telemetry(
                when, gps["lat_deg"], gps["lon_deg"], alt["altitude_agl_m"],
                att["yaw_deg"], att["pitch_deg"], att["roll_deg"],
                using_defaults=alt["using_defaults"] or att["using_defaults"] or gps["using_defaults"],
            )

    class Detector:
        last_inference_ms = 0.0

        def detect(self, frame, frame_idx, timestamp):
            return [
                Detection(BoundingBox(*box), frame_idx, timestamp)
                for box in detections.get(str(index[0]), []) if box[4] >= args.conf
            ]

    cfg = runner.load_yaml_config(os.path.join(ROOT, "config", "scout_config.yaml"))
    cfg["camera"]["source"] = "replay.mp4"
    if args.tilt is not None:
        cfg["camera"]["mount_pitch_deg"] = args.tilt
    if args.dedup is not None:
        cfg["geotagging"]["dedup_radius_m"] = args.dedup
    if args.min_det is not None:
        cfg["geotagging"]["min_detections_to_confirm"] = args.min_det
    cfg["detection"]["target_fps"] = 1000
    cfg["output"].update(directory=tempfile.mkdtemp(prefix="replay_"), record_video=False, headless=True)
    cfg["ctrl_port"] = 0  # any free port

    runner.ThreadedCamera, runner.PixhawkMavlinkReader = Camera, Pixhawk
    pipeline = runner.PiScoutPipeline(cfg)
    pipeline._create_detector = Detector
    with contextlib.redirect_stdout(io.StringIO()) as log:
        pipeline.run()
    if "[ERROR]" in log.getvalue():
        sys.exit(log.getvalue()[-3000:])

    survivors = pipeline.survivor_table.get_confirmed_survivors()
    print(f"{total} frames, tilt {pipeline.camera_tilt_deg}, dedup {pipeline.dedup_radius_m} m, "
          f"min-det {pipeline.min_detections}: {len(survivors)} entries")
    for s in survivors:
        print(f"  #{s.survivor_id:2d}  {s.latitude:.7f}, {s.longitude:.7f}  seen {s.detection_count} times")
    print(f"Full output (including detections.jsonl): {pipeline.output_dir}")


if __name__ == "__main__":
    main()

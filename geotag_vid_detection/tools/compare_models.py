"""Run person detectors over recorded raw flight video and save every detection.

Needs ultralytics and torch (laptop only, not the Pi):
    python tools/compare_models.py --models yolo26n.pt yolo11s.pt --sizes 640 960

Each run is written to output/model_compare/<model>_<size>.json as
{flight: {frame_index: [[x1, y1, x2, y2, confidence], ...]}}.
Labels are {flight: {frame: [[x1, y1, x2, y2, ignore], ...]}}, listing every frame.
With --labels, also prints recall and false positives at several confidence thresholds.
"""

import argparse
import glob
import json
import os
import time

import cv2

PERSON = 0


def iou(a, b):
    x1, y1 = max(a[0], b[0]), max(a[1], b[1])
    x2, y2 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0.0, x2 - x1) * max(0.0, y2 - y1)
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def score(detections, labels, conf, match_iou=0.3):
    """Recall and false positives per frame over the labelled frames only."""
    found = total = false_pos = frames = 0
    for flight, per_frame in labels.items():
        for frame, truth in per_frame.items():
            frames += 1
            unused = [t for t in truth if not t[4]]
            ignored = [t for t in truth if t[4]]  # tiny or cut-off people: neither hit nor miss
            total += len(unused)
            boxes = [d for d in detections[flight].get(frame, []) if d[4] >= conf]
            for box in sorted(boxes, key=lambda d: -d[4]):
                best = max(unused, key=lambda t: iou(box, t), default=None)
                if best is not None and iou(box, best) >= match_iou:
                    unused.remove(best)
                    found += 1
                elif not any(iou(box, t) >= match_iou for t in ignored):
                    false_pos += 1
    return found / max(1, total), false_pos / max(1, frames)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--models", nargs="+", required=True)
    ap.add_argument("--sizes", nargs="+", type=int, default=[640])
    ap.add_argument("--videos", default="output/*/*_raw.mp4")
    ap.add_argument("--out", default="output/model_compare")
    ap.add_argument("--labels", help="answer key, e.g. data/person_labels_2026-12.json")
    args = ap.parse_args()

    from ultralytics import YOLO

    labels = None
    if args.labels:
        with open(args.labels) as f:
            labels = json.load(f)
    os.makedirs(args.out, exist_ok=True)

    for name in args.models:
        model = YOLO(name)
        for size in args.sizes:
            tag = f"{os.path.splitext(os.path.basename(name))[0]}_{size}"
            path = os.path.join(args.out, tag + ".json")
            if os.path.exists(path):
                with open(path) as f:
                    result = json.load(f)
                ms = None
            else:
                result, count, start = {}, 0, time.time()
                for video in sorted(glob.glob(args.videos)):
                    frames = result[os.path.basename(os.path.dirname(video))] = {}
                    cap = cv2.VideoCapture(video)
                    index = 0
                    while True:
                        ok, image = cap.read()
                        if not ok:
                            break
                        boxes = model.predict(image, imgsz=size, conf=0.1, classes=[PERSON], verbose=False)[0].boxes
                        if len(boxes):
                            frames[str(index)] = [
                                [round(v, 1) for v in xyxy] + [round(c, 3)]
                                for xyxy, c in zip(boxes.xyxy.tolist(), boxes.conf.tolist())
                            ]
                        index += 1
                        count += 1
                ms = 1000 * (time.time() - start) / max(1, count)
                with open(path, "w") as f:
                    json.dump(result, f)

            line = f"{tag:<18}" + (f" {ms:6.1f} ms/frame" if ms else " (cached)       ")
            if labels:
                for conf in (0.15, 0.25, 0.4, 0.55):
                    recall, fp = score(result, labels, conf)
                    line += f" | @{conf}: recall {recall:5.1%} fp/frame {fp:.3f}"
            print(line, flush=True)


if __name__ == "__main__":
    main()

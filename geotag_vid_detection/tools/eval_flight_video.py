"""Evaluate person detectors on recorded drone flight videos and check rotation invariance."""

from __future__ import annotations

import argparse
import os
import sys
import time
from pathlib import Path
from typing import List, Optional, Tuple

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from src.detection.base import BaseDetector
from src.detection.ncnn_detector import NcnnPersonDetector
from src.detection.onnx_detector import OnnxPersonDetector
from src.detection.yolo_detector import Yolo26Detector


def load_detector(model_path: str, conf: float, imgsz: int, threads: int) -> BaseDetector:
    p = Path(model_path)
    if p.is_dir():
        return NcnnPersonDetector(
            model_path=str(p),
            confidence_threshold=conf,
            imgsz=imgsz,
            num_threads=threads,
        )
    if p.suffix.lower() == ".onnx":
        return OnnxPersonDetector(
            model_path=str(p),
            confidence_threshold=conf,
            num_threads=threads,
        )
    return Yolo26Detector(
        model_name=str(p),
        confidence_threshold=conf,
        imgsz=imgsz,
    )


def _apply_clahe(frame: np.ndarray, clip: float) -> np.ndarray:
    lab = cv2.cvtColor(frame, cv2.COLOR_BGR2LAB)
    l_ch, a_ch, b_ch = cv2.split(lab)
    cl = cv2.createCLAHE(clipLimit=clip, tileGridSize=(8, 8)).apply(l_ch)
    return cv2.cvtColor(cv2.merge((cl, a_ch, b_ch)), cv2.COLOR_LAB2BGR)


def evaluate_video(
    detector: BaseDetector,
    video_path: str,
    stride: int = 5,
    crop_hud: int = 36,
    clahe_clip: float = 0.0,
    rotations: bool = False,
) -> None:
    cap = cv2.VideoCapture(video_path)
    if not cap.isOpened():
        raise RuntimeError(f"Could not open video: {video_path}")

    frames: List[Tuple[int, np.ndarray]] = []
    idx = 0
    while True:
        ok, frame = cap.read()
        if not ok or frame is None:
            break
        if idx % stride == 0:
            if crop_hud > 0 and frame.shape[0] > crop_hud:
                frame = frame[crop_hud:, :, :]
            frames.append((idx, frame))
        idx += 1
    cap.release()

    rot_codes = (
        [("0", None), ("90cw", cv2.ROTATE_90_CLOCKWISE), ("180", cv2.ROTATE_180), ("90ccw", cv2.ROTATE_90_COUNTERCLOCKWISE)]
        if rotations
        else [("0", None)]
    )

    print(f"\n=== {video_path} ({len(frames)} sampled frames, stride={stride}) ===")
    for rname, rcode in rot_codes:
        hits = 0
        boxes = 0
        confs: List[float] = []
        areas: List[float] = []
        t0 = time.monotonic()
        for fidx, fr in frames:
            img = fr if rcode is None else cv2.rotate(fr, rcode)
            if clahe_clip > 0:
                img = _apply_clahe(img, clahe_clip)
            dets = detector.detect(img, frame_idx=fidx, timestamp=0.0)
            if dets:
                hits += 1
                boxes += len(dets)
                for d in dets:
                    confs.append(d.bbox.confidence)
                    areas.append(d.bbox.width * d.bbox.height)
        ms = ((time.monotonic() - t0) / max(1, len(frames))) * 1000.0
        mean_c = float(np.mean(confs)) if confs else 0.0
        med_area = float(np.median(areas)) if areas else 0.0
        print(
            f"  rot={rname:5s} | hit_frames={hits:3d}/{len(frames)} "
            f"| boxes={boxes:3d} | mean_conf={mean_c:.3f} "
            f"| med_area={med_area:7.0f}px2 | {ms:5.1f} ms/frame"
        )


def main() -> None:
    p = argparse.ArgumentParser(description="Benchmark person detector on recorded drone videos")
    p.add_argument("--model", default="models/yolo26n_ncnn_model", help="Path to .pt, .onnx, or NCNN folder")
    p.add_argument("--video", action="append", required=True, help="Video file path (can pass multiple)")
    p.add_argument("--conf", type=float, default=0.25, help="Confidence threshold")
    p.add_argument("--imgsz", type=int, default=640, help="Inference input size")
    p.add_argument("--threads", type=int, default=4, help="CPU threads for NCNN/ONNX")
    p.add_argument("--stride", type=int, default=5, help="Evaluate every Nth frame")
    p.add_argument("--crop-hud", type=int, default=36, help="Top HUD pixels to crop out (0 to disable)")
    p.add_argument("--clahe", type=float, default=0.0, help="Optional CLAHE clip limit (e.g. 2.0)")
    p.add_argument("--rotations", action="store_true", help="Also evaluate 90/180/270 deg rotations")
    args = p.parse_args()

    det = load_detector(args.model, args.conf, args.imgsz, args.threads)
    for vp in args.video:
        evaluate_video(det, vp, stride=args.stride, crop_hud=args.crop_hud, clahe_clip=args.clahe, rotations=args.rotations)


if __name__ == "__main__":
    main()

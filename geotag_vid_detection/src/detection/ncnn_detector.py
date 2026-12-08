"""
NCNN Person Detector (YOLO26n NCNN) for Raspberry Pi 5 ARM NEON.
Filters strictly for class 0 ('person') and records per-frame inference_ms.
"""

import os
import time
from typing import List
import numpy as np

from ..core.types import BoundingBox, Detection
from .base import BaseDetector


class NcnnPersonDetector(BaseDetector):
    """YOLO26n NCNN detector via Ultralytics NCNN runtime."""

    def __init__(
        self,
        model_path: str = "models/yolo26n_ncnn_model",
        confidence_threshold: float = 0.25,
        nms_threshold: float = 0.45,
        imgsz: int = 640,
    ):
        if not 0.0 <= confidence_threshold <= 1.0:
            raise ValueError("confidence_threshold must be between 0 and 1")
        if not 0.0 <= nms_threshold <= 1.0:
            raise ValueError("nms_threshold must be between 0 and 1")
        if imgsz <= 0 or imgsz % 32 != 0:
            raise ValueError("imgsz must be a positive multiple of 32")

        resolved = model_path
        if not os.path.exists(resolved):
            alt_path = os.path.join(os.path.dirname(__file__), "..", "..", model_path)
            if os.path.exists(alt_path):
                resolved = os.path.abspath(alt_path)
            else:
                raise FileNotFoundError(f"YOLO NCNN model not found: {model_path}")

        from ultralytics import YOLO

        self.model_path = resolved
        self.confidence_threshold = float(confidence_threshold)
        self.nms_threshold = float(nms_threshold)
        self.imgsz = int(imgsz)
        self.last_inference_ms: float = 0.0
        self.model = YOLO(self.model_path, task="detect")

    def detect(self, image: np.ndarray, frame_idx: int = 0, timestamp: float = 0.0) -> List[Detection]:
        t_start = time.monotonic()
        results = self.model.predict(
            source=image,
            imgsz=self.imgsz,
            conf=self.confidence_threshold,
            iou=self.nms_threshold,
            classes=[0],
            verbose=False,
        )
        self.last_inference_ms = (time.monotonic() - t_start) * 1000.0

        boxes = results[0].boxes if results else None
        if boxes is None:
            return []

        detections: List[Detection] = []
        for coords, conf, cls_id in zip(
            boxes.xyxy.tolist(),
            boxes.conf.tolist(),
            boxes.cls.tolist(),
        ):
            if int(cls_id) != 0:
                continue
            x1, y1, x2, y2 = (float(v) for v in coords)
            detections.append(
                Detection(
                    bbox=BoundingBox(
                        xmin=x1,
                        ymin=y1,
                        xmax=x2,
                        ymax=y2,
                        confidence=float(conf),
                        class_id=0,
                        class_name="person",
                    ),
                    frame_idx=frame_idx,
                    timestamp=timestamp,
                )
            )
        return detections

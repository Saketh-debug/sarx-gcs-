"""
Ultralytics YOLO26 Lightweight Person Detector
Configured for person-only class filtering (COCO class 0).
"""

from typing import List, Optional
import numpy as np

from ..core.types import Detection, BoundingBox
from .base import BaseDetector


class Yolo26Detector(BaseDetector):
    """
    YOLO26 detector (nano/small) for Raspberry Pi 5 / offline benchmark.
    Filters exclusively for class 0 ('person').
    """

    def __init__(
        self,
        model_name: str = "yolo26n.pt",
        confidence_threshold: float = 0.35,
        device: str = "cpu",
        imgsz: int = 640,
    ):
        self.model_name = model_name
        self.confidence_threshold = confidence_threshold
        self.device = device
        self.imgsz = imgsz
        self._model = None

    def _lazy_load_model(self):
        if self._model is None:
            from ultralytics import YOLO
            self._model = YOLO(self.model_name)

    def detect(self, image: np.ndarray, frame_idx: int, timestamp: float) -> List[Detection]:
        self._lazy_load_model()

        # Run inference filtering for person class (class index 0)
        results = self._model.predict(
            source=image,
            conf=self.confidence_threshold,
            classes=[0],       # 0 = person
            device=self.device,
            imgsz=self.imgsz,
            verbose=False,
        )

        detections: List[Detection] = []
        if not results:
            return detections

        r = results[0]
        boxes = r.boxes
        if boxes is None or len(boxes) == 0:
            return detections

        # Extract xyxy and confidences
        xyxy = boxes.xyxy.cpu().numpy()
        confs = boxes.conf.cpu().numpy()

        for i in range(len(xyxy)):
            box = xyxy[i]
            conf = float(confs[i])

            bbox = BoundingBox(
                xmin=float(box[0]),
                ymin=float(box[1]),
                xmax=float(box[2]),
                ymax=float(box[3]),
                confidence=conf,
                class_id=0,
                class_name="person",
            )
            detections.append(Detection(
                bbox=bbox,
                frame_idx=frame_idx,
                timestamp=timestamp,
            ))

        return detections


# Backwards-compatible alias for legacy imports
Yolo11Detector = Yolo26Detector

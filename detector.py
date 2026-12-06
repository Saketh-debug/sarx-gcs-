import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from ultralytics import YOLO


@dataclass(frozen=True)
class Detection:
    box: tuple[float, float, float, float]
    center: tuple[float, float]
    bottom_center: tuple[float, float]
    confidence: float


class HumanDetector:
    def __init__(self, config: dict[str, Any], root: Path) -> None:
        self.config = config
        model_path = Path(config["model_path"])
        if not model_path.is_absolute():
            model_path = root / model_path
        if not model_path.exists():
            raise FileNotFoundError(f"YOLO NCNN model not found: {model_path}")

        self.confidence = float(config["confidence_threshold"])
        self.nms_threshold = float(config["nms_threshold"])
        self.imgsz = int(config["imgsz"])
        self.target_fps = float(config["target_fps"])
        if not 0 <= self.confidence <= 1:
            raise ValueError("detection.confidence_threshold must be between 0 and 1")
        if not 0 <= self.nms_threshold <= 1:
            raise ValueError("detection.nms_threshold must be between 0 and 1")
        if self.target_fps <= 0:
            raise ValueError("detection.target_fps must be positive")
        if self.imgsz <= 0 or self.imgsz % 32 != 0:
            raise ValueError("detection.imgsz must be a positive multiple of 32")

        self.model = YOLO(str(model_path), task="detect")
        self._last_inference_started: float | None = None

    def detect(self, frame: Any) -> tuple[list[Detection], float]:
        interval = 1.0 / self.target_fps
        now = time.monotonic()
        if self._last_inference_started is not None:
            delay = interval - (now - self._last_inference_started)
            if delay > 0:
                time.sleep(delay)

        started = time.monotonic()
        self._last_inference_started = started
        results = self.model.predict(
            source=frame,
            imgsz=self.imgsz,
            conf=self.confidence,
            iou=self.nms_threshold,
            classes=[0],
            verbose=False,
        )
        inference_ms = (time.monotonic() - started) * 1000
        boxes = results[0].boxes
        if boxes is None:
            return [], inference_ms

        detections = []
        for coordinates, confidence, class_id in zip(
            boxes.xyxy.tolist(),
            boxes.conf.tolist(),
            boxes.cls.tolist(),
            strict=True,
        ):
            if int(class_id) != 0:
                continue
            x1, y1, x2, y2 = (float(value) for value in coordinates)
            detections.append(
                Detection(
                    box=(x1, y1, x2, y2),
                    center=((x1 + x2) / 2, (y1 + y2) / 2),
                    bottom_center=((x1 + x2) / 2, y2),
                    confidence=float(confidence),
                )
            )
        return detections, inference_ms

from .base import BaseDetector
from .yolo_detector import Yolo11Detector
from .onnx_detector import OnnxPersonDetector

__all__ = ["BaseDetector", "Yolo11Detector", "OnnxPersonDetector"]

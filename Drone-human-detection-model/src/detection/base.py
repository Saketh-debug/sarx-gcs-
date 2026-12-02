"""
Abstract Base Detector Interface
Allows plug-and-play swapping between YOLOv11, VisDrone models, SAHI tiled inference, or ONNX/TensorRT runtimes.
"""

from abc import ABC, abstractmethod
from typing import List
import numpy as np
from ..core.types import Detection, BoundingBox


class BaseDetector(ABC):
    """
    Interface for person detectors.
    """

    @abstractmethod
    def detect(self, image: np.ndarray, frame_idx: int, timestamp: float) -> List[Detection]:
        """
        Runs object detection on an RGB image frame.
        
        Args:
            image: np.ndarray (H, W, 3) in BGR (OpenCV) or RGB format.
            frame_idx: Index of current video frame.
            timestamp: Timestamp in seconds.
            
        Returns:
            List of Detection objects (person detections only).
        """
        pass

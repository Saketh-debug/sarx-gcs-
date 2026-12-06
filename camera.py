import importlib.util
import warnings
from pathlib import Path
from typing import Any

import cv2
import numpy as np


class FrameSource:
    def __init__(self, capture: Any, picamera: bool = False) -> None:
        self.capture = capture
        self.picamera = picamera

    def read(self) -> tuple[bool, np.ndarray | None]:
        if self.picamera:
            return True, self.capture.capture_array()
        ok, frame = self.capture.read()
        return ok, frame if ok else None

    def close(self) -> None:
        if self.picamera:
            self.capture.stop()
            self.capture.close()
        else:
            self.capture.release()


def _is_camera_index(source: Any) -> bool:
    if isinstance(source, int):
        return source >= 0
    return isinstance(source, str) and source.isdecimal()


def open_frame_source(
    camera_config: dict[str, Any], source_override: str | None = None
) -> FrameSource:
    source = camera_config.get("source", 0) if source_override is None else source_override
    if isinstance(source, str) and source.lower() == "picamera2":
        camera_index = True
        source = 0
    else:
        camera_index = _is_camera_index(source)

    backend = str(camera_config.get("backend", "auto")).lower()
    if backend not in {"auto", "opencv", "picamera2"}:
        raise ValueError("camera.backend must be auto, opencv, or picamera2")
    picamera_available = importlib.util.find_spec("picamera2") is not None
    use_picamera = backend == "picamera2" or (
        backend == "auto" and camera_index and picamera_available
    )

    width = int(camera_config["width"])
    height = int(camera_config["height"])
    if width <= 0 or height <= 0:
        raise ValueError("camera.width and camera.height must be positive")

    if use_picamera:
        try:
            from picamera2 import Picamera2
        except ImportError as error:
            raise RuntimeError(
                "Picamera2 was selected but is not importable by this Python "
                "environment. Install/configure the Raspberry Pi system package "
                "for the same Python version, or set camera.backend to opencv."
            ) from error

        camera = Picamera2()
        camera.configure(
            camera.create_video_configuration(
                main={"size": (width, height), "format": "BGR888"}
            )
        )
        camera.start()
        return FrameSource(camera, picamera=True)

    if backend == "picamera2":
        raise RuntimeError("camera.backend is picamera2, but Picamera2 is unavailable")

    capture_source: int | str | Path
    capture_source = int(source) if _is_camera_index(source) else str(source)
    capture = cv2.VideoCapture(capture_source)
    if not capture.isOpened():
        capture.release()
        raise RuntimeError(f"Could not open camera/video/image source: {source}")

    if _is_camera_index(source):
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        actual = (int(capture.get(cv2.CAP_PROP_FRAME_WIDTH)), int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        if actual != (width, height):
            warnings.warn(
                f"Camera requested {width}x{height}, but OpenCV reports "
                f"{actual[0]}x{actual[1]}. Check camera mode support.",
                stacklevel=2,
            )
    return FrameSource(capture)

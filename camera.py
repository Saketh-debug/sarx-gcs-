import importlib.util
import threading
import warnings
from pathlib import Path
from typing import Any

import cv2
import numpy as np




class FrameSource:
    def __init__(
        self, capture: Any, picamera: bool = False, latest_only: bool = False
    ) -> None:
        self.capture = capture
        self.picamera = picamera
        self._latest_only = latest_only
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._latest_frame: np.ndarray | None = None
        self._has_frame = threading.Event()
        self._closed = False
        self._thread: threading.Thread | None = None
        if self._latest_only:
            self._thread = threading.Thread(target=self._reader_loop, daemon=True)
            self._thread.start()

    def _read_raw(self) -> tuple[bool, np.ndarray | None]:
        if self.picamera:
            try:
                frame = self.capture.capture_array()
            except Exception:
                return False, None
            return (frame is not None), frame
        ok, frame = self.capture.read()
        return ok, frame if ok else None

    def _reader_loop(self) -> None:
        while not self._stop_event.is_set():
            ok, frame = self._read_raw()
            if not ok or frame is None:
                self._stop_event.set()
                self._has_frame.set()
                return
            with self._lock:
                self._latest_frame = frame
            self._has_frame.set()

    def read(self) -> tuple[bool, np.ndarray | None]:
        if not self._latest_only:
            return self._read_raw()
        self._has_frame.wait(timeout=2.0)
        with self._lock:
            frame = self._latest_frame
            self._latest_frame = None
        if frame is None:
            return False, None
        self._has_frame.clear()
        return True, frame

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        self._stop_event.set()
        self._has_frame.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.0)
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
        return FrameSource(camera, picamera=True, latest_only=True)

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
    return FrameSource(capture, latest_only=camera_index)

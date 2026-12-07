"""
Zero-Lag Threaded Video Capture for Raspberry Pi
Constantly flushes camera buffers in a background thread to prevent latency accumulation.
Supports OpenCV V4L2/USB (/dev/video0), PiCamera2, RTSP, and local video files.
"""

import importlib.util
import time
import shutil
import subprocess
import threading
import warnings
from typing import Optional, Tuple
import numpy as np
import cv2


class ThreadedCamera:
    """
    Decoupled threaded camera grabber.
    Ensures zero buffer lag so inference always receives the most recent frame.
    Supports OpenCV V4L2/USB, Raspberry Pi CSI (Picamera2 / rpicam-vid), RTSP, and video files.
    """

    def __init__(
        self,
        source=0,
        width: int = 1280,
        height: int = 720,
        target_fps: float = 30.0,
        shutter_us: int = 0,
        exposure_mode: str = "sport",
        analogue_gain: float = 0.0,
        invert_vertical: bool = False,
        backend: str = "auto",
    ):
        backend_norm = str(backend or "auto").lower()
        if backend_norm not in {"auto", "opencv", "picamera2"}:
            raise ValueError("camera.backend must be auto, opencv, or picamera2")
        self.requested_backend = backend_norm
        if isinstance(source, str) and source.lower() == "picamera2":
            source = 0
            if self.requested_backend == "auto":
                self.requested_backend = "picamera2"

        self.source = source
        self.target_width = width
        self.target_height = height
        self.target_fps = target_fps
        self.shutter_us = int(shutter_us)
        self.exposure_mode = str(exposure_mode or "sport").lower()
        self.analogue_gain = float(analogue_gain)
        self.invert_vertical = bool(invert_vertical)

        self.cap: Optional[cv2.VideoCapture] = None
        self._picam2 = None
        self._rpicam_proc: Optional[subprocess.Popen] = None
        self._backend: str = "opencv"  # "opencv", "picamera2", or "rpicam"

        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()

        self._latest_frame: Optional[np.ndarray] = None
        self._frame_idx: int = 0
        self._last_served_idx: int = -1
        self._last_frame_time: float = 0.0
        self._finished: bool = False
        self.is_video_file = (
            isinstance(source, str)
            and not source.isdigit()
            and not source.startswith("rtsp://")
            and not source.startswith("http://")
        )

        self._init_source()

    def _init_csi_camera(self) -> bool:
        """Attempts to initialize Raspberry Pi CSI camera (e.g. IMX219) via Picamera2 or rpicam-vid."""
        # 1. Try Picamera2 (native Python libcamera binding)
        try:
            from picamera2 import Picamera2
            picam2 = Picamera2()
            config = picam2.create_preview_configuration(
                main={"format": "RGB888", "size": (self.target_width, self.target_height)}
            )
            picam2.configure(config)
            self._apply_picamera2_controls(picam2)
            picam2.start()
            initial_frame = picam2.capture_array()
            if initial_frame is not None and initial_frame.size > 0:
                initial_frame = self._orient_frame(initial_frame)
                self._picam2 = picam2
                self._backend = "picamera2"
                self._latest_frame = initial_frame
                self._frame_idx = 1
                self._last_frame_time = time.time()
                self.actual_width = initial_frame.shape[1]
                self.actual_height = initial_frame.shape[0]
                self.actual_fps = self.target_fps
                self.total_frames = -1
                print(f"[Camera] Initialized Raspberry Pi CSI camera via Picamera2 ({self.actual_width}x{self.actual_height})")
                return True
            picam2.stop()
        except Exception:
            pass

        # 2. Fallback to rpicam-vid / libcamera-vid raw YUV420 pipe (no extra Python packages required)
        rpicam_bin = shutil.which("rpicam-vid") or shutil.which("libcamera-vid")
        if rpicam_bin:
            try:
                fps_int = max(1, int(round(self.target_fps)))
                cmd = [
                    rpicam_bin,
                    "-t", "0",
                    "--nopreview",
                    "--width", str(self.target_width),
                    "--height", str(self.target_height),
                    "--framerate", str(fps_int),
                    "--denoise", "cdn_off",
                    "--codec", "yuv420",
                    "-o", "-",
                ]
                if self.shutter_us > 0:
                    cmd.extend(["--shutter", str(self.shutter_us)])
                    if self.analogue_gain > 0:
                        cmd.extend(["--gain", str(self.analogue_gain)])
                elif self.exposure_mode in ("sport", "short"):
                    cmd.extend(["--exposure", "sport"])
                proc = subprocess.Popen(
                    cmd,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.DEVNULL,
                    bufsize=self.target_width * self.target_height * 3 // 2,
                )
                frame = self._read_yuv420_frame(proc.stdout, self.target_width, self.target_height)
                if frame is not None:
                    frame = self._orient_frame(frame)
                    self._rpicam_proc = proc
                    self._backend = "rpicam"
                    self._latest_frame = frame
                    self._frame_idx = 1
                    self._last_frame_time = time.time()
                    self.actual_width = frame.shape[1]
                    self.actual_height = frame.shape[0]
                    self.actual_fps = float(fps_int)
                    self.total_frames = -1
                    print(f"[Camera] Initialized Raspberry Pi CSI camera via {rpicam_bin} ({self.actual_width}x{self.actual_height} @ {fps_int} FPS)")
                    return True
                proc.terminate()
            except Exception as e:
                print(f"[Camera] {rpicam_bin} initialization failed: {e}")

        return False

    def _orient_frame(self, frame: np.ndarray) -> np.ndarray:
        """Applies vertical flip when camera is mounted upside down."""
        if self.invert_vertical:
            return cv2.flip(frame, 0)
        return frame

    def _apply_picamera2_controls(self, picam2):
        """Applies fast-shutter / sport exposure controls on IMX219 to reduce aerial motion blur."""
        try:
            if self.shutter_us > 0:
                gain = self.analogue_gain if self.analogue_gain > 0 else 4.0
                picam2.set_controls({
                    "AeEnable": False,
                    "ExposureTime": self.shutter_us,
                    "AnalogueGain": gain,
                })
                print(f"[Camera] Picamera2 fixed shutter set to {self.shutter_us} us (gain={gain:.1f}x)")
            elif self.exposure_mode in ("sport", "short"):
                from libcamera import controls
                picam2.set_controls({
                    "AeEnable": True,
                    "AeExposureMode": controls.AeExposureModeEnum.Short,
                })
                print("[Camera] Picamera2 AE exposure mode set to Short (fast shutter)")
        except Exception as e:
            print(f"[Camera] Warning: could not apply Picamera2 exposure controls: {e}")

    @staticmethod
    def _read_yuv420_frame(stream, width: int, height: int) -> Optional[np.ndarray]:
        """Reads exactly one YUV420 frame from a subprocess stdout stream and converts to BGR."""
        frame_bytes = width * height * 3 // 2
        buf = bytearray()
        while len(buf) < frame_bytes:
            chunk = stream.read(frame_bytes - len(buf))
            if not chunk:
                return None
            buf.extend(chunk)
        yuv = np.frombuffer(buf, dtype=np.uint8).reshape((height * 3 // 2, width))
        return cv2.cvtColor(yuv, cv2.COLOR_YUV2BGR_I420)

    def _init_source(self):
        is_cam_index = isinstance(self.source, int) or (
            isinstance(self.source, str) and self.source.isdigit()
        )
        picam_available = importlib.util.find_spec("picamera2") is not None
        if (
            not self.is_video_file
            and is_cam_index
            and (
                self.requested_backend == "picamera2"
                or (self.requested_backend == "auto" and picam_available)
            )
        ):
            if self._init_csi_camera():
                return
            if self.requested_backend == "picamera2":
                raise RuntimeError(
                    "camera.backend is picamera2, but Picamera2/CSI camera could not be initialized."
                )

        src = int(self.source) if (isinstance(self.source, str) and self.source.isdigit()) else self.source
        self.cap = cv2.VideoCapture(src)

        if self.cap.isOpened():
            if not self.is_video_file:
                try:
                    self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.target_width)
                    self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.target_height)
                except Exception:
                    pass

            # Test-read first frame to ensure driver and hardware capture are active
            ret, initial_frame = self.cap.read()
            if ret and initial_frame is not None:
                initial_frame = self._orient_frame(initial_frame)
                self._backend = "opencv"
                self._latest_frame = initial_frame
                self._frame_idx = 1
                self._last_frame_time = time.time()
                self.actual_width = initial_frame.shape[1]
                self.actual_height = initial_frame.shape[0]
                if not self.is_video_file and (self.actual_width, self.actual_height) != (self.target_width, self.target_height):
                    warnings.warn(
                        f"Camera requested {self.target_width}x{self.target_height}, "
                        f"but OpenCV reports {self.actual_width}x{self.actual_height}.",
                        stacklevel=2,
                    )
                raw_fps = self.cap.get(cv2.CAP_PROP_FPS)
                self.actual_fps = raw_fps if (raw_fps and raw_fps > 0) else self.target_fps
                self.total_frames = int(self.cap.get(cv2.CAP_PROP_FRAME_COUNT)) if self.is_video_file else -1
                return

        # If OpenCV failed to open or read from a live camera (common for Pi CSI IMX219), try CSI backends
        if not self.is_video_file:
            if self.cap:
                self.cap.release()
                self.cap = None
            print("[Camera] OpenCV V4L2 returned no frames; trying Raspberry Pi CSI (libcamera/rpicam)...")
            if self._init_csi_camera():
                return

        if not self.cap or not self.cap.isOpened():
            raise RuntimeError(f"Unable to open camera source: {self.source}")

        self.actual_width = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)) or self.target_width
        self.actual_height = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)) or self.target_height
        raw_fps = self.cap.get(cv2.CAP_PROP_FPS)
        self.actual_fps = raw_fps if (raw_fps and raw_fps > 0) else self.target_fps
        self.total_frames = int(self.cap.get(cv2.CAP_PROP_FRAME_COUNT)) if self.is_video_file else -1

    def start(self):
        """Starts background frame polling thread for live cameras."""
        if self._running:
            return
        self._running = True
        self._finished = False
        # For video files, we read sequentially on demand in read_latest()
        # to prevent skipping frames during offline benchmark evaluation.
        if not self.is_video_file:
            self._thread = threading.Thread(target=self._update, daemon=True, name="Camera-Grabber")
            self._thread.start()

    def _update(self):
        fail_count = 0
        while self._running:
            frame = None
            ret = False

            if self._backend == "picamera2" and self._picam2 is not None:
                try:
                    frame = self._picam2.capture_array()
                    ret = frame is not None and frame.size > 0
                except Exception:
                    ret = False
            elif self._backend == "rpicam" and self._rpicam_proc is not None:
                if self._rpicam_proc.poll() is None and self._rpicam_proc.stdout is not None:
                    frame = self._read_yuv420_frame(
                        self._rpicam_proc.stdout, self.actual_width, self.actual_height
                    )
                    ret = frame is not None
                else:
                    ret = False
            elif self.cap and self.cap.isOpened():
                ret, frame = self.cap.read()
            else:
                time.sleep(0.01)
                continue

            if not ret or frame is None:
                fail_count += 1
                if fail_count == 1 or fail_count % 150 == 0:
                    print(f"[Camera] Warning: capture returned empty frame on source {self.source} ({self._backend})")
                time.sleep(0.02)
                continue

            fail_count = 0
            frame = self._orient_frame(frame)
            with self._lock:
                self._latest_frame = frame
                self._frame_idx += 1
                self._last_frame_time = time.time()

    def read_latest(self) -> Tuple[bool, Optional[np.ndarray], int, float]:
        """
        Retrieves frame.
        - For live cameras: returns the freshest available frame with zero buffer lag.
        - For video files: reads sequentially so no frames are dropped during evaluation.
        Returns (has_frame, frame, frame_idx, timestamp)
        """
        if self.is_video_file:
            if not self.cap or not self.cap.isOpened():
                return False, None, self._frame_idx, time.time()
            ret, frame = self.cap.read()
            if not ret:
                self._finished = True
                return False, None, self._frame_idx, time.time()
            frame = self._orient_frame(frame)
            self._frame_idx += 1
            return True, frame, self._frame_idx, time.time()

        with self._lock:
            if self._finished and self._last_served_idx >= self._frame_idx:
                return False, None, self._frame_idx, self._last_frame_time

            if self._latest_frame is None:
                return False, None, self._frame_idx, self._last_frame_time

            self._last_served_idx = self._frame_idx
            return True, self._latest_frame.copy(), self._frame_idx, self._last_frame_time

    def is_alive(self) -> bool:
        if self.is_video_file:
            return not self._finished
        with self._lock:
            if self._finished and self._last_served_idx >= self._frame_idx:
                return False
            return self._running or not self._finished

    def stop(self):
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        if self.cap:
            self.cap.release()
            self.cap = None
        if self._picam2 is not None:
            try:
                self._picam2.stop()
            except Exception:
                pass
            self._picam2 = None
        if self._rpicam_proc is not None:
            try:
                self._rpicam_proc.terminate()
                self._rpicam_proc.wait(timeout=2.0)
            except Exception:
                try:
                    self._rpicam_proc.kill()
                except Exception:
                    pass
            self._rpicam_proc = None

"""
Camera Intrinsics and Pixel Projection Model
"""

import math
from pathlib import Path
from typing import Tuple, Optional, List
import cv2
import numpy as np
import yaml


class CameraModel:
    """
    Pinhole camera model with support for wide-angle FOV, variable resolution,
    and optional YAML calibration (K 3x3 matrix + D distortion coefficients).
    Coordinate Frame (OpenCV standard):
      X: Right
      Y: Down
      Z: Forward (Optical axis)
    """

    def __init__(
        self,
        width: int = 1920,
        height: int = 1080,
        hfov_deg: Optional[float] = 120.0,
        vfov_deg: Optional[float] = None,
        dfov_deg: Optional[float] = None,
        distortion_coeffs: Optional[List[float]] = None,
        camera_matrix: Optional[np.ndarray] = None,
    ):
        self.width = int(width)
        self.height = int(height)
        self.aspect_ratio = self.width / self.height
        self._calibrated = camera_matrix is not None

        if camera_matrix is not None:
            K = np.asarray(camera_matrix, dtype=np.float64)
            if K.shape != (3, 3):
                raise ValueError(f"camera_matrix must be 3x3, got {K.shape}")
            self._camera_matrix = K
            self.fx = float(K[0, 0])
            self.fy = float(K[1, 1])
            self.cx = float(K[0, 2])
            self.cy = float(K[1, 2])
            self.hfov_rad = 2.0 * math.atan((self.width / 2.0) / self.fx)
            self.vfov_rad = 2.0 * math.atan((self.height / 2.0) / self.fy)
            self.dfov_rad = 2.0 * math.atan(
                math.sqrt((self.width / 2.0) ** 2 + (self.height / 2.0) ** 2) / self.fx
            )
        elif hfov_deg is not None:
            if not 0 < hfov_deg < 180:
                raise ValueError("hfov_deg must be between 0 and 180 degrees")
            self.hfov_rad = math.radians(hfov_deg)
            # fx = (W / 2) / tan(HFOV / 2)
            self.fx = (self.width / 2.0) / math.tan(self.hfov_rad / 2.0)
            self.fy = self.fx  # Assume square pixels
            self.vfov_rad = 2.0 * math.atan((self.height / 2.0) / self.fy)
            self.dfov_rad = 2.0 * math.atan(math.sqrt((self.width / 2.0)**2 + (self.height / 2.0)**2) / self.fx)
            self.cx = self.width / 2.0
            self.cy = self.height / 2.0
            self._camera_matrix = None
        elif vfov_deg is not None:
            self.vfov_rad = math.radians(vfov_deg)
            self.fy = (self.height / 2.0) / math.tan(self.vfov_rad / 2.0)
            self.fx = self.fy
            self.hfov_rad = 2.0 * math.atan((self.width / 2.0) / self.fx)
            self.dfov_rad = 2.0 * math.atan(math.sqrt((self.width / 2.0)**2 + (self.height / 2.0)**2) / self.fx)
            self.cx = self.width / 2.0
            self.cy = self.height / 2.0
            self._camera_matrix = None
        elif dfov_deg is not None:
            self.dfov_rad = math.radians(dfov_deg)
            diag_half = math.sqrt((self.width / 2.0)**2 + (self.height / 2.0)**2)
            self.fx = diag_half / math.tan(self.dfov_rad / 2.0)
            self.fy = self.fx
            self.hfov_rad = 2.0 * math.atan((self.width / 2.0) / self.fx)
            self.vfov_rad = 2.0 * math.atan((self.height / 2.0) / self.fy)
            self.cx = self.width / 2.0
            self.cy = self.height / 2.0
            self._camera_matrix = None
        else:
            raise ValueError("Must provide camera_matrix or at least one of hfov_deg, vfov_deg, or dfov_deg")

        self.distortion_coeffs = distortion_coeffs if distortion_coeffs is not None else [0.0, 0.0, 0.0, 0.0, 0.0]
        self._dist_array = np.asarray(self.distortion_coeffs, dtype=np.float64).reshape(-1)
        if self._calibrated and self._dist_array.size < 4:
            raise ValueError("Calibration distortion coefficients D must have at least 4 elements")

    @classmethod
    def from_calibration_file(
        cls,
        calibration_file: str | Path,
        width: int,
        height: int,
        flip_vertical: bool = False,
    ) -> "CameraModel":
        """Loads K (3x3) and D (>=4) from a YAML calibration file.

        K is rescaled if the frame has the calibrated aspect ratio at another size.
        flip_vertical: frames are flipped top-to-bottom but the calibration images were not.
        """
        path = Path(calibration_file)
        with path.open(encoding="utf-8") as f:
            calibration = yaml.safe_load(f)
        if not isinstance(calibration, dict) or "K" not in calibration or "D" not in calibration:
            raise ValueError(f"Calibration file must contain K and D: {path}")
        matrix = np.asarray(calibration["K"], dtype=np.float64)
        distortion = np.asarray(calibration["D"], dtype=np.float64).reshape(-1)
        if matrix.shape != (3, 3) or distortion.size < 4:
            raise ValueError(f"Invalid K or D dimensions in calibration file: {path}")
        cal_w, cal_h = calibration.get("image_width"), calibration.get("image_height")
        if cal_w and cal_h and (int(cal_w), int(cal_h)) != (width, height):
            if abs(width / height - cal_w / cal_h) > 0.01:
                raise ValueError(
                    f"Calibration is for {cal_w}x{cal_h} but frames are {width}x{height} "
                    "(different aspect ratio, so it cannot be rescaled)."
                )
            matrix = np.diag([width / cal_w, height / cal_h, 1.0]) @ matrix
        if flip_vertical:
            matrix[1, 2] = (height - 1) - matrix[1, 2]
            distortion = distortion.copy()
            distortion[2] = -distortion[2]  # p1 changes sign when y is mirrored
        return cls(
            width=width,
            height=height,
            hfov_deg=None,
            distortion_coeffs=distortion.tolist(),
            camera_matrix=matrix,
        )

    @property
    def hfov_deg(self) -> float:
        return math.degrees(self.hfov_rad)

    @property
    def vfov_deg(self) -> float:
        return math.degrees(self.vfov_rad)

    @property
    def dfov_deg(self) -> float:
        return math.degrees(self.dfov_rad)

    @property
    def intrinsic_matrix(self) -> np.ndarray:
        """3x3 Camera Intrinsics Matrix K."""
        return np.array([
            [self.fx, 0.0,     self.cx],
            [0.0,     self.fy, self.cy],
            [0.0,     0.0,     1.0    ]
        ], dtype=np.float64)

    def pixel_to_ray(self, u: float, v: float) -> np.ndarray:
        """
        Converts pixel coordinates (u, v) into a unit 3D viewing ray in camera frame.
        Applies cv2.undistortPoints when calibrated K/D are configured.
        
        Args:
            u: Horizontal pixel coordinate (0 to width)
            v: Vertical pixel coordinate (0 to height)
            
        Returns:
            Unit vector np.ndarray [x, y, z] in camera frame.
        """
        if self._calibrated or np.any(self._dist_array != 0.0):
            K = self._camera_matrix if self._camera_matrix is not None else self.intrinsic_matrix
            pixel = np.array([[[float(u), float(v)]]], dtype=np.float64)
            normalized = cv2.undistortPoints(pixel, K, self._dist_array)[0, 0]
            x, y = float(normalized[0]), float(normalized[1])
        else:
            # Normalized camera coordinates (ideal pinhole)
            x = (u - self.cx) / self.fx
            y = (v - self.cy) / self.fy
        z = 1.0

        ray = np.array([x, y, z], dtype=np.float64)
        norm = np.linalg.norm(ray)
        return ray / norm

    def project_point_to_pixel(self, pt_cam: np.ndarray) -> Optional[Tuple[float, float]]:
        """
        Projects a 3D point in camera frame [X, Y, Z] to pixel coordinates (u, v).
        Returns None if the point is behind the camera (Z <= 0).
        """
        x, y, z = pt_cam[0], pt_cam[1], pt_cam[2]
        if z <= 1e-6:
            return None  # Behind or at camera optical center

        u = self.fx * (x / z) + self.cx
        v = self.fy * (y / z) + self.cy
        return float(u), float(v)

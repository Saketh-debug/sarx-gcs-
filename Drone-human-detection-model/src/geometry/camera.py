"""
Camera Intrinsics and Pixel Projection Model
"""

import math
from typing import Tuple, Optional, List
import numpy as np


class CameraModel:
    """
    Pinhole camera model with support for wide-angle FOV and variable resolution.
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
    ):
        self.width = int(width)
        self.height = int(height)
        self.aspect_ratio = self.width / self.height

        # Calculate focal length from specified FOV
        if hfov_deg is not None:
            self.hfov_rad = math.radians(hfov_deg)
            # fx = (W / 2) / tan(HFOV / 2)
            self.fx = (self.width / 2.0) / math.tan(self.hfov_rad / 2.0)
            self.fy = self.fx  # Assume square pixels
            self.vfov_rad = 2.0 * math.atan((self.height / 2.0) / self.fy)
            self.dfov_rad = 2.0 * math.atan(math.sqrt((self.width / 2.0)**2 + (self.height / 2.0)**2) / self.fx)
        elif vfov_deg is not None:
            self.vfov_rad = math.radians(vfov_deg)
            self.fy = (self.height / 2.0) / math.tan(self.vfov_rad / 2.0)
            self.fx = self.fy
            self.hfov_rad = 2.0 * math.atan((self.width / 2.0) / self.fx)
            self.dfov_rad = 2.0 * math.atan(math.sqrt((self.width / 2.0)**2 + (self.height / 2.0)**2) / self.fx)
        elif dfov_deg is not None:
            self.dfov_rad = math.radians(dfov_deg)
            diag_half = math.sqrt((self.width / 2.0)**2 + (self.height / 2.0)**2)
            self.fx = diag_half / math.tan(self.dfov_rad / 2.0)
            self.fy = self.fx
            self.hfov_rad = 2.0 * math.atan((self.width / 2.0) / self.fx)
            self.vfov_rad = 2.0 * math.atan((self.height / 2.0) / self.fy)
        else:
            raise ValueError("Must provide at least one of hfov_deg, vfov_deg, or dfov_deg")

        self.cx = self.width / 2.0
        self.cy = self.height / 2.0
        self.distortion_coeffs = distortion_coeffs or [0.0, 0.0, 0.0, 0.0, 0.0]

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
        
        Args:
            u: Horizontal pixel coordinate (0 to width)
            v: Vertical pixel coordinate (0 to height)
            
        Returns:
            Unit vector np.ndarray [x, y, z] in camera frame.
        """
        # Normalized camera coordinates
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

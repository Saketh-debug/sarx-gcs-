import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import yaml

from detector import Detection
from telemetry import TelemetrySnapshot


WGS84_A_M = 6_378_137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)


@dataclass(frozen=True)
class GeoTag:
    lat: float
    lon: float
    ground_range_m: float
    grazing_angle_deg: float


def _rotation_x(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], dtype=float)


def _rotation_y(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], dtype=float)


def _rotation_z(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], dtype=float)


class Geotagger:
    def __init__(
        self,
        camera_config: dict[str, Any],
        geotagging_config: dict[str, Any],
        root: Path,
    ) -> None:
        self.camera = camera_config
        self.config = geotagging_config
        calibration_path = camera_config.get("calibration_file")
        self.camera_matrix: np.ndarray | None = None
        self.distortion: np.ndarray | None = None
        if calibration_path:
            path = Path(calibration_path)
            if not path.is_absolute():
                path = root / path
            with path.open(encoding="utf-8") as file:
                calibration = yaml.safe_load(file)
            if not isinstance(calibration, dict) or "K" not in calibration or "D" not in calibration:
                raise ValueError(f"Calibration file must contain K and D: {path}")
            matrix = np.asarray(calibration["K"], dtype=np.float64)
            distortion = np.asarray(calibration["D"], dtype=np.float64).reshape(-1)
            if matrix.shape != (3, 3) or distortion.size < 4:
                raise ValueError(f"Invalid K or D dimensions in calibration file: {path}")
            self.camera_matrix = matrix
            self.distortion = distortion

        positive_values = (
            "max_bank_deg",
            "max_pitch_deg",
            "max_usable_range_m",
            "dedup_radius_m",
            "min_detections_to_confirm",
        )
        for key in positive_values:
            if float(self.config[key]) <= 0:
                raise ValueError(f"geotagging.{key} must be positive")

        self._max_bank_deg = float(self.config["max_bank_deg"])
        self._max_pitch_deg = float(self.config["max_pitch_deg"])
        self._min_grazing_angle_deg = float(self.config["min_grazing_angle_deg"])
        self._max_usable_range_m = float(self.config["max_usable_range_m"])
        self._nadir_mount = float(self.camera["mount_pitch_deg"]) <= -75.0

        self._tan_half_hfov: float | None = None
        if self.camera_matrix is None or self.distortion is None:
            hfov = math.radians(float(self.camera["hfov_deg"]))
            if not 0 < hfov < math.pi:
                raise ValueError("camera.hfov_deg must be between 0 and 180 degrees")
            self._tan_half_hfov = math.tan(hfov / 2.0)

        # Precompute optical camera (right, down, forward) -> mounted body FRD rotation.
        camera_to_body = np.array(
            [[0, 0, 1], [1, 0, 0], [0, 1, 0]], dtype=float
        )
        mount_roll = math.radians(float(self.camera["mount_roll_deg"]))
        mount_pitch = math.radians(float(self.camera["mount_pitch_deg"]))
        mount_yaw = math.radians(float(self.camera["mount_yaw_deg"]))
        self._mount_to_body = (
            _rotation_z(mount_yaw)
            @ _rotation_y(mount_pitch)
            @ _rotation_x(mount_roll)
            @ camera_to_body
        )

    def project(
        self,
        detection: Detection,
        frame_shape: tuple[int, ...],
        telemetry: TelemetrySnapshot,
    ) -> GeoTag | None:
        if math.degrees(abs(telemetry.roll)) > self._max_bank_deg:
            return None
        if math.degrees(abs(telemetry.pitch)) > self._max_pitch_deg:
            return None
        if telemetry.agl_m <= 0:
            return None

        height, width = frame_shape[:2]
        pixel_x, pixel_y = (
            detection.center if self._nadir_mount else detection.bottom_center
        )

        if self.camera_matrix is not None and self.distortion is not None:
            pixel = np.array([[[pixel_x, pixel_y]]], dtype=np.float64)
            normalized = cv2.undistortPoints(
                pixel, self.camera_matrix, self.distortion
            )[0, 0]
            ray_camera = np.array([normalized[0], normalized[1], 1.0])
        else:
            assert self._tan_half_hfov is not None
            focal_pixels = width / (2.0 * self._tan_half_hfov)
            ray_camera = np.array(
                [
                    (pixel_x - width / 2.0) / focal_pixels,
                    (pixel_y - height / 2.0) / focal_pixels,
                    1.0,
                ],
                dtype=float,
            )
        ray_camera /= np.linalg.norm(ray_camera)

        body_ray = self._mount_to_body @ ray_camera

        world_ray = (
            _rotation_z(telemetry.yaw)
            @ _rotation_y(telemetry.pitch)
            @ _rotation_x(telemetry.roll)
            @ body_ray
        )
        north, east, down = (float(value) for value in world_ray)
        horizontal_component = math.hypot(north, east)
        grazing_angle = math.degrees(math.atan2(down, horizontal_component))
        if down <= 0 or grazing_angle < self._min_grazing_angle_deg:
            return None

        ground_range = telemetry.agl_m * horizontal_component / down
        if ground_range > self._max_usable_range_m:
            return None

        lat_rad = math.radians(telemetry.lat)
        sin_lat = math.sin(lat_rad)
        cos_lat = math.cos(lat_rad)
        if abs(cos_lat) < 1e-8:
            return None

        denom = 1.0 - WGS84_E2 * sin_lat * sin_lat
        meridian_radius = WGS84_A_M * (1.0 - WGS84_E2) / (denom ** 1.5)
        prime_vertical_radius = WGS84_A_M / math.sqrt(denom)

        delta_lat = (telemetry.agl_m * north / down) / meridian_radius
        delta_lon = (telemetry.agl_m * east / down) / (prime_vertical_radius * cos_lat)
        return GeoTag(
            lat=telemetry.lat + math.degrees(delta_lat),
            lon=telemetry.lon + math.degrees(delta_lon),
            ground_range_m=ground_range,
            grazing_angle_deg=grazing_angle,
        )

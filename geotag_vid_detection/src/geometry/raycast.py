"""
Ray-Casting, Ground Plane Intersection, and Geodesic Projection Engine
"""

import math
from typing import Optional, Tuple
import numpy as np

from ..core.types import Telemetry, Geotag
from .camera import CameraModel
from .transform import camera_to_ned_matrix, body_to_ned_matrix, camera_to_body_matrix


# WGS84 Ellipsoid Constants
WGS84_A = 6378137.0           # Semi-major axis (meters)
WGS84_F = 1.0 / 298.257223563 # Flattening
WGS84_E2 = 2 * WGS84_F - WGS84_F**2 # Eccentricity squared


def metric_offsets_to_latlon(
    origin_lat: float,
    origin_lon: float,
    north_offset_m: float,
    east_offset_m: float,
) -> Tuple[float, float]:
    """
    Converts local metric offsets (North, East in meters) into WGS84 (Lat, Lon).
    Uses high-precision ellipsoidal radii of curvature.
    """
    lat_rad = math.radians(origin_lat)

    # Meridional radius of curvature (North-South)
    M = (WGS84_A * (1.0 - WGS84_E2)) / ((1.0 - WGS84_E2 * (math.sin(lat_rad)**2))**1.5)

    # Prime vertical radius of curvature (East-West)
    N_phi = WGS84_A / math.sqrt(1.0 - WGS84_E2 * (math.sin(lat_rad)**2))

    # Delta radians
    d_lat = north_offset_m / M
    d_lon = east_offset_m / (N_phi * math.cos(lat_rad))

    target_lat = origin_lat + math.degrees(d_lat)
    target_lon = origin_lon + math.degrees(d_lon)
    return target_lat, target_lon


def latlon_to_metric_offsets(
    origin_lat: float,
    origin_lon: float,
    target_lat: float,
    target_lon: float,
) -> Tuple[float, float]:
    """
    Converts target (Lat, Lon) into local metric offsets (North, East in meters)
    relative to origin (Lat, Lon).
    """
    lat_rad = math.radians(origin_lat)

    M = (WGS84_A * (1.0 - WGS84_E2)) / ((1.0 - WGS84_E2 * (math.sin(lat_rad)**2))**1.5)
    N_phi = WGS84_A / math.sqrt(1.0 - WGS84_E2 * (math.sin(lat_rad)**2))

    d_lat = math.radians(target_lat - origin_lat)
    d_lon = math.radians(target_lon - origin_lon)

    north_offset_m = d_lat * M
    east_offset_m = d_lon * (N_phi * math.cos(lat_rad))
    return north_offset_m, east_offset_m


class RayCastEngine:
    """
    Intersects viewing rays from camera pixels with the flat ground plane
    taking into account drone attitude, camera mount tilt, and altitude.
    """

    def __init__(
        self,
        camera: CameraModel,
        mount_pitch_deg: float = -30.0,
        mount_roll_deg: float = 0.0,
        mount_yaw_deg: float = 0.0,
        max_usable_range_m: float = 100.0,
        min_grazing_angle_deg: float = 10.0,
    ):
        self.camera = camera
        self.mount_pitch_deg = mount_pitch_deg
        self.mount_roll_deg = mount_roll_deg
        self.mount_yaw_deg = mount_yaw_deg
        self.max_usable_range_m = max_usable_range_m
        self.min_grazing_angle_deg = min_grazing_angle_deg

    def pixel_to_geotag(
        self,
        u: float,
        v: float,
        telemetry: Telemetry,
        custom_mount_pitch_deg: Optional[float] = None,
    ) -> Optional[Geotag]:
        """
        Projects a single camera pixel (u, v) down to the ground plane and returns
        its estimated WGS84 Geotag.
        
        Args:
            u: Horizontal pixel coordinate
            v: Vertical pixel coordinate (e.g. feet bottom-center)
            telemetry: Current drone state (lat, lon, altitude_agl, yaw, pitch, roll)
            custom_mount_pitch_deg: Optional override for camera pitch tilt
            
        Returns:
            Geotag object, or None if the ray points above the horizon or exceeds
            safe range/grazing angle thresholds.
        """
        if telemetry.altitude_agl <= 0.1:
            return None  # On the ground or invalid altitude

        mount_pitch = self.mount_pitch_deg if custom_mount_pitch_deg is None else custom_mount_pitch_deg

        # 1. Pixel to camera ray (unit vector in Camera frame)
        ray_c = self.camera.pixel_to_ray(u, v)

        # 2. Rotate ray into Navigation (NED) frame
        R_ned_c = camera_to_ned_matrix(
            yaw_deg=telemetry.yaw_deg,
            pitch_deg=telemetry.pitch_deg,
            roll_deg=telemetry.roll_deg,
            mount_pitch_deg=mount_pitch,
            mount_roll_deg=self.mount_roll_deg,
            mount_yaw_deg=self.mount_yaw_deg,
        )
        ray_ned = R_ned_c @ ray_c
        r_n, r_e, r_d = ray_ned[0], ray_ned[1], ray_ned[2]

        # 3. Horizon check: In NED, Down (+Z) must be positive to hit the ground
        if r_d <= 1e-4:
            return None  # Ray points horizontal or up into the sky

        # 4. Grazing angle check
        grazing_angle_deg = math.degrees(math.asin(min(1.0, max(0.0, r_d))))
        if grazing_angle_deg < self.min_grazing_angle_deg:
            return None  # Too shallow; high geometric dilation of precision

        # 5. Ray-plane intersection with ground plane at relative Z = +altitude_agl
        # Drone is at relative origin (0, 0, 0), ground is at Z = +h_agl
        # Vector equation: P = s * ray_ned, where P_z = s * r_d = h_agl
        s = telemetry.altitude_agl / r_d
        north_m = s * r_n
        east_m = s * r_e
        ground_distance_m = math.sqrt(north_m**2 + east_m**2)

        if ground_distance_m > self.max_usable_range_m:
            return None  # Beyond usable sensor range

        # 6. Convert local metric offsets to WGS84 Geodetic
        target_lat, target_lon = metric_offsets_to_latlon(
            origin_lat=telemetry.latitude,
            origin_lon=telemetry.longitude,
            north_offset_m=north_m,
            east_offset_m=east_m,
        )

        # 7. Confidence weighting based on grazing angle and range
        # Confidence is 1.0 when looking straight down, drops towards min_grazing_angle
        confidence = min(1.0, max(0.1, math.sin(math.radians(grazing_angle_deg))))

        return Geotag(
            latitude=target_lat,
            longitude=target_lon,
            distance_from_drone_m=ground_distance_m,
            east_offset_m=east_m,
            north_offset_m=north_m,
            confidence=confidence,
            ray_grazing_angle_deg=grazing_angle_deg,
        )

    def ground_point_to_pixel(
        self,
        target_lat: float,
        target_lon: float,
        telemetry: Telemetry,
        custom_mount_pitch_deg: Optional[float] = None,
    ) -> Optional[Tuple[float, float]]:
        """
        Reverse projection: Given a ground target (Lat, Lon), projects it into
        the camera pixel coordinates (u, v). Useful for synthetic simulation and unit testing.
        """
        mount_pitch = self.mount_pitch_deg if custom_mount_pitch_deg is None else custom_mount_pitch_deg

        # 1. Target relative to drone in NED frame
        north_m, east_m = latlon_to_metric_offsets(
            origin_lat=telemetry.latitude,
            origin_lon=telemetry.longitude,
            target_lat=target_lat,
            target_lon=target_lon,
        )
        down_m = telemetry.altitude_agl  # Ground is down relative to drone

        target_ned = np.array([north_m, east_m, down_m], dtype=np.float64)

        # 2. Transform NED to Camera Frame
        # R_ned_c transforms Camera -> NED, so R_c_ned = (R_ned_c)^T
        R_ned_c = camera_to_ned_matrix(
            yaw_deg=telemetry.yaw_deg,
            pitch_deg=telemetry.pitch_deg,
            roll_deg=telemetry.roll_deg,
            mount_pitch_deg=mount_pitch,
            mount_roll_deg=self.mount_roll_deg,
            mount_yaw_deg=self.mount_yaw_deg,
        )
        R_c_ned = R_ned_c.T
        target_c = R_c_ned @ target_ned

        # 3. Project 3D point in camera frame to pixel
        return self.camera.project_point_to_pixel(target_c)

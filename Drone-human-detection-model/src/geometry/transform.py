"""
Spatial Coordinate Frames & Rotation Matrix Transforms

Coordinate Frames:
1. Camera Frame (C):
   - X: Right
   - Y: Down
   - Z: Forward (Optical Axis)

2. Drone Body Frame (B) - Standard FRD (Forward-Right-Down):
   - X: Forward
   - Y: Right
   - Z: Down

3. Navigation Frame (N) - Standard NED (North-East-Down):
   - X: True North
   - Y: True East
   - Z: Nadir (Down towards center of Earth)
"""

import math
import numpy as np
from typing import Tuple


def rotation_x(angle_rad: float) -> np.ndarray:
    """Rotation around X-axis (Roll: positive = right wing down)."""
    c = math.cos(angle_rad)
    s = math.sin(angle_rad)
    return np.array([
        [1.0, 0.0,  0.0],
        [0.0,   c,   -s],
        [0.0,   s,    c]
    ], dtype=np.float64)


def rotation_pitch(pitch_down_rad: float) -> np.ndarray:
    """
    Rotation around Y-axis in FRD (Forward-Right-Down) coordinates.
    Positive pitch_down_rad rotates Forward (+X) down towards Nadir (+Z).
    """
    c = math.cos(pitch_down_rad)
    s = math.sin(pitch_down_rad)
    return np.array([
        [  c, 0.0,   -s],
        [0.0, 1.0,  0.0],
        [  s, 0.0,    c]
    ], dtype=np.float64)


def rotation_z(angle_rad: float) -> np.ndarray:
    """Rotation around Z-axis (Yaw / Heading: positive = clockwise from North to East)."""
    c = math.cos(angle_rad)
    s = math.sin(angle_rad)
    return np.array([
        [  c,  -s,  0.0],
        [  s,   c,  0.0],
        [0.0, 0.0,  1.0]
    ], dtype=np.float64)


def camera_to_body_matrix(
    mount_pitch_deg: float = -30.0,
    mount_roll_deg: float = 0.0,
    mount_yaw_deg: float = 0.0,
) -> np.ndarray:
    """
    Computes the 3x3 rotation matrix R_b_c that transforms a vector from 
    Camera Frame (C) to Drone Body Frame (B: Forward-Right-Down).

    Base alignment (mount_pitch=0, mount_roll=0, mount_yaw=0):
      Camera Z (forward optical axis) -> Body X (forward)
      Camera X (right)                -> Body Y (right)
      Camera Y (down)                 -> Body Z (down)
      
      Vector in body:
        x_B = z_C
        y_B = x_C
        z_B = y_C

    Mount tilt (mount_pitch_deg):
      Negative angle tilts camera downwards below horizontal (e.g. -30 deg).
      pitch_down_angle = -mount_pitch_deg (+30 deg).
    """
    R_base = np.array([
        [0.0, 0.0, 1.0],  # x_B = z_C
        [1.0, 0.0, 0.0],  # y_B = x_C
        [0.0, 1.0, 0.0],  # z_B = y_C
    ], dtype=np.float64)

    # Mount rotations in Body Frame:
    # Negative mount_pitch_deg tilts camera down towards ground (+Z)
    pitch_rot = rotation_pitch(math.radians(-mount_pitch_deg))
    roll_rot = rotation_x(math.radians(mount_roll_deg))
    yaw_rot = rotation_z(math.radians(mount_yaw_deg))

    R_mount = yaw_rot @ pitch_rot @ roll_rot
    return R_mount @ R_base


def body_to_ned_matrix(
    yaw_deg: float,
    pitch_deg: float,
    roll_deg: float,
) -> np.ndarray:
    """
    Computes the 3x3 rotation matrix R_ned_b that transforms a vector from
    Drone Body Frame (B: FRD) to Navigation Frame (NED).

    Standard aeronautical sequence:
      1. Yaw (psi) around Z (North to East)
      2. Pitch (theta) around Y (positive = nose UP, so pitch_down = -pitch)
      3. Roll (phi) around X (positive = right wing down)
    """
    yaw_rad = math.radians(yaw_deg)
    # Nose up is negative pitch down
    pitch_down_rad = math.radians(-pitch_deg)
    roll_rad = math.radians(roll_deg)

    R_z = rotation_z(yaw_rad)
    R_pitch = rotation_pitch(pitch_down_rad)
    R_x = rotation_x(roll_rad)

    return R_z @ R_pitch @ R_x


def camera_to_ned_matrix(
    yaw_deg: float,
    pitch_deg: float,
    roll_deg: float,
    mount_pitch_deg: float = -30.0,
    mount_roll_deg: float = 0.0,
    mount_yaw_deg: float = 0.0,
) -> np.ndarray:
    """
    Computes full rotation matrix R_ned_c from Camera Frame directly to NED.
    R_ned_c = R_ned_b * R_b_c
    """
    R_b_c = camera_to_body_matrix(mount_pitch_deg, mount_roll_deg, mount_yaw_deg)
    R_ned_b = body_to_ned_matrix(yaw_deg, pitch_deg, roll_deg)
    return R_ned_b @ R_b_c

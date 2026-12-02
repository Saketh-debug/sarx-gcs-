"""
Synthetic Flight Trajectory & Ground-Truth Generator for NIDAR Disaster Simulation
"""

import math
from typing import List, Tuple, Optional
import numpy as np

from ..core.types import Telemetry
from .base import BaseTelemetryReader
from ..geometry.raycast import metric_offsets_to_latlon


class SyntheticFlightSimulator(BaseTelemetryReader):
    """
    Simulates a scout drone flying a realistic continuous lawnmower survey path
    over a 10-hectare disaster area (e.g. 316m x 316m), recording per-frame telemetry.
    """

    def __init__(
        self,
        origin_lat: float = 17.385044,
        origin_lon: float = 78.486671,
        altitude_agl_m: float = 25.0,
        flight_speed_mps: float = 6.0,
        swath_spacing_m: float = 25.0,
        area_width_m: float = 300.0,
        area_length_m: float = 300.0,
        fps: float = 15.0,
        wind_jitter_deg: float = 0.5,
    ):
        self.origin_lat = origin_lat
        self.origin_lon = origin_lon
        self.altitude_agl = altitude_agl_m
        self.flight_speed = flight_speed_mps
        self.swath_spacing = swath_spacing_m
        self.area_width = area_width_m
        self.area_length = area_length_m
        self.fps = fps
        self.dt = 1.0 / fps
        self.wind_jitter = wind_jitter_deg

        self.telemetry_log: List[Telemetry] = []
        self._generate_trajectory()

    def _generate_trajectory(self):
        """Generates continuous lawnmower flight path across the 10-hectare grid."""
        current_time = 0.0
        x_m = 0.0  # East
        y_m = 0.0  # North

        num_legs = int(math.ceil(self.area_width / self.swath_spacing))
        np.random.seed(42)

        for leg_idx in range(num_legs):
            target_east = leg_idx * self.swath_spacing
            direction = 1 if leg_idx % 2 == 0 else -1  # 1 = North, -1 = South
            target_north = self.area_length if direction == 1 else 0.0
            heading = 0.0 if direction == 1 else 180.0

            # 1. Fly straight leg
            dist_leg = abs(target_north - y_m)
            leg_duration = dist_leg / self.flight_speed
            steps = int(leg_duration * self.fps)

            for step in range(steps):
                y_m += (direction * self.flight_speed * self.dt)
                current_time += self.dt

                # Realistic aerodynamic attitude: slight forward pitch down (-2 deg) during cruise
                pitch = -2.0 + np.random.normal(0, self.wind_jitter)
                roll = 0.0 + np.random.normal(0, self.wind_jitter)
                yaw = heading + np.random.normal(0, self.wind_jitter / 2.0)

                lat, lon = metric_offsets_to_latlon(self.origin_lat, self.origin_lon, y_m, x_m)
                self.telemetry_log.append(Telemetry(
                    timestamp=current_time,
                    latitude=lat,
                    longitude=lon,
                    altitude_agl=self.altitude_agl + np.random.normal(0, 0.1),
                    yaw_deg=yaw % 360.0,
                    pitch_deg=pitch,
                    roll_deg=roll,
                    ground_speed=self.flight_speed,
                ))

            # 2. Turn to next leg if not the last
            if leg_idx < num_legs - 1:
                next_east = (leg_idx + 1) * self.swath_spacing
                turn_dist = next_east - x_m
                turn_duration = turn_dist / (self.flight_speed * 0.7)  # Slower in turns
                turn_steps = int(turn_duration * self.fps)

                for step in range(turn_steps):
                    x_m += (self.flight_speed * 0.7 * self.dt)
                    current_time += self.dt

                    # Bank angle (roll) during turn
                    roll = 5.0 + np.random.normal(0, self.wind_jitter)
                    pitch = 0.0 + np.random.normal(0, self.wind_jitter)
                    yaw = 90.0  # Heading East

                    lat, lon = metric_offsets_to_latlon(self.origin_lat, self.origin_lon, y_m, x_m)
                    self.telemetry_log.append(Telemetry(
                        timestamp=current_time,
                        latitude=lat,
                        longitude=lon,
                        altitude_agl=self.altitude_agl,
                        yaw_deg=yaw,
                        pitch_deg=pitch,
                        roll_deg=roll,
                        ground_speed=self.flight_speed * 0.7,
                    ))

    def get_telemetry_for_frame(self, frame_idx: int, timestamp: float) -> Optional[Telemetry]:
        if 0 <= frame_idx < len(self.telemetry_log):
            return self.telemetry_log[frame_idx]
        return None

    def get_all_telemetry(self) -> List[Telemetry]:
        return self.telemetry_log

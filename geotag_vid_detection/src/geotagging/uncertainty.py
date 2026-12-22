"""How far off one tag is likely to be, from the viewing geometry.

The sigmas are assumptions until the field tests measure them; set them in the
`uncertainty` section of the config.
"""

import math
from dataclasses import dataclass

from ..core.types import Geotag, Telemetry


@dataclass
class ErrorModel:
    angle_sigma_deg: float = 1.5     # pitch, roll and camera mount angle together
    heading_sigma_deg: float = 5.0   # compass
    height_sigma_m: float = 1.0
    gps_sigma_m: float = 1.5         # drone position at HDOP 1 or better
    timing_sigma_s: float = 0.1      # camera-to-telemetry mismatch

    def estimate(self, geotag: Geotag, telemetry: Telemetry) -> float:
        """One-sigma horizontal error (m) of this tag."""
        grazing = math.radians(max(1.0, geotag.ray_grazing_angle_deg))
        height = telemetry.altitude_agl
        ground = geotag.distance_from_drone_m
        angle = math.radians(self.angle_sigma_deg)
        terms = (
            height / math.sin(grazing) ** 2 * angle,       # along the view direction
            height / math.sin(grazing) * angle,            # across it
            ground * math.radians(self.heading_sigma_deg),
            self.height_sigma_m / math.tan(grazing),
            self.gps_sigma_m * max(1.0, telemetry.gps_hdop or 1.0),
            (telemetry.ground_speed or 0.0) * self.timing_sigma_s,
        )
        return math.sqrt(sum(t * t for t in terms))

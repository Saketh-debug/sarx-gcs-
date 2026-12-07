"""
Abstract Base Telemetry Reader
"""

from abc import ABC, abstractmethod
from typing import Iterator, Optional, List
from ..core.types import Telemetry


class BaseTelemetryReader(ABC):
    """Abstract interface for reading telemetry data per video frame."""

    @abstractmethod
    def get_telemetry_for_frame(self, frame_idx: int, timestamp: float) -> Optional[Telemetry]:
        """Returns the drone telemetry corresponding to a given frame or timestamp."""
        pass

    @abstractmethod
    def get_all_telemetry(self) -> List[Telemetry]:
        """Returns all loaded telemetry records in chronological order."""
        pass

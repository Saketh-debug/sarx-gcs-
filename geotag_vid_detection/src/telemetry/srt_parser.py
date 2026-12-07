"""
DJI Subtitle (.SRT) Telemetry Extractor
Parses frame-by-frame GPS coordinates, altitude, heading, pitch, and roll
from DJI video subtitles.
"""

import os
import re
from typing import List, Optional
from ..core.types import Telemetry
from .base import BaseTelemetryReader


class DjiSrtTelemetryReader(BaseTelemetryReader):
    """
    Parses telemetry stored in DJI SRT subtitle sidecar files.
    """

    def __init__(self, srt_file_path: str):
        self.srt_file_path = srt_file_path
        self.telemetry_records: List[Telemetry] = []
        self._parse()

    def _parse(self):
        if not os.path.exists(self.srt_file_path):
            raise FileNotFoundError(f"SRT file not found: {self.srt_file_path}")

        with open(self.srt_file_path, "r", encoding="utf-8", errors="ignore") as f:
            content = f.read()

        # Split into SRT subtitle blocks
        blocks = re.split(r"\n\s*\n", content.strip())
        for block in blocks:
            telem = self._parse_block(block)
            if telem:
                self.telemetry_records.append(telem)

    def _parse_time_ms(self, time_str: str) -> float:
        # Format: 00:00:01,234
        parts = time_str.replace(",", ".").split(":")
        if len(parts) == 3:
            h, m, s = float(parts[0]), float(parts[1]), float(parts[2])
            return h * 3600.0 + m * 60.0 + s
        return 0.0

    def _parse_block(self, block: str) -> Optional[Telemetry]:
        lines = block.strip().split("\n")
        if len(lines) < 2:
            return None

        # Time range line (e.g. 00:00:00,000 --> 00:00:00,033)
        time_match = re.search(r"(\d{2}:\d{2}:\d{2}[,\.]\d{3})\s*-->\s*(\d{2}:\d{2}:\d{2}[,\.]\d{3})", lines[1])
        ts = self._parse_time_ms(time_match.group(1)) if time_match else 0.0

        text = " ".join(lines[2:])

        # Pattern 1: Modern DJI format
        # [latitude: 12.9716] [longitude: 77.5946] [altitude: 25.0] [rel_altitude: 20.0] [yaw: 45.0] [pitch: -30.0] [roll: 0.0]
        lat_m = re.search(r"\[latitude\s*:\s*([\-\d\.]+)\]", text, re.I)
        lon_m = re.search(r"\[longitude\s*:\s*([\-\d\.]+)\]", text, re.I)
        alt_m = re.search(r"\[(?:rel_)?altitude\s*:\s*([\-\d\.]+)\]", text, re.I)
        yaw_m = re.search(r"\[yaw\s*:\s*([\-\d\.]+)\]", text, re.I)
        pitch_m = re.search(r"\[pitch\s*:\s*([\-\d\.]+)\]", text, re.I)
        roll_m = re.search(r"\[roll\s*:\s*([\-\d\.]+)\]", text, re.I)

        if lat_m and lon_m:
            return Telemetry(
                timestamp=ts,
                latitude=float(lat_m.group(1)),
                longitude=float(lon_m.group(1)),
                altitude_agl=float(alt_m.group(1)) if alt_m else 25.0,
                yaw_deg=float(yaw_m.group(1)) if yaw_m else 0.0,
                pitch_deg=float(pitch_m.group(1)) if pitch_m else 0.0,
                roll_deg=float(roll_m.group(1)) if roll_m else 0.0,
            )

        # Pattern 2: Older DJI format: GPS (77.5946, 12.9716, 25)
        gps_m = re.search(r"GPS\s*\(\s*([\-\d\.]+)\s*,\s*([\-\d\.]+)(?:\s*,\s*([\-\d\.]+))?\s*\)", text, re.I)
        if gps_m:
            # Usually GPS(lon, lat) or GPS(lat, lon)
            p1 = float(gps_m.group(1))
            p2 = float(gps_m.group(2))
            alt = float(gps_m.group(3)) if gps_m.group(3) else 25.0
            # Latitude is between -90 and 90, Longitude between -180 and 180
            lat = p2 if abs(p1) > 90.0 and abs(p2) <= 90.0 else p1
            lon = p1 if lat == p2 else p2

            return Telemetry(
                timestamp=ts,
                latitude=lat,
                longitude=lon,
                altitude_agl=alt,
                yaw_deg=0.0,
                pitch_deg=-30.0,
                roll_deg=0.0,
            )

        return None

    def get_telemetry_for_frame(self, frame_idx: int, timestamp: float) -> Optional[Telemetry]:
        if not self.telemetry_records:
            return None
        # Closest timestamp search
        closest = min(self.telemetry_records, key=lambda t: abs(t.timestamp - timestamp))
        return closest

    def get_all_telemetry(self) -> List[Telemetry]:
        return self.telemetry_records

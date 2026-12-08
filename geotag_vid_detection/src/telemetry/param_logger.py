"""Per-frame telemetry parameter audit logger (writes JSON arrays directly)."""

import json
import math
from pathlib import Path
from typing import Any, Dict, List

from ..core.types import Telemetry


class TelemetryParameterLogger:
    """Buffers per-frame telemetry parameters and writes .json arrays periodically and on close."""

    def __init__(self, run_dir: str | Path, flush_interval: int = 10) -> None:
        self.run_dir = Path(run_dir)
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self._names = ("altitude", "yaw", "roll", "pitch", "gps")
        self._records: Dict[str, List[Dict[str, Any]]] = {name: [] for name in self._names}
        self._flush_interval = max(1, int(flush_interval))
        self._write_count = 0
        self._closed = False

    def _flush(self) -> None:
        for name, records in self._records.items():
            json_path = self.run_dir / f"{name}.json"
            tmp = json_path.with_suffix(".json.tmp")
            tmp.write_text(
                json.dumps(records, indent=2, allow_nan=False) + "\n",
                encoding="utf-8",
            )
            tmp.replace(json_path)

    def log(
        self,
        snapshot: Telemetry,
        frame_id: int,
        image_timestamp_utc: str,
    ) -> None:
        if self._closed:
            return
        rows = {
            "altitude": {
                "frame_id": frame_id,
                "timestamp_utc": image_timestamp_utc,
                "rangefinder_timestamp_utc": snapshot.rangefinder_timestamp_utc,
                "time_boot_ms": snapshot.gps_time_boot_ms,
                "altitude_agl_m": snapshot.altitude_agl,
                "altitude_source": snapshot.altitude_source,
            },
            "yaw": {
                "frame_id": frame_id,
                "timestamp_utc": image_timestamp_utc,
                "attitude_timestamp_utc": snapshot.attitude_timestamp_utc,
                "time_boot_ms": snapshot.attitude_time_boot_ms,
                "yaw_rad": math.radians(snapshot.yaw_deg),
                "yaw_deg": snapshot.yaw_deg,
            },
            "roll": {
                "frame_id": frame_id,
                "timestamp_utc": image_timestamp_utc,
                "attitude_timestamp_utc": snapshot.attitude_timestamp_utc,
                "time_boot_ms": snapshot.attitude_time_boot_ms,
                "roll_rad": math.radians(snapshot.roll_deg),
                "roll_deg": snapshot.roll_deg,
            },
            "pitch": {
                "frame_id": frame_id,
                "timestamp_utc": image_timestamp_utc,
                "attitude_timestamp_utc": snapshot.attitude_timestamp_utc,
                "time_boot_ms": snapshot.attitude_time_boot_ms,
                "pitch_rad": math.radians(snapshot.pitch_deg),
                "pitch_deg": snapshot.pitch_deg,
            },
            "gps": {
                "frame_id": frame_id,
                "timestamp_utc": image_timestamp_utc,
                "gps_timestamp_utc": snapshot.gps_timestamp_utc,
                "time_boot_ms": snapshot.gps_time_boot_ms,
                "lat_deg": snapshot.latitude,
                "lon_deg": snapshot.longitude,
                "gps_fix_type": snapshot.gps_fix_type,
                "using_defaults": snapshot.using_defaults,
            },
        }
        for name, row in rows.items():
            self._records[name].append(row)
        self._write_count += 1
        if self._write_count % self._flush_interval == 0:
            self._flush()

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        self._flush()

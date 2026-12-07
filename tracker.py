import csv
import json
import math
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from detector import Detection
from geotagger import GeoTag
from telemetry import TelemetrySnapshot


EARTH_RADIUS_M = 6_371_000.0
CSV_FIELDS = (
    "survivor_id",
    "confirmed_timestamp_utc",
    "image_timestamp_utc",
    "gps_timestamp_utc",
    "predicted_human_lat_deg",
    "predicted_human_lon_deg",
    "drone_lat_deg",
    "drone_lon_deg",
    "average_confidence",
    "detection_count",
    "using_defaults",
)


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    delta_phi = phi2 - phi1
    delta_lambda = math.radians(lon2 - lon1)
    hav = (
        math.sin(delta_phi / 2) ** 2
        + math.cos(phi1) * math.cos(phi2) * math.sin(delta_lambda / 2) ** 2
    )
    return 2 * EARTH_RADIUS_M * math.asin(min(1.0, math.sqrt(hav)))


class SurvivorLogger:
    def __init__(self, run_dir: Path, update_interval_s: float = 0.0) -> None:
        run_dir.mkdir(parents=True, exist_ok=True)
        self.json_path = run_dir / "survivors.json"
        self.csv_path = run_dir / "survivors.csv"
        self.records: list[dict[str, Any]] = []
        self._update_interval_s = max(0.0, float(update_interval_s))
        self._last_write = 0.0
        self._dirty = False
        self._flush_files()
        with self.csv_path.open("w", newline="", encoding="utf-8") as file:
            csv.DictWriter(file, fieldnames=CSV_FIELDS).writeheader()

    def _write_json(self) -> None:
        temporary_path = self.json_path.with_suffix(".json.tmp")
        temporary_path.write_text(
            json.dumps(self.records, indent=2, allow_nan=False) + "\n",
            encoding="utf-8",
        )
        temporary_path.replace(self.json_path)

    def _write_csv(self) -> None:
        with self.csv_path.open("w", newline="", encoding="utf-8") as file:
            writer = csv.DictWriter(file, fieldnames=CSV_FIELDS)
            writer.writeheader()
            for record in self.records:
                writer.writerow({field: record[field] for field in CSV_FIELDS})
            file.flush()

    def _flush_files(self) -> None:
        self._write_json()
        self._write_csv()
        self._last_write = time.monotonic()
        self._dirty = False

    def log(self, record: dict[str, Any]) -> None:
        self.records.append(record)
        self._flush_files()

    def update(self) -> None:
        self._dirty = True
        if (
            self._update_interval_s <= 0.0
            or time.monotonic() - self._last_write >= self._update_interval_s
        ):
            self._flush_files()

    def close(self) -> None:
        if self._dirty:
            self._flush_files()


class SurvivorTracker:
    def __init__(
        self, dedup_radius_m: float, min_detections_to_confirm: int, logger: SurvivorLogger
    ) -> None:
        if dedup_radius_m <= 0 or min_detections_to_confirm <= 0:
            raise ValueError("Dedup radius and confirmation count must be positive")
        self.dedup_radius_m = dedup_radius_m
        self.min_detections = min_detections_to_confirm
        self.logger = logger
        self._clusters: list[dict[str, Any]] = []

    def add(
        self,
        detection: Detection,
        geotag: GeoTag,
        telemetry: TelemetrySnapshot,
        frame_id: int,
        frame_timestamp: str | None = None,
    ) -> dict[str, Any] | None:
        cluster: dict[str, Any] | None = None
        best_distance = self.dedup_radius_m
        for item in self._clusters:
            distance = haversine_m(item["lat"], item["lon"], geotag.lat, geotag.lon)
            if distance <= best_distance:
                best_distance = distance
                cluster = item
        if cluster is None:
            cluster = {
                "survivor_id": f"SURVIVOR_{len(self._clusters) + 1:03d}",
                "lat": geotag.lat,
                "lon": geotag.lon,
                "weight_sum": 0.0,
                "weighted_lat_sum": 0.0,
                "weighted_lon_sum": 0.0,
                "confidence_sum": 0.0,
                "detection_count": 0,
                "last_frame": None,
                "detections": [],
                "using_defaults": False,
                "confirmed": False,
                "record": None,
            }
            self._clusters.append(cluster)

        if cluster["last_frame"] == frame_id:
            return None

        count = cluster["detection_count"] + 1
        cluster["confidence_sum"] += detection.confidence
        cluster["detection_count"] = count
        cluster["last_frame"] = frame_id
        cluster["image_timestamp"] = frame_timestamp
        cluster["gps_timestamp"] = telemetry.gps_timestamp
        cluster["drone_lat"] = telemetry.lat
        cluster["drone_lon"] = telemetry.lon
        cluster["detections"].append(
            {
                "frame_id": frame_id,
                "image_timestamp_utc": frame_timestamp,
                "gps_timestamp_utc": telemetry.gps_timestamp,
                "drone_lat_deg": telemetry.lat,
                "drone_lon_deg": telemetry.lon,
                "altitude_agl_m": telemetry.agl_m,
                "altitude_source": telemetry.altitude_source,
                "roll_rad": telemetry.roll,
                "roll_deg": math.degrees(telemetry.roll),
                "pitch_rad": telemetry.pitch,
                "pitch_deg": math.degrees(telemetry.pitch),
                "yaw_rad": telemetry.yaw,
                "yaw_deg": math.degrees(telemetry.yaw),
                "predicted_human_lat_deg": geotag.lat,
                "predicted_human_lon_deg": geotag.lon,
                "grazing_angle_deg": geotag.grazing_angle_deg,
                "ground_range_m": geotag.ground_range_m,
                "confidence": detection.confidence,
                "using_defaults": telemetry.using_defaults,
            }
        )
        weight = math.sin(math.radians(geotag.grazing_angle_deg)) ** 2
        if weight > 0:
            cluster["weight_sum"] += weight
            cluster["weighted_lat_sum"] += weight * geotag.lat
            cluster["weighted_lon_sum"] += weight * geotag.lon
            cluster["lat"] = cluster["weighted_lat_sum"] / cluster["weight_sum"]
            cluster["lon"] = cluster["weighted_lon_sum"] / cluster["weight_sum"]
        else:
            cluster["lat"] = (
                sum(item["predicted_human_lat_deg"] for item in cluster["detections"]) / count
            )
            cluster["lon"] = (
                sum(item["predicted_human_lon_deg"] for item in cluster["detections"]) / count
            )
        cluster["using_defaults"] = (
            cluster["using_defaults"] or telemetry.using_defaults
        )

        if count < self.min_detections:
            return None

        latest_first_detections = list(reversed(cluster["detections"]))
        if cluster["confirmed"] and cluster["record"] is not None:
            record = cluster["record"]
            record["image_timestamp_utc"] = cluster["image_timestamp"]
            record["gps_timestamp_utc"] = cluster["gps_timestamp"]
            record["predicted_human_lat_deg"] = cluster["lat"]
            record["predicted_human_lon_deg"] = cluster["lon"]
            record["drone_lat_deg"] = cluster["drone_lat"]
            record["drone_lon_deg"] = cluster["drone_lon"]
            record["average_confidence"] = cluster["confidence_sum"] / count
            record["detection_count"] = count
            record["using_defaults"] = cluster["using_defaults"]
            record["detections"] = latest_first_detections
            self.logger.update()
            return None

        cluster["confirmed"] = True
        record = {
            "survivor_id": cluster["survivor_id"],
            "confirmed_timestamp_utc": datetime.now(timezone.utc).isoformat(
                timespec="milliseconds"
            ),
            "image_timestamp_utc": cluster["image_timestamp"],
            "gps_timestamp_utc": cluster["gps_timestamp"],
            "predicted_human_lat_deg": cluster["lat"],
            "predicted_human_lon_deg": cluster["lon"],
            "drone_lat_deg": cluster["drone_lat"],
            "drone_lon_deg": cluster["drone_lon"],
            "average_confidence": cluster["confidence_sum"] / count,
            "detection_count": count,
            "using_defaults": cluster["using_defaults"],
            "detections": latest_first_detections,
        }
        cluster["record"] = record
        self.logger.log(record)
        print(
            f"[CONFIRMED] {record['survivor_id']} "
            f"lat={record['predicted_human_lat_deg']:.7f} "
            f"lon={record['predicted_human_lon_deg']:.7f} "
            f"confidence={record['average_confidence']:.3f} "
            f"count={count} using_defaults={record['using_defaults']}"
        )
        return record

import importlib
import json
import math
import os
import time
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any


MAV_CMD_SET_MESSAGE_INTERVAL = 511
MAVLINK_MSG_IDS = {
    "gps_raw_int": 24,
    "attitude": 30,
    "global_position_int": 33,
    "distance_sensor": 132,
}
DEFAULT_STREAM_RATES_HZ = {
    "attitude": 20.0,
    "global_position_int": 10.0,
    "gps_raw_int": 5.0,
    "distance_sensor": 10.0,
}
MAV_SENSOR_ROTATION_PITCH_270 = 25


@dataclass(frozen=True)
class TelemetrySnapshot:
    lat: float
    lon: float
    agl_m: float
    roll: float
    pitch: float
    yaw: float
    using_defaults: bool
    gps_fix_type: int | None
    altitude_source: str
    gps_timestamp: str | None = None
    attitude_timestamp: str | None = None
    rangefinder_timestamp: str | None = None
    gps_time_boot_ms: int | None = None
    attitude_time_boot_ms: int | None = None


class Telemetry:
    def __init__(self, config: dict[str, Any]) -> None:
        self.connection_config = config["connection"]
        self.flight_config = config["flight"]
        self.fallback = bool(self.connection_config["fallback_if_unconnected"])
        self.stale_timeout = float(self.connection_config["stale_timeout_s"])
        if self.stale_timeout <= 0:
            raise ValueError("connection.stale_timeout_s must be positive")

        self.connection: Any | None = None
        self._position: dict[str, float] | None = None
        self._position_time: float | None = None
        self._gps_time_boot_ms: int | None = None
        self._attitude: dict[str, float] | None = None
        self._attitude_time: float | None = None
        self._attitude_utc_timestamp: str | None = None
        self._attitude_time_boot_ms: int | None = None
        self._gps_fix_type: int | None = None
        self._gps_fix_time: float | None = None
        self._gps_utc_timestamp: str | None = None
        self._rangefinder_m: float | None = None
        self._rangefinder_time: float | None = None
        self._rangefinder_utc_timestamp: str | None = None
        self._stream_rates_requested = False
        self._defaulted_fields: set[str] = set()
        self._last_connect_attempt = 0.0
        self._connect()

    def _connect(self) -> None:
        now = time.monotonic()
        self._last_connect_attempt = now
        configured_port = self.connection_config.get("port", "auto")
        if configured_port == "auto":
            ports = [
                port
                for port in self.connection_config.get("scan_ports", [])
                if os.path.exists(port)
            ]
            if not ports:
                self.connection = None
                return
        else:
            ports = [str(configured_port)]

        try:
            mavutil = importlib.import_module("pymavlink.mavutil")
        except ImportError as error:
            self._connection_failure(f"pymavlink is unavailable: {error}")
            return

        errors: list[str] = []
        for port in ports:
            try:
                self.connection = mavutil.mavlink_connection(
                    port, baud=int(self.connection_config["baudrate"])
                )
                self._stream_rates_requested = False
                print(f"[INFO] MAVLink connection opened on {port}; awaiting telemetry.")
                return
            except (OSError, RuntimeError, ValueError) as error:
                errors.append(f"{port}: {error}")

        self.connection = None
        detail = "; ".join(errors) if errors else "no configured serial device is present"
        self._connection_failure(detail)

    def _connection_failure(self, detail: str) -> None:
        message = f"Cube Orange connection unavailable ({detail})."
        if not self.fallback:
            raise RuntimeError(message)
        print(f"[WARN] {message} Configured flight defaults will be used.")

    def _request_stream_rates(self, target_system: int, target_component: int) -> None:
        mav = getattr(self.connection, "mav", None)
        command_long_send = getattr(mav, "command_long_send", None)
        if command_long_send is None:
            self._stream_rates_requested = True
            return

        configured = self.connection_config.get("stream_rates_hz") or {}
        for name, msg_id in MAVLINK_MSG_IDS.items():
            rate_hz = float(configured.get(name, DEFAULT_STREAM_RATES_HZ[name]))
            if rate_hz <= 0:
                continue
            interval_us = int(round(1_000_000.0 / rate_hz))
            try:
                command_long_send(
                    target_system,
                    target_component,
                    MAV_CMD_SET_MESSAGE_INTERVAL,
                    0,
                    msg_id,
                    interval_us,
                    0,
                    0,
                    0,
                    0,
                    0,
                )
            except (OSError, RuntimeError, AttributeError) as error:
                print(f"[WARN] Failed to request stream rate for {name}: {error}")
                return
        self._stream_rates_requested = True

    def _receive(self, max_messages: int = 256) -> None:
        if self.connection is None:
            if time.monotonic() - self._last_connect_attempt >= 5.0:
                self._connect()
            return

        for _ in range(max_messages):
            try:
                message = self.connection.recv_match(blocking=False)
            except (OSError, RuntimeError) as error:
                self.connection = None
                self._connection_failure(f"telemetry read failed: {error}")
                return
            if message is None:
                return

            now = time.monotonic()
            message_type = message.get_type()
            if message_type == "HEARTBEAT":
                if not self._stream_rates_requested:
                    get_src_sys = getattr(message, "get_srcSystem", None)
                    get_src_comp = getattr(message, "get_srcComponent", None)
                    target_sys = int(get_src_sys()) if get_src_sys is not None else int(
                        getattr(self.connection, "target_system", 1) or 1
                    )
                    target_comp = int(get_src_comp()) if get_src_comp is not None else int(
                        getattr(self.connection, "target_component", 1) or 1
                    )
                    self._request_stream_rates(target_sys, target_comp)
            elif message_type == "GLOBAL_POSITION_INT":
                self._position = {
                    "lat": float(message.lat) / 1e7,
                    "lon": float(message.lon) / 1e7,
                    "relative_alt": float(message.relative_alt) / 1000.0,
                }
                self._position_time = now
                self._gps_utc_timestamp = datetime.now(timezone.utc).isoformat(
                    timespec="milliseconds"
                )
                boot_ms = getattr(message, "time_boot_ms", None)
                self._gps_time_boot_ms = int(boot_ms) if boot_ms is not None else None
            elif message_type == "ATTITUDE":
                self._attitude = {
                    "roll": float(message.roll),
                    "pitch": float(message.pitch),
                    "yaw": float(message.yaw),
                }
                self._attitude_time = now
                self._attitude_utc_timestamp = datetime.now(timezone.utc).isoformat(
                    timespec="milliseconds"
                )
                boot_ms = getattr(message, "time_boot_ms", None)
                self._attitude_time_boot_ms = int(boot_ms) if boot_ms is not None else None
            elif message_type == "GPS_RAW_INT":
                self._gps_fix_type = int(message.fix_type)
                self._gps_fix_time = now
            elif message_type == "DISTANCE_SENSOR":
                orientation = getattr(message, "orientation", None)
                if orientation is None or int(orientation) == MAV_SENSOR_ROTATION_PITCH_270:
                    dist_m = float(message.current_distance) / 100.0
                    min_cm = getattr(message, "min_distance", None)
                    max_cm = getattr(message, "max_distance", None)
                    in_bounds = dist_m > 0
                    if min_cm is not None and max_cm is not None and float(max_cm) > 0:
                        in_bounds = (float(min_cm) / 100.0) <= dist_m <= (float(max_cm) / 100.0)
                    if in_bounds:
                        self._rangefinder_m = dist_m
                        self._rangefinder_time = now
                        self._rangefinder_utc_timestamp = datetime.now(timezone.utc).isoformat(
                            timespec="milliseconds"
                        )
            elif message_type == "RANGEFINDER":
                dist_m = float(message.distance)
                if dist_m > 0:
                    self._rangefinder_m = dist_m
                    self._rangefinder_time = now
                    self._rangefinder_utc_timestamp = datetime.now(timezone.utc).isoformat(
                        timespec="milliseconds"
                    )

    def _fresh(self, received_at: float | None, now: float) -> bool:
        return received_at is not None and now - received_at <= self.stale_timeout

    def _default(self, field: str, value: float, units: str) -> float:
        if not self.fallback:
            raise RuntimeError(
                f"Cube Orange telemetry is missing or stale for required value: {field}"
            )
        if field not in self._defaulted_fields:
            print(
                f"[DEFAULT] No Cube Orange data: default value of {field} "
                f"({value} {units}) is used."
            )
            self._defaulted_fields.add(field)
        return value

    def _live(self, field: str, value: float) -> float:
        self._defaulted_fields.discard(field)
        return value

    def update(self) -> TelemetrySnapshot:
        self._receive()
        now = time.monotonic()
        position_fresh = self._fresh(self._position_time, now)
        gps_fix_fresh = self._fresh(self._gps_fix_time, now)
        gps_fix_valid = (
            gps_fix_fresh
            and self._gps_fix_type is not None
            and self._gps_fix_type >= 3
        )

        if position_fresh and gps_fix_valid and self._position is not None:
            lat = self._live("lat", self._position["lat"])
            lon = self._live("lon", self._position["lon"])
            gps_timestamp = self._gps_utc_timestamp
            gps_time_boot_ms = self._gps_time_boot_ms
        else:
            lat = self._default("lat", float(self.flight_config["origin_lat"]), "deg")
            lon = self._default("lon", float(self.flight_config["origin_lon"]), "deg")
            gps_timestamp = None
            gps_time_boot_ms = None

        rangefinder_fresh = (
            self._fresh(self._rangefinder_time, now)
            and self._rangefinder_m is not None
            and self._rangefinder_m > 0
        )
        if rangefinder_fresh and self._rangefinder_m is not None:
            agl_m = self._live("agl_m", self._rangefinder_m)
            altitude_source = "rangefinder"
            rangefinder_timestamp = self._rangefinder_utc_timestamp
        elif position_fresh and self._position is not None:
            agl_m = self._live("agl_m", max(0.0, self._position["relative_alt"]))
            altitude_source = "relative_alt"
            rangefinder_timestamp = None
        else:
            agl_m = self._default(
                "agl_m",
                float(self.flight_config["default_altitude_agl_m"]),
                "m",
            )
            altitude_source = "default"
            rangefinder_timestamp = None

        if self._fresh(self._attitude_time, now) and self._attitude is not None:
            roll = self._live("roll", self._attitude["roll"])
            pitch = self._live("pitch", self._attitude["pitch"])
            yaw = self._live("yaw", self._attitude["yaw"])
            attitude_timestamp = self._attitude_utc_timestamp
            attitude_time_boot_ms = self._attitude_time_boot_ms
        else:
            roll = self._default("roll", 0.0, "rad")
            pitch = self._default("pitch", 0.0, "rad")
            yaw = self._default("yaw", 0.0, "rad")
            attitude_timestamp = None
            attitude_time_boot_ms = None

        return TelemetrySnapshot(
            lat=lat,
            lon=lon,
            agl_m=agl_m,
            roll=roll,
            pitch=pitch,
            yaw=yaw,
            using_defaults=bool(self._defaulted_fields),
            gps_fix_type=self._gps_fix_type,
            altitude_source=altitude_source,
            gps_timestamp=gps_timestamp,
            attitude_timestamp=attitude_timestamp,
            rangefinder_timestamp=rangefinder_timestamp,
            gps_time_boot_ms=gps_time_boot_ms,
            attitude_time_boot_ms=attitude_time_boot_ms,
        )

    def close(self) -> None:
        if self.connection is not None:
            self.connection.close()
            self.connection = None


class TelemetryParameterLogger:
    """Appends one JSONL line per telemetry parameter per frame, writing JSON arrays on close."""

    def __init__(self, run_dir: Path, flush_interval: int = 1) -> None:
        self.run_dir = run_dir
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self._names = ("altitude", "yaw", "roll", "pitch", "gps")
        self._files = {
            name: (self.run_dir / f"{name}.jsonl").open("a", encoding="utf-8")
            for name in self._names
        }
        self._flush_interval = max(1, int(flush_interval))
        self._write_count = 0
        self._closed = False

    def log(
        self,
        snapshot: TelemetrySnapshot,
        frame_id: int,
        image_timestamp_utc: str,
    ) -> None:
        rows = {
            "altitude": {
                "frame_id": frame_id,
                "timestamp_utc": image_timestamp_utc,
                "rangefinder_timestamp_utc": snapshot.rangefinder_timestamp,
                "time_boot_ms": snapshot.gps_time_boot_ms,
                "altitude_agl_m": snapshot.agl_m,
                "altitude_source": snapshot.altitude_source,
            },
            "yaw": {
                "frame_id": frame_id,
                "timestamp_utc": image_timestamp_utc,
                "attitude_timestamp_utc": snapshot.attitude_timestamp,
                "time_boot_ms": snapshot.attitude_time_boot_ms,
                "yaw_rad": snapshot.yaw,
                "yaw_deg": math.degrees(snapshot.yaw),
            },
            "roll": {
                "frame_id": frame_id,
                "timestamp_utc": image_timestamp_utc,
                "attitude_timestamp_utc": snapshot.attitude_timestamp,
                "time_boot_ms": snapshot.attitude_time_boot_ms,
                "roll_rad": snapshot.roll,
                "roll_deg": math.degrees(snapshot.roll),
            },
            "pitch": {
                "frame_id": frame_id,
                "timestamp_utc": image_timestamp_utc,
                "attitude_timestamp_utc": snapshot.attitude_timestamp,
                "time_boot_ms": snapshot.attitude_time_boot_ms,
                "pitch_rad": snapshot.pitch,
                "pitch_deg": math.degrees(snapshot.pitch),
            },
            "gps": {
                "frame_id": frame_id,
                "timestamp_utc": image_timestamp_utc,
                "gps_timestamp_utc": snapshot.gps_timestamp,
                "time_boot_ms": snapshot.gps_time_boot_ms,
                "lat_deg": snapshot.lat,
                "lon_deg": snapshot.lon,
                "gps_fix_type": snapshot.gps_fix_type,
                "using_defaults": snapshot.using_defaults,
            },
        }
        self._write_count += 1
        should_flush = self._write_count % self._flush_interval == 0
        for name, row in rows.items():
            handle = self._files[name]
            handle.write(json.dumps(row, allow_nan=False) + "\n")
            if should_flush:
                handle.flush()

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        for name, handle in self._files.items():
            handle.close()
            jsonl_path = self.run_dir / f"{name}.jsonl"
            records = [
                json.loads(line)
                for line in jsonl_path.read_text(encoding="utf-8").splitlines()
                if line.strip()
            ]
            json_path = self.run_dir / f"{name}.json"
            tmp = json_path.with_suffix(".json.tmp")
            tmp.write_text(
                json.dumps(records, indent=2, allow_nan=False) + "\n",
                encoding="utf-8",
            )
            tmp.replace(json_path)

import importlib
import os
import time
from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Any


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
        self._attitude: dict[str, float] | None = None
        self._attitude_time: float | None = None
        self._gps_fix_type: int | None = None
        self._gps_fix_time: float | None = None
        self._gps_utc_timestamp: str | None = None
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

    def _receive(self) -> None:
        if self.connection is None:
            if time.monotonic() - self._last_connect_attempt >= 5.0:
                self._connect()
            return

        while True:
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
            if message_type == "GLOBAL_POSITION_INT":
                self._position = {
                    "lat": float(message.lat) / 1e7,
                    "lon": float(message.lon) / 1e7,
                    "relative_alt": float(message.relative_alt) / 1000.0,
                }
                self._position_time = now
                self._gps_utc_timestamp = datetime.now(timezone.utc).isoformat(
                    timespec="milliseconds"
                )
            elif message_type == "GPS_RAW_INT":
                self._gps_fix_type = int(message.fix_type)
                self._gps_fix_time = now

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
        else:
            lat = self._default("lat", float(self.flight_config["origin_lat"]), "deg")
            lon = self._default("lon", float(self.flight_config["origin_lon"]), "deg")
            gps_timestamp = None

        relative_alt_fresh = (
            position_fresh
            and self._position is not None
            and self._position["relative_alt"] > 0
        )
        if relative_alt_fresh:
            agl_m = self._live("agl_m", self._position["relative_alt"])
            altitude_source = "relative_alt"
        else:
            agl_m = self._default(
                "agl_m",
                float(self.flight_config["default_altitude_agl_m"]),
                "m",
            )
            altitude_source = "default"

        roll = 0.0
        pitch = 0.0
        yaw = 0.0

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
        )

    def close(self) -> None:
        if self.connection is not None:
            self.connection.close()
            self.connection = None

import argparse
import os
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import cv2
import yaml

from camera import FrameSource, open_frame_source
from detector import Detection, HumanDetector
from geotagger import Geotagger
from telemetry import Telemetry, TelemetryParameterLogger, TelemetrySnapshot
from tracker import SurvivorLogger, SurvivorTracker


ROOT = Path(__file__).resolve().parent


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="NIDAR SAR human detection and geotagging.")
    parser.add_argument(
        "--config",
        type=Path,
        default=ROOT / "config.yaml",
        help="YAML configuration file (default: config.yaml)",
    )
    parser.add_argument(
        "--source",
        help="Override camera.source with a camera index, image/video path, or stream URL",
    )
    parser.add_argument("--headless", action="store_true", help="Disable preview windows")
    parser.add_argument("--max-frames", type=int, help="Stop after processing this many frames")
    parser.add_argument(
        "--resolution",
        help="Override camera resolution (e.g. 720, 1080, or WIDTHxHEIGHT)",
    )
    parser.add_argument(
        "--altitude",
        type=float,
        help="Override flight.default_altitude_agl_m in meters",
    )
    parser.add_argument(
        "--mount-pitch",
        type=float,
        help="Override camera.mount_pitch_deg in degrees (e.g. -90 for nadir, -45 for oblique)",
    )
    parser.add_argument(
        "--dedup-radius",
        type=float,
        help="Override geotagging.dedup_radius_m in meters",
    )
    return parser.parse_args()


def load_config(path: Path) -> dict[str, Any]:
    with path.open(encoding="utf-8") as file:
        config = yaml.safe_load(file)
    if not isinstance(config, dict):
        raise ValueError(f"Configuration must be a YAML mapping: {path}")
    required_sections = (
        "connection",
        "flight",
        "camera",
        "detection",
        "geotagging",
        "output",
    )
    if any(not isinstance(config.get(section), dict) for section in required_sections):
        raise ValueError(
            "Configuration must define mapping sections: "
            + ", ".join(required_sections)
        )
    return config


def create_run_directory(output_config: dict[str, Any]) -> Path:
    root = Path(output_config["root_dir"])
    if not root.is_absolute():
        root = ROOT / root
    base_name = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    run_dir = root / base_name
    suffix = 1
    while run_dir.exists():
        run_dir = root / f"{base_name}_{suffix}"
        suffix += 1
    run_dir.mkdir(parents=True, exist_ok=False)
    return run_dir


def _has_display() -> bool:
    return sys.platform == "win32" or bool(
        os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")
    )


def _annotate(
    frame: Any,
    detections: list[Detection],
    telemetry: TelemetrySnapshot,
    confirmed_ids: set[int],
) -> Any:
    annotated = frame.copy()
    for index, detection in enumerate(detections):
        x1, y1, x2, y2 = (int(round(value)) for value in detection.box)
        cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 220, 0), 2)
        label = f"person {detection.confidence:.2f}"
        if index in confirmed_ids:
            label = f"confirmed {label}"
        cv2.putText(
            annotated,
            label,
            (x1, max(y1 - 8, 18)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (0, 220, 0),
            2,
        )

    telemetry_label = "DEFAULT/SIMULATED" if telemetry.using_defaults else "LIVE"
    cv2.putText(
        annotated,
        f"{telemetry_label} GPS {telemetry.lat:.6f}, {telemetry.lon:.6f} "
        f"AGL {telemetry.agl_m:.1f}m",
        (12, 28),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.65,
        (0, 0, 255) if telemetry.using_defaults else (0, 220, 0),
        2,
    )
    return annotated


def _apply_cli_overrides(config: dict[str, Any], args: argparse.Namespace) -> None:
    if args.resolution is not None:
        presets = {"720": (1280, 720), "1080": (1920, 1080)}
        res = str(args.resolution).strip().lower()
        if res in presets:
            width, height = presets[res]
        elif "x" in res:
            w_str, h_str = res.split("x", 1)
            width, height = int(w_str), int(h_str)
        else:
            raise ValueError(
                f"Invalid --resolution '{args.resolution}'. Use 720, 1080, or WIDTHxHEIGHT."
            )
        config["camera"]["width"] = width
        config["camera"]["height"] = height
    if args.altitude is not None:
        config["flight"]["default_altitude_agl_m"] = float(args.altitude)
    if args.mount_pitch is not None:
        config["camera"]["mount_pitch_deg"] = float(args.mount_pitch)
    if args.dedup_radius is not None:
        config["geotagging"]["dedup_radius_m"] = float(args.dedup_radius)


def run(config: dict[str, Any], args: argparse.Namespace) -> Path:
    _apply_cli_overrides(config, args)
    output_config = config["output"]
    run_dir = create_run_directory(output_config)
    logger = SurvivorLogger(run_dir, update_interval_s=2.0)
    param_logger = TelemetryParameterLogger(run_dir, flush_interval=10)
    tracker = SurvivorTracker(
        dedup_radius_m=float(config["geotagging"]["dedup_radius_m"]),
        min_detections_to_confirm=int(
            config["geotagging"]["min_detections_to_confirm"]
        ),
        logger=logger,
    )
    detector = HumanDetector(config["detection"], ROOT)
    geotagger = Geotagger(config["camera"], config["geotagging"], ROOT)
    telemetry = Telemetry(config)
    source: FrameSource | None = None
    writer: cv2.VideoWriter | None = None
    display_available = _has_display()
    headless = bool(output_config["headless"]) or args.headless or not display_available
    if not output_config["headless"] and not args.headless and not display_available:
        print("[WARN] No display detected; forcing headless output.")

    try:
        source = open_frame_source(config["camera"], args.source)
        frame_id = 0
        started = time.monotonic()
        frame_interval = 1.0 / float(config["detection"]["target_fps"])
        try:
            while args.max_frames is None or frame_id < args.max_frames:
                loop_started = time.monotonic()
                ok, frame = source.read()
                if not ok or frame is None:
                    break

                frame_id += 1
                frame_timestamp = datetime.now(timezone.utc).isoformat(timespec="milliseconds")
                snapshot = telemetry.update()
                param_logger.log(snapshot, frame_id, frame_timestamp)
                detections, inference_ms = detector.detect(frame)
                confirmed_indices: set[int] = set()
                for index, detection in enumerate(detections):
                    geotag = geotagger.project(detection, frame.shape, snapshot)
                    if geotag is None:
                        continue
                    record = tracker.add(
                        detection, geotag, snapshot, frame_id=frame_id, frame_timestamp=frame_timestamp
                    )
                    if record is not None:
                        confirmed_indices.add(index)

                now = time.monotonic()
                fps = frame_id / max(now - started, 1e-9)
                print(
                    f"[FPS] {fps:.2f} | inference={inference_ms:.1f} ms | "
                    f"persons={len(detections)} | "
                    f"telemetry={'DEFAULT' if snapshot.using_defaults else 'LIVE'}"
                )

                if output_config["record_video"] or not headless:
                    annotated = _annotate(
                        frame, detections, snapshot, confirmed_indices
                    )
                    if output_config["record_video"]:
                        if writer is None:
                            height, width = frame.shape[:2]
                            video_path = run_dir / "sar_detection.mp4"
                            writer = cv2.VideoWriter(
                                str(video_path),
                                cv2.VideoWriter_fourcc(*"mp4v"),
                                float(config["detection"]["target_fps"]),
                                (width, height),
                            )
                            if not writer.isOpened():
                                raise RuntimeError(
                                    f"Could not create output video: {video_path}"
                                )
                        writer.write(annotated)

                    if not headless:
                        cv2.imshow("NIDAR SAR human detection", annotated)
                        if cv2.waitKey(1) & 0xFF == ord("q"):
                            break

                elapsed = time.monotonic() - loop_started
                if elapsed < frame_interval:
                    time.sleep(frame_interval - elapsed)
        finally:
            if source is not None:
                source.close()
            if writer is not None:
                writer.release()
            if not headless:
                cv2.destroyAllWindows()
    finally:
        logger.close()
        param_logger.close()
        telemetry.close()

    if frame_id == 0:
        raise RuntimeError("No frames were received from the configured camera source")
    print(f"[INFO] Run output: {run_dir}")
    return run_dir


def main() -> None:
    args = parse_args()
    if args.max_frames is not None and args.max_frames <= 0:
        raise SystemExit("--max-frames must be positive")
    config = load_config(args.config)
    run(config, args)


if __name__ == "__main__":
    main()

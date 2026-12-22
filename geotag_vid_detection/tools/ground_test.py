"""Test 4: ground projection from a balcony or stand, with the height typed in. GPS is not used.

Put markers on flat ground. For each one, tape-measure how far FORWARD (the way the
drone's nose points) and how far RIGHT (negative = left) it is from the point directly
below the lens. Then, on the Pi, from a desktop session:

    python3 tools/ground_test.py --height 3.2 --pixhawk auto \
        --markers 1.0,0 2.0,0 3.0,0 2.0,-1.0 2.0,1.0

A live view opens. Press SPACE to freeze a frame, click the markers in the order you
listed them (U undoes), then press ENTER. Run with only --height to see where in front
of the drone the markers will be visible.

Camera, calibration and mount angles come from config/scout_config.yaml. Drone pitch and
roll come from --pixhawk, or from --pitch and --roll. --image reuses a saved frame.
"""

import argparse
import math
import os
import sys
import time

import cv2
import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, ROOT)

from pi_scout_runner import load_yaml_config  # noqa: E402
from src.core.types import Telemetry  # noqa: E402
from src.geometry.camera import CameraModel  # noqa: E402
from src.geometry.raycast import RayCastEngine  # noqa: E402

PASS_PERCENT = 3.0
WINDOW = "ground test"


def ground_offset(engine, u, v, height, pitch, roll):
    """(forward, right) in metres of a pixel, or None if it does not hit the ground."""
    # Yaw 0 makes north = forward and east = right.
    telem = Telemetry(0.0, 0.0, 0.0, height, 0.0, pitch, roll)
    tag = engine.pixel_to_geotag(u, v, telem)
    return (tag.north_offset_m, tag.east_offset_m) if tag else None


def evaluate(engine, pixels, truth, height, pitch, roll, tilt=None):
    """Per-marker (predicted, error_m). `tilt` overrides the mount pitch."""
    saved = engine.mount_pitch_deg
    if tilt is not None:
        engine.mount_pitch_deg = tilt
    out = []
    for (u, v), (fwd, right) in zip(pixels, truth):
        got = ground_offset(engine, u, v, height, pitch, roll)
        out.append((got, math.hypot(got[0] - fwd, got[1] - right) if got else math.inf))
    engine.mount_pitch_deg = saved
    return out


def rms(results):
    return math.sqrt(sum(e * e for _, e in results) / len(results))


def build_engine(cfg, width, height):
    cam = cfg.get("camera", {})
    cal = cam.get("calibration_file")
    if cal:
        model = CameraModel.from_calibration_file(
            os.path.join(ROOT, cal), width=width, height=height,
            flip_vertical=bool(cam.get("invert_vertical", False)),
        )
    else:
        model = CameraModel(width=width, height=height, hfov_deg=float(cam.get("hfov_deg", 62.2)))
    # No range or grazing limits here: we want to see the error, not reject the point.
    return RayCastEngine(
        model,
        mount_pitch_deg=float(cam.get("mount_pitch_deg", -90.0)),
        mount_roll_deg=float(cam.get("mount_roll_deg", 0.0)),
        mount_yaw_deg=float(cam.get("mount_yaw_deg", 0.0)),
        max_usable_range_m=1000.0,
        min_grazing_angle_deg=1.0,
    )


def read_attitude(port, baud):
    """Median pitch and roll from the Pixhawk over about two seconds."""
    from src.telemetry.mavlink_reader import PixhawkMavlinkReader

    reader = PixhawkMavlinkReader(connection_string=port, baudrate=baud, mock_if_missing=False)
    reader.start()
    samples = []
    deadline = time.time() + 30.0
    try:
        while time.time() < deadline and len(samples) < 40:
            t = reader.get_latest_telemetry()
            if t and t.attitude_timestamp_utc:
                samples.append((t.pitch_deg, t.roll_deg))
            time.sleep(0.05)
    finally:
        reader.stop()
    if len(samples) < 40:
        sys.exit("No attitude from the Pixhawk. Check the connection, or give --pitch and --roll.")
    pitch, roll = np.median(np.array(samples), axis=0)
    return float(pitch), float(roll)


def capture_frame(cfg):
    """Live view through the same camera code and settings as the flight runner."""
    from src.camera.threaded_capture import ThreadedCamera

    cam = cfg.get("camera", {})
    sensor = (cam.get("sensor_width"), cam.get("sensor_height"))
    camera = ThreadedCamera(
        source=cam.get("source", 0),
        width=int(cam.get("width", 1280)),
        height=int(cam.get("height", 720)),
        target_fps=10.0,
        shutter_us=int(cam.get("shutter_us", 0)),
        exposure_mode=str(cam.get("exposure_mode", "sport")),
        analogue_gain=float(cam.get("analogue_gain", 0.0)),
        invert_vertical=bool(cam.get("invert_vertical", False)),
        backend=str(cam.get("backend", "auto")),
        sensor_size=(int(sensor[0]), int(sensor[1])) if all(sensor) else None,
    )
    try:
        if cam.get("calibration_file") and all(sensor) and camera.sensor_mode_applied is None:
            sys.exit("The camera is not in the calibrated sensor mode; use the CSI camera on the Pi.")
        camera.start()
        print("Live view: SPACE freezes the frame, Q quits.")
        while True:
            ok, frame, _, _ = camera.read_latest()
            if ok:
                cv2.imshow(WINDOW, frame)
            key = cv2.waitKey(30) & 0xFF
            if key == ord("q"):
                sys.exit("Cancelled.")
            if key == 32 and ok:
                return frame
    finally:
        camera.stop()


def click_markers(frame, truth):
    pixels = []
    cv2.namedWindow(WINDOW)
    cv2.setMouseCallback(
        WINDOW,
        lambda event, x, y, *_: pixels.append((x, y))
        if event == cv2.EVENT_LBUTTONDOWN and len(pixels) < len(truth) else None,
    )
    while True:
        view = frame.copy()
        for i, (x, y) in enumerate(pixels):
            cv2.drawMarker(view, (x, y), (0, 0, 255), cv2.MARKER_CROSS, 16, 1)
            cv2.putText(view, str(i + 1), (x + 8, y - 8), 0, 0.7, (0, 0, 255), 2)
        if len(pixels) < len(truth):
            fwd, right = truth[len(pixels)]
            text = f"Click marker {len(pixels) + 1}: forward {fwd} m, right {right} m"
        else:
            text = "ENTER to finish, U to undo"
        cv2.putText(view, text, (12, 28), 0, 0.7, (0, 255, 255), 2)
        cv2.imshow(WINDOW, view)
        key = cv2.waitKey(30) & 0xFF
        if key == ord("q"):
            sys.exit("Cancelled.")
        if key == ord("u") and pixels:
            pixels.pop()
        if key == 13 and len(pixels) == len(truth):
            cv2.destroyAllWindows()
            return pixels


def pair(text):
    try:
        a, b = text.split(",")
        return float(a), float(b)
    except ValueError:
        raise argparse.ArgumentTypeError(f"expected two numbers as A,B, got {text!r}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--height", type=float, required=True, help="lens height above the ground, m")
    ap.add_argument("--markers", nargs="+", type=pair, metavar="FWD,RIGHT", help="measured positions, m")
    ap.add_argument("--points", nargs="+", type=pair, metavar="U,V", help="marker pixels (skips clicking)")
    ap.add_argument("--image", help="use a saved raw frame instead of the camera")
    ap.add_argument("--pixhawk", metavar="PORT", help="read pitch and roll from here (a port, or auto)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--pitch", type=float, default=0.0, help="drone pitch, nose up positive")
    ap.add_argument("--roll", type=float, default=0.0, help="drone roll, right side down positive")
    ap.add_argument("--tilt", type=float, help="camera mount pitch, overrides the config")
    ap.add_argument("--config", default=os.path.join(ROOT, "config", "scout_config.yaml"))
    args = ap.parse_args()

    cfg = load_yaml_config(args.config)
    if not cfg:
        sys.exit(f"Could not read {args.config}")
    cam = cfg.setdefault("camera", {})
    if args.tilt is not None:
        cam["mount_pitch_deg"] = args.tilt
    width, height_px = int(cam.get("width", 1280)), int(cam.get("height", 720))

    if not args.markers:
        engine = build_engine(cfg, width, height_px)
        print(f"Visible ground at {args.height} m, level drone, camera {engine.mount_pitch_deg}°:")
        for label, v in (("near edge", height_px - 40), ("middle", height_px / 2), ("far edge", 40)):
            left = ground_offset(engine, 40, v, args.height, 0.0, 0.0)
            right = ground_offset(engine, width - 40, v, args.height, 0.0, 0.0)
            if left and right:
                print(f"  {label:9}: {left[0]:5.1f} m forward, {left[1]:+.1f} to {right[1]:+.1f} m right")
            else:
                print(f"  {label:9}: at or above the horizon")
        return

    pitch, roll = args.pitch, args.roll
    if args.pixhawk:
        pitch, roll = read_attitude(args.pixhawk, args.baud)
    print(f"Drone pitch {pitch:+.1f}°, roll {roll:+.1f}°")

    if args.image:
        frame = cv2.imread(args.image)
        if frame is None:
            sys.exit(f"Could not read {args.image}")
    else:
        frame = capture_frame(cfg)
        saved = f"ground_test_{time.strftime('%Y-%m-%d_%H-%M-%S')}.png"
        cv2.imwrite(saved, frame)
        print(f"Frame saved to {saved}")

    if args.points:
        if len(args.points) != len(args.markers):
            sys.exit("--points and --markers must have the same number of entries")
        pixels = args.points
    else:
        pixels = click_markers(frame, args.markers)

    engine = build_engine(cfg, frame.shape[1], frame.shape[0])
    results = evaluate(engine, pixels, args.markers, args.height, pitch, roll)

    print(f"\nHeight {args.height} m, camera {engine.mount_pitch_deg}°. Pass: each error under "
          f"{PASS_PERCENT:.0f}% of height ({args.height * PASS_PERCENT / 100:.2f} m)\n")
    print("  #   pixel         measured fwd,right    computed fwd,right    error     % height")
    for i, ((u, v), (fwd, right), (got, err)) in enumerate(zip(pixels, args.markers, results), 1):
        computed = f"{got[0]:7.2f}, {got[1]:6.2f}" if got else "  above horizon"
        print(f"  {i}  {u:5.0f},{v:4.0f}    {fwd:7.2f}, {right:6.2f}       {computed:<20}"
              f"{err:6.2f} m  {100 * err / args.height:6.1f}%")

    worst = max(e for _, e in results)
    passed = worst <= args.height * PASS_PERCENT / 100
    print(f"\n{'PASS' if passed else 'FAIL'}: worst {worst:.2f} m ({100 * worst / args.height:.1f}% of height)")
    if passed:
        return

    # Hints: which single mistake would explain the error?
    mirrored = evaluate(engine, pixels, [(f, -r) for f, r in args.markers], args.height, pitch, roll)
    if rms(mirrored) < 0.5 * rms(results):
        print("Hint: left and right are swapped. Check the image orientation (invert_vertical).")
    nominal = engine.mount_pitch_deg
    tilt = min(np.arange(nominal - 15, nominal + 15.01, 0.1),
               key=lambda t: rms(evaluate(engine, pixels, args.markers, args.height, pitch, roll, t)))
    fitted = rms(evaluate(engine, pixels, args.markers, args.height, pitch, roll, tilt))
    if fitted < 0.7 * rms(results):
        print(f"Hint: a camera angle of {tilt:.1f}° instead of {nominal}° would cut the RMS error "
              f"from {rms(results):.2f} m to {fitted:.2f} m.")


if __name__ == "__main__":
    main()

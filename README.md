# YOLO11n NCNN SAR camera test

## Environment

Use Python 3.12 and install the project dependencies:

```sh
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

If `picamera2` is importable from the system's **Python 3.12**, create the venv
with `python3.12 -m venv --system-site-packages .venv` so the camera module is
visible inside it. A Python 3.11 system module is not automatically compatible
with a Python 3.12 venv. `picamera2` is not installed from PyPI here; on a Pi,
ensure the selected Python can import it, or use a compatible OpenCV camera
source.

## Export and run

```sh
python export_model.py
python test_yolo_ncnn.py --source 0
```

The export script downloads `yolo11n.pt` and writes the NCNN model to
`models/yolo11n_ncnn_model`. It exports at 1280x1280 by default to give distant
people more input pixels than a 640x640 export. This increases inference work
substantially (roughly four times the image area); use `--imgsz 640` if Pi speed
is more important than small-person detail. The inference `--imgsz` must match
the export size.

The live test defaults to confidence `0.25`, filters strictly to class `0`
(`person`), and requests 1640x1232 from camera sources so the wide-angle camera
does not discard resolution before detection. Drivers may not support every
requested size. A larger inference size and lower confidence can help surface
small people, but cannot guarantee detection at a particular distance; test
against footage from the actual camera and expect a speed/false-positive tradeoff.
Preview is automatically disabled on non-Windows systems without `DISPLAY` or
`WAYLAND_DISPLAY`; pass `--headless` to disable it explicitly.

Use the same size for export and inference, for example:

```sh
python export_model.py --imgsz 1280
python test_yolo_ncnn.py --source 0 --imgsz 1280
```

Use `--model models/best_ncnn_model`, `--conf 0.4`, or
`--source picamera2 --camera-backend picamera2` to change the model, threshold,
or camera. `--source` also accepts an OpenCV camera index, image/video path, or
stream URL. With `--camera-backend auto`, source `0` uses Picamera2 when
available; file paths and URLs use OpenCV.

## NIDAR SAR detection and geotagging

The config-driven flight pipeline is launched with:

```sh
python main.py --config config.yaml
```

`config.yaml` contains the connection, flight defaults, camera, detection,
geotagging, and output settings. The model path defaults to the exported YOLO11n
NCNN model. Camera capture requests 1640x1232; if the host can import Picamera2
and `camera.source` is `0`, the `auto` backend uses it, otherwise it tries
OpenCV. Override the source with `--source path/to/sample.jpg` or a video file
for a headless bench run. `--max-frames` is useful for short checks.

The telemetry module reads MAVLink asynchronously from the configured serial
port(s), using a two-second stale timeout by default. If the vehicle is absent,
the configured `flight` location and altitude and zero attitude are explicitly
reported as defaults. The default origin (`0, 0`) is only a placeholder:
configure it before a bench test if you need plausible test coordinates, and
never treat default-marked coordinates as real rescue locations. `relative_alt`
is used as an AGL estimate when no fresh rangefinder reading is available.

Geotagging uses the camera center for nadir mounts (pitch <= -75 degrees) and
the box bottom-center when tilted. The `camera.hfov_deg` pinhole model is
provisional; for operational mapping, calibrate the actual lens and provide a
YAML file with `K` (3x3 camera matrix) and `D` (distortion coefficients), then
set `camera.calibration_file`. Geotags assume a locally flat ground plane and
the configured camera mount angles; validate against surveyed landmarks and
range measurements before relying on them.

Confirmed detections are deduplicated by Haversine distance and written once to
`output/<run timestamp>/survivors.json` and `survivors.csv`. Optional MP4
recording and headless behavior are controlled by `output`. Set
`output.record_video: true` to save annotated video. Geotags are estimates, not
flight-control inputs.

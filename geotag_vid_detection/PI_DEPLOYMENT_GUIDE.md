# NIDAR Scout Drone - Raspberry Pi Embedded Deployment Guide

This guide explains how to configure, test, and fly the human detection and ground geotagging pipeline on a **Raspberry Pi (Pi 4 or Pi 5)** connected to a **Pixhawk / Cube Orange flight controller**.

---

## 1. Zero Hardcoding: The Configuration System

All flight parameters, connection ports, baud rates, camera angles, and model settings are centralized in:
👉 [config/scout_config.yaml](config/scout_config.yaml)

You never need to edit Python code to change a value. You can either:
1. **Edit `config/scout_config.yaml` directly**, OR
2. **Override any parameter on the fly via command-line flags**:
   - Change camera angle: `--tilt -45.0` (or `-30.0`, `-25.0`, etc.)
   - Change connection port: `--port /dev/ttyACM0` (or `/dev/serial0`, `/dev/ttyUSB0`, `auto`)
   - Change baud rate: `--baud 115200` (or `921600`, `57600`)
   - Change flight altitude: `--alt 25.0`
   - Change flight speed: `--speed 6.0`
   - Change camera source: `--source 0` (USB camera) or `--source data/test_people.mp4`

---

## 2. Connecting Raspberry Pi to Cube Orange / Pixhawk

### Option A: Direct USB Cable (Recommended for Cube Orange)
Connecting via a USB cable from a Raspberry Pi USB port to the Cube Orange Micro-USB port is the most reliable companion computer setup:
- **Port**: `/dev/ttyACM0` (or `/dev/ttyACM1`)
- **Default Baud**: `115200`
- **ArduPilot Parameter**: `SERIAL0_PROTOCOL = 2` (MAVLink 2, enabled by default on USB)
- **Why it works**: No GPIO level shifting or flow control issues.

### Option B: UART GPIO Pins (`/dev/serial0`)
If connecting via GPIO pins 14 (TX) & 15 (RX) to TELEM2 on Cube Orange:
- **Port**: `/dev/serial0`
- **Why UART often fails initially on Raspberry Pi**:
  1. **Linux Serial Console Conflict**: By default, Raspberry Pi OS sends login console messages over `/dev/serial0`, corrupting MAVLink packets.
     *Fix*: Run `sudo raspi-config nonint do_serial 2` (disables console, enables hardware serial).
  2. **Hardware Flow Control (CTS/RTS)**: The Cube Orange TELEM2 port has CTS and RTS pins enabled by default. If your Pi only connects TX, RX, and GND, the Cube Orange pauses transmission waiting for CTS!
     *Fix*: In Mission Planner / QGroundControl, set `SERIAL2_OPTIONS = 0` and `BRD_SER2_RTSCTS = 0` (disables flow control).
  3. **Baud Rate Mismatch**: Set `SERIAL2_BAUD = 115` (for 115200 baud) or `921` (for 921600 baud) and `SERIAL2_PROTOCOL = 2` (MAVLink 2).

---

## 3. How the Code Obtains Flight Speed, Altitude & Attitude

- **When connected to the Cube Orange / Pixhawk**:
  The code does **not** assume any fixed speed or altitude. The background thread reads live MAVLink messages directly from the flight controller IMU, barometer, and GPS at 20 Hz:
  - `GLOBAL_POSITION_INT.relative_alt`: True altitude Above Ground Level (AGL) in meters.
  - `GLOBAL_POSITION_INT.vx, vy`: True instantaneous ground speed in m/s ($v = \sqrt{vx^2 + vy^2}$).
  - `ATTITUDE.pitch, roll, yaw`: True real-time drone tilt angles.
- **When running offline or bench testing (without flight controller)**:
  The pipeline uses the fallback parameters defined in `config/scout_config.yaml` (`default_altitude_agl_m`, `default_speed_mps`, etc.) so you can test smoothly anywhere.

---

## 4. How to Run

### Live Flight Mode (on the drone):
```bash
python3 pi_scout_runner.py --port /dev/ttyACM0 --baud 115200 --source 0 --tilt -30.0 --headless --record
```
*(If you want to auto-detect the port, simply pass `--port auto`)*

### Bench-Test Mode (with test video):
```bash
# Test with 7 people walking:
python3 pi_scout_runner.py --source data/test_people.mp4 --tilt -30.0 --fps 15.0 --headless --record

# Test with outdoor pedestrians:
python3 pi_scout_runner.py --source data/people_outdoor_walking.mp4 --tilt -30.0 --fps 15.0 --headless --record
```

---

## 5. Raspberry Pi CSI Camera (IMX219) Setup

For full-FOV `1640x1232` capture (`62.2°` HFOV) without sensor cropping:
- Install `sudo apt install -y python3-picamera2` and ensure your virtualenv uses `--system-site-packages` (handled by `setup_pi.sh`).
- Verify `Picamera2` works inside your active environment:
  ```bash
  python3 -c "from picamera2 import Picamera2; p = Picamera2(); print(p.sensor_modes); p.close()"
  ```
- If `Picamera2` is unavailable, `ThreadedCamera` falls back to `rpicam-vid --codec mjpeg` automatically (stride-safe at `1640x1232`).

---

## 6. Live Output Formats

Outputs are saved into a timestamped subfolder `output/YYYY-MM-DD_HH-MM-SS/`:
- **`<timestamp>.json`**: Real-time JSON database of unique survivor GPS coordinates.
- **`<timestamp>.csv`**: Formatted CSV table for ground control & delivery drone handover.
- **`<timestamp>.mkv`**: Optional recorded video (MJPG in `.mkv`, with `.avi`/`.mp4` fallbacks) showing HUD telemetry and detection boxes.

---

## 7. Virtual Camera Output (`v4l2loopback`) for VTX / VNC

`pi_scout_runner.py` keeps exclusive CSI ownership via `Picamera2` and optionally mirrors live frames (with optional YOLO + GPS overlays) to `/dev/video10` via `ffmpeg` (`vtx_stream` in `config/scout_config.yaml`).

1. Create the `/dev/video10` virtual camera on the Pi:
   ```bash
   sudo modprobe v4l2loopback devices=1 video_nr=10 card_label="NIDAR_VTX" exclusive_caps=1
   ```
2. View low-latency video in VNC:
   ```bash
   ffplay -f v4l2 -fflags nobuffer -flags low_delay -framedrop /dev/video10
   ```
3. View fullscreen on the VTX display output:
   ```bash
   ffplay -f v4l2 -fflags nobuffer -flags low_delay -framedrop -fs /dev/video10
   ```

# SARX Companion Drone — Project Summary & Change Log

## 1. What the Project Is About

**SARX Companion Drone** (`sarx-drone`) is an end-to-end autonomous UAV companion-computer and ground-control system built around an **ArduPilot flight controller (Cube Orange+ / Pixhawk)**, a **Raspberry Pi 5** onboard companion computer, a long-range **ESP-NOW telemetry bridge** (dual ESP32s), and a **React + Python Web GCS** that runs alongside Mission Planner.

### Core Architecture
1. **Flight Controller (Cube Orange+ / ArduPilot)**  
   Remains the authoritative safety controller (RC mode switch, EKF, battery, RC/GCS failsafes, GUIDED setpoint watchdog). Connected to the Raspberry Pi 5 over USB CDC ACM (`921600` baud).
2. **Onboard Companion Computer (`onboard_pi/`)**  
   - `mavlink-router` (`onboard_pi/config/mavlink-router.conf`) multiplexes MAVLink 2 traffic between the Cube Orange+, the Air ESP32 (`/dev/ttyAMA0`, `115200` baud), and the local autonomy daemon (`udpin:127.0.0.1:14552`).
   - `onboard_pi/autonomy/` runs a deterministic **Autonomy Finite State Machine (FSM)** (`BOOT → IDLE → PREARM → TAKEOFF → HOVER / EXPLORE → NAV_LAND → LAND → IDLE`) in `GUIDED` mode.
3. **ESP-NOW Telemetry Bridge (`firmware/`)**  
   - `firmware/esp_now_air/esp_now_air.ino` (ESP32 on drone wired to Pi UART0 `GPIO 14/15`) and `firmware/esp_now_ground/esp_now_ground.ino` (ESP32 on ground laptop USB) form a transparent bidirectional `802.11 LR` MAVLink bridge.
4. **Shared Wire Protocol (`common/`)**  
   - `common/mission_codec.py` & `common/protocol_def.h` pack waypoint missions into CRC16-CCITT-protected binary blobs split into 128-byte MAVLink 2 `TUNNEL` frames (`payload_type = 200`), alongside `ACK`/`NACK`, `STATUS`, `CMD`, and `PING`/`PONG` frames.
5. **Ground Station (`ground/`)**  
   - `ground/router/ground_router.py` owns the ground serial/UDP link, relays full MAVLink to/from Mission Planner (`127.0.0.1:14550`), and serves a WebSocket (`ws://127.0.0.1:8080`) for the Web UI.
   - `ground/web_ui/` is a React + Vite + Leaflet GCS application with two views: **Auto Fly / Mission Operations** and **Hardware & Telemetry Tests**.
6. **Simulation & Testing (`simulation/`, `run_sim.py`, `run_mp_sitl.py`)**  
   - `simulation/mock_vehicle.py` provides a lightweight mock ArduCopter vehicle & MAVLink hub for testing on Windows/Linux/Pi without hardware.
   - `run_sim.py` / `run_sim.bat` launches the full 4-process simulation stack in one click; `run_mp_sitl.py` / `run_mp_sitl.bat` connects to Mission Planner SITL.

---

## 2. What Was Already Built Before This Session

- **Shared Codec (`common/mission_codec.py`, `common/protocol_def.h`)**: Binary waypoint packing (`lat_e7`, `lon_e7`, `alt_m`), CRC16-CCITT verification, 128-byte `TUNNEL` chunking/reassembly, and `CMD_START`, `CMD_ABORT`, `CMD_TAKEOFF`, `CMD_LAND`, `CMD_PING`.
- **Onboard Autonomy (`onboard_pi/autonomy/`)**:
  - `main.py`, `mav_interface.py`, `mission_rx.py`, `status_tx.py`, `fsm.py`.
  - `onboard_pi/test_hardware_link.py` for Pi ↔ Pixhawk bench verification.
  - `onboard_pi/config/mavlink-router.conf` and `onboard_pi/config/autonomy.service`.
- **Ground Stack (`ground/`)**:
  - `ground/router/ground_router.py` with Mission Planner UDP relay + WebSocket bridge.
  - `ground/web_ui/` with interactive Leaflet map (`MapView.jsx`), KML uploader (`KmlUploader.jsx`), waypoint editor (`WaypointEditor.jsx`), mission controls (`MissionControls.jsx`), status panel (`StatusPanel.jsx`), and 6-step diagnostics page (`DiagnosticsView.jsx`).
- **ESP-NOW Firmware (`firmware/`)** and **Simulation (`simulation/`)** including `test_full_stack.py`.

---

## 3. Summary of Everything Done in This Session

### A. Raspberry Pi Setup Documentation (`.md` & `.html`)
- Created [`RASPBERRY_PI_SETUP.md`](RASPBERRY_PI_SETUP.md) and standalone styled [`RASPBERRY_PI_SETUP.html`](RASPBERRY_PI_SETUP.html) covering:
  - Cube Orange+ USB-C & Air ESP32 UART0 wiring (`GPIO 14/15`, `3.3V` logic, `115200` baud).
  - ArduPilot parameters (`SERIAL0_PROTOCOL = 2`, failsafe settings).
  - Pi OS prep (`raspi-config` UART0, `dialout` group), Python `.venv` setup, `mavlink-router` build/config, `test_hardware_link.py`, `systemd` service setup, and ground station check.

### B. Pi ↔ GCS Connection Status Monitoring
- **`ground/router/ground_router.py`**:
  - Tracks `_last_pi_time` whenever `MSG_ACK`, `MSG_NACK`, `MSG_STATUS`, or `MSG_PONG` arrives from the Pi.
  - Broadcasts `pi_online` (`< 3.5s` freshness window) and `pi_age` in `link_stats` at 1 Hz.
- **`ground/web_ui/src/App.jsx` & `StatusPanel.jsx`**:
  - Added a live **PI↔GCS ONLINE / OFFLINE** status badge (with RTT ms) in the top header.
  - Added **Pi ↔ GCS link** readout and a **⚡ Ping Pi** button in `StatusPanel.jsx`.

### C. Bench Arm Test (No Flight) on Main Page
- **`common/mission_codec.py` & `common/protocol_def.h`**: Added `CMD_ARM = 6` and `CMD_DISARM = 7`.
- **`onboard_pi/autonomy/mav_interface.py`**: Added `disarm()` and `COMMAND_ACK` parsing (`last_arm_ack_result`) to report FC arm rejections.
- **`onboard_pi/autonomy/fsm.py`**:
  - `CMD_ARM` only arms when in `State.IDLE` and on the ground (`rel_alt < 1.5m`) without triggering takeoff.
  - `CMD_DISARM` is blocked if airborne (`rel_alt >= 1.5m`).
- **`ground/router/ground_router.py`**: Mapped `"arm"` and `"disarm"` WebSocket commands.
- **`ground/web_ui/src/components/MissionControls.jsx`**: Added **⚡ Arm Test** and **🛑 Disarm** buttons under **3 · Bench Arm Test (No Flight)** (disabled when offline or airborne).

### D. Enclosed Region Sweep Planner (Boustrophedon Coverage)
- **`ground/web_ui/src/utils/sweep.js`**:
  - Implemented `generateSweepWaypoints()` and `polygonAreaSqM()` using local ENU projection, polygon rotation, half-open scanline intersection, and alternating back-and-forth (lawnmower) passes.
  - Supports configurable track spacing (`2–100m`), auto-alignment to the longest polygon edge (or manual angle `0–180°`), optional return-to-launch landing waypoint, and 255-waypoint protocol limit validation.
- **`ground/web_ui/src/components/RegionSweepPanel.jsx` & `MapView.jsx`**:
  - Added **📍 Waypoint Mode / ⬡ Draw Region** toggle, clickable/draggable/deletable polygon corners on the map, area readout (`m²` / `ha`), **Box at Drone** quick helper, and **🧹 Sweep Region** button.

### E. Flight Logic Audit, Bug Fixes, and Safeties / Failsafes
- **Fixed missing `useEffect` import** in `ground/web_ui/src/App.jsx`.
- **Fixed `MissionControls.jsx` stale `sent` state**: Resets `sent` whenever `waypoints` changes so edited missions cannot be started with an old ACK.
- **Fixed 500ms command queue blocking** in `ground/router/ground_router.py`: Split `_pump_commands` onto its own thread so `ABORT`, `LAND`, `ARM`, and `DISARM` transmit immediately without waiting on `mission_inbox.get(timeout=0.5)`.
- **Non-blocking verified `PREARM` sequence** in `onboard_pi/autonomy/fsm.py`:
  - Replaced blocking `time.sleep(1.5)` + blind `takeoff()` with verified `WAIT_GPS` → `WAIT_GUIDED` (5s timeout) → `WAIT_ARM` (5s timeout + `COMMAND_ACK` rejection check) before commanding takeoff.
- **Added Autonomy & Link Failsafes**:
  - **FC Heartbeat Loss (`>3.0s`)** in `fsm.py`: Drops active flight states to `IDLE` so ArduPilot's own failsafe takes over.
  - **Low Battery (`<= 15%` from `SYS_STATUS`)** in `mav_interface.py` & `fsm.py`: Blocks prearm on ground; commands `LAND` if airborne in `HOVER` / `EXPLORE` / `NAV_LAND`.
  - **Takeoff Climb Timeout (`30s`)** & **Unexpected Disarm Guard** in `TAKEOFF` / `HOVER` / `EXPLORE` / `NAV_LAND`.
  - **Mission Bounds Validation** in `fsm.py`: Rejects missions exceeding `max_alt_m` (`120m`) or `max_wp_dist_m` (`2000m`).

### F. Live Log Status & Failsafe Alert Display
- **`ground/router/ground_router.py`**: Forwards MAVLink `STATUSTEXT` messages (`severity` + `text`) to the Web UI.
- **`ground/web_ui/src/utils/ws.js`**: Continuously records deduplicated timestamped `logs` (up to 100 entries) and detects failsafe conditions (`failsafes`).
- **`ground/web_ui/src/components/LiveLogPanel.jsx`**: Added a collapsible **Live Log Status** dock below the map on the main page.
- **Live Log Status & Failsafe Alert Display**:
  - `ground/router/ground_router.py`: Forwards MAVLink `STATUSTEXT` messages (`severity` + `text`) to the Web UI.
  - `ground/web_ui/src/utils/ws.js`, `LiveLogPanel.jsx`, `FailsafeBanner.jsx`: Live event log dock and pulsing failsafe banner.

### G. Common Launch Terminal & Unified `requirements.txt`
- **`launch.py` & `launch.bat`**:
  - Unified single-terminal launcher combining the GCS stack (`mock_vehicle.py` / `sitl_bridge.py`, `ground_router.py`, `onboard_pi/autonomy/main.py`, `ground/web_ui`) with live human detection (`Drone-human-detection-model/pi_scout_runner.py`).
  - Supports 5 modes (`sim`, `ground`, `sitl`, `pi`, `detect`) via interactive menu or CLI flags, streams color-coded tagged logs (`[vehicle]`, `[router]`, `[autonomy]`, `[web-ui]`, `[vision]`), and cleanly terminates process trees on `Ctrl+C`.
- **`requirements.txt`**:
  - Consolidated root dependency list covering `ground/router/`, `onboard_pi/`, `Drone-human-detection-model/` (ONNX Runtime + OpenCV + NumPy + PyYAML), and `simulation/`.

### H. Remote Vision / Recording Control & Mission Auto-Arm
- **Shared Protocol (`common/mission_codec.py`, `common/protocol_def.h`, `onboard_pi/autonomy/status_tx.py`)**:
  - Added `CMD_VISION_START = 8` and `CMD_VISION_STOP = 9`.
  - Extended 1 Hz `MSG_STATUS` telemetry with `v` (`1` = active/recording, `0` = standby) and `c` (confirmed survivor count).
- **Standby Pre-Warming & Local UDP IPC (`Drone-human-detection-model/pi_scout_runner.py`)**:
  - Added `--standby` (keeps camera + ONNX model loaded and warm while pausing inference and `.mp4` recording) and `--ctrl-port` (default `14560`).
  - `_start_session()` creates a fresh timestamped `output/YYYY-MM-DD_HH-MM-SS/` folder and opens `cv2.VideoWriter`; `_stop_session()` exports final JSON/CSV and releases/finalizes the `.mp4` file cleanly.
- **Autonomy FSM Integration (`onboard_pi/autonomy/fsm.py`)**:
  - Added `VisionClient` (`127.0.0.1:14560`) to handle manual `CMD_VISION_START` / `CMD_VISION_STOP` commands and automatically start detection/recording on `TAKEOFF` / `EXPLORE` and stop/finalize video on return to `IDLE`.
- **Ground Router & Web GCS UI (`ground/router/ground_router.py`, `MissionControls.jsx`, `StatusPanel.jsx`, `App.jsx`, `ws.js`)**:
  - Mapped `"vision_start"` / `"vision_stop"` WebSocket commands, added **6 · Human Detection & Recording** (**▶ Start Model & Rec** / **⏹ Stop & Save**), live `Vision / Rec` status readout, and live log entries.

---

## 4. Verification Performed

- **Web UI Production Build (`npm --prefix ground\web_ui run build`)**: Passed (`vite build`, 86 modules transformed, built in 1.51s).
- **Python Syntax Check (`python -m py_compile` on `common/mission_codec.py`, `status_tx.py`, `fsm.py`, `ground_router.py`, `pi_scout_runner.py`, `launch.py`)**: Passed (exit code 0).
- **Launcher CLI & Unified Dependencies (`python launch.py --help`, `pip install --dry-run -r requirements.txt`)**: Passed (exit code 0).
- **Full-Stack Integration Test (`python simulation/test_full_stack.py`)**: Passed end-to-end (`IDLE → PREARM → TAKEOFF → EXPLORE`).
- **Polygon Sweep Algorithm (`node` check on `sweep.js`)**: Generated 9 waypoints covering a 4138 m² test rectangle at 15m spacing with no errors.
- **Bench Arm / Disarm & Pi Status Test** (against `mock_vehicle.py` + `ground_router.py` + `autonomy/main.py`): Verified `status`, `CMD_ARM` (`armed: True`), and `CMD_DISARM` (`armed: False`).

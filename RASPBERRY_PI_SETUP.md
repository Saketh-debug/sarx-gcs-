# Raspberry Pi 5 Companion Computer Setup Guide

This guide walks through setting up the **SARX Companion Autonomy** stack on a Raspberry Pi 5 connected to a **Cube Orange+ / Pixhawk** (ArduPilot) and an **Air ESP32 (ESP-NOW)** telemetry bridge.

---

## 1. Hardware Wiring

### A. Cube Orange+ ↔ Raspberry Pi 5
Connect the Cube Orange+ **USB-C** port to any Raspberry Pi 5 USB port (recommended, uses `921600` baud over USB CDC ACM and appears under `/dev/serial/by-id/usb-ArduPilot_CubeOrangePlus_*`).

### B. Air ESP32 (ESP-NOW Bridge) ↔ Raspberry Pi 5 UART
Per `firmware/esp_now_air/esp_now_air.ino` (`115200` baud, 3.3V logic):

| Air ESP32 Pin | Raspberry Pi 5 Pin | Notes |
|---|---|---|
| **GPIO 17 (TX)** | **GPIO 15 (Pin 10, UART0 RX)** | ESP32 TX → Pi RX |
| **GPIO 16 (RX)** | **GPIO 14 (Pin 8, UART0 TX)** | ESP32 RX ← Pi TX |
| **GND** | **GND (Pin 6 or 9)** | Common ground required |
| **5V / VIN** | **5V (Pin 2 or 4)** or BEC | Clean 5V supply |

> [!WARNING]
> Both the Raspberry Pi 5 GPIO UART and ESP32 use **3.3V** logic. Never connect 5V to UART TX/RX pins.

---

## 2. ArduPilot (Cube Orange+) Parameters

Verify these parameters in Mission Planner before connecting the Pi:
- `SERIAL0_PROTOCOL = 2` (MAVLink 2 on USB)
- `BRD_SAFETY_DEFLT` / safety switch configured per your airframe
- `FS_GCS_ENABLE` / `FS_THR_ENABLE` / `BATT_FS_LOW_ACT` configured on the flight controller (the Pi never overrides ArduPilot's built-in failsafes)

---

## 3. Raspberry Pi OS Preparation

1. **Update OS & install system packages:**
   ```bash
   sudo apt update && sudo apt upgrade -y
   sudo apt install -y git python3-pip python3-venv pkg-config \
     gcc g++ meson ninja-build systemd
   ```

2. **Enable UART0 & disable serial console:**
   ```bash
   sudo raspi-config
   ```
   Navigate to **Interface Options → Serial Port**:
   - *"Would you like a login shell to be accessible over serial?"* → **No**
   - *"Would you like the serial port hardware to be enabled?"* → **Yes**

   Reboot and confirm `/dev/ttyAMA0` exists:
   ```bash
   sudo reboot
   ls -l /dev/ttyAMA0
   ```

3. **Add your user to `dialout` (serial port permissions):**
   ```bash
   sudo usermod -aG dialout $USER
   ```
   Log out and back in (or reboot) for group membership to apply.

---

## 4. Clone the Repository & Install Python Dependencies

```bash
cd ~
git clone <YOUR_REPO_URL> sarx-drone
cd ~/sarx-drone

python3 -m venv .venv
source .venv/bin/activate
pip install --upgrade pip
pip install -r onboard_pi/requirements.txt
```

---

## 5. Install and Configure `mavlink-router`

`mavlink-router` multiplexes MAVLink traffic between the Cube Orange+ (USB), the Air ESP32 (`/dev/ttyAMA0`), and the local Pi autonomy daemon (`127.0.0.1:14552`).

1. **Build and install `mavlink-routerd`:**
   ```bash
   cd ~
   git clone https://github.com/mavlink-router/mavlink-router.git
   cd mavlink-router
   git submodule update --init --recursive
   meson setup build .
   ninja -C build
   sudo ninja -C build install
   ```

2. **Find your exact Cube Orange+ device ID:**
   ```bash
   ls -l /dev/serial/by-id/usb-ArduPilot*
   ```

3. **Configure `/etc/mavlink-router/main.conf`:**
   ```bash
   sudo mkdir -p /etc/mavlink-router
   sudo cp ~/sarx-drone/onboard_pi/config/mavlink-router.conf /etc/mavlink-router/main.conf
   sudo nano /etc/mavlink-router/main.conf
   ```
   Update the `[UartEndpoint cube]` `Device = ...` line with the exact `/dev/serial/by-id/...` path from step 2.

4. **Enable and start `mavlink-router`:**
   ```bash
   sudo systemctl enable --now mavlink-router
   sudo systemctl status mavlink-router
   ```

---

## 6. Verify Hardware & Telemetry Link

Run the onboard diagnostic script to confirm the Pi sees the Cube Orange+ heartbeat, GPS, battery, and IMU:

```bash
cd ~/sarx-drone
source .venv/bin/activate
python onboard_pi/test_hardware_link.py
```

Expected output: `[PASS] MAVLink Heartbeat detected!` and live stream Hz + GPS/Battery/IMU readouts.

---

## 7. Run the Autonomy Daemon

### Manual Test Run
```bash
cd ~/sarx-drone
source .venv/bin/activate
python onboard_pi/autonomy/main.py --conn udpin:127.0.0.1:14552 --takeoff-alt 15 --accept-radius 2.5 --dwell 2.0
```

### Autostart with `systemd`
Edit `onboard_pi/config/autonomy.service` so `User=`, `WorkingDirectory=`, and `ExecStart=` match your Pi username and `.venv` Python path (e.g., `/home/pi/sarx-drone/.venv/bin/python`), then install:

```bash
sudo cp ~/sarx-drone/onboard_pi/config/autonomy.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now autonomy.service
journalctl -u autonomy -f
```

---

## 8. Ground Station Connection Check

1. Flash `firmware/esp_now_ground/esp_now_ground.ino` to the ground ESP32 and `firmware/esp_now_air/esp_now_air.ino` to the air ESP32 (optionally set each other's MAC addresses for unicast).
2. On the ground laptop, start `ground_router.py`:
   ```bash
   python ground/router/ground_router.py --link COM5 --baud 115200
   ```
3. Start the Web UI (`cd ground/web_ui && npm run dev`) and open `http://127.0.0.1:5173`.
4. Verify the top bar shows **ROUTER ONLINE**, **PI↔GCS ONLINE**, and the Cube's mode (`DISARMED`), or click **⚡ Ping Pi** in the Status panel to measure round-trip latency.

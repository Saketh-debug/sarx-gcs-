#!/usr/bin/env bash
# ==============================================================================
# NIDAR Scout Drone - Raspberry Pi Setup & Optimization Script
# Compatible with Raspberry Pi OS (64-bit Bullseye / Bookworm on Pi 4 & Pi 5)
# ==============================================================================

set -e

echo "=================================================================="
echo " Setting up Raspberry Pi Companion Computer for Scout Drone"
echo "=================================================================="

# 1. Update package lists
sudo apt update

# 2. Install essential system libraries for OpenCV, Serial & Pi CSI Camera (Picamera2)
sudo apt install -y python3-pip python3-dev python3-venv libgl1 libglib2.0-0 python3-picamera2
if apt-cache show rpicam-apps >/dev/null 2>&1; then
    sudo apt install -y rpicam-apps
elif apt-cache show libcamera-apps >/dev/null 2>&1; then
    sudo apt install -y libcamera-apps
fi

# 3. Create virtual environment with access to system site-packages (for Picamera2 / libcamera)
VENV_DIR="$HOME/drone_env"
if [ ! -d "$VENV_DIR" ]; then
    echo "[+] Creating virtual environment at $VENV_DIR..."
    python3 -m venv --system-site-packages "$VENV_DIR"
elif ! grep -q "include-system-site-packages = true" "$VENV_DIR/pyvenv.cfg" 2>/dev/null; then
    echo "[!] Existing $VENV_DIR does not include system site-packages; Picamera2 may be hidden."
    echo "    Recreate with: rm -rf $VENV_DIR && python3 -m venv --system-site-packages $VENV_DIR"
fi

# 4. Activate venv and install dependencies while keeping NumPy ABI compatible with system Picamera2
source "$VENV_DIR/bin/activate"
pip install --upgrade pip
SYS_NP_MAJOR=$(/usr/bin/python3 -c 'import numpy; print(numpy.__version__.split(".")[0])' 2>/dev/null || true)
if [ "$SYS_NP_MAJOR" = "1" ]; then
    CONSTRAINT_FILE=$(mktemp)
    echo "numpy>=1.24.0,<2.0.0" > "$CONSTRAINT_FILE"
    pip install -c "$CONSTRAINT_FILE" -r requirements_pi.txt
    rm -f "$CONSTRAINT_FILE"
else
    pip install -r requirements_pi.txt
fi

# Verify Picamera2 is importable inside the venv
if python3 -c "from picamera2 import Picamera2; print('[+] Picamera2 import OK')" 2>/dev/null; then
    :
else
    echo "[!] Warning: Picamera2 failed to import inside $VENV_DIR; runner will use rpicam-vid MJPEG fallback."
fi

# 5. Enable hardware UART for Pixhawk (/dev/serial0)
echo "[+] Configuring UART hardware serial pins..."
sudo raspi-config nonint do_serial 2  # Disable serial console, enable serial port hardware
sudo usermod -a -G dialout $USER

echo "=================================================================="
echo " Setup complete! Pixhawk serial is ready on /dev/serial0"
echo " Activate environment with: source ~/drone_env/bin/activate"
echo " Run mission with: python3 pi_scout_runner.py --source 0 --headless"
echo "=================================================================="

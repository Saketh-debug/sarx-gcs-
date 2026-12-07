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

# 2. Install essential system libraries for OpenCV & Serial
sudo apt install -y python3-pip python3-dev python3-venv libgl1 libglib2.0-0

# 3. Create virtual environment
VENV_DIR="$HOME/drone_env"
if [ ! -d "$VENV_DIR" ]; then
    echo "[+] Creating virtual environment at $VENV_DIR..."
    python3 -m venv --system-site-packages "$VENV_DIR"
fi

# 4. Activate venv and install dependencies
source "$VENV_DIR/bin/activate"
pip install --upgrade pip
pip install -r requirements_pi.txt

# 5. Enable hardware UART for Pixhawk (/dev/serial0)
echo "[+] Configuring UART hardware serial pins..."
sudo raspi-config nonint do_serial 2  # Disable serial console, enable serial port hardware
sudo usermod -a -G dialout $USER

echo "=================================================================="
echo " Setup complete! Pixhawk serial is ready on /dev/serial0"
echo " Activate environment with: source ~/drone_env/bin/activate"
echo " Run mission with: python3 pi_scout_runner.py --source 0 --headless"
echo "=================================================================="

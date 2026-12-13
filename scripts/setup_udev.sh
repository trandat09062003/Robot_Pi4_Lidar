#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(dirname "$SCRIPT_DIR")"

echo "[1/3] Them user '$USER' vao nhom dialout..."
sudo usermod -aG dialout "$USER"

echo "[2/3] Copy udev rules vao /etc/udev/rules.d/99-robot-devices.rules..."
sudo cp "$REPO_ROOT/udev/99-robot-devices.rules" /etc/udev/rules.d/99-robot-devices.rules

echo "[3/3] Reload udev rules..."
sudo udevadm control --reload-rules
sudo udevadm trigger

echo "Hoan tat! Hay rut cap USB cua LiDAR va ESP32 ra roi cam lai."
echo "Kiem tra bang lenh: ls -l /dev/ydlidar /dev/esp32"


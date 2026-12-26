#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(dirname "$SCRIPT_DIR")"

echo "[1/4] Them user '$USER' vao nhom video & dialout..."
sudo usermod -aG video,dialout "$USER"

echo "[2/4] Cap nhat udev rules (/etc/udev/rules.d/99-robot-devices.rules)..."
sudo cp "$REPO_ROOT/udev/99-robot-devices.rules" /etc/udev/rules.d/99-robot-devices.rules
sudo udevadm control --reload-rules
sudo udevadm trigger

echo "[3/4] Cau hinh uvcvideo (/etc/modprobe.d/uvcvideo-pi4.conf)..."
echo "options uvcvideo nodrop=1 timeout=10000" | sudo tee /etc/modprobe.d/uvcvideo-pi4.conf >/dev/null

CMDLINE="/boot/firmware/cmdline.txt"
if [ -f "$CMDLINE" ]; then
    echo "[4/4] Tat USB autosuspend trong $CMDLINE..."
    if ! grep -qw "usbcore.autosuspend=-1" "$CMDLINE"; then
        sudo cp "$CMDLINE" "${CMDLINE}.bak"
        sudo sed -i '1s/$/ usbcore.autosuspend=-1/' "$CMDLINE"
        echo "Da them usbcore.autosuspend=-1 (backup tai ${CMDLINE}.bak)"
    else
        echo "usbcore.autosuspend=-1 da ton tai trong $CMDLINE."
    fi
else
    echo "[4/4] Khong tim thay $CMDLINE, bo qua buoc cmdline."
fi

echo ""
echo "Hoan tat phan mem! Hay cam san camera roi tat han nguon Pi 4 trong 10 giay va bat lai."
echo "Sau khi bat lai, kiem tra bang: lsusb && ls -l /dev/video0"

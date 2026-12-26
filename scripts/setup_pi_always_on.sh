#!/usr/bin/env bash
set -euo pipefail

# ==============================================================================
# Cau hinh Raspberry Pi (Ubuntu 22.04 Desktop/Server) luon bat 24/7 khi chay
# he thong Robot_Pi4_Lidar:
#   - Khong bao gio suspend / sleep / hibernate
#   - Cho phep man hinh tu tat sau N giay (mac dinh 300s = 5 phut) nhung
#     he thong ROS 2 / Web Dashboard van chay ngam lien tuc
#   - Tat WiFi power save de khong bi rot mang / mat ket noi web dashboard
#   - Bat systemd linger de service user (omni-robot.service) luon song ngam
#
# Cach chay:
#   sudo bash scripts/setup_pi_always_on.sh
#   sudo bash scripts/setup_pi_always_on.sh --screen-off-sec 180
# ==============================================================================

if [ "$EUID" -ne 0 ]; then
    echo "Hay chay bang sudo: sudo bash $0"
    exit 1
fi

SCREEN_OFF_SEC=300
if [ "${1:-}" = "--screen-off-sec" ] && [ -n "${2:-}" ]; then
    if ! [[ "$2" =~ ^[0-9]+$ ]]; then
        echo "Gia tri --screen-off-sec phai la so nguyen >= 0"
        exit 1
    fi
    SCREEN_OFF_SEC="$2"
fi

TARGET_USER="${SUDO_USER:-kata}"
TARGET_UID="$(id -u "$TARGET_USER" 2>/dev/null || true)"

echo "=== [1/5] Khoa cac che do sleep / suspend / hibernate cua systemd ==="
systemctl mask \
    sleep.target \
    suspend.target \
    hibernate.target \
    hybrid-sleep.target \
    suspend-then-hibernate.target

echo "=== [2/5] Cau hinh logind & sleep.conf (khong tu ngu khi idle) ==="
mkdir -p /etc/systemd/logind.conf.d
cat > /etc/systemd/logind.conf.d/99-always-on.conf <<EOF
[Login]
IdleAction=ignore
HandleSuspendKey=ignore
HandleHibernateKey=ignore
HandleLidSwitch=ignore
HandleLidSwitchExternalPower=ignore
HandleLidSwitchDocked=ignore
EOF

mkdir -p /etc/systemd/sleep.conf.d
cat > /etc/systemd/sleep.conf.d/99-always-on.conf <<EOF
[Sleep]
AllowSuspend=no
AllowHibernation=no
AllowHybridSleep=no
AllowSuspendThenHibernate=no
EOF

# Khong restart systemd-logind de tranh lam dong phien desktop hien tai;
# mask targets da co hieu luc ngay, file conf.d se ap dung day du sau reboot.
systemctl daemon-reload

echo "=== [3/5] Tat WiFi power save (toan cuc & tren moi profile WiFi) ==="
mkdir -p /etc/NetworkManager/conf.d
# Dat tien to zz- de uu tien cao hon default-wifi-powersave-on.conf
cat > /etc/NetworkManager/conf.d/zz-disable-wifi-powersave.conf <<EOF
[connection]
wifi.powersave = 2
EOF

if command -v nmcli >/dev/null 2>&1; then
    while IFS= read -r conn_name; do
        [ -z "$conn_name" ] && continue
        nmcli connection modify "$conn_name" 802-11-wireless.powersave 2 || true
        echo "  - Da tat powersave cho WiFi profile: $conn_name"
    done < <(nmcli -t -f NAME,TYPE connection show | awk -F: '$2 == "802-11-wireless" {print $1}')
    nmcli general reload conf || true
fi

if command -v iw >/dev/null 2>&1; then
    for iface in $(iw dev 2>/dev/null | awk '/Interface/{print $2}'); do
        iw dev "$iface" set power_save off || true
    done
fi

echo "=== [4/5] Cau hinh GNOME & systemd linger cho user '${TARGET_USER}' ==="
if [ -n "$TARGET_UID" ]; then
    loginctl enable-linger "$TARGET_USER"
    BUS_ADDR="unix:path=/run/user/${TARGET_UID}/bus"
    if [ -S "/run/user/${TARGET_UID}/bus" ] && command -v gsettings >/dev/null 2>&1; then
        su - "$TARGET_USER" -c "DBUS_SESSION_BUS_ADDRESS='${BUS_ADDR}' gsettings set org.gnome.settings-daemon.plugins.power sleep-inactive-ac-type 'nothing'"
        su - "$TARGET_USER" -c "DBUS_SESSION_BUS_ADDRESS='${BUS_ADDR}' gsettings set org.gnome.settings-daemon.plugins.power sleep-inactive-ac-timeout 0"
        su - "$TARGET_USER" -c "DBUS_SESSION_BUS_ADDRESS='${BUS_ADDR}' gsettings set org.gnome.settings-daemon.plugins.power sleep-inactive-battery-type 'nothing'"
        su - "$TARGET_USER" -c "DBUS_SESSION_BUS_ADDRESS='${BUS_ADDR}' gsettings set org.gnome.settings-daemon.plugins.power sleep-inactive-battery-timeout 0"
        su - "$TARGET_USER" -c "DBUS_SESSION_BUS_ADDRESS='${BUS_ADDR}' gsettings set org.gnome.desktop.session idle-delay ${SCREEN_OFF_SEC}"
    else
        echo "  (Bo qua gsettings vi khong thay D-Bus session cua ${TARGET_USER}; hay chay khi da dang nhap desktop neu can)"
    fi
else
    echo "  (Khong tim thay user '${TARGET_USER}', bo qua linger & gsettings)"
fi

echo "=== [5/5] Kiem tra ket qua ==="
echo "Sleep targets:"
for t in sleep.target suspend.target hibernate.target hybrid-sleep.target suspend-then-hibernate.target; do
    echo "  $t: $(systemctl is-enabled "$t" 2>&1 || true)"
done
if [ -n "$TARGET_UID" ]; then
    echo "Linger (${TARGET_USER}): $(loginctl show-user "$TARGET_USER" -p Linger --value 2>&1 || true)"
fi
echo "WiFi NM override: /etc/NetworkManager/conf.d/zz-disable-wifi-powersave.conf"
echo "Thoi gian tu tat man hinh (van chay ngam): ${SCREEN_OFF_SEC}s (0 = khong bao gio tat man hinh)"
echo ""
echo "Hoan tat! Pi se luon bat & chay ngam 24/7, man hinh van co the tat de tiet kiem dien."
echo "Luu y: cau hinh /etc/systemd/logind.conf.d/99-always-on.conf se ap dung day du sau lan reboot tiep theo (cac muc khac da co hieu luc ngay)."

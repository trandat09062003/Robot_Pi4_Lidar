#!/usr/bin/env bash
set -euo pipefail

if [ "$EUID" -ne 0 ]; then
    echo "Hay chay bang sudo: sudo bash $0"
    exit 1
fi

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
HOST_NAME="pirobot"
WEB_PORT="8000"
PORTAL_PORT="8088"
SYNC_HOSTNAME="false"
if [ "${1:-}" = "--sync-hostname" ]; then
    SYNC_HOSTNAME="true"
fi

echo "=== [1/6] Kiem tra & cai goi can thiet (avahi, network-manager, dnsmasq-base) ==="
MISSING_PKGS=()
for pkg in avahi-daemon avahi-utils network-manager dnsmasq-base; do
    if ! dpkg -s "$pkg" >/dev/null 2>&1; then
        MISSING_PKGS+=("$pkg")
    fi
done
if [ "${#MISSING_PKGS[@]}" -gt 0 ]; then
    apt-get update
    DEBIAN_FRONTEND=noninteractive apt-get install -y "${MISSING_PKGS[@]}"
fi

echo "=== [2/6] Cau hinh Avahi mDNS (${HOST_NAME}.local & wifi.local, chi IPv4) ==="
AVAHI_CONF="/etc/avahi/avahi-daemon.conf"
if [ -f "$AVAHI_CONF" ]; then
    cp -n "$AVAHI_CONF" "${AVAHI_CONF}.bak" || true
    if grep -qE '^#?host-name=' "$AVAHI_CONF"; then
        sed -i "s/^#\?host-name=.*/host-name=${HOST_NAME}/" "$AVAHI_CONF"
    else
        sed -i "/^\[server\]/a host-name=${HOST_NAME}" "$AVAHI_CONF"
    fi
    if grep -qE '^#?use-ipv4=' "$AVAHI_CONF"; then
        sed -i 's/^#\?use-ipv4=.*/use-ipv4=yes/' "$AVAHI_CONF"
    else
        sed -i '/^\[server\]/a use-ipv4=yes' "$AVAHI_CONF"
    fi
    if grep -qE '^#?use-ipv6=' "$AVAHI_CONF"; then
        sed -i 's/^#\?use-ipv6=.*/use-ipv6=no/' "$AVAHI_CONF"
    else
        sed -i '/^\[server\]/a use-ipv6=no' "$AVAHI_CONF"
    fi
fi

mkdir -p /etc/avahi/services
cat > /etc/avahi/services/pirobot-http.service <<EOF
<?xml version="1.0" standalone='no'?>
<!DOCTYPE service-group SYSTEM "avahi-service.dtd">
<service-group>
  <name replace-wildcards="yes">${HOST_NAME} Web Dashboard</name>
  <service>
    <type>_http._tcp</type>
    <port>80</port>
  </service>
</service-group>
EOF

systemctl enable avahi-daemon
systemctl restart avahi-daemon

if [ "$SYNC_HOSTNAME" = "true" ]; then
    echo "=== [Tuy chon] Dong bo hostname he thong -> ${HOST_NAME} ==="
    OLD_HOST="$(hostname)"
    hostnamectl set-hostname "$HOST_NAME"
    if grep -qE '^127\.0\.1\.1\s' /etc/hosts; then
        sed -i "s/^127\.0\.1\.1\s.*/127.0.1.1\t${HOST_NAME}/" /etc/hosts
    else
        echo -e "127.0.1.1\t${HOST_NAME}" >> /etc/hosts
    fi
    echo "Da doi hostname tu '${OLD_HOST}' -> '${HOST_NAME}' (nen reboot de X11/VNC dong bo hoan toan)."
fi

echo "=== [3/6] Cau hinh NetworkManager + DNS wifi.local cho che do tu phat Wi-Fi ==="
mkdir -p /etc/NetworkManager/conf.d /etc/NetworkManager/dnsmasq-shared.d /etc/polkit-1/localauthority/50-local.d

# Cho phep NetworkManager quan ly Wi-Fi neu Ubuntu Server dang de unmanaged
cat > /etc/NetworkManager/conf.d/10-globally-managed-devices.conf <<EOF
[keyfile]
unmanaged-devices=none
EOF

# Khi Pi phat Hotspot (10.42.0.1), moi thiet bi truy cap wifi.local / pirobot.local deu tro ve Pi
cat > /etc/NetworkManager/dnsmasq-shared.d/pirobot-wifi.conf <<EOF
address=/wifi.local/10.42.0.1
address=/pirobot.local/10.42.0.1
EOF

# Cho phep web_dashboard_node (user thuong trong nhom sudo/netdev) dieu khien nmcli khong can hoi mat khau
cat > /etc/polkit-1/localauthority/50-local.d/50-pirobot-networkmanager.pkla <<EOF
[Allow NetworkManager control for local users]
Identity=unix-group:sudo;unix-group:netdev
Action=org.freedesktop.NetworkManager.*
ResultAny=yes
ResultInactive=yes
ResultActive=yes
EOF

systemctl enable NetworkManager
systemctl restart NetworkManager

echo "=== [4/6] Kiem tra va mo firewall (neu dang bat) ==="
if command -v ufw >/dev/null 2>&1; then
    UFW_STATUS="$(ufw status | head -n 1 || true)"
    echo "UFW: $UFW_STATUS"
    if echo "$UFW_STATUS" | grep -qiE '^Status:\s*active'; then
        ufw allow 80/tcp
        ufw allow "${WEB_PORT}/tcp"
        ufw allow "${PORTAL_PORT}/tcp"
        ufw allow 5353/udp
        ufw allow 53/udp
        ufw allow 67/udp
        echo "Da mo cong HTTP, mDNS (5353), DNS (53), DHCP (67) tren UFW."
    fi
fi

echo "=== [5/6] Cai systemd service pirobot-wifi (Auto-Hotspot + Port 80 + Portal wifi.local) ==="
# Tat service cu pirobot-port80 neu da tung cai de tranh xung dot rule iptables
if systemctl list-unit-files | grep -q '^pirobot-port80\.service'; then
    systemctl disable --now pirobot-port80.service || true
fi

chmod +x "${REPO_DIR}/scripts/pirobot_wifi_service.py"
cat > /etc/systemd/system/pirobot-wifi.service <<EOF
[Unit]
Description=PiRobot Auto-Hotspot Watchdog, Port 80 Router & Wi-Fi Config Portal (wifi.local)
After=NetworkManager.service avahi-daemon.service
Wants=NetworkManager.service avahi-daemon.service

[Service]
Type=simple
WorkingDirectory=${REPO_DIR}
Environment=PIROBOT_AP_SSID=PiRobot-Setup
Environment=PIROBOT_AP_PASS=12345678
Environment=PIROBOT_WIFI_PORTAL_PORT=${PORTAL_PORT}
Environment=PIROBOT_DASHBOARD_PORT=${WEB_PORT}
ExecStart=/usr/bin/python3 ${REPO_DIR}/scripts/pirobot_wifi_service.py
Restart=always
RestartSec=3

[Install]
WantedBy=multi-user.target
EOF

systemctl daemon-reload
systemctl enable pirobot-wifi.service
systemctl restart pirobot-wifi.service

echo "=== [6/6] Kiem tra ket qua ==="
sleep 2
LAN_IP="$(hostname -I | awk '{print $1}')"
echo "IP hien tai: ${LAN_IP:-chua co}"
echo "Service pirobot-wifi: $(systemctl is-active pirobot-wifi.service || true)"
echo "avahi-resolve pirobot.local: $(avahi-resolve -4 -n "${HOST_NAME}.local" 2>&1 || true)"
echo "avahi-resolve wifi.local:    $(avahi-resolve -4 -n "wifi.local" 2>&1 || true)"
echo "HTTP http://${HOST_NAME}.local/ -> $(curl -s -o /dev/null -w '%{http_code}' --max-time 3 "http://${HOST_NAME}.local/" || echo FAIL)"
echo "HTTP http://wifi.local/         -> $(curl -s -o /dev/null -w '%{http_code}' --max-time 3 "http://wifi.local/" || echo FAIL)"
echo ""
echo "Hoan tat!"
echo "- Khi Pi co Wi-Fi: mo http://${HOST_NAME}.local (hoac http://wifi.local/ de doi Wi-Fi)."
echo "- Khi Pi KHONG bat duoc Wi-Fi: Pi tu phat Wi-Fi 'PiRobot-Setup' (mat khau: 12345678)."
echo "  Ket noi dien thoai/laptop vao Wi-Fi nay va mo http://wifi.local de chon & dang nhap Wi-Fi!"

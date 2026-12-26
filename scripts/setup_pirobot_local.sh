#!/usr/bin/env bash
set -euo pipefail

if [ "$EUID" -ne 0 ]; then
    echo "Hay chay bang sudo: sudo bash $0"
    exit 1
fi

HOST_NAME="pirobot"
WEB_PORT="8000"
SYNC_HOSTNAME="false"
if [ "${1:-}" = "--sync-hostname" ]; then
    SYNC_HOSTNAME="true"
fi

echo "=== [1/5] Cau hinh Avahi mDNS (${HOST_NAME}.local, chi IPv4) ==="
AVAHI_CONF="/etc/avahi/avahi-daemon.conf"
if [ -f "$AVAHI_CONF" ]; then
    cp -n "$AVAHI_CONF" "${AVAHI_CONF}.bak" || true
    # Set or add host-name=pirobot under [server]
    if grep -qE '^#?host-name=' "$AVAHI_CONF"; then
        sed -i "s/^#\?host-name=.*/host-name=${HOST_NAME}/" "$AVAHI_CONF"
    else
        sed -i "/^\[server\]/a host-name=${HOST_NAME}" "$AVAHI_CONF"
    fi
    # Ensure use-ipv4=yes and use-ipv6=no so clients always connect via IPv4 to web_dashboard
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

echo "=== [2/5] Kiem tra va mo firewall (neu dang bat) ==="
if command -v ufw >/dev/null 2>&1; then
    UFW_STATUS="$(ufw status | head -n 1 || true)"
    echo "UFW: $UFW_STATUS"
    if echo "$UFW_STATUS" | grep -qiE '^Status:\s*active'; then
        ufw allow 80/tcp
        ufw allow "${WEB_PORT}/tcp"
        ufw allow 5353/udp
        echo "Da mo cong 80/tcp, ${WEB_PORT}/tcp, 5353/udp tren UFW."
    fi
fi

echo "--- iptables INPUT hien tai ---"
iptables -L INPUT -n -v || true

echo "=== [3/5] Chuyen huong cong 80 -> ${WEB_PORT} bang iptables ==="
cat > /usr/local/sbin/pirobot-port80.sh <<EOF
#!/usr/bin/env bash
set -euo pipefail
iptables -t nat -C PREROUTING -m addrtype --dst-type LOCAL -p tcp --dport 80 -j REDIRECT --to-port ${WEB_PORT} 2>/dev/null || \
    iptables -t nat -A PREROUTING -m addrtype --dst-type LOCAL -p tcp --dport 80 -j REDIRECT --to-port ${WEB_PORT}
iptables -t nat -C OUTPUT -m addrtype --dst-type LOCAL -p tcp --dport 80 -j REDIRECT --to-port ${WEB_PORT} 2>/dev/null || \
    iptables -t nat -A OUTPUT -m addrtype --dst-type LOCAL -p tcp --dport 80 -j REDIRECT --to-port ${WEB_PORT}
EOF
chmod 755 /usr/local/sbin/pirobot-port80.sh

echo "=== [4/5] Cai systemd service de tu giu sau khi reboot ==="
cat > /etc/systemd/system/pirobot-port80.service <<EOF
[Unit]
Description=Redirect HTTP port 80 to Omni Robot Web Dashboard port ${WEB_PORT}
After=network.target
Wants=network.target

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/usr/local/sbin/pirobot-port80.sh

[Install]
WantedBy=multi-user.target
EOF

systemctl daemon-reload
systemctl enable pirobot-port80.service
systemctl restart pirobot-port80.service

echo "=== [5/5] Kiem tra ket qua ==="
sleep 1
LAN_IP="$(hostname -I | awk '{print $1}')"
echo "IP LAN: ${LAN_IP}"
echo "avahi-resolve: $(avahi-resolve -4 -n "${HOST_NAME}.local" 2>&1 || true)"
echo "HTTP http://${HOST_NAME}.local/     -> $(curl -s -o /dev/null -w '%{http_code}' --max-time 3 "http://${HOST_NAME}.local/" || echo FAIL)"
echo "HTTP http://${LAN_IP}/              -> $(curl -s -o /dev/null -w '%{http_code}' --max-time 3 "http://${LAN_IP}/" || echo FAIL)"
echo "HTTP http://${HOST_NAME}.local:${WEB_PORT}/ -> $(curl -s -o /dev/null -w '%{http_code}' --max-time 3 "http://${HOST_NAME}.local:${WEB_PORT}/" || echo FAIL)"
echo "--- iptables nat rules ---"
iptables -t nat -L PREROUTING -n -v | grep -E 'Chain|80|8000' || true
iptables -t nat -L OUTPUT -n -v | grep -E 'Chain|80|8000' || true
echo ""
echo "Hoan tat! Hay mo http://${HOST_NAME}.local (hoac http://${LAN_IP}) tren thiet bi khac."

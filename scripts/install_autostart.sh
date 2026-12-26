#!/usr/bin/env bash
set -e

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
USER_NAME="$(id -un)"

chmod +x "$REPO_DIR/scripts/start_robot.sh"

# 1. User systemd service (works automatically when desktop auto-login is enabled)
mkdir -p "$HOME/.config/systemd/user"
cat > "$HOME/.config/systemd/user/omni-robot.service" <<EOF
[Unit]
Description=Omni Robot 4-Wheel ROS 2 Bringup & WebServer
After=network.target
Wants=network.target

[Service]
Type=simple
WorkingDirectory=$REPO_DIR
ExecStart=/bin/bash $REPO_DIR/scripts/start_robot.sh
Restart=always
RestartSec=3

[Install]
WantedBy=default.target
EOF

systemctl --user daemon-reload
systemctl --user enable omni-robot.service

# 2. Optional system-wide service (runs even without desktop login) if invoked with sudo
if [ "$EUID" -eq 0 ]; then
    TARGET_USER="${SUDO_USER:-$USER_NAME}"
    cat > /etc/systemd/system/omni-robot.service <<EOF
[Unit]
Description=Omni Robot 4-Wheel ROS 2 Bringup & WebServer
After=network.target
Wants=network.target

[Service]
Type=simple
User=$TARGET_USER
Group=$TARGET_USER
SupplementaryGroups=dialout video
WorkingDirectory=$REPO_DIR
ExecStart=/bin/bash $REPO_DIR/scripts/start_robot.sh
Restart=always
RestartSec=3

[Install]
WantedBy=multi-user.target
EOF
    systemctl daemon-reload
    systemctl enable omni-robot.service
    echo "System-wide omni-robot.service enabled!"
fi

echo "User omni-robot.service enabled! Start now with: systemctl --user start omni-robot.service"

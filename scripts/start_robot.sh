#!/usr/bin/env bash
set -e

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export ROS_DOMAIN_ID=30

source /opt/ros/humble/setup.bash
source "$REPO_DIR/ros2_ws/install/setup.bash"

exec ros2 launch omni_robot robot_bringup.launch.py

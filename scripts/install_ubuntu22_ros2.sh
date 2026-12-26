#!/usr/bin/env bash
set -e

# ==============================================================================
# Script cai dat tu dong moi truong ROS 2 Humble + YDLIDAR X4 + Omni Robot
# Danh cho Raspberry Pi 4 (8GB) chay Ubuntu 22.04 LTS (Server / Desktop ARM64)
# ==============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(dirname "$SCRIPT_DIR")"
WS_DIR="$REPO_ROOT/ros2_ws"

echo "=========================================="
echo " 1. Cap nhat Ubuntu & cai cong cu co ban"
echo "=========================================="
sudo apt update && sudo apt upgrade -y
sudo apt install -y \
    software-properties-common curl gnupg lsb-release \
    git cmake pkg-config swig build-essential \
    python3-pip python3-serial i2c-tools net-tools avahi-daemon avahi-utils network-manager dnsmasq-base

echo "=========================================="
echo " 2. Cai dat ROS 2 Humble (Ubuntu 22.04)"
echo "=========================================="
sudo add-apt-repository universe -y
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg

echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | \
    sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update
sudo apt install -y \
    ros-humble-ros-base \
    ros-humble-robot-state-publisher \
    ros-humble-xacro \
    ros-humble-tf2-ros \
    ros-humble-teleop-twist-keyboard \
    ros-humble-slam-toolbox \
    ros-humble-navigation2 \
    ros-humble-nav2-bringup \
    python3-colcon-common-extensions \
    python3-rosdep

# Neu ban dung Ubuntu Desktop va muon RViz2 truc tiep tren Pi:
# sudo apt install -y ros-humble-rviz2

echo "=========================================="
echo " 3. Cai thu vien Python (pyserial, paho-mqtt)"
echo "=========================================="
pip3 install --user pyserial paho-mqtt

echo "=========================================="
echo " 4. Build & Install YDLidar-SDK"
echo "=========================================="
mkdir -p "$HOME/tools"
if [ ! -d "$HOME/tools/YDLidar-SDK" ]; then
    git clone https://github.com/YDLIDAR/YDLidar-SDK.git "$HOME/tools/YDLidar-SDK"
fi
cd "$HOME/tools/YDLidar-SDK"
mkdir -p build && cd build
cmake ..
make -j4
sudo make install
sudo ldconfig

echo "=========================================="
echo " 5. Clone ydlidar_ros2_driver (nhanh humble)"
echo "=========================================="
mkdir -p "$WS_DIR/src"
if [ ! -d "$WS_DIR/src/ydlidar_ros2_driver" ]; then
    git clone -b humble https://github.com/YDLIDAR/ydlidar_ros2_driver.git "$WS_DIR/src/ydlidar_ros2_driver"
fi
if [ -f "$REPO_ROOT/scripts/ydlidar_dtr_fix.patch" ]; then
    git -C "$WS_DIR/src/ydlidar_ros2_driver" apply --check "$REPO_ROOT/scripts/ydlidar_dtr_fix.patch" 2>/dev/null && \
        git -C "$WS_DIR/src/ydlidar_ros2_driver" apply "$REPO_ROOT/scripts/ydlidar_dtr_fix.patch" || true
fi

echo "=========================================="
echo " 6. Build ROS 2 Workspace (colcon build)"
echo "=========================================="
# Dam bao tat ca file Python/launch co quyen thuc thi neu can
source /opt/ros/humble/setup.bash
cd "$WS_DIR"
colcon build --symlink-install --parallel-workers 4

echo "=========================================="
echo " 7. Cau hinh udev rules & .bashrc"
echo "=========================================="
bash "$REPO_ROOT/scripts/setup_udev.sh"

if ! grep -q "$WS_DIR/install/setup.bash" "$HOME/.bashrc"; then
    {
        echo ""
        echo "# ROS 2 Humble & Omni Robot"
        echo "source /opt/ros/humble/setup.bash"
        echo "source $WS_DIR/install/setup.bash"
        echo "export ROS_DOMAIN_ID=30"
    } >> "$HOME/.bashrc"
fi

echo "=========================================="
echo " HOAN TAT CAI DAT!"
echo " Chay lenh sau hoac mo terminal moi de su dung:"
echo "   source ~/.bashrc"
echo "   ros2 launch omni_robot robot_bringup.launch.py"
echo "=========================================="

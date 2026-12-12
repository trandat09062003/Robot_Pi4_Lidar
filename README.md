# Robot Omni 4 Bánh - Raspberry Pi 4 (8GB) + ESP32 + YDLIDAR X4 (Ubuntu 22.04 / ROS 2 Humble)

Kho mã nguồn đầy đủ (Firmware ESP32 + ROS 2 Humble Workspace + Scripts cài đặt) cho hệ thống **Robot Omni 4 bánh** sử dụng:
- **Máy tính trung tâm (High-level):** Raspberry Pi 4 Model B (8GB RAM) chạy **Ubuntu 22.04 LTS (64-bit)** và **ROS 2 Humble**.
- **Cảm biến quét Laser 360°:** **YDLIDAR X4** (mạch chuyển đổi USB-UART EAI CP2102 có 2 cổng Micro-USB `USB_DATA` và `USB_PWR`).
- **Vi điều khiển cấp thấp (Low-level):** **ESP32-WROOM-32 DevKit V1 (30 chân, USB-C)** điều khiển PID 4 động cơ DC có Encoder qua **2x cầu H L298N**, đọc **IMU MPU6050**, **Camera nhiệt AMG8833 (8x8)**, **thanh dò line 5 kênh**, và kích **Relay 5V** cho đèn còi công nghiệp 12V (**LTE-1101J**).

---

## Mục lục
1. [Cấu trúc thư mục](#1-cấu-trúc-thư-mục)
2. [Sơ đồ đấu nối phần cứng (Wiring)](#2-sơ-đồ-đấu-nối-phần-cứng-wiring)
3. [Bước 1: Đẩy code từ máy tính lên GitHub](#3-bước-1-đẩy-code-từ-máy-tính-lên-github)
4. [Bước 2: Cài đặt và nạp code cho ESP32](#4-bước-2-cài-đặt-và-nạp-code-cho-esp32)
5. [Bước 3: Chuẩn bị Ubuntu 22.04 trên Raspberry Pi 4 8GB](#5-bước-3-chuẩn-bị-ubuntu-2204-trên-raspberry-pi-4-8gb)
6. [Bước 4: Kéo code từ GitHub về Pi và cài đặt môi trường ROS 2](#6-bước-4-kéo-code-từ-github-về-pi-và-cài-đặt-môi-trường-ros-2)
7. [Bước 5: Cố định cổng USB (udev rules) cho LiDAR & ESP32](#7-bước-5-cố-định-cổng-usb-udev-rules-cho-lidar--esp32)
8. [Bước 6: Chạy thử và vận hành hệ thống](#8-bước-6-chạy-thử-và-vận-hành-hệ-thống)
9. [Lỗi thường gặp & Cách khắc phục](#9-lỗi-thường-gặp--cách-khắc-phục)

---

## 1. Cấu trúc thư mục

```text
Robot_Pi4_Lidar/
├── firmware/
│   └── esp32_omni_controller/        # Code ESP32 (PlatformIO & Arduino tương thích 2.x/3.x)
│       ├── platformio.ini
│       ├── include/
│       │   ├── config.h              # Cấu hình chân GPIO, thông số bánh xe, PID, ngưỡng nhiệt
│       │   ├── kinematics.h          # Động học thuận & nghịch Omni 4 bánh (X-config 45°)
│       │   └── sensors.h             # Driver MPU6050, AMG8833 (I2C) & Dò line 5 kênh
│       └── src/
│           └── main.cpp              # Vòng lặp PID 50Hz + Telemetry 20Hz + Watchdog an toàn
├── ros2_ws/
│   └── src/
│       └── omni_robot/               # Package ROS 2 Humble
│           ├── config/
│           │   ├── ydlidar_x4.yaml   # Cấu hình chuẩn cho YDLIDAR X4 (baud 128000)
│           │   ├── slam_toolbox.yaml # Cấu hình vẽ bản đồ 2D SLAM
│           │   └── nav2_params.yaml  # Cấu hình điều hướng tự hành Nav2 (hỗ trợ đi ngang vy)
│           ├── launch/
│           │   ├── robot_bringup.launch.py  # Khởi động Robot + ESP32 + YDLIDAR X4 + URDF
│           │   ├── slam.launch.py           # Khởi động Robot + SLAM Toolbox
│           │   └── navigation.launch.py     # Khởi động Robot + Nav2
│           ├── omni_robot/
│           │   ├── esp32_bridge_node.py     # Cầu nối Serial Pi <-> ESP32, xuất /odom, /imu, /thermal
│           │   ├── line_follower_node.py    # Thuật toán dò line 5 kênh
│           │   └── mqtt_telemetry_node.py   # Stream JSON qua MQTT cho PyQt5 / C# Winform
│           ├── urdf/omni_robot.urdf.xacro   # Mô hình khung 60x60x80cm & tọa độ TF các cảm biến
│           └── maps/                        # Thư mục lưu bản đồ sau khi SLAM
├── scripts/
│   ├── install_ubuntu22_ros2.sh      # Script cài full ROS 2 Humble + YDLidar-SDK + Build
│   └── setup_udev.sh                 # Script cài đặt udev rules (/dev/ydlidar, /dev/esp32)
└── udev/
    └── 99-robot-devices.rules        # File rules phân biệt USB LiDAR và ESP32
```

---

## 2. Sơ đồ đấu nối phần cứng (Wiring)

### A. Sơ đồ chân ESP32-WROOM-32 DevKit V1 (bản 30 chân USB-C)

> **Lưu ý quan trọng về 2x L298N:** Để đủ chân GPIO cho cả 4 động cơ, 4 encoder, I2C, dò line 5 kênh và Relay trên bản 30 chân, firmware sử dụng **chế độ PWM 2 chân/động cơ**: **GIỮ NGUYÊN 2 jumper nhựa trên `ENA` và `ENB`** của cả hai module L298N, và cấp xung PWM trực tiếp vào `IN1/IN2/IN3/IN4`.

| Thiết bị | Chân trên thiết bị | Chân ESP32 (GPIO) | Ghi chú |
| :--- | :--- | :--- | :--- |
| **L298N #1 (Trước)** | `IN1`, `IN2` (Bánh Trước-Trái `FL`) | `GPIO 32`, `GPIO 33` | Giữ jumper `ENA` nối 5V |
| | `IN3`, `IN4` (Bánh Trước-Phải `FR`) | `GPIO 25`, `GPIO 26` | Giữ jumper `ENB` nối 5V |
| **L298N #2 (Sau)** | `IN1`, `IN2` (Bánh Sau-Trái `RL`) | `GPIO 27`, `GPIO 14` | Giữ jumper `ENA` nối 5V |
| | `IN3`, `IN4` (Bánh Sau-Phải `RR`) | `GPIO 13`, `GPIO 23` | Giữ jumper `ENB` nối 5V |
| **4x Encoder (Kênh A)** | `FL_A`, `FR_A`, `RL_A`, `RR_A` | `GPIO 36 (VP)`, `GPIO 39 (VN)`, `GPIO 34`, `GPIO 35` | Cấp nguồn **3.3V** cho Hall Encoder; nếu là cực thu hở thêm trở kéo lên 10kΩ lên 3.3V |
| **MPU6050 (I2C)** | `SDA`, `SCL`, `VCC`, `GND` | `GPIO 21`, `GPIO 22`, `3V3`, `GND` | Địa chỉ `0x68` (`AD0` nối GND) |
| **Camera nhiệt AMG8833** | `SDA`, `SCL`, `VIN`, `GND` | `GPIO 21`, `GPIO 22`, `3V3`, `GND` | Địa chỉ mặc định `0x69` (dùng chung bus I2C với MPU6050) |
| **Dò line 5 kênh** | `S1`, `S2`, `S3`, `S4`, `S5` | `GPIO 19`, `GPIO 18`, `GPIO 5`, `GPIO 17`, `GPIO 16` | Cấp 3.3V hoặc 5V (nếu cảm biến xuất 5V nên qua cầu chia áp 1kΩ/2kΩ vào ESP32) |
| **Relay 5V (Đèn còi 12V)** | `IN`, `VCC`, `GND` | `GPIO 4`, `VIN (5V)`, `GND` | Tiếp điểm `COM`/`NO` của Relay đóng nguồn 12V cho đèn còi `LTE-1101J` |
| **Tránh dùng** | — | `GPIO 12`, `GPIO 1 (TX0)`, `GPIO 3 (RX0)` | `GPIO 12` ảnh hưởng boot flash; `TX0/RX0` dùng giao tiếp USB với Pi 4 |

### B. Kết nối YDLIDAR X4 & ESP32 với Raspberry Pi 4
1. **YDLIDAR X4:** Cắm dây 5 chân từ LiDAR vào mạch adapter đen `EAI` (chip CP2102). Cắm cáp Micro-USB từ cổng **`USB_DATA`** trên mạch adapter vào cổng USB 2.0/3.0 của Raspberry Pi 4.
   - *Mẹo nguồn:* Nếu khi chạy LiDAR bị dừng mô-tơ hoặc rớt kết nối do cổng USB Pi thiếu dòng khởi động, hãy cắm thêm một dây Micro-USB từ nguồn 5V (mạch hạ áp `LM2596` hoặc `XL4015`) vào cổng **`USB_PWR`** trên mạch adapter của LiDAR.
2. **ESP32:** Cắm cáp USB-C từ ESP32 vào cổng USB của Raspberry Pi 4.
3. **Nguồn điện (Cực kỳ quan trọng):**
   - Pin LiPo 3S (11.1V–12.6V) qua công tắc 20A → Terminal Block chia nguồn:
     - Nhánh 1 → **Mạch hạ áp XL4015 (5V - 5A)** → cấp vào cổng USB-C hoặc chân 5V (pin 2, 4) của **Raspberry Pi 4**.
     - Nhánh 2 → **Mạch hạ áp LM2596 (chỉnh đúng 5.0V)** → cấp chân `VIN` của ESP32, nguồn 5V Relay và cổng `USB_PWR` LiDAR (nếu cần).
     - Nhánh 3 → **12V trực tiếp** → cấp chân `+12V` của 2 module `L298N` và đèn còi `LTE-1101J` (qua Relay).
   - **Tất cả chân GND (Pin, L298N, LM2596, XL4015, ESP32, Pi 4) PHẢI nối chung với nhau!**

---

## 3. Bước 1: Đẩy code từ máy tính lên GitHub

Trên máy tính Windows của bạn (tại thư mục `c:\Users\Public\Documents\Altium\08052026\robot_pi_lidra`), mở PowerShell hoặc Terminal và chạy các lệnh sau để đẩy toàn bộ code lên repo `Robot_Pi4_Lidar`:

```powershell
cd c:\Users\Public\Documents\Altium\08052026\robot_pi_lidra

git init
git add .
git commit -m "Initial commit: ESP32 firmware and ROS 2 Humble Omni robot package"
git branch -M main
git remote add origin https://github.com/trandat09062003/Robot_Pi4_Lidar.git
git push -u origin main
```

---

## 4. Bước 2: Cài đặt và nạp code cho ESP32

Bạn có thể chọn **1 trong 2 cách** trên máy tính Windows (hoặc trực tiếp trên Ubuntu nếu dùng VS Code):

### Cách A: Dùng VS Code + PlatformIO (Khuyên dùng)
1. Tải và cài **VS Code**: https://code.visualstudio.com/
2. Mở VS Code → vào tab **Extensions** (`Ctrl+Shift+X`) → tìm **`PlatformIO IDE`** và bấm **Install** (chờ khoảng 2–5 phút để PlatformIO tải toolchain).
3. Nếu máy tính Windows chưa nhận cổng COM của ESP32 chip **CH340**, tải và cài driver CH340 tại: https://www.wch-ic.com/downloads/CH341SER_EXE.html
4. Trong VS Code: chọn **File → Open Folder...** → mở thư mục `firmware/esp32_omni_controller`.
5. Cắm ESP32 vào máy tính bằng cáp USB-C (cáp có truyền dữ liệu).
6. Nhấn nút **Upload (mũi tên `→` ở thanh xanh dưới cùng VS Code)** để biên dịch và nạp code xuống ESP32.
   - *Lưu ý:* Nếu khi nạp xuất hiện dòng `Connecting........_____.....` chạy mãi, hãy **nhấn giữ nút `BOOT`** trên mạch ESP32 khoảng 2 giây rồi thả ra.
7. Bấm biểu tượng **Serial Monitor (hình phích cắm)** ở thanh dưới cùng (tốc độ `115200`), bạn sẽ thấy các dòng `TEL,...` chạy liên tục là nạp thành công!

### Cách B: Dùng Arduino IDE 2.x
1. Tải **Arduino IDE 2.x**: https://www.arduino.cc/en/software
2. Vào **File → Preferences**, tại mục *Additional Boards Manager URLs*, dán link:
   `https://espressif.github.io/arduino-esp32/package_esp32_index.json`
3. Vào **Tools → Board → Boards Manager**, tìm `esp32` (của Espressif Systems) và bấm **Install**.
4. Tạo một Sketch mới, chép 3 file `include/config.h`, `include/kinematics.h`, `include/sensors.h` vào cùng thư mục với file `.ino`, và chép nội dung `src/main.cpp` vào file `.ino`.
5. Chọn **Board:** `DOIT ESP32 DEVKIT V1`, chọn đúng **Port COM**, bấm **Upload**.

> **Hiệu chỉnh thông số cơ khí ESP32 (`include/config.h`):**
> - Đo thực tế `WHEEL_RADIUS`, `ROBOT_LX`, `ROBOT_LY` và `ENCODER_PPR` (số xung kênh A trên 1 vòng quay của bánh xe).
> - Nếu chạy thử mà bánh xe nào quay ngược chiều, chỉ cần đổi `MOTOR_xx_DIR` từ `1` thành `-1` trong `config.h` rồi nạp lại.

---

## 5. Bước 3: Chuẩn bị Ubuntu 22.04 trên Raspberry Pi 4 8GB

1. Tải **Raspberry Pi Imager** trên máy tính: https://www.raspberrypi.com/software/
2. Chọn thiết bị: **Raspberry Pi 4**.
3. Chọn hệ điều hành (**OS**): **Other general-purpose OS → Ubuntu → Ubuntu Server 22.04.5 LTS (64-bit)** *(Khuyên dùng **Ubuntu Server** để nhẹ RAM/CPU cho SLAM & Nav2; nếu cần giao diện trực tiếp trên Pi thì chọn **Ubuntu Desktop 22.04.5 LTS 64-bit**)*.
4. Chọn thẻ nhớ microSD (tối thiểu **32GB Class 10 / A1**).
5. Bấm **Edit Settings (Cài đặt tùy chỉnh)** trước khi ghi thẻ:
   - Đặt **Hostname** (ví dụ `omni-pi`).
   - Bật **Enable SSH** (Use password authentication).
   - Đặt **Username** (ví dụ `ubuntu` hoặc `pi`) và **Password**.
   - Nhập tên **Wi-Fi (SSID)** và mật khẩu Wi-Fi (nên dùng Wi-Fi 5GHz nếu router hỗ trợ).
6. Ghi thẻ nhớ, lắp vào Pi 4, cấp nguồn **5V - 5A ổn định** (tránh dùng sạc điện thoại yếu gây sập nguồn hoặc lỗi `under-voltage`).
7. Kết nối SSH từ máy tính Windows vào Pi 4:
   ```powershell
   ssh ubuntu@omni-pi.local
   # Hoặc dùng IP của Pi, ví dụ: ssh ubuntu@192.168.1.50
   ```

---

## 6. Bước 4: Kéo code từ GitHub về Pi và cài đặt môi trường ROS 2

Sau khi đăng nhập SSH vào Raspberry Pi 4 (Ubuntu 22.04), thực hiện các lệnh sau:

### Cách 1: Chạy script cài đặt tự động (Khuyên dùng)

```bash
# 1. Cài git nếu chưa có và kéo repo về thư mục Home
sudo apt update && sudo apt install -y git
cd ~
git clone https://github.com/trandat09062003/Robot_Pi4_Lidar.git
cd ~/Robot_Pi4_Lidar

# 2. Cấp quyền thực thi và chạy script cài toàn bộ môi trường
chmod +x scripts/*.sh
./scripts/install_ubuntu22_ros2.sh
```

Script trên sẽ tự động làm đầy đủ các bước:
- Cập nhật Ubuntu 22.04 và cài các công cụ build (`cmake`, `swig`, `build-essential`, `i2c-tools`, `python3-serial`).
- Thêm kho lưu trữ chính thức của ROS 2 và cài **ROS 2 Humble** (`ros-base`, `slam-toolbox`, `navigation2`, `nav2-bringup`, `robot-state-publisher`, `xacro`, `teleop-twist-keyboard`, `colcon`).
- Cài thư viện Python `pyserial` và `paho-mqtt`.
- Tải và biên dịch **YDLidar-SDK** (`~/tools/YDLidar-SDK`).
- Tải driver **ydlidar_ros2_driver** nhánh **`humble`** vào `ros2_ws/src/`.
- Biên dịch toàn bộ workspace bằng `colcon build --symlink-install`.
- Cài đặt **udev rules** và tự động thêm `source` vào `~/.bashrc`.

Sau khi script chạy xong, nạp lại `~/.bashrc`:
```bash
source ~/.bashrc
```

### Cách 2: Cài đặt thủ công từng bước (nếu muốn tự kiểm soát)

<details>
<summary>Bấm để mở chi tiết từng lệnh cài đặt thủ công trên Ubuntu 22.04</summary>

```bash
# 1. Cài công cụ hệ thống
sudo apt update && sudo apt upgrade -y
sudo apt install -y software-properties-common curl gnupg lsb-release git cmake pkg-config swig build-essential python3-pip python3-serial

# 2. Thêm repo ROS 2 Humble
sudo add-apt-repository universe -y
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# 3. Cài ROS 2 Humble & các gói SLAM/Nav2
sudo apt update
sudo apt install -y ros-humble-ros-base ros-humble-robot-state-publisher ros-humble-xacro ros-humble-tf2-ros ros-humble-teleop-twist-keyboard ros-humble-slam-toolbox ros-humble-navigation2 ros-humble-nav2-bringup python3-colcon-common-extensions
pip3 install --user pyserial paho-mqtt

# 4. Cài YDLidar-SDK
mkdir -p ~/tools && cd ~/tools
git clone https://github.com/YDLIDAR/YDLidar-SDK.git
cd YDLidar-SDK && mkdir build && cd build
cmake .. && make -j4 && sudo make install && sudo ldconfig

# 5. Kéo repo của bạn và driver YDLIDAR nhánh humble
cd ~
git clone https://github.com/trandat09062003/Robot_Pi4_Lidar.git
cd ~/Robot_Pi4_Lidar/ros2_ws/src
git clone -b humble https://github.com/YDLIDAR/ydlidar_ros2_driver.git

# 6. Build workspace
cd ~/Robot_Pi4_Lidar/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install

# 7. Thêm vào ~/.bashrc
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
echo "source ~/Robot_Pi4_Lidar/ros2_ws/install/setup.bash" >> ~/.bashrc
echo "export ROS_DOMAIN_ID=30" >> ~/.bashrc
source ~/.bashrc
```

</details>

---

## 7. Bước 5: Cố định cổng USB (udev rules) cho LiDAR & ESP32

Nếu không cố định tên cổng, mỗi lần bật Pi 4 thứ tự `/dev/ttyUSB0` và `/dev/ttyUSB1` có thể bị tráo đổi cho nhau.

1. Nếu bạn đã chạy `install_ubuntu22_ros2.sh`, rule đã được cài. Hoặc chạy lại:
   ```bash
   cd ~/Robot_Pi4_Lidar
   ./scripts/setup_udev.sh
   ```
2. Rút cả cáp USB của YDLIDAR X4 và ESP32 ra rồi cắm lại.
3. Kiểm tra bằng lệnh:
   ```bash
   ls -l /dev/ydlidar /dev/esp32
   ```
   Nếu thấy cả `/dev/ydlidar -> ttyUSBx` và `/dev/esp32 -> ttyUSBy` là thành công!

> **Trường hợp đặc biệt:** Nếu ESP32 của bạn không phải chip CH340 (`1a86:7523`) mà cũng dùng chip CP2102 (`10c4:ea60`) giống YDLIDAR X4, hãy chạy `lsusb` để kiểm tra. Nếu cả hai cùng là `10c4:ea60`, hãy mở file `/etc/udev/rules.d/99-robot-devices.rules`, comment 2 dòng đầu và gán theo vị trí cổng USB vật lý (`KERNELS=="1-1.x"`) như hướng dẫn trong file.

---

## 8. Bước 6: Chạy thử và vận hành hệ thống

### 8.1. Khởi động cơ bản (ESP32 + YDLIDAR X4 + URDF)
```bash
ros2 launch omni_robot robot_bringup.launch.py
```
*(Nếu muốn test riêng ESP32 mà chưa cắm LiDAR, thêm tham số: `enable_lidar:=false`)*

Mở một cửa sổ SSH thứ 2 trên Pi để kiểm tra các topic đang hoạt động:
```bash
ros2 topic list
```
Bạn sẽ thấy các topic chính:
- `/scan`: Dữ liệu quét 360° từ **YDLIDAR X4**
- `/odom`: Tọa độ Odometry tính từ Encoder 4 bánh
- `/imu/data_raw`: Gia tốc & vận tốc góc từ **MPU6050**
- `/line_sensor`: Giá trị bit 5 mắt dò line (`0..31`)
- `/thermal/max_temp`, `/thermal/raw`, `/thermal/image`: Dữ liệu nhiệt từ **AMG8833**
- `/cmd_vel`: Lệnh điều khiển vận tốc (`vx, vy, wz`)
- `/alarm_cmd`: Bật/tắt đèn còi 12V (`true` / `false`)

Kiểm tra nhanh dữ liệu LiDAR và nhiệt độ:
```bash
ros2 topic hz /scan
ros2 topic echo /thermal/max_temp
```

### 8.2. Điều khiển Robot Omni di chuyển mọi hướng (Teleop)
Trên cửa sổ SSH khác:
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
- `i` / `,`: Tiến / Lùi (`+vx` / `-vx`)
- `j` / `l`: Xoay Trái / Phải (`+wz` / `-wz`)
- **Giữ phím `Shift` + `J` / `L`** (tức `J` / `L` hoa): **Trượt ngang Trái / Phải** (`+vy` / `-vy`) — đặc trưng của bánh Omni!
- `k`: Dừng khẩn cấp.

### 8.3. Test bật/tắt đèn còi cảnh báo 12V (Relay) & Dò line
- **Bật đèn còi cảnh báo thủ công:**
  ```bash
  ros2 topic pub --once /alarm_cmd std_msgs/msg/Bool "{data: true}"
  ```
- **Tắt đèn còi:**
  ```bash
  ros2 topic pub --once /alarm_cmd std_msgs/msg/Bool "{data: false}"
  ```
  *(Lưu ý: Firmware mặc định tự động bật còi nếu AMG8833 đo được điểm nhiệt `>= 45.0°C`; có thể tắt/chỉnh trong `config.h`)*

- **Chạy chế độ dò line:**
  ```bash
  ros2 launch omni_robot robot_bringup.launch.py enable_line_follower:=true
  # Ở terminal khác bật dò line:
  ros2 topic pub --once /line_follow_enable std_msgs/msg/Bool "{data: true}"
  ```

### 8.4. Chạy vẽ bản đồ 2D (SLAM Toolbox) & Xem trên RViz2
1. Trên **Raspberry Pi 4**, chạy:
   ```bash
   ros2 launch omni_robot slam.launch.py
   ```
2. Để xem bản đồ trực quan mượt mà (không làm nặng Pi), mở **RViz2 trên Laptop/PC** chạy Ubuntu 22.04 + ROS 2 Humble nối cùng mạng Wi-Fi với Pi (đặt cùng `export ROS_DOMAIN_ID=30`):
   ```bash
   export ROS_DOMAIN_ID=30
   rviz2
   ```
   Trong RViz2:
   - Đặt **Fixed Frame** = `map`.
   - Bấm **Add → By topic** để thêm `/map` (`Map`), `/scan` (`LaserScan`), `/thermal/image` (`Image`), và thêm `TF` / `RobotModel`.
   - **Mẹo quan trọng với YDLIDAR X4:** Trong mục `LaserScan` của RViz2, mở rộng phần **Topic → Reliability Policy** và chuyển từ *Reliable* sang **`Best Effort`** nếu không thấy tia laser hiện lên.
3. Lái robot đi chậm một vòng quanh phòng bằng `teleop_twist_keyboard` để quét bản đồ.
4. **Lưu bản đồ sau khi quét xong:**
   ```bash
   ros2 run nav2_map_server map_saver_cli -f ~/Robot_Pi4_Lidar/ros2_ws/src/omni_robot/maps/my_map
   ```

### 8.5. Chạy tự hành tránh vật cản (Nav2)
Sau khi đã lưu `my_map.yaml` và `my_map.pgm`:
```bash
ros2 launch omni_robot navigation.launch.py map:=$HOME/Robot_Pi4_Lidar/ros2_ws/src/omni_robot/maps/my_map.yaml
```
Trên RViz2 (Laptop/PC), dùng **2D Pose Estimate** để định vị vị trí ban đầu của robot trên bản đồ, sau đó dùng **Nav2 Goal** để chọn điểm đến — robot Omni sẽ tự lập đường đi và di chuyển (bao gồm cả đi ngang `vy`).

### 8.6. Stream dữ liệu qua MQTT lên giao diện PC (PyQt5 / C# Winform)
1. Cài MQTT Broker (Mosquitto) trên Pi 4:
   ```bash
   sudo apt install -y mosquitto mosquitto-clients
   sudo systemctl enable --now mosquitto
   ```
   *(Để máy tính khác kết nối vào Mosquitto của Pi, mở `/etc/mosquitto/mosquitto.conf` thêm `listener 1883` và `allow_anonymous true`, rồi `sudo systemctl restart mosquitto`)*
2. Chạy robot kèm MQTT node:
   ```bash
   ros2 launch omni_robot robot_bringup.launch.py enable_mqtt:=true
   ```
   - Dữ liệu JSON được gửi liên tục lên topic MQTT `omni_robot/telemetry`:
     `{"x": 0.12, "y": -0.05, "vx": 0.2, "vy": 0.0, "wz": 0.0, "max_temp": 31.5, "line_mask": 4, "alarm": false}`
   - Giao diện PC có thể gửi lệnh điều khiển xuống `omni_robot/cmd_vel` (`{"vx": 0.2, "vy": 0.0, "wz": 0.0}`) hoặc `omni_robot/alarm_cmd` (`{"on": true}`).

---

## 9. Lỗi thường gặp & Cách khắc phục

| Hiện tượng | Nguyên nhân phổ biến | Cách xử lý |
| :--- | :--- | :--- |
| **YDLIDAR X4 không quay hoặc báo lỗi timeout** | Cổng USB của Pi 4 không đủ dòng khởi động mô-tơ | Cắm thêm nguồn 5V ngoài vào cổng **`USB_PWR`** trên mạch chuyển đổi đen EAI; kiểm tra lại `/dev/ydlidar` và `baudrate: 128000` |
| **RViz2 không hiện tia `/scan`** | Lỗi không khớp QoS hoặc chưa chọn `laser_frame` | Đổi `Reliability Policy` của LaserScan trong RViz2 thành **`Best Effort`**; kiểm tra `ros2 topic hz /scan` |
| **Pi báo `Permission denied: /dev/ttyUSB0`** | Chưa phân quyền dialout / udev | Chạy `./scripts/setup_udev.sh`, sau đó **đăng xuất SSH và đăng nhập lại** (hoặc `sudo reboot`) |
| **Robot đi sai hướng (tiến thành xoay hoặc đi ngang)** | Lắp ngược cực dây 1 trong 4 động cơ | Đổi giá trị `MOTOR_FL_DIR` / `FR` / `RL` / `RR` từ `1` thành `-1` trong `firmware/esp32_omni_controller/include/config.h` và nạp lại ESP32 |
| **Lỗi `bash: ... \r: command not found` khi chạy `.sh`** | File script bị định dạng xuống dòng Windows (CRLF) | Chạy `sed -i 's/\r$//' scripts/*.sh` trước khi chạy |
| **Cập nhật code mới từ GitHub về Pi** | — | Chạy `cd ~/Robot_Pi4_Lidar && git pull && cd ros2_ws && colcon build --symlink-install` |


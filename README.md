# Robot Tự Hành Tuần Tra & Giám Sát An Ninh (Raspberry Pi 4 + ESP32 + YDLIDAR X4 + Camera AI)

Hệ thống robot di động 2 bánh vi sai (kèm 2 bánh tự lựa cân bằng) tích hợp **ROS 2 Humble** trên Raspberry Pi 4, bộ điều khiển vòng kín **ESP32-WROOM-32** chạy ở 50 Hz, quét **YDLIDAR X4 360°**, dò line 5 kênh, cảm biến nhiệt **AMG8833**, IMU **MPU6050**, Camera AI **YOLOv4-tiny** phát hiện người và giao diện điều khiển Web trực quan (`http://pirobot.local` / `http://wifi.local`).

![Sơ đồ kiến trúc và chức năng toàn hệ thống](docs/diagrams/01_kien_truc_he_thong.png)

> Tài liệu phân tích chi tiết thuật toán từng chế độ và công thức điều khiển xem tại: **[docs/THUAT_TOAN.md](docs/THUAT_TOAN.md)**

---

## Mục lục

1. [Tổng quan chức năng & Thành phần hệ thống](#1-tổng-quan-chức-năng--thành-phần-hệ-thống)
2. [Cấu trúc thư mục dự án](#2-cấu-trúc-thư-mục-dự-án)
3. [Phần 1 — Sơ đồ đấu nối phần cứng từng chân](#3-phần-1--sơ-đồ-đấu-nối-phần-cứng-từng-chân)
4. [Phần 2 — Biên dịch & Nạp Firmware ESP32](#4-phần-2--biên-dịch--nạp-firmware-esp32)
5. [Phần 3 — Cài đặt Raspberry Pi 4, ROS 2 Humble & YDLIDAR-SDK](#5-phần-3--cài-đặt-raspberry-pi-4-ros-2-humble--ydlidar-sdk)
6. [Phần 4 — Cấu hình `pirobot.local`, Tự phát Wi-Fi `wifi.local`, Autostart & Chạy 24/7](#6-phần-4--cấu-hình-pirobotlocal-tự-phát-wi-fi-wifilocal-autostart--chạy-247)
7. [Phần 5 — Hướng dẫn vận hành từng chế độ chạy trên Web Dashboard](#7-phần-5--hướng-dẫn-vận-hành-từng-chế-độ-chạy-trên-web-dashboard)
8. [Phần 6 — Sử dụng ROS 2 CLI, RViz2, Nav2 & MQTT PC GUI](#8-phần-6--sử-dụng-ros-2-cli-rviz2-nav2--mqtt-pc-gui)
9. [Phần 7 — Kiểm tra thực tế & Xử lý sự cố thường gặp](#9-phần-7--kiểm-tra-thực-tế--xử-lý-sự-cố-thường-gặp)

---

## 1. Tổng quan chức năng & Thành phần hệ thống

### Phân chia nhiệm vụ theo module phần cứng
- **Raspberry Pi 4 (Ubuntu 22.04 + ROS 2 Humble):** Đóng vai trò bộ não cấp cao — đọc YDLIDAR X4, dựng bản đồ 2D (SLAM Toolbox), tính toán né vật cản và dẫn đường theo tọa độ Waypoint, chạy AI YOLOv4-tiny nhận diện người từ Camera, phục vụ Web Dashboard (`:8000`) và tự quản lý Wi-Fi Hotspot (`:8088`).
- **ESP32-WROOM-32 DevKit V1 (30 chân):** Bộ điều khiển thời gian thực cấp thấp — đọc 2 Encoder vuông pha (660 xung/vòng), đọc MPU6050 & AMG8833 (I2C), đọc 5 mắt dò line (ADC1), chạy vòng lặp PID vận tốc 50 Hz + Feedforward + xung kích khởi động, tích phân Odometry cung tròn RK2+ và điều khiển cầu H L298N + Đèn/Còi cảnh báo.
- **Kênh truyền thông Pi 4 ↔ ESP32 (`esp32_bridge_node`):** Ở chế độ `auto`, Pi ưu tiên giao tiếp qua cáp USB (`/dev/esp32`, 115200 bps). Nếu rút cáp hoặc mất gói USB quá 1.5s, node tự chuyển sang Wi-Fi UDP cổng `8888` (`robotlidar.local`).

### Vai trò các module phần mềm chính

| Thành phần | Vị trí | Chức năng & Tác dụng |
| :--- | :--- | :--- |
| Firmware ESP32 (PlatformIO / Arduino) | [firmware/esp32_omni_controller/](firmware/esp32_omni_controller/) & [firmware/esp32_omni_arduino/](firmware/esp32_omni_arduino/) | Điều khiển động cơ 50 Hz, bảo vệ đối xứng khi lỗi encoder, đọc cảm biến, tích phân Odometry RK2+, lưu cấu hình vào NVS Flash, WebServer nội bộ tại `http://robotlidar.local`. |
| Cầu nối ESP32 (`esp32_bridge`) | [esp32_bridge_node.py](ros2_ws/src/omni_robot/omni_robot/esp32_bridge_node.py) | Chuyển `/cmd_vel` → `CMD,vx,vy,wz`, `/alarm_cmd` → `RLY,1/0`; nhận `TEL`/`THM` từ ESP32 để publish `/odom`, `/imu/data_raw`, `/line_sensor`, `/thermal/*`, TF `odom → base_footprint`. |
| Thuật toán né vật cản | [avoidance.py](ros2_ws/src/omni_robot/omni_robot/avoidance.py) | Lọc nhiễu đơn tia LiDAR, phân vùng hành lang thân xe, lùi lấy góc khi kẹt sát, chốt hướng thoát chống lắc đầu và kích xung quay `TurnKickHelper`. |
| Dò line 5 kênh (`line_follower`) | [line_follower_node.py](ros2_ws/src/omni_robot/omni_robot/line_follower_node.py) | Điều khiển PD bám vạch có lọc đạo hàm, giảm tốc mượt khi vào cua và cứu mất vạch 3 giai đoạn. |
| SLAM & Tuần tra bản đồ | [map_patrol.py](ros2_ws/src/omni_robot/omni_robot/map_patrol.py) | Khởi chạy/dừng `slam_toolbox`, xuất bản đồ 2D ra ảnh PNG, lưu/tải file `.pgm + .yaml`, quản lý lộ trình Waypoint và phối hợp với `avoidance.py`. |
| Camera AI phát hiện người | [vision_detector.py](ros2_ws/src/omni_robot/omni_robot/vision_detector.py) | Hot-plug Camera CSI/USB (`/dev/video0`), suy luận YOLOv4-tiny (fallback OpenCV HOG), lưu tối đa 30 ảnh cảnh báo kèm tọa độ robot và tự kích còi. |
| Web Dashboard Server | [web_dashboard_node.py](ros2_ws/src/omni_robot/omni_robot/web_dashboard_node.py) & [dashboard.html](ros2_ws/src/omni_robot/web/dashboard.html) | Giao diện điều khiển tập trung trên trình duyệt, stream MJPEG, radar LiDAR, bản đồ SLAM, cấu hình Wi-Fi (`/wifi`) và nút cưỡng chế tắt còi (`/api/alarm/silence`). |
| Quản lý Wi-Fi & Auto-Hotspot | [wifi_manager.py](ros2_ws/src/omni_robot/omni_robot/wifi_manager.py) & [pirobot_wifi_service.py](scripts/pirobot_wifi_service.py) | Tự phát `PiRobot-Setup` khi Pi mất mạng, định tuyến cổng `80` sang Dashboard (`:8000`) hoặc trang `wifi.html` (`:8088`), đồng bộ `wifi.local`. |
| MQTT Telemetry (`mqtt_telemetry`) | [mqtt_telemetry_node.py](ros2_ws/src/omni_robot/omni_robot/mqtt_telemetry_node.py) | Stream JSON ra MQTT topic `omni_robot/telemetry` phục vụ app PC (PyQt5 / C# Winform). |

---

## 2. Cấu trúc thư mục dự án

```text
Robot_Pi4_Lidar/
├── README.md                                  # Tài liệu hướng dẫn chi tiết toàn bộ hệ thống
├── docs/
│   ├── THUAT_TOAN.md                          # Phân tích chi tiết công thức, module và thuật toán
│   └── diagrams/                              # Ảnh sơ đồ thuật toán & script sinh ảnh (PNG)
│       ├── generate_diagrams.py
│       ├── 01_kien_truc_he_thong.png
│       ├── 02_dieu_khien_dong_co_pid_odom.png
│       ├── 03_che_do_thu_cong_va_giam_sat.png
│       ├── 04_che_do_do_line_pd.png
│       ├── 05_che_do_tu_hanh_lidar.png
│       └── 06_che_do_tuan_tra_slam_va_ai_wifi.png
├── firmware/
│   ├── esp32_omni_controller/                 # Project PlatformIO (khuyên dùng)
│   │   ├── platformio.ini
│   │   ├── include/{config.h,kinematics.h,sensors.h}
│   │   └── src/main.cpp
│   └── esp32_omni_arduino/                    # Bản tương đương cho Arduino IDE (.ino)
├── ros2_ws/src/omni_robot/
│   ├── config/                                # Tham số ydlidar_x4.yaml, slam_toolbox.yaml, nav2_params.yaml
│   ├── launch/                                # robot_bringup.launch.py, slam.launch.py, navigation.launch.py
│   ├── models/                                # yolov4-tiny.cfg & yolov4-tiny.weights
│   ├── omni_robot/                            # Các node Python ROS 2 & module điều hướng/AI/Wi-Fi
│   ├── urdf/omni_robot.urdf.xacro             # Khung xe & hệ trục tọa độ TF các cảm biến
│   └── web/{dashboard.html,wifi.html}         # Giao diện Web Dashboard & trang Wi-Fi Portal
├── scripts/                                   # Script cài đặt ROS 2, udev, wifi.local, camera, always-on
└── udev/99-robot-devices.rules                # Quy tắc gán cố định /dev/ydlidar và /dev/esp32
```

---

## 3. Phần 1 — Sơ đồ đấu nối phần cứng từng chân

> **Thông số cơ khí mặc định trong [config.h](firmware/esp32_omni_controller/include/config.h):** đường kính bánh chủ động `WHEEL_DIAMETER = 0.065 m`, khoảng cách tâm 2 bánh `WHEEL_BASE = 0.180 m`, độ phân giải encoder 2x `TICKS_PER_REV = 660.0` xung/vòng. Nếu xe thực tế dùng bánh hoặc khung khác, cần đo lại và sửa đúng hai thông số này trước khi nạp ESP32.

### 3.1. Bảng nối chân ESP32-WROOM-32 DevKit V1 (30 chân)

| Thiết bị | Chân thiết bị | Chân ESP32 (GPIO) | Ghi chú kỹ thuật |
| :--- | :--- | :--- | :--- |
| **L298N — Bánh Trái** | `ENA` | `GPIO 25` | Bỏ jumper `ENA` để cấp xung PWM 2 kHz từ ESP32 |
| | `IN1`, `IN2` | `GPIO 26`, `GPIO 27` | Đảo chiều mềm trên Web ESP32 nếu quay ngược |
| **L298N — Bánh Phải** | `ENB` | `GPIO 14` | Bỏ jumper `ENB` để cấp xung PWM 2 kHz từ ESP32 |
| | `IN3`, `IN4` | `GPIO 13`, `GPIO 2` | `GPIO 2` là chân strapping; không gắn tải kéo lên nguồn ngoài khi nạp code |
| **Encoder Bánh Trái** | Kênh `A`, Kênh `B` | `GPIO 32`, `GPIO 18` | Cấp nguồn `3.3V` cho cảm biến Hall; ngắt `CHANGE` trên kênh A |
| **Encoder Bánh Phải** | Kênh `A`, Kênh `B` | `GPIO 19`, `GPIO 23` | Dùng `INPUT_PULLUP` nội bộ; nếu encoder cực thu hở nên thêm trở kéo `10kΩ` lên `3.3V` |
| **MPU6050 (IMU)** | `SDA`, `SCL` | `GPIO 21`, `GPIO 22` | Địa chỉ `0x68` (`AD0` nối GND), nguồn `3.3V` |
| **AMG8833 (Nhiệt 8×8)** | `SDA`, `SCL` | `GPIO 21`, `GPIO 22` | Tùy chọn; địa chỉ `0x69`, dùng chung bus I2C với MPU6050 |
| **Dò Line 5 kênh** | `S1..S5` (Trái → Phải) | `GPIO 36, 39, 34, 35, 33` | Dùng hoàn toàn các chân ADC1 để không xung đột khi bật Wi-Fi |
| **Đèn cảnh báo** | Tín hiệu điều khiển | `GPIO 4` | Xuất mức `HIGH` khi có cảnh báo |
| **Còi cảnh báo** | Tín hiệu kích còi | `GPIO 5` | Mặc định `BUZZER_ACTIVE_LOW = false` (`HIGH` = kêu, `LOW` = tắt); nếu dùng module kích mức thấp, đổi thành `true` trong `config.h` |
| **UART2 dự phòng Pi 4** | `RX2`, `TX2` | `GPIO 16`, `GPIO 17` | Chỉ dùng nếu đấu dây UART trực tiếp thay cho cáp USB |

### 3.2. Kết nối YDLIDAR X4, Camera & ESP32 với Raspberry Pi 4

1. **YDLIDAR X4:** Cắm cáp 5 chân từ LiDAR vào bo adapter `EAI` (chip `CP2102`). Nối cổng **`USB_DATA`** trên bo adapter vào cổng USB của Raspberry Pi 4. Nếu mô-tơ LiDAR quay chập chờn hoặc rớt cổng khi khởi động do sụt áp USB, cấp thêm nguồn 5V từ mạch hạ áp ngoài vào cổng **`USB_PWR`** trên adapter.
2. **ESP32:** Nối cáp USB-C / Micro-USB từ ESP32 vào cổng USB còn lại của Pi 4 (khi đó Pi nhận thiết bị là `/dev/esp32`, đồng thời nuôi nguồn và truyền Telemetry 20 Hz ổn định).
3. **Camera:** Dùng Webcam USB cắm vào cổng USB 2.0/3.0 của Pi 4 hoặc Camera CSI cắm đúng chiều cáp vào khe CSI (Camera CSI cần bật trong `raspi-config`/firmware và reboot Pi sau khi cắm).

### 3.3. Sơ đồ cấp nguồn chuẩn (Tránh sụt áp & Reset Pi/ESP32)

- **Pin LiPo 3S (11.1V – 12.6V)** → Công tắc tổng `20A` → Cầu đấu chia làm 3 nhánh song song:
  1. **Nhánh 1 → Mạch hạ áp `XL4015` (chỉnh đúng `5.1V / 5A`)** → Cấp nguồn cho **Raspberry Pi 4**.
  2. **Nhánh 2 → Mạch hạ áp `LM2596` (chỉnh đúng `5.0V`)** → Cấp chân `VIN` của ESP32, nguồn cảm biến 5V (nếu có) và cổng `USB_PWR` của LiDAR.
  3. **Nhánh 3 → `12V` trực tiếp** → Cấp cực `+12V` của module **L298N** và nguồn còi 12V (nếu qua transistor/relay).
- **Quy tắc bắt buộc:** Toàn bộ chân **`GND` (Pin, L298N, XL4015, LM2596, ESP32, Pi 4)** phải nối chung về một điểm mass duy nhất.

---

## 4. Phần 2 — Biên dịch & Nạp Firmware ESP32

### 4.1. Kiểm tra cấu hình trước khi nạp

Mở [firmware/esp32_omni_controller/include/config.h](firmware/esp32_omni_controller/include/config.h) và kiểm tra:
- **Thông số Wi-Fi ESP32:** `WIFI_SSID` / `WIFI_PASS` và `WIFI_SSID_2` / `WIFI_PASS_2` (khi không bắt được Wi-Fi, ESP32 phát AP tên `Robot_ESP32_Test`, mật khẩu `12345678`).
- **Thông số cơ khí:** `WHEEL_DIAMETER`, `WHEEL_BASE`, `TICKS_PER_REV`.
- **Mức kích còi:** `BUZZER_ACTIVE_LOW` (`false` cho còi/mạch kích `HIGH`, `true` cho module kích `LOW`).

### 4.2. Cách 1 — Dùng PlatformIO (Khuyên dùng)

```bash
# Kiểm tra cổng COM (Windows) hoặc /dev/ttyUSB* (Linux)
pio device list

# Biên dịch và nạp vào ESP32 (thay COM15 bằng cổng thực tế)
pio run -d firmware/esp32_omni_controller -t upload --upload-port COM15
```

Khi nạp xong, ESP32 sẽ phát **1 tiếng còi ngắn `150 ms`** báo khởi động hoàn tất.

### 4.3. Cách 2 — Dùng Arduino IDE

1. Cài gói board **ESP32 by Espressif Systems** trong *Boards Manager*.
2. Mở file [esp32_omni_arduino.ino](firmware/esp32_omni_arduino/esp32_omni_arduino.ino), chọn board **DOIT ESP32 DEVKIT V1**, Upload Speed `460800` (hoặc `115200` nếu cáp dài).
3. Nhấn **Upload** (giữ nút `BOOT` trên ESP32 nếu mạch tự reset không vào chế độ nạp).

### 4.4. Kiểm tra phần cứng & Hiệu chuẩn ban đầu trên Web ESP32

Sau khi nạp, mở trình duyệt vào `http://robotlidar.local` (hoặc `http://192.168.4.1` khi bắt Wi-Fi `Robot_ESP32_Test`):
1. Bấm **Test Bánh Trái (Tiến)** và **Test Bánh Phải (Tiến)** — mỗi bánh chạy riêng 1 giây. Nếu bánh nào quay lùi, bấm nút **Đảo chiều Motor** tương ứng (tự lưu vào Flash NVS).
2. Quan sát vận tốc Encoder khi bánh quay tiến: nếu giá trị âm, bấm **Đảo chiều Encoder** tương ứng.
3. Nếu gắn thanh dò line 5 kênh: đặt cả 5 mắt lên nền trắng/sàn → bấm **Lấy mẫu Nền**; đặt từng mắt (hoặc cả thanh) đè lên vạch đen → bấm **Lấy mẫu Line** rồi lưu.

---

## 5. Phần 3 — Cài đặt Raspberry Pi 4, ROS 2 Humble & YDLIDAR-SDK

Thực hiện trên **Raspberry Pi 4 chạy Ubuntu 22.04 (ARM64)**:

### 5.1. Clone mã nguồn & Chạy script cài đặt tự động

```bash
cd ~
git clone https://github.com/trandat09062003/Robot_Pi4_Lidar.git
cd ~/Robot_Pi4_Lidar

# Cài ROS 2 Humble, SLAM Toolbox, Nav2, YDLidar-SDK (có vá lỗi DTR CP2102) và build ros2_ws
bash scripts/install_ubuntu22_ros2.sh
```

Script `install_ubuntu22_ros2.sh` tự động thực hiện các bước:
1. Cài các gói hệ thống (`avahi-daemon`, `avahi-utils`, `network-manager`, `dnsmasq-base`, `python3-serial`, `i2c-tools`, ...).
2. Thêm kho ROS 2 Humble và cài `ros-humble-ros-base`, `slam-toolbox`, `navigation2`, `xacro`, `robot-state-publisher`, `colcon`.
3. Cài thư viện Python (`pyserial`, `paho-mqtt`).
4. Tải & biên dịch `YDLidar-SDK`, áp dụng bản vá [ydlidar_dtr_fix.patch](scripts/ydlidar_dtr_fix.patch) cho `ydlidar_ros2_driver` (khắc phục lỗi treo chân DTR khiến YDLIDAR X4 không quay trên một số bo CP2102).
5. Build workspace `~/Robot_Pi4_Lidar/ros2_ws` bằng `colcon build --symlink-install` và cài đặt udev rules.

### 5.2. Cài đặt Camera AI (OpenCV) & Fix ổn định USB Camera trên Pi 4

```bash
# Cài OpenCV nếu chưa có
sudo apt install -y python3-opencv python3-numpy

# Cấp quyền video/dialout, tăng timeout uvcvideo và tắt USB autosuspend
bash ~/Robot_Pi4_Lidar/scripts/fix_usb_camera_pi4.sh
```

Sau khi chạy `fix_usb_camera_pi4.sh`, tắt hẳn nguồn Pi trong 10 giây rồi bật lại và kiểm tra:

```bash
ls -l /dev/esp32 /dev/ydlidar /dev/video0
```

> Lưu ý: Không nên cắm nhầm hai thiết bị cùng chip CH340 hoặc cùng chip CP2102; file [99-robot-devices.rules](udev/99-robot-devices.rules) phân biệt theo VID:PID (`10c4:ea60` → `/dev/ydlidar`, `1a86:7523` → `/dev/esp32`).

### 5.3. Cập nhật mã nguồn khi có phiên bản mới trên GitHub

```bash
cd ~/Robot_Pi4_Lidar
git pull origin main
cd ~/Robot_Pi4_Lidar/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

---

## 6. Phần 4 — Cấu hình `pirobot.local`, Tự phát Wi-Fi `wifi.local`, Autostart & Chạy 24/7

### 6.1. Cài đặt tên miền nội bộ & Tự phát Wi-Fi khi mất mạng

Chạy một lần trên Raspberry Pi 4:

```bash
cd ~/Robot_Pi4_Lidar
sudo bash scripts/setup_pirobot_local.sh
```

*(Thêm `--sync-hostname` nếu muốn đổi luôn hostname hệ điều hành của Pi thành `pirobot`.)*

Sau khi chạy script này, hệ thống hoạt động hoàn toàn tự động:
- **Khi Pi bắt được Wi-Fi nhà/văn phòng:**
  - Mở **`http://pirobot.local`** trên điện thoại/laptop cùng mạng để vào **Robot Dashboard** (không cần nhớ địa chỉ IP).
  - Mở **`http://wifi.local`** (hoặc bấm nút **`📶 Wi-Fi`** trên góc trên Dashboard) để xem trạng thái mạng hoặc đổi sang Wi-Fi khác.
- **Khi Pi KHÔNG bắt được Wi-Fi nào** (mang xe sang phòng mới, đổi mật khẩu router...):
  - Sau ~25 giây chờ khởi động (và ~15 giây xác nhận mất mạng), `pirobot-wifi.service` tự động phát Wi-Fi tên **`PiRobot-Setup`** (mật khẩu mặc định: **`12345678`**).
  - Dùng điện thoại/laptop bắt vào Wi-Fi `PiRobot-Setup` → mở trình duyệt vào **`http://wifi.local`** (hoặc `http://10.42.0.1`) → bấm **Quét Wi-Fi**, chọn mạng sẵn có và nhập mật khẩu để Pi kết nối.
  - Nếu nhập sai mật khẩu hoặc kết nối không thành công sau ~25 giây, Pi tự động phát lại `PiRobot-Setup` để tránh mất liên lạc.

### 6.2. Tự động khởi chạy Robot khi bật nguồn & Chống ngủ 24/7

```bash
cd ~/Robot_Pi4_Lidar

# 1. Cài dịch vụ chạy ngầm ROS 2 + Web Dashboard ngay khi cấp nguồn
#    (Chạy với sudo nếu muốn tự chạy cả khi chưa đăng nhập màn hình Desktop)
sudo bash scripts/install_autostart.sh

# 2. Khóa sleep/suspend, tắt Wi-Fi power save để không rớt kết nối Web Dashboard
sudo bash scripts/setup_pi_always_on.sh
```

Kiểm tra trạng thái dịch vụ sau khi cài:

```bash
systemctl status pirobot-wifi.service
systemctl status omni-robot.service     # hoặc: systemctl --user status omni-robot.service
journalctl -u omni-robot.service -f     # xem log ROS 2 trực tiếp
```

---

## 7. Phần 5 — Hướng dẫn vận hành từng chế độ chạy trên Web Dashboard

Mở trình duyệt tại **`http://pirobot.local`** (hoặc `http://<IP_Pi>:8000`). Hệ thống hỗ trợ 4 chế độ vận hành chính, nút **E-STOP** (`Space`) và nút **Tắt còi cưỡng chế** luôn hiển thị trên thanh trạng thái đầu trang.

### 7.1. Chế độ 1 — Thủ công (`🎮 Thủ công`)

![Sơ đồ chế độ Thủ công](docs/diagrams/03_che_do_thu_cong_va_giam_sat.png)

- **Cách chạy:** Chọn tab `🎮 Thủ công`, kéo thanh trượt **Tốc độ dài** (`0.10–0.80 m/s`) và **Tốc độ xoay** (`0.20–2.00 rad/s`), giữ nút mũi tên trên màn hình hoặc dùng phím **`W A S D`** (tiến/lùi/rẽ), **`Q E`** (xoay tại chỗ), **`Space`** (`E-STOP`).
- **Bảo vệ an toàn:** Trình duyệt gửi giữ phím mỗi `160 ms`; nếu rớt Wi-Fi hoặc thả phím quá `0.5 s`, cả Pi và ESP32 tự động hãm xe về `0`.
- **Điều khiển còi & Tắt khẩn:**
  - Nút **`🔔 Còi: BẬT/TẮT`** bật tắt thủ công còi D5.
  - Nút **`🔇 Tắt còi cưỡng chế`** trên thanh trên cùng (hoặc trên banner cảnh báo người) tắt tức thì cả còi lẫn chế độ **Tự còi khi thấy người** để Camera AI không kích còi lặp lại khi bạn đang đứng trước xe.

### 7.2. Chế độ 2 — Dò Line 5 kênh (`〰️ Dò Line`)

![Sơ đồ chế độ Dò Line 5 kênh](docs/diagrams/04_che_do_do_line_pd.png)

- **Cách chạy:** Đảm bảo 5 mắt dò line đã được lấy mẫu Nền/Line (có thể kiểm tra 5 ô `S1..S5` sáng xanh đúng vị trí vạch trên Dashboard), đặt xe lên vạch và chọn **`〰️ Dò Line`**.
- **Nguyên lý hoạt động:** Node `line_follower` tính sai số trọng số `[-2, -1, 0, +1, +2]`, chạy vòng lặp PD có lọc thông thấp và tự giảm tốc độ tiến theo độ cong (`1 - 0.38 * |err|`). Nếu vạch bị đứt đoạn `< 0.25 s`, xe chạy thẳng qua khe; nếu mất vạch lâu hơn, xe xoay tìm lại theo hướng cuối cùng nhìn thấy vạch (tối đa `3.0 s` trước khi dừng an toàn).

### 7.3. Chế độ 3 — Tự hành tránh vật cản LiDAR (`🤖 Tự hành LiDAR`)

![Sơ đồ chế độ Tự hành LiDAR](docs/diagrams/05_che_do_tu_hanh_lidar.png)

- **Cách chạy:** Bấm nút **`🔄 Quay LiDAR`** ở Khung 3 cho đến khi trạng thái chuyển sang **`🟢 LiDAR: ĐANG QUAY`** và thấy tia quét 360° trên Radar → chọn **`🤖 Tự hành LiDAR`**.
- **Nguyên lý hoạt động:** Thuật toán lọc bỏ nhiễu đơn tia, tính hành lang va chạm phía trước/sau theo bề rộng thân xe (`±0.24 m`), phân ngưỡng phản ứng mượt (`< 0.88 m` giảm tốc ôm cua, `< 0.56 m` xoay chốt hướng, `< 0.34 m` tự lùi `0.65 s` nếu phía sau thoáng rồi mới quay thoát, tự lùi sâu thoát kẹt nếu xoay tại chỗ quá `2.4 s`).

### 7.4. Chế độ 4 — Quét bản đồ SLAM & Tuần tra theo điểm (`🗺️ Tuần tra Bản đồ`)

![Sơ đồ Tuần tra SLAM, Camera AI và Wi-Fi](docs/diagrams/06_che_do_tuan_tra_slam_va_ai_wifi.png)

- **Bước 1 — Dựng hoặc nạp bản đồ 2D:**
  - Nếu chưa có bản đồ: bật LiDAR, bấm **`🗺️ Bật Quét Bản Đồ (SLAM)`**, lái xe đi chậm một vòng quanh khu vực bằng chế độ Thủ công để `slam_toolbox` vẽ tường và không gian trống. Xong nhập tên (VD: `tang_1`) và bấm **Lưu bản đồ**.
  - Nếu đã có bản đồ: chọn từ danh sách thả xuống và bấm **Tải bản đồ**.
- **Bước 2 — Thiết lập lộ trình & Tuần tra:**
  - Nhấp chuột/chạm trực tiếp lên Canvas bản đồ để đặt các điểm `P1, P2, ...` (hoặc bấm nút thêm theo vị trí hiện tại của xe).
  - Đánh dấu **Lặp lại** nếu muốn tuần tra liên tục, chọn tốc độ tuần tra và bấm **Bắt đầu Tuần tra** (hoặc chuyển sang tab `🗺️ Tuần tra Bản đồ`).
  - Trong lúc tuần tra, `map_patrol.py` tự động phối hợp với `avoidance.py` để né vật cản bất ngờ (người, ghế mới đặt) rồi quay lại đi tiếp tới waypoint kế tiếp.
- **Giám sát An ninh AI song song:** Khi bật **`👁️ AI Nhận diện`**, Camera chạy **YOLOv4-tiny** phát hiện người theo thời gian thực, lưu ảnh chụp vào nhật ký (tối đa 30 ảnh gần nhất kèm tọa độ `(x, y)` trên bản đồ), tự hú còi nếu **`🔔 Tự còi khi thấy người`** đang bật và tự tắt sau `10 s` không còn phát hiện người.

---

## 8. Phần 6 — Sử dụng ROS 2 CLI, RViz2, Nav2 & MQTT PC GUI

### 8.1. Khởi chạy thủ công bằng lệnh ROS 2

```bash
source /opt/ros/humble/setup.bash
source ~/Robot_Pi4_Lidar/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=30

# Khởi động đầy đủ (mặc định transport:=auto, enable_lidar:=true, enable_web:=true)
ros2 launch omni_robot robot_bringup.launch.py

# Chỉ dùng Wi-Fi kết nối ESP32 (không cần cáp USB)
ros2 launch omni_robot robot_bringup.launch.py transport:=wifi esp32_host:=robotlidar.local

# Bật thêm MQTT stream cho phần mềm PC
ros2 launch omni_robot robot_bringup.launch.py enable_mqtt:=true
```

### 8.2. Các ROS 2 Topic & Service chính

| Tên Topic / Service | Kiểu dữ liệu | Ý nghĩa |
| :--- | :--- | :--- |
| `/cmd_vel` | `geometry_msgs/Twist` | Lệnh vận tốc điều khiển robot (`linear.x`, `angular.z`) |
| `/odom` | `nav_msgs/Odometry` | Tọa độ & vận tốc robot từ thuật toán RK2+ |
| `/scan` | `sensor_msgs/LaserScan` | Dữ liệu quét 360° từ YDLIDAR X4 |
| `/imu/data_raw` | `sensor_msgs/Imu` | Gia tốc 3 trục & vận tốc góc từ MPU6050 |
| `/line_sensor` | `std_msgs/Int32` | Bitmask 5 bit (`0..31`) của thanh dò line |
| `/line_follow_enable` | `std_msgs/Bool` | Bật/tắt node dò line PD |
| `/thermal/max_temp`, `/thermal/raw`, `/thermal/image` | `Float32`, `Float32MultiArray`, `Image` | Nhiệt độ cực đại, ma trận 8×8 và ảnh nhiệt AMG8833 |
| `/alarm_cmd`, `/alarm_state` | `std_msgs/Bool` | Lệnh bật/tắt đèn còi và trạng thái phản hồi từ ESP32 |
| `/esp32_transport` | `std_msgs/String` | Kênh kết nối hiện tại (`serial`, `wifi`, `disconnected`) |

### 8.3. Mở RViz2 hoặc chạy Nav2 trên PC Ubuntu 22.04

Trên máy tính Ubuntu cùng mạng Wi-Fi (đặt cùng `export ROS_DOMAIN_ID=30`):

```bash
export ROS_DOMAIN_ID=30
rviz2
```

- Đặt **Fixed Frame** = `map` (khi chạy SLAM/Nav2) hoặc `odom` (khi chỉ test bringup).
- Trong phần hiển thị `LaserScan` (`/scan`), chuyển **Reliability Policy** sang **`Best Effort`** để hiện tia quét.
- Để chạy ngăn xếp Nav2 độc lập với bản đồ đã lưu:

```bash
ros2 launch omni_robot navigation.launch.py map:=$HOME/Robot_Pi4_Lidar/ros2_ws/src/omni_robot/maps/my_map.yaml
```

### 8.4. Giao tiếp MQTT với ứng dụng PC (PyQt5 / C# Winform)

```bash
sudo apt install -y mosquitto mosquitto-clients
sudo systemctl enable --now mosquitto
```

Khi chạy với `enable_mqtt:=true`:
- Telemetry JSON xuất ra topic `omni_robot/telemetry`:
  `{"x": 0.12, "y": -0.05, "vx": 0.2, "vy": 0.0, "wz": 0.0, "max_temp": 31.5, "line_mask": 4, "alarm": false}`
- Điều khiển từ PC gửi vào `omni_robot/cmd_vel` (`{"vx": 0.2, "vy": 0.0, "wz": 0.0}`) hoặc `omni_robot/alarm_cmd` (`{"on": true}`).

---

## 9. Phần 7 — Kiểm tra thực tế & Xử lý sự cố thường gặp

| Triệu chứng | Nguyên nhân phổ biến | Cách khắc phục |
| :--- | :--- | :--- |
| **Xe tự xoay tròn tại chỗ khi vừa ra lệnh đi thẳng** | Ngược chiều 1 bên Motor/Encoder hoặc dây 1 kênh Encoder bị lỏng. | Mở `http://robotlidar.local` test từng bánh Trái/Phải xem chiều quay & giá trị Encoder. Nếu mất hẳn xung, firmware tự ngắt PID đối xứng cả 2 bánh để báo và tránh xoay vòng. |
| **Bánh không nhúc nhích khi quay tại chỗ trên sàn nhám** | Ma sát ngang 2 bánh tự lựa cao hơn lực PWM khởi động. | Firmware đã có `MIN_PWM_TURN_DEF = 185`, `KICK_PWM_TURN = 255` và Stall Boost tự đẩy lực sau `120 ms`. Nếu vẫn yếu, kiểm tra lại áp pin 3S và giảm ma sát bánh tự lựa. |
| **Còi D5 luôn kêu dù đã bấm tắt** | (1) Đang bật **Tự còi khi thấy người** và có người đứng trước Camera; (2) Ngược phân cực module còi (Active-LOW vs Active-HIGH). | Bấm **`🔇 Tắt còi cưỡng chế`** trên Web. Nếu bấm bật lại im mà tắt lại kêu, đổi `BUZZER_ACTIVE_LOW` trong `config.h` và nạp lại ESP32. |
| **LiDAR báo lỗi không mở cổng hoặc không quay** | Thiếu dòng USB trên Pi hoặc kẹt DTR trên chip CP2102. | Đảm bảo đã chạy `setup_udev.sh`, bản vá `ydlidar_dtr_fix.patch` đã được áp dụng khi cài `install_ubuntu22_ros2.sh`, và cấp thêm 5V vào cổng `USB_PWR` trên mạch adapter LiDAR. |
| **Camera USB giật hoặc rớt `/dev/video0` trên Pi 4** | USB autosuspend của kernel Linux hoặc thiếu nguồn USB. | Chạy `bash scripts/fix_usb_camera_pi4.sh`, tắt nguồn hoàn toàn 10s rồi khởi động lại. |
| **Mang Pi ra mạng Wi-Fi mới không biết IP để SSH/mở Web** | Pi chưa lưu Wi-Fi ở nơi mới. | Đợi ~40s sau khi bật nguồn để Pi phát Wi-Fi **`PiRobot-Setup`** (MK: `12345678`), kết nối vào đó và mở **`http://wifi.local`** để đăng nhập mạng Wi-Fi mới. |

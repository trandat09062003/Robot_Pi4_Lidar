# Phân Tích Chuyên Sâu Module & Thuật Toán Điều Khiển

Tài liệu này trình bày chi tiết vai trò của từng module phần cứng/phần mềm trong hệ thống **Robot 2 bánh chủ động + 2 bánh tự lựa** (Raspberry Pi 4 + ESP32 + YDLIDAR X4 + Camera AI), kèm theo mô hình toán học và lưu đồ thuật toán cho từng chế độ vận hành.

Toàn bộ ảnh sơ đồ trong tài liệu được sinh trực tiếp từ script [generate_diagrams.py](diagrams/generate_diagrams.py). Để tạo lại ảnh sau khi chỉnh sửa, chạy:

```bash
python docs/diagrams/generate_diagrams.py
```

---

## 1. Kiến trúc tổng thể & Vai trò từng module

![Sơ đồ chức năng và kiến trúc toàn hệ thống](diagrams/01_kien_truc_he_thong.png)

Hệ thống được tách làm 2 tầng xử lý rõ ràng để đảm bảo vừa có đáp ứng thời gian thực ở cấp phần cứng, vừa tận dụng được sức mạnh tính toán bản đồ và thị giác máy tính trên Linux:

### 1.1. Tầng điều khiển cấp thấp — Firmware ESP32 (`firmware/esp32_omni_controller`)

| File / Module | Chức năng chính & Tác dụng thực tế |
| :--- | :--- |
| [config.h](../firmware/esp32_omni_controller/include/config.h) | Tập trung toàn bộ hằng số cơ khí (`WHEEL_DIAMETER = 0.065m`, `WHEEL_BASE = 0.180m`, `TICKS_PER_REV = 660`), sơ đồ chân GPIO, cấu hình Wi-Fi/UDP/Serial, ngưỡng xung kích (`KICK_PWM_DRIVE`, `KICK_PWM_TURN`), hệ số PID mặc định và phân cực còi (`BUZZER_ACTIVE_LOW`). |
| [kinematics.h](../firmware/esp32_omni_controller/include/kinematics.h) | Hiện thực động học thuận/nghịch cho xe vi sai 2 bánh (`inverseDiffKinematics`, `forwardDiffKinematics`) có giữ tỉ lệ bán kính cong khi bão hòa vận tốc, cùng bộ tích phân cung tròn `integratePoseRK2`. |
| [sensors.h](../firmware/esp32_omni_controller/include/sensors.h) | Giao tiếp I2C 400 kHz đọc IMU **MPU6050** (`0x68`, tự hiệu chuẩn offset 200 mẫu lúc khởi động, lọc bù bổ sung `0.96/0.04` tính `roll/pitch`, loại nhiễu tĩnh `< 0.35°/s`), đọc cảm biến nhiệt 8×8 **AMG8833** (`0x69`), và đọc 5 kênh dò line ADC1 với ngưỡng trễ (hysteresis `±80`). |
| [main.cpp](../firmware/esp32_omni_controller/src/main.cpp) | Chạy vòng điều khiển PID vận tốc 50 Hz bằng `micros()`, xử lý ngắt Encoder 2x (`CHANGE`), phát gói Telemetry `TEL` (20 Hz) và ma trận nhiệt `THM` (5 Hz) qua USB Serial / UDP / UART2, đồng thời cung cấp WebServer cấu hình độc lập tại `http://robotlidar.local`. |

### 1.2. Tầng xử lý cấp cao — Package ROS 2 `omni_robot` (`ros2_ws/src/omni_robot`)

| Node / Module | Chức năng chính & Tác dụng thực tế |
| :--- | :--- |
| [esp32_bridge_node.py](../ros2_ws/src/omni_robot/omni_robot/esp32_bridge_node.py) | Cầu nối truyền thông hai chiều giữa ROS 2 và ESP32. Chế độ `auto` tự động ưu tiên cổng USB `/dev/esp32` (115200 bps); nếu rút cáp hoặc mất tín hiệu > 1.5s sẽ chuyển sang Wi-Fi UDP cổng `8888`. Xuất các topic `/odom`, `/imu/data_raw`, `/line_sensor`, `/thermal/*`, `/alarm_state`, TF `odom -> base_footprint` và nhận `/cmd_vel`, `/alarm_cmd`. |
| [avoidance.py](../ros2_ws/src/omni_robot/omni_robot/avoidance.py) | Bộ lọc tia LiDAR (`compute_scan_sectors`), bộ né vật cản có trạng thái (`ObstacleAvoider`) và bộ kích xung quay (`TurnKickHelper`). Được dùng chung cho cả chế độ **Tự hành LiDAR** lẫn chế độ **Tuần tra Bản đồ**. |
| [line_follower_node.py](../ros2_ws/src/omni_robot/omni_robot/line_follower_node.py) | Nhận bitmask 5 bit từ `/line_sensor`, tính sai số có trọng số, chạy bộ điều khiển PD có lọc đạo hàm và cơ chế cứu line 3 giai đoạn khi mất vạch. |
| [map_patrol.py](../ros2_ws/src/omni_robot/omni_robot/map_patrol.py) | Quản lý tiến trình `slam_toolbox`, chuyển đổi `OccupancyGrid` thành ảnh PNG hiển thị real-time, tính diện tích vùng đã quét ($\text{m}^2$), lưu/nạp bản đồ chuẩn `.pgm + .yaml`, kiểm tra điểm waypoint có nằm trên tường không và tính lệnh dẫn đường tuần tra. |
| [vision_detector.py](../ros2_ws/src/omni_robot/omni_robot/vision_detector.py) | Tự động dò thiết bị `/dev/video*` (ưu tiên định dạng MJPG 640×480 @ 15fps để giảm tải bus USB của Pi 4), chạy mô hình **YOLOv4-tiny** (OpenCV DNN CPU, tự động fallback sang **OpenCV HOG** nếu thiếu weights), lưu tối đa 30 ảnh cảnh báo và phát tín hiệu kích còi khi thấy người. |
| [web_dashboard_node.py](../ros2_ws/src/omni_robot/omni_robot/web_dashboard_node.py) | Chạy HTTP Server đa luồng (`:8000`), phục vụ [dashboard.html](../ros2_ws/src/omni_robot/web/dashboard.html) và [wifi.html](../ros2_ws/src/omni_robot/web/wifi.html), stream MJPEG camera, điều phối chuyển chế độ vận hành, bật/tắt LiDAR động, API `/api/alarm/silence` cưỡng chế tắt còi và API `/api/wifi/*`. |
| [wifi_manager.py](../ros2_ws/src/omni_robot/omni_robot/wifi_manager.py) | Bao đóng `nmcli` (NetworkManager): quét Wi-Fi, lưu cache danh sách mạng trước khi bật Hotspot, kết nối Wi-Fi bất đồng bộ và tự bật lại Hotspot nếu kết nối thất bại để tránh mất quyền điều khiển Pi. |
| [mqtt_telemetry_node.py](../ros2_ws/src/omni_robot/omni_robot/mqtt_telemetry_node.py) | Tùy chọn (`enable_mqtt:=true`): đẩy JSON trạng thái lên broker Mosquitto (`omni_robot/telemetry`) và nhận lệnh từ app PC (`omni_robot/cmd_vel`, `omni_robot/alarm_cmd`). |

### 1.3. Hạ tầng hệ thống & Dịch vụ nền (`scripts/` & `udev/`)

| Thành phần | Tác dụng |
| :--- | :--- |
| [pirobot_wifi_service.py](../scripts/pirobot_wifi_service.py) | Service systemd độc lập với ROS 2: theo dõi `wlan0`, tự phát Wi-Fi `PiRobot-Setup` (`10.42.0.1`) nếu mất mạng > 15s (sau thời gian chờ boot 25s), đồng bộ mDNS `wifi.local`, và tự động định tuyến cổng `80` sang `:8000` (khi Dashboard chạy) hoặc `:8088` (khi ROS 2 chưa chạy). |
| [99-robot-devices.rules](../udev/99-robot-devices.rules) | Cố định tên thiết bị USB: **CP2102** (`10c4:ea60`) → `/dev/ydlidar`, **CH340** (`1a86:7523`) → `/dev/esp32`, tránh tráo cổng `/dev/ttyUSB0` và `/dev/ttyUSB1` sau mỗi lần reboot. |
| [setup_pirobot_local.sh](../scripts/setup_pirobot_local.sh) | Cài đặt Avahi (`pirobot.local`), NetworkManager + `dnsmasq` (`wifi.local`), quy tắc Polkit cho `nmcli` và đăng ký `pirobot-wifi.service`. |
| [setup_pi_always_on.sh](../scripts/setup_pi_always_on.sh) | Khóa chế độ ngủ/ngủ đông của Ubuntu, tắt tiết kiệm pin Wi-Fi (`wifi.powersave = 2`) và bật `logind linger` để robot chạy ổn định 24/7. |
| [fix_usb_camera_pi4.sh](../scripts/fix_usb_camera_pi4.sh) | Bổ sung `options uvcvideo nodrop=1 timeout=10000` và `usbcore.autosuspend=-1` giúp Webcam USB không bị rớt khung hình trên cổng USB của Pi 4. |

---

## 2. Thuật toán điều khiển động cơ & Odometry trên ESP32

![Thuật toán điều khiển động cơ 50Hz và Odometry RK2+](diagrams/02_dieu_khien_dong_co_pid_odom.png)

### 2.1. Động học vi sai 2 bánh (`kinematics.h`)

Từ vận tốc đặt toàn xe $(v_x, \omega_z)$ với khoảng cách tâm 2 bánh chủ động $L = 0.180\text{ m}$ (`WHEEL_BASE`):

- **Động học nghịch** (giới hạn $|\omega_z| \le 4.50\text{ rad/s}$):
  $$v_L = v_x - \frac{\omega_z \cdot L}{2}, \qquad v_R = v_x + \frac{\omega_z \cdot L}{2}$$
  Nếu $\max(|v_L|, |v_R|) > v_{\max}$ ($0.55\text{ m/s}$), cả hai bánh được chia cùng một hệ số tỉ lệ $s = v_{\max} / \max(|v_L|, |v_R|)$ nhằm giữ nguyên bán kính cong quỹ đạo thay vì cắt cứng từng bánh gây lệch hướng.
- **Động học thuận** (từ tốc độ đo được $v_{L,\text{meas}}, v_{R,\text{meas}}$):
  $$v_x = \frac{v_{L,\text{meas}} + v_{R,\text{meas}}}{2}, \qquad \omega_z = \frac{v_{R,\text{meas}} - v_{L,\text{meas}}}{L}$$

### 2.2. Giới hạn gia tốc bất đối xứng & Mô hình nghịch tuyến tính hóa

1. **Asymmetric Slew Rate (`slewTowardAsym`):**
   - Khi tăng tốc cùng chiều: giới hạn $\Delta v \le a_{\text{accel}} \cdot \Delta t$ với $a_{\text{accel}} = 1.8\text{ m/s}^2$ giúp bánh không bị trượt trên sàn.
   - Khi giảm tốc/phanh: cho phép $\Delta v \le a_{\text{decel}} \cdot \Delta t$ với $a_{\text{decel}} = 3.0\text{ m/s}^2$ để xe dừng gọn mà không chúi đầu.
   - Khi đảo chiều đột ngột: vận tốc mục tiêu nội bộ nhảy ngay qua $0$ để kích hoạt xung thắng ma sát tĩnh tức thì.
2. **Linearized Feedforward (`wheelVelocityToFF`):**
   Thay vì cộng thẳng một hằng số `MIN_PWM` gây giật bước nhảy ở tốc độ thấp, mô hình dùng đoạn chuyển tiếp tuyến tính từ $0$ đến $v_{\text{ramp}} = 0.04\text{ m/s}$:
   $$\text{FF}(v) = \operatorname{sign}(v)\cdot\left(\text{PWM}_{\min} \cdot \min\left(\frac{|v|}{0.04}, 1\right) + \frac{|v|}{v_{\max}}\cdot(255 - \text{PWM}_{\min})\right)\cdot k_{\text{trim}}$$
   Trong đó $\text{PWM}_{\min} = 120$ khi chạy thẳng và nâng lên $185$ (`MIN_PWM_TURN_DEF`) khi quay tại chỗ để thắng lực ma sát ngang của 2 bánh tự lựa. Hệ số `trim` ($\pm 30\%$ chỉnh từ Web) chỉ nhân vào khâu Feedforward để bù sai lệch cơ khí giữa hai động cơ mà không làm sai lệch setpoint của vòng PID.

### 2.3. Xung kích khởi động, chống kẹt khi quay & PID chống bão hòa

- **Xung kích khởi động (`KICK_DURATION_MS = 220 ms`):** Khi xe đứng yên bắt đầu chạy, đảo chiều hoặc chuyển từ đi thẳng sang quay tại chỗ, ESP32 phát mức tối thiểu `215 PWM` (đi thẳng) hoặc `255 PWM` (quay tại chỗ) trong `220 ms`, đồng thời **đóng băng thành phần tích phân $I$** để không bị tích lũy sai số gây vọt lố sau khi hết xung kích.
- **Chống kẹt khi quay tại chỗ (Stall Boost):** Nếu hết `220 ms` xung kích mà bánh vẫn đứng im ($|v_{\text{meas}}| < 0.015\text{ m/s}$) quá `120 ms`, PWM tối thiểu được tăng dần theo thời gian lên tối đa `255`.
- **PID vận tốc (`50 Hz` theo `micros()`):** Dùng $K_p = 180, K_i = 140, K_d = 1.5$ với đạo hàm lấy trên đại lượng đo (derivative-on-measurement) kết hợp bộ lọc thông thấp $\alpha = 0.25$ và giới hạn chống bão hòa tích phân.
- **Bảo vệ đối xứng khi lỗi Encoder (`updateEncoderHealth`):** Chỉ kiểm tra trên vận tốc đã slew để tránh báo lỗi giả khi mới phát lệnh. Nếu phát hiện **mất xung** ($|v_{\text{cmd}}| > 0.10\text{ m/s}, |v_{\text{meas}}| < 0.008\text{ m/s}$ quá `500 ms`) hoặc **ngược pha** (ngược dấu quá `350 ms`) ở **chỉ một bánh**, hệ thống ngắt PID trên **cả hai bánh** (chuyển sang thuần Feedforward đối xứng) nhằm triệt tiêu hiện tượng xe tự quay tròn do một bên kéo tải bù vòng lặp.

### 2.4. Đo vận tốc & Tích phân Odometry cung tròn RK2+

- Ngắt ngoài đọc 2 sườn (`CHANGE`) trên kênh A kết hợp mức logic kênh B cho độ phân giải $660\text{ xung/vòng}$ với bánh đường kính $0.065\text{ m}$. Vận tốc được làm mượt qua bộ lọc EMA `0.5 / 0.5`.
- Góc quay $\Delta\psi$ ưu tiên lấy từ con quay hồi chuyển `imu.gz * dt` của MPU6050 (đã trừ offset và cắt nhiễu tĩnh `< 0.35°/s`), tự động fallback về $(d_R - d_L)/L$ nếu không gắn MPU6050.
- Tọa độ $(x, y, \psi)$ được cập nhật bằng tích phân cung tròn chính xác (RK2+):
  $$\text{Nếu } |\Delta\psi| < 10^{-6}:\quad x \mathrel{+}= d_C \cos\psi,\quad y \mathrel{+}= d_C \sin\psi$$
  $$\text{Ngược lại } (R = d_C/\Delta\psi):\quad x \mathrel{+}= R(\sin(\psi+\Delta\psi) - \sin\psi),\quad y \mathrel{-}= R(\cos(\psi+\Delta\psi) - \cos\psi)$$

---

## 3. Phân tích thuật toán theo từng chế độ chạy

### 3.1. Chế độ Thủ công (`manual` / `MODE_ROS_CMD` / `MODE_MANUAL`)

![Sơ đồ chức năng và luồng xử lý chế độ Thủ công](diagrams/03_che_do_thu_cong_va_giam_sat.png)

- **Chuỗi truyền lệnh:** Trên Web Dashboard, giữ phím `W A S D Q E` hoặc nhấn nút điều hướng sẽ gửi `/api/cmd` mỗi `160 ms`. `web_dashboard_node` xuất `/cmd_vel`, được `esp32_bridge_node` đẩy xuống ESP32 ở tần số `25 Hz` dưới dạng chuỗi `CMD,vx,vy,wz`.
- **An toàn Watchdog 2 tầng:**
  1. Phía Pi (`web_dashboard_node` & `esp32_bridge_node`): nếu quá `0.5 s` không nhận được lệnh mới từ trình duyệt hoặc node cấp trên, tự động gửi vận tốc `(0, 0, 0)`.
  2. Phía ESP32 (`CMD_TIMEOUT_MS = 500 ms`): mất gói `CMD` quá `500 ms` sẽ gọi `stopAllMotors()`. Riêng giao diện Web dự phòng trực tiếp trên ESP32 có watchdog `WEB_MANUAL_MS = 1200 ms`.
- **Hỗ trợ đi thẳng (Straight Assist):** Khi xe đi thẳng ($|v_x| > 0.05, |\omega_z| < 0.02$) và người dùng bật tùy chọn Straight Assist, ESP32 chốt góc `holdTargetYaw` tại thời điểm bắt đầu đi thẳng và dùng vòng PID góc bù $\omega_z$. Nếu phát hiện góc lệch vượt quá `0.55 rad` ($\approx 31.5^\circ$, dấu hiệu gắn ngược trục MPU6050 gây phản hồi dương), tính năng tự động ngắt để bảo vệ xe.

---

### 3.2. Chế độ Dò Line 5 kênh (`auto_line` / `MODE_LINE`)

![Sơ đồ thuật toán chế độ Dò Line 5 kênh](diagrams/04_che_do_do_line_pd.png)

Thuật toán được đồng bộ giữa node ROS 2 [line_follower_node.py](../ros2_ws/src/omni_robot/omni_robot/line_follower_node.py) (chạy mặc định khi điều khiển từ Dashboard) và chế độ dự phòng `MODE_LINE` ngay trong firmware ESP32:

1. **Nhị phân hóa có trễ (Hysteresis `±80 ADC`):** Mỗi mắt `S1..S5` so sánh giá trị ADC1 hiện tại với ngưỡng hiệu chuẩn `threshLine[i] = (sampleLine[i] + sampleBg[i]) / 2`. Khi điểm đọc ở sát ngưỡng, bit cũ được giữ lại trong dải `±80` để loại bỏ hiện tượng nhấp nháy cạnh vạch.
2. **Tính sai số tâm vạch:** Gán trọng số đối xứng $w = [-2.0, -1.0, 0.0, +1.0, +2.0]$. Với các mắt đang bắt vạch ($b_i = 1$), sai số chuẩn hóa là:
   $$e = \frac{\sum_{b_i=1} w_i}{\text{count}}$$
   ($e < 0$: vạch lệch sang trái; $e > 0$: vạch lệch sang phải).
3. **Bộ điều khiển PD & Giảm tốc theo độ cong:**
   - Đạo hàm $d = -(e - e_{\text{prev}})/\Delta t$ được lọc thông thấp ($\alpha = 0.25$) và reset về `0` ở chu kỳ đầu tiên vừa bắt lại vạch để tránh cú giật đạo hàm (*derivative kick*).
   - Tốc độ góc: $\omega_z = \operatorname{clamp}(-K_p \cdot e + K_d \cdot d_{\text{filt}}, -1.80, +1.80)$ (mặc định ROS node: $K_p = 0.65, K_d = 0.14$).
   - Tốc độ tiến tự giảm mượt khi cua gắt: $v_x = v_{\text{base}} \cdot \max(0.22, 1.0 - 0.38|e|)$.
4. **Cứu line 3 giai đoạn khi mất vạch (`count == 0`):**
   - **0 – 0.25 s** (và trước đó bám tâm tốt $|e_{\text{last}}| < 0.9$): đi thẳng chậm `0.5 * base_v` để băng qua đoạn vạch đứt ngắn.
   - **0.25 – 3.0 s:** dừng tiến, xoay tại chỗ `1.10 rad/s` về phía cuối cùng còn nhìn thấy vạch (`last_turn_sign`).
   - **≥ 3.0 s:** dừng hẳn `(0, 0)` chờ vạch hoặc thao tác thủ công.

---

### 3.3. Chế độ Tự hành tránh vật cản LiDAR (`auto_avoid` — `avoidance.py`)

![Sơ đồ thuật toán Tự hành tránh vật cản LiDAR 360](diagrams/05_che_do_tu_hanh_lidar.png)

Để tránh xe bị rung lắc khi gặp nhiễu đơn tia hoặc kẹt góc vì bánh tự lựa ma sát lớn, thuật toán trong [avoidance.py](../ros2_ws/src/omni_robot/omni_robot/avoidance.py) xử lý theo 4 lớp:

1. **Phân vùng không gian chuẩn REP-103 (`compute_scan_sectors`):**
   - Lọc bỏ tia ngoài dải `[max(range_min, 0.12m), range_max]`. Dùng `_robust_min` (lấy giá trị nhỏ thứ 2 thay vì nhỏ nhất) để triệt tiêu tia nhiễu đơn lẻ mà vẫn giữ được vật cản mảnh như chân bàn/ghế.
   - Tách riêng **hành lang thân xe** phía trước/sau ($|y| \le 0.24\text{ m}$), góc trước (`±28°`), chéo trước (`25°..75°`), hai bên (`28°..110°`) và phía sau (`> 135°`). Không lấy vùng sau `> 110°` để quyết định hướng né trái/phải.
2. **Đánh giá độ thoáng & Chốt hướng né (`_pick_dir`):**
   - Điểm thoáng mỗi bên kết hợp 50% khoảng cách tối thiểu đã lọc và 50% phân vị thứ 10 (`_open_clearance`). Hướng được **chốt vào biến `_avoid_dir`** cho đến khi hết vùng nguy hiểm nhằm ngăn robot lắc đầu qua lại ở ngã ba.
3. **Máy trạng thái 4 mức khoảng cách:**
   - **Sát nguy hiểm (`front < 0.34m` hoặc chéo `< 0.24m`):** Nếu phía sau thoáng (`rear > 0.32m`), **lùi `0.65 s` (`-0.22 m/s`)** để tạo khoảng hở cho mũi xe rồi **quay tại chỗ `0.70 s`**. Nếu bị kẹt cả trước và sau → trạng thái `blocked`, quay mạnh tại chỗ.
   - **Vùng dừng/né (`front < 0.56m` hoặc chéo `< 0.30m`):** Lần đầu tiếp cận nếu còn dư khoảng sau (`> 0.44m`) sẽ lùi nhẹ `0.45 s` lấy góc quay; quay tại chỗ ở `2.75 rad/s`. Nếu kẹt quay tại chỗ quá `2.4 s` → tự động lùi sâu `0.75 s` và tính lại hướng thoát.
   - **Vùng giảm tốc (`front_eff < 0.88m`):** Giữ cả hai bánh chuyển động (`vx >= 0.22 m/s`, `wz` trong `[0.55..1.05] rad/s`) để lượn tránh mượt mà không làm bánh trong bị tụt về `0 PWM`.
   - **Thoát né (Hysteresis `0.45 s`) & Tách lề:** Giữ hướng né thêm `0.45 s` sau khi mũi xe vừa qua vật cản để tránh quặt ngược lại va vào cạnh vật cản; nếu đi song song sát tường (`< 0.36 m`), tách nhẹ `0.65 rad/s`.
4. **`TurnKickHelper`:** Mỗi khi chuyển sang xoay tại chỗ hoặc đảo chiều xoay, tự động nâng vận tốc góc lên `3.20 rad/s` trong `0.25 s` đầu để thắng lực cản ngang của 2 bánh tự lựa.

---

### 3.4. Chế độ Tuần tra Bản đồ SLAM (`patrol`), Camera AI & Tự phát Wi-Fi

![Sơ đồ Tuần tra SLAM, Camera AI và Tự phát Wi-Fi](diagrams/06_che_do_tuan_tra_slam_va_ai_wifi.png)

#### Luồng A — Vẽ bản đồ 2D SLAM & Tuần tra theo điểm (`map_patrol.py`)
- **SLAM & Lưu bản đồ:** Khởi chạy `slam_toolbox` (`online_async_launch.py`), nhận `/map` (`OccupancyGrid`: `-1` chưa biết, `0..49` trống, `>= 65` tường), tự tính kích thước mét và diện tích đã quét (`explored_area_m2`), đồng thời xuất ảnh PNG và lưu file chuẩn ROS `.pgm + .yaml`.
- **Điều hướng Waypoint (`10 Hz`):**
  1. Kiểm tra chuyển điểm khi khoảng cách tới điểm đích `dist < 0.22 m` (hoặc lặp vòng / kết thúc lộ trình).
  2. Nếu LiDAR còn mới (`scan_age < 1.5 s`), luôn ưu tiên chạy qua `ObstacleAvoider.step()` trước. Khi gặp vật cản trên đường tuần tra, robot tự né rồi quay lại hướng về waypoint hiện tại.
  3. Khi đường thoáng: dùng ngưỡng trễ góc (hysteresis) chuyển trạng thái xoay tại chỗ khi $|\Delta\psi| > 0.42\text{ rad}$ ($\approx 24^\circ$) và chỉ cho phép chạy tiến khi $|\Delta\psi| < 0.16\text{ rad}$ ($\approx 9^\circ$).
  4. Biên dạng giảm tốc mượt khi áp sát đích: $v = \min(v_{\text{patrol}}, \sqrt{2 \cdot 0.45 \cdot d}) \cdot \max(0, \cos\Delta\psi)$, tránh vọt lố và quay vòng quanh điểm đến.

#### Luồng B — Camera AI phát hiện người & Điều khiển Còi (`vision_detector.py` + `web_dashboard_node.py`)
- Luồng đọc ảnh tách riêng với luồng suy luận AI (OpenCV DNN **YOLOv4-tiny**, fallback **HOG** nếu thiếu weights). Khi phát hiện người (`conf > ngưỡng`), vẽ khung bao, lưu ảnh chụp kèm tọa độ `(x, y)` tối đa 30 ảnh gần nhất (cách nhau tối thiểu `4 s`).
- Khi tùy chọn **`auto_alarm_on_person`** bật, hệ thống tự publish `/alarm_cmd = true` khi thấy người, và **tự động tắt còi sau `10 s`** kể từ lần cuối còn thấy người trong khung hình (kèm tối đa 3 lần gửi lại nếu ESP32 vẫn báo trạng thái bật). Nút **`Tắt còi cưỡng chế`** gọi `/api/alarm/silence` để vừa tắt ngay cờ `auto_alarm_on_person` (tránh AI kích lại còi sau 4 giây), vừa phát lệnh `RLY,0` hai lần cách nhau `150 ms` xuống ESP32.

#### Luồng C — Tự phát Wi-Fi dự phòng & Cổng `http://wifi.local` (`pirobot_wifi_service.py`)
- Service chạy nền độc lập với ROS 2: chờ `25 s` lúc khởi động để Pi tự kết nối các mạng đã lưu. Nếu `wlan0` ở trạng thái ngắt kết nối liên tục quá `15 s`, service quét trước danh sách Wi-Fi để lưu vào cache rồi bật Hotspot **`PiRobot-Setup`** (IP `10.42.0.1`, mật khẩu `12345678`).
- `dnsmasq` của NetworkManager trỏ trực tiếp `wifi.local` và `pirobot.local` về `10.42.0.1` giúp điện thoại/laptop mở được ngay trang cấu hình mà không phụ thuộc mDNS. Khi người dùng chọn Wi-Fi mới và nhập mật khẩu, hàm kết nối chạy ở luồng nền; nếu sai mật khẩu hoặc quá giờ không lấy được IP, hệ thống **tự động bật lại `PiRobot-Setup`** để không bị mất kết nối với Pi.

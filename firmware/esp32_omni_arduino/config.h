#pragma once
#include <Arduino.h>

// ============================================================================
// CẤU HÌNH PHẦN CỨNG ROBOT OMNI 4 BÁNH - ESP32 DEVKIT V1 (30 PIN)
// ============================================================================

// --- Giao tiếp Serial (USB) với Raspberry Pi 4 ---
#define SERIAL_BAUDRATE     115200
#define CMD_TIMEOUT_MS      500     // Dừng động cơ nếu mất tín hiệu từ Pi/Web > 500ms
#define CTRL_LOOP_MS        20      // Chu kỳ PID điều khiển động cơ: 50 Hz (20ms)
#define TELEMETRY_MS        50      // Chu kỳ gửi Telemetry lên Pi: 20 Hz (50ms)
#define THERMAL_SEND_MS     200     // Chu kỳ gửi ma trận nhiệt 8x8: 5 Hz (200ms)

// --- Giao tiếp Không dây Wi-Fi / IP & WebServer trên ESP32 ---
// Hỗ trợ tự động chọn 1 trong 2 mạng Wi-Fi có sóng (ưu tiên mạng khả dụng)
#define WIFI_ENABLED        true
#define WIFI_SSID           "VIETSET_TECH"
#define WIFI_PASS           "vs68686868"
#define WIFI_SSID_2         "Nha Tro 5"
#define WIFI_PASS_2         "1234567890"
#define WIFI_USE_STATIC_IP  false   // false: ESP32 tự lấy IP từ router + phát tên robotlidar.local
#define ESP32_STATIC_IP     192, 168, 1, 88
#define ESP32_GATEWAY       192, 168, 1, 1
#define ESP32_SUBNET        255, 255, 255, 0
#define ESP32_MDNS_NAME     "robotlidar"  // Truy cập trực tiếp bằng http://robotlidar.local
#define ESP32_UDP_PORT      8888          // Cổng UDP trao đổi CMD/TEL/THM với Pi 4
#define ESP32_HTTP_PORT     80            // Cổng WebServer điều khiển trực tiếp qua IP ESP32

// --- Thông số cơ khí Robot Omni 4 bánh (đơn vị: mét) ---
// Khung nhôm 2020 kích thước 60x60x80cm -> điều chỉnh đúng khoảng cách thực tế tâm bánh xe
#define WHEEL_RADIUS        0.050f  // Bán kính bánh Omni (0.050m cho bánh 100mm; 0.0635m cho bánh 127mm)
#define ROBOT_LX            0.250f  // Nửa khoảng cách trục trước - sau (m)
#define ROBOT_LY            0.250f  // Nửa khoảng cách trục trái - phải (m)

// --- Thông số Encoder & Động cơ DC giảm tốc 12V ---
// Lưu ý: Đo thực tế số xung trên 1 vòng bánh xe (Encoder Channel A)
// Ví dụ: Encoder 11 PPR * Tỉ số truyền hộp số 30 = 330 xung/vòng
#define ENCODER_PPR         330.0f
#define MAX_WHEEL_RAD_S     15.0f   // Tốc độ góc tối đa của bánh xe (rad/s)

// --- Thông số PID vận tốc bánh xe ---
#define PID_KP              18.0f
#define PID_KI              25.0f
#define PID_KD              0.5f
#define PWM_FREQ            20000   // 20 kHz (êm tai, không rít động cơ)
#define PWM_RES_BITS        8       // 0..255
#define PWM_MAX             255
#define PWM_MIN_DEADZONE    35      // Ngưỡng PWM tối thiểu để thắng ma sát tĩnh

// --- Sơ đồ chân 2x L298N (Chế độ 2-pin PWM: GIỮ JUMPER ENA/ENB TRÊN MODULE L298N) ---
// Mỗi động cơ dùng 2 chân IN1/IN2 phát PWM trực tiếp -> tiết kiệm 4 chân GPIO cho cảm biến!
// Nếu động cơ quay ngược chiều mong muốn, đổi giá trị MOTOR_DIR_xx thành -1.
#define MOTOR_FL_IN1        32
#define MOTOR_FL_IN2        33
#define MOTOR_FL_DIR        1

#define MOTOR_FR_IN1        25
#define MOTOR_FR_IN2        26
#define MOTOR_FR_DIR        1

#define MOTOR_RL_IN1        27
#define MOTOR_RL_IN2        14
#define MOTOR_RL_DIR        1

#define MOTOR_RR_IN1        13
#define MOTOR_RR_IN2        23
#define MOTOR_RR_DIR        1

// --- Sơ đồ chân 4x Encoder (Channel A - dùng các chân Input-Only 34,35,36,39) ---
// LƯU Ý: GPIO 34, 35, 36(VP), 39(VN) KHÔNG có điện trở kéo lên nội bộ.
// Nếu encoder là Open-Collector, cần gắn điện trở kéo lên 10k lên nguồn 3.3V!
#define ENC_FL_PIN          36      // VP
#define ENC_FR_PIN          39      // VN
#define ENC_RL_PIN          34
#define ENC_RR_PIN          35

// --- Giao tiếp I2C (MPU6050 + Camera nhiệt AMG8833) ---
#define I2C_SDA_PIN         21
#define I2C_SCL_PIN         22
#define MPU6050_ADDR        0x68    // AD0 nối GND -> 0x68
#define AMG8833_ADDR        0x69    // Mặc định module AMG8833 -> 0x69 (tránh trùng MPU6050)

// --- Thanh cảm biến dò line hồng ngoại 5 kênh (Digital Active LOW hoặc HIGH) ---
#define LINE_PIN_1          19
#define LINE_PIN_2          18
#define LINE_PIN_3          5
#define LINE_PIN_4          17
#define LINE_PIN_5          16
#define LINE_ACTIVE_LOW     true    // true: gặp vạch đen/trắng tùy mạch trả mức 0

// --- Module Relay 1 kênh 5V kích đèn còi cảnh báo 12V (LTE-1101J) ---
#define RELAY_PIN           4
#define RELAY_ACTIVE_LOW    false   // Đổi true nếu module relay kích mức LOW (IN=0 -> đóng)

// --- Cảnh báo nhiệt tự động (tính bằng độ C) ---
#define AUTO_THERMAL_ALARM  true
#define THERMAL_ALARM_C     45.0f   // Tự bật còi/đèn nếu AMG8833 phát hiện điểm >= 45°C

// --- LED trạng thái onboard ---
#define STATUS_LED_PIN      2


#pragma once
#include <Arduino.h>

// ============================================================================
// CẤU HÌNH PHẦN CỨNG ROBOT 2 BÁNH CHỦ ĐỘNG + 2 BÁNH TỰ LỰA (THEO xe.txt)
// Tương thích hoàn toàn với Raspberry Pi 4 + ROS 2 Humble (USB Serial & Wi-Fi UDP)
// ============================================================================

// --- Giao tiếp Serial (USB) & UART2 với Raspberry Pi 4 ---
#define SERIAL_BAUDRATE     115200
#define UART2_RX_PIN        16
#define UART2_TX_PIN        17
#define CMD_TIMEOUT_MS      500     // Dừng động cơ nếu mất tín hiệu từ Pi > 500ms
#define WEB_MANUAL_MS       1200    // Watchdog an toàn khi giữ nút trên Web ESP32
#define CTRL_LOOP_MS        20      // Chu kỳ PID điều khiển động cơ: 50 Hz (20ms)
#define TELEMETRY_MS        50      // Chu kỳ gửi Telemetry lên Pi: 20 Hz (50ms)
#define THERMAL_SEND_MS     200     // Chu kỳ gửi ma trận nhiệt 8x8 (nếu gắn AMG8833): 5 Hz

// --- Giao tiếp Wi-Fi / IP & WebServer trên ESP32 ---
#define WIFI_ENABLED        true
#define WIFI_SSID           "VIETSET_TECH"
#define WIFI_PASS           "vs68686868"
#define WIFI_SSID_2         "Nha Tro 5"
#define WIFI_PASS_2         "1234567890"
#define AP_FALLBACK_ENABLED true
#define AP_SSID             "Robot_ESP32_Test"
#define AP_PASS             "12345678"
#define WIFI_USE_STATIC_IP  false
#define ESP32_STATIC_IP     192, 168, 1, 88
#define ESP32_GATEWAY       192, 168, 1, 1
#define ESP32_SUBNET        255, 255, 255, 0
#define ESP32_MDNS_NAME     "robotlidar"  // Truy cập trực tiếp http://robotlidar.local
#define ESP32_UDP_PORT      8888          // Cổng UDP trao đổi CMD/TEL/THM với Pi 4
#define ESP32_HTTP_PORT     80            // Cổng WebServer điều khiển & tinh chỉnh trên ESP32

// --- Thông số cơ khí Robot 2 bánh vi sai (đơn vị: mét) ---
#define WHEEL_DIAMETER      0.065f  // Đường kính bánh chủ động (m) - VD: 65mm (hoặc đo thực tế)
#define WHEEL_BASE          0.180f  // Khoảng cách tâm 2 bánh chủ động (m) - VD: 180mm
// Đọc 2 sườn xung (CHANGE) trên kênh A -> gấp đôi xung RISING
#define TICKS_PER_REV       660.0f  // Số xung encoder trên 1 vòng bánh xe (2x)
#define METERS_PER_TICK     ((PI * WHEEL_DIAMETER) / TICKS_PER_REV)

#define MAX_LINEAR_VEL      0.55f   // Vận tốc thẳng tối đa (m/s)
#define MAX_ANGULAR_VEL     4.50f   // Vận tốc góc tối đa (rad/s) đủ lực quay tại chỗ với L298N + 2 bánh tự lựa
#define MAX_WHEEL_ACCEL     1.8f    // Giới hạn gia tốc bánh khi tăng tốc (m/s^2) - êm, không trượt
#define MAX_WHEEL_DECEL     3.0f    // Giới hạn giảm tốc bánh khi phanh thường (m/s^2) - không chúi đầu
#define CTRL_STOP_DEADBAND  0.015f  // Vùng chết vận tốc dừng (m/s)
#define VEL_FF_RAMP_SPEED   0.04f   // Rút ngắn vùng ramp để bánh bắt đầu có lực ngay ở tốc độ thấp
#define MIN_PWM_DRIVE_DEF   120     // Ngưỡng PWM tối thiểu thắng ma sát L298N khi đi thẳng (0..255)
#define MIN_PWM_TURN_DEF    185     // Ngưỡng PWM tối thiểu khi quay tại chỗ (thắng ma sát ngang 2 bánh tự lựa)
#define KICK_PWM_DRIVE      215     // Xung kích khởi động motor khi đi thẳng từ đứng yên (0..255)
#define KICK_PWM_TURN       255     // Xung kích khởi động tối đa khi quay trái/phải/quay đầu 180° (0..255)
#define KICK_DURATION_MS    220     // Thời lượng xung kích thắng ma sát tĩnh (ms)
#define GOAL_TOLERANCE      0.05f   // Sai số dừng tới tọa độ đích (5cm)
#define WAYPOINT_MAX_DECEL  0.45f   // Gia tốc giảm tốc khi tiếp cận waypoint (m/s^2)

// --- Thông số PID mặc định (đã tuyến tính hóa mô hình nghịch động cơ, không nén deadzone kép) ---
#define VEL_KP_DEF          180.0f
#define VEL_KI_DEF          140.0f
#define VEL_KD_DEF          1.5f

#define YAW_KP_DEF          2.6f
#define YAW_KI_DEF          0.05f
#define YAW_KD_DEF          0.22f

#define DIST_KP_DEF         1.2f
#define DIST_KI_DEF         0.0f    // Không dùng Ki cho khoảng cách để tránh vọt lố/quay vòng quanh đích
#define DIST_KD_DEF         0.10f

#define LINE_KP_DEF         1.20f
#define LINE_KI_DEF         0.0f
#define LINE_KD_DEF         0.28f

// --- Sơ đồ chân Driver L298N (GIỮ NGUYÊN THEO xe.txt) ---
// Bánh Trái
#define ENA_PIN             25      // PWM bánh trái
#define IN1_PIN             26
#define IN2_PIN             27
#define MOTOR_L_DIR_DEF     1       // Đổi thành -1 nếu bánh trái quay ngược chiều (cũng chỉnh được trên Web)

// Bánh Phải
#define ENB_PIN             14      // PWM bánh phải
#define IN3_PIN             13
#define IN4_PIN             2       // Nhường GPIO 4, 5 cho Đèn và Còi
#define MOTOR_R_DIR_DEF     1       // Đổi thành -1 nếu bánh phải quay ngược chiều (cũng chỉnh được trên Web)

#define PWM_FREQ            2000    // 2 kHz tối ưu mô-men xoắn ở tốc độ thấp cho cầu H L298N
#define PWM_RES_BITS        8       // 0..255
#define PWM_MAX             255

// --- Sơ đồ chân 2 Encoder vuông pha (A + B) ---
#define ENC_L_A             32
#define ENC_L_B             18
#define ENC_R_A             19
#define ENC_R_B             23
#define ENC_L_DIR_DEF       -1      // Chiều đếm mặc định Encoder trái (+1 hoặc -1)
#define ENC_R_DIR_DEF       1       // Chiều đếm mặc định Encoder phải (+1 hoặc -1)

// --- Giao tiếp I2C (MPU6050 + tùy chọn AMG8833) ---
#define I2C_SDA_PIN         21
#define I2C_SCL_PIN         22
#define MPU6050_ADDR        0x68
#define AMG8833_ADDR        0x69
#define GYRO_Z_DIR_DEF      1       // Đổi -1 nếu gắn ngược cảm biến MPU6050

// --- 5 kênh dò line ADC1 (trái ngoài -> phải ngoài) ---
#define LINE_PIN_1          36
#define LINE_PIN_2          39
#define LINE_PIN_3          34
#define LINE_PIN_4          35
#define LINE_PIN_5          33

// --- Đèn & Còi cảnh báo ---
#define LED_PIN             4
#define BUZZER_PIN          5
#define BUZZER_ACTIVE_LOW   false   // false: HIGH kêu, LOW tắt (Active-HIGH)

// --- Cảnh báo nhiệt tự động (nếu gắn AMG8833) ---
#define AUTO_THERMAL_ALARM  true
#define THERMAL_ALARM_C     45.0f

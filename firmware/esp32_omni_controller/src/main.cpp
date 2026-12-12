#include <Arduino.h>
#include <Wire.h>
#include "config.h"
#include "kinematics.h"
#include "sensors.h"

// ============================================================================
// FIRMWARE ESP32 ĐIỀU KHIỂN ĐỘNG CƠ PID + CẢM BIẾN ROBOT OMNI 4 BÁNH
// Giao thức Serial <-> Raspberry Pi 4 (Ubuntu 22.04 / ROS 2 Humble):
//   Nhận:
//     CMD,<vx>,<vy>,<wz>   -> Đặt vận tốc thân xe (m/s, m/s, rad/s)
//     RLY,<0|1>            -> Bật/tắt Relay đèn còi cảnh báo 12V
//     PID,<kp>,<ki>,<kd>   -> Cập nhật hệ số PID khi chạy
//     RST                  -> Reset bộ đếm encoder
//   Gửi:
//     TEL,<vx>,<vy>,<wz>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>,<line_mask>,<tmax>,<tavg>,<relay>
//     THM,<p0>,<p1>,...,<p63>
// ============================================================================

struct MotorPins {
    int in1;
    int in2;
    int ch1;
    int ch2;
    int dir_sign;
};

static const MotorPins MOTORS[4] = {
    {MOTOR_FL_IN1, MOTOR_FL_IN2, 0, 1, MOTOR_FL_DIR},
    {MOTOR_FR_IN1, MOTOR_FR_IN2, 2, 3, MOTOR_FR_DIR},
    {MOTOR_RL_IN1, MOTOR_RL_IN2, 4, 5, MOTOR_RL_DIR},
    {MOTOR_RR_IN1, MOTOR_RR_IN2, 6, 7, MOTOR_RR_DIR}
};

// Encoder ISRs
volatile int32_t enc_ticks[4] = {0, 0, 0, 0};
volatile int8_t  enc_dir[4]   = {1, 1, 1, 1};
portMUX_TYPE enc_mux = portMUX_INITIALIZER_UNLOCKED;

void IRAM_ATTR isrEnc0() { portENTER_CRITICAL_ISR(&enc_mux); enc_ticks[0] += enc_dir[0]; portEXIT_CRITICAL_ISR(&enc_mux); }
void IRAM_ATTR isrEnc1() { portENTER_CRITICAL_ISR(&enc_mux); enc_ticks[1] += enc_dir[1]; portEXIT_CRITICAL_ISR(&enc_mux); }
void IRAM_ATTR isrEnc2() { portENTER_CRITICAL_ISR(&enc_mux); enc_ticks[2] += enc_dir[2]; portEXIT_CRITICAL_ISR(&enc_mux); }
void IRAM_ATTR isrEnc3() { portENTER_CRITICAL_ISR(&enc_mux); enc_ticks[3] += enc_dir[3]; portEXIT_CRITICAL_ISR(&enc_mux); }

// PWM abstraction tương thích cả ESP32 Arduino Core 2.x (PlatformIO) và 3.x (Arduino IDE mới)
inline void setupPwmPin(int pin, int channel) {
#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
    (void)channel;
    ledcAttach(pin, PWM_FREQ, PWM_RES_BITS);
#else
    ledcSetup(channel, PWM_FREQ, PWM_RES_BITS);
    ledcAttachPin(pin, channel);
#endif
}

inline void writePwm(int pin, int channel, uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
    (void)channel;
    ledcWrite(pin, duty);
#else
    ledcWrite(channel, duty);
#endif
}

// Trạng thái điều khiển & PID
ChassisVelocity target_vel = {0.0f, 0.0f, 0.0f};
WheelSpeeds target_wheel = {0, 0, 0, 0};
WheelSpeeds actual_wheel = {0, 0, 0, 0};

float pid_kp = PID_KP;
float pid_ki = PID_KI;
float pid_kd = PID_KD;
float pid_err_prev[4] = {0, 0, 0, 0};
float pid_integral[4] = {0, 0, 0, 0};
int32_t prev_ticks[4] = {0, 0, 0, 0};

unsigned long last_cmd_ms = 0;
unsigned long last_ctrl_ms = 0;
unsigned long last_tel_ms = 0;
unsigned long last_thm_ms = 0;

ImuData imu;
ThermalData thermal;
bool manual_relay = false;
bool auto_relay = false;

String serial_buf;

void setRelay(bool on) {
    bool level = RELAY_ACTIVE_LOW ? !on : on;
    digitalWrite(RELAY_PIN, level ? HIGH : LOW);
}

void setMotorOutput(int idx, float pwm_cmd) {
    int cmd = (int)roundf(pwm_cmd) * MOTORS[idx].dir_sign;
    if (abs(cmd) < 5) {
        writePwm(MOTORS[idx].in1, MOTORS[idx].ch1, 0);
        writePwm(MOTORS[idx].in2, MOTORS[idx].ch2, 0);
        return;
    }

    int mag = constrain(abs(cmd), PWM_MIN_DEADZONE, PWM_MAX);
    if (cmd > 0) {
        enc_dir[idx] = 1 * MOTORS[idx].dir_sign;
        writePwm(MOTORS[idx].in1, MOTORS[idx].ch1, mag);
        writePwm(MOTORS[idx].in2, MOTORS[idx].ch2, 0);
    } else {
        enc_dir[idx] = -1 * MOTORS[idx].dir_sign;
        writePwm(MOTORS[idx].in1, MOTORS[idx].ch1, 0);
        writePwm(MOTORS[idx].in2, MOTORS[idx].ch2, mag);
    }
}

void stopAllMotors() {
    target_vel = {0, 0, 0};
    target_wheel = {0, 0, 0, 0};
    for (int i = 0; i < 4; i++) {
        pid_integral[i] = 0;
        pid_err_prev[i] = 0;
        writePwm(MOTORS[i].in1, MOTORS[i].ch1, 0);
        writePwm(MOTORS[i].in2, MOTORS[i].ch2, 0);
    }
}

void handleSerialLine(const String& line) {
    if (line.startsWith("CMD,")) {
        float vx = 0, vy = 0, wz = 0;
        if (sscanf(line.c_str() + 4, "%f,%f,%f", &vx, &vy, &wz) == 3) {
            target_vel.vx = vx;
            target_vel.vy = vy;
            target_vel.wz = wz;
            target_wheel = inverseKinematics(target_vel);
            last_cmd_ms = millis();
        }
    } else if (line.startsWith("RLY,")) {
        int val = atoi(line.c_str() + 4);
        manual_relay = (val != 0);
        setRelay(manual_relay || auto_relay);
    } else if (line.startsWith("PID,")) {
        float kp, ki, kd;
        if (sscanf(line.c_str() + 4, "%f,%f,%f", &kp, &ki, &kd) == 3) {
            pid_kp = kp;
            pid_ki = ki;
            pid_kd = kd;
        }
    } else if (line == "RST") {
        portENTER_CRITICAL(&enc_mux);
        for (int i = 0; i < 4; i++) {
            enc_ticks[i] = 0;
            prev_ticks[i] = 0;
        }
        portEXIT_CRITICAL(&enc_mux);
    }
}

void setup() {
    Serial.begin(SERIAL_BAUDRATE);
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
    Wire.setClock(400000);

    pinMode(STATUS_LED_PIN, OUTPUT);
    pinMode(RELAY_PIN, OUTPUT);
    setRelay(false);

    // Khởi tạo PWM 4 động cơ
    for (int i = 0; i < 4; i++) {
        setupPwmPin(MOTORS[i].in1, MOTORS[i].ch1);
        setupPwmPin(MOTORS[i].in2, MOTORS[i].ch2);
    }
    stopAllMotors();

    // Khởi tạo 4 ngắt Encoder
    pinMode(ENC_FL_PIN, INPUT);
    pinMode(ENC_FR_PIN, INPUT);
    pinMode(ENC_RL_PIN, INPUT);
    pinMode(ENC_RR_PIN, INPUT);
    attachInterrupt(digitalPinToInterrupt(ENC_FL_PIN), isrEnc0, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC_FR_PIN), isrEnc1, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC_RL_PIN), isrEnc2, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC_RR_PIN), isrEnc3, RISING);

    // Khởi tạo cảm biến
    initLineSensor();
    initMPU6050(imu);
    initAMG8833(thermal);

    last_cmd_ms = millis();
    last_ctrl_ms = millis();
    last_tel_ms = millis();
    last_thm_ms = millis();
}

void loop() {
    // 1. Đọc lệnh Serial từ Raspberry Pi 4
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\n') {
            serial_buf.trim();
            if (serial_buf.length() > 0) {
                handleSerialLine(serial_buf);
            }
            serial_buf = "";
        } else if (c != '\r') {
            if (serial_buf.length() < 120) serial_buf += c;
        }
    }

    unsigned long now = millis();

    // 2. Watchdog an toàn nếu mất kết nối từ Pi
    if (now - last_cmd_ms > CMD_TIMEOUT_MS) {
        if (fabsf(target_vel.vx) > 0.001f || fabsf(target_vel.vy) > 0.001f || fabsf(target_vel.wz) > 0.001f) {
            stopAllMotors();
        }
    }

    // 3. Vòng lặp điều khiển PID 50Hz
    if (now - last_ctrl_ms >= CTRL_LOOP_MS) {
        float dt = (now - last_ctrl_ms) / 1000.0f;
        last_ctrl_ms = now;

        int32_t cur_ticks[4];
        portENTER_CRITICAL(&enc_mux);
        for (int i = 0; i < 4; i++) cur_ticks[i] = enc_ticks[i];
        portEXIT_CRITICAL(&enc_mux);

        float targets[4] = {target_wheel.fl, target_wheel.fr, target_wheel.rl, target_wheel.rr};
        float meas[4];

        for (int i = 0; i < 4; i++) {
            int32_t d_ticks = cur_ticks[i] - prev_ticks[i];
            prev_ticks[i] = cur_ticks[i];
            float rev = (float)d_ticks / ENCODER_PPR;
            meas[i] = (rev * 2.0f * PI) / dt; // rad/s

            if (fabsf(targets[i]) < 0.05f) {
                pid_integral[i] = 0;
                pid_err_prev[i] = 0;
                setMotorOutput(i, 0.0f);
            } else {
                float err = targets[i] - meas[i];
                pid_integral[i] = constrain(pid_integral[i] + err * dt, -10.0f, 10.0f);
                float deriv = (err - pid_err_prev[i]) / dt;
                pid_err_prev[i] = err;

                // Feed-forward + PID
                float ff = (targets[i] / MAX_WHEEL_RAD_S) * PWM_MAX;
                float u = ff + pid_kp * err + pid_ki * pid_integral[i] + pid_kd * deriv;
                u = constrain(u, -PWM_MAX, PWM_MAX);
                setMotorOutput(i, u);
            }
        }

        actual_wheel.fl = meas[0];
        actual_wheel.fr = meas[1];
        actual_wheel.rl = meas[2];
        actual_wheel.rr = meas[3];
    }

    // 4. Gửi Telemetry 20Hz lên Pi
    if (now - last_tel_ms >= TELEMETRY_MS) {
        last_tel_ms = now;
        readMPU6050(imu);
        uint8_t line_mask = readLineMask();
        ChassisVelocity act = forwardKinematics(actual_wheel);

        bool relay_state = (manual_relay || auto_relay);
        Serial.printf("TEL,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%u,%.2f,%.2f,%d\n",
                      act.vx, act.vy, act.wz,
                      imu.ax, imu.ay, imu.az,
                      imu.gx, imu.gy, imu.gz,
                      line_mask,
                      thermal.max_temp, thermal.avg_temp,
                      relay_state ? 1 : 0);
    }

    // 5. Đọc & gửi ma trận nhiệt AMG8833 5Hz + tự kích Relay nếu quá nhiệt
    if (now - last_thm_ms >= THERMAL_SEND_MS) {
        last_thm_ms = now;
        digitalWrite(STATUS_LED_PIN, !digitalRead(STATUS_LED_PIN));
        if (thermal.ok) {
            readAMG8833(thermal);
            if (AUTO_THERMAL_ALARM) {
                auto_relay = (thermal.max_temp >= THERMAL_ALARM_C);
                setRelay(manual_relay || auto_relay);
            }
            Serial.print("THM");
            for (int i = 0; i < 64; i++) {
                Serial.printf(",%.2f", thermal.pixels[i]);
            }
            Serial.println();
        }
    }
}


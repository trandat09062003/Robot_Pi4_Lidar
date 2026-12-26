#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "config.h"

// ============================================================================
// DRIVER CẢM BIẾN: MPU6050 (3 TRỤC), AMG8833 (TÙY CHỌN), DÒ LINE 5 KÊNH ADC1
// ============================================================================

struct ImuData {
    bool ok = false;
    float ax_g = 0.0f, ay_g = 0.0f, az_g = 1.0f;     // gia tốc (g) cho Web ESP32
    float ax = 0.0f, ay = 0.0f, az = 9.80665f;       // m/s^2 cho ROS 2 /imu/data_raw
    float gx_dps = 0.0f, gy_dps = 0.0f, gz_dps = 0.0f; // deg/s
    float gx = 0.0f, gy = 0.0f, gz = 0.0f;           // rad/s cho ROS 2
    float gx_offset = 0.0f, gy_offset = 0.0f, gz_offset = 0.0f;
    float roll_deg = 0.0f, pitch_deg = 0.0f;
};

struct ThermalData {
    bool ok = false;
    float pixels[64] = {0};
    float max_temp = 0.0f;
    float avg_temp = 0.0f;
};

inline bool i2cDevicePresent(uint8_t addr) {
    Wire.beginTransmission(addr);
    return (Wire.endTransmission() == 0);
}

// --- MPU6050 ---
inline bool initMPU6050(ImuData& imu) {
    if (!i2cDevicePresent(MPU6050_ADDR)) {
        imu.ok = false;
        return false;
    }

    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x6B); // PWR_MGMT_1
    Wire.write(0x00);
    if (Wire.endTransmission(true) != 0) {
        imu.ok = false;
        return false;
    }

    // DLPF ~44Hz giảm nhiễu rung động cơ
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x1A);
    Wire.write(0x03);
    Wire.endTransmission(true);

    // Gyro +/- 250 dps
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x1B);
    Wire.write(0x00);
    Wire.endTransmission(true);

    // Accel +/- 2g
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x1C);
    Wire.write(0x00);
    Wire.endTransmission(true);

    delay(40);
    long sumX = 0, sumY = 0, sumZ = 0;
    int valid = 0;
    for (int i = 0; i < 200; i++) {
        Wire.beginTransmission(MPU6050_ADDR);
        Wire.write(0x43);
        if (Wire.endTransmission(false) == 0 && Wire.requestFrom((uint8_t)MPU6050_ADDR, (uint8_t)6) == 6) {
            int16_t rawGX = (Wire.read() << 8) | Wire.read();
            int16_t rawGY = (Wire.read() << 8) | Wire.read();
            int16_t rawGZ = (Wire.read() << 8) | Wire.read();
            sumX += rawGX;
            sumY += rawGY;
            sumZ += rawGZ;
            valid++;
        }
        delay(3);
    }

    if (valid > 0) {
        imu.gx_offset = (float)sumX / (float)valid;
        imu.gy_offset = (float)sumY / (float)valid;
        imu.gz_offset = (float)sumZ / (float)valid;
    }
    imu.ok = true;
    return true;
}

inline void readMPU6050(ImuData& imu, float dt, int gyro_z_sign = 1) {
    if (!imu.ok) return;
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x3B);
    if (Wire.endTransmission(false) != 0) return;

    if (Wire.requestFrom((uint8_t)MPU6050_ADDR, (uint8_t)14) == 14) {
        int16_t rawAX = (Wire.read() << 8) | Wire.read();
        int16_t rawAY = (Wire.read() << 8) | Wire.read();
        int16_t rawAZ = (Wire.read() << 8) | Wire.read();
        (void)((Wire.read() << 8) | Wire.read());
        int16_t rawGX = (Wire.read() << 8) | Wire.read();
        int16_t rawGY = (Wire.read() << 8) | Wire.read();
        int16_t rawGZ = (Wire.read() << 8) | Wire.read();

        imu.ax_g = (float)rawAX / 16384.0f;
        imu.ay_g = (float)rawAY / 16384.0f;
        imu.az_g = (float)rawAZ / 16384.0f;

        imu.ax = imu.ax_g * 9.80665f;
        imu.ay = imu.ay_g * 9.80665f;
        imu.az = imu.az_g * 9.80665f;

        imu.gx_dps = ((float)rawGX - imu.gx_offset) / 131.0f;
        imu.gy_dps = ((float)rawGY - imu.gy_offset) / 131.0f;
        imu.gz_dps = (((float)rawGZ - imu.gz_offset) / 131.0f) * (float)gyro_z_sign;

        if (fabsf(imu.gx_dps) < 0.35f) imu.gx_dps = 0.0f;
        if (fabsf(imu.gy_dps) < 0.35f) imu.gy_dps = 0.0f;
        if (fabsf(imu.gz_dps) < 0.35f) imu.gz_dps = 0.0f;

        constexpr float DEG2RAD = PI / 180.0f;
        imu.gx = imu.gx_dps * DEG2RAD;
        imu.gy = imu.gy_dps * DEG2RAD;
        imu.gz = imu.gz_dps * DEG2RAD;

        if (dt > 0.0f && dt < 0.5f) {
            float accRoll  = atan2f(imu.ay_g, imu.az_g) * 180.0f / PI;
            float accPitch = atan2f(-imu.ax_g, sqrtf(imu.ay_g * imu.ay_g + imu.az_g * imu.az_g)) * 180.0f / PI;
            imu.roll_deg  = 0.96f * (imu.roll_deg  + imu.gx_dps * dt) + 0.04f * accRoll;
            imu.pitch_deg = 0.96f * (imu.pitch_deg + imu.gy_dps * dt) + 0.04f * accPitch;
        }
    }
}

// --- AMG8833 (Grid-EYE 8x8 - tùy chọn) ---
inline bool initAMG8833(ThermalData& thm) {
    if (!i2cDevicePresent(AMG8833_ADDR)) {
        thm.ok = false;
        return false;
    }
    Wire.beginTransmission(AMG8833_ADDR);
    Wire.write(0x00); Wire.write(0x00);
    Wire.endTransmission(true);

    Wire.beginTransmission(AMG8833_ADDR);
    Wire.write(0x01); Wire.write(0x3F);
    Wire.endTransmission(true);

    Wire.beginTransmission(AMG8833_ADDR);
    Wire.write(0x02); Wire.write(0x00);
    Wire.endTransmission(true);

    thm.ok = true;
    return true;
}

inline void readAMG8833(ThermalData& thm) {
    if (!thm.ok) return;
    float max_t = -100.0f;
    float sum_t = 0.0f;

    for (int blk = 0; blk < 4; blk++) {
        uint8_t start_reg = 0x80 + blk * 32;
        Wire.beginTransmission(AMG8833_ADDR);
        Wire.write(start_reg);
        if (Wire.endTransmission(false) != 0) return;

        if (Wire.requestFrom((uint8_t)AMG8833_ADDR, (uint8_t)32) == 32) {
            for (int i = 0; i < 16; i++) {
                uint8_t lo = Wire.read();
                uint8_t hi = Wire.read();
                uint16_t raw = ((uint16_t)hi << 8) | lo;
                int16_t sval = (raw & 0x0800) ? (int16_t)(raw | 0xF000) : (int16_t)(raw & 0x0FFF);
                float temp = sval * 0.25f;
                int idx = blk * 16 + i;
                thm.pixels[idx] = temp;
                if (temp > max_t) max_t = temp;
                sum_t += temp;
            }
        }
    }
    thm.max_temp = max_t;
    thm.avg_temp = sum_t / 64.0f;
}

// --- Cảm biến dò line 5 kênh (Analog ADC1) ---
static const int LINE_PINS[5] = {LINE_PIN_1, LINE_PIN_2, LINE_PIN_3, LINE_PIN_4, LINE_PIN_5};

inline void initLineSensor() {
    analogReadResolution(12);
    for (int i = 0; i < 5; i++) {
        pinMode(LINE_PINS[i], INPUT);
    }
}

inline void readLineADC(int out_adc[5]) {
    // Lấy trung bình 4 mẫu ADC1 liên tiếp để lọc nhiễu xung PWM từ cầu H L298N
    for (int i = 0; i < 5; i++) {
        int sum = 0;
        for (int s = 0; s < 4; s++) {
            sum += analogRead(LINE_PINS[i]);
        }
        out_adc[i] = sum >> 2;
    }
}

inline uint8_t computeLineMask(const int adc[5], const int sampleLine[5], const int sampleBg[5],
                               const int thresh[5], uint8_t prevMask = 0, int hyst = 80) {
    uint8_t mask = 0;
    for (int i = 0; i < 5; i++) {
        bool wasOn = (prevMask & (1 << i)) != 0;
        bool onLine;
        if (sampleLine[i] >= sampleBg[i]) {
            int th = wasOn ? (thresh[i] - hyst) : (thresh[i] + hyst);
            onLine = (adc[i] > th);
        } else {
            int th = wasOn ? (thresh[i] + hyst) : (thresh[i] - hyst);
            onLine = (adc[i] < th);
        }
        if (onLine) mask |= (1 << i);
    }
    return mask;
}

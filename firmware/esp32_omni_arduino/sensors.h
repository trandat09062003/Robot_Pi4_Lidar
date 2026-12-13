#pragma once
#include <Arduino.h>
#include <Wire.h>
#include "config.h"

// ============================================================================
// DRIVER NHẸ QUA WIRE.H CHO MPU6050, AMG8833 (8x8 THERMAL) & DÒ LINE 5 KÊNH
// Tự kiểm tra sự hiện diện thiết bị I2C để không treo hệ thống khi test rời
// ============================================================================

struct ImuData {
    bool ok = false;
    float ax = 0, ay = 0, az = 9.80665f; // m/s^2
    float gx = 0, gy = 0, gz = 0;       // rad/s
    float gz_bias = 0;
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
    Wire.write(0x00); // Wake up
    Wire.endTransmission(true);

    // DLPF ~44Hz để lọc nhiễu rung động động cơ
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x1A); // CONFIG
    Wire.write(0x03);
    Wire.endTransmission(true);

    // Hiệu chuẩn nhanh gz_bias khi robot đứng yên (~50 mẫu)
    delay(50);
    double sum_gz = 0.0;
    int valid = 0;
    for (int i = 0; i < 50; i++) {
        Wire.beginTransmission(MPU6050_ADDR);
        Wire.write(0x47); // GYRO_ZOUT_H
        if (Wire.endTransmission(false) == 0 && Wire.requestFrom((uint8_t)MPU6050_ADDR, (uint8_t)2) == 2) {
            int16_t raw_gz = (Wire.read() << 8) | Wire.read();
            sum_gz += (raw_gz / 131.0) * (PI / 180.0);
            valid++;
        }
        delay(4);
    }
    imu.gz_bias = (valid > 0) ? (float)(sum_gz / valid) : 0.0f;
    imu.ok = true;
    return true;
}

inline void readMPU6050(ImuData& imu) {
    if (!imu.ok) return;
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x3B); // ACCEL_XOUT_H
    if (Wire.endTransmission(false) != 0) return;

    if (Wire.requestFrom((uint8_t)MPU6050_ADDR, (uint8_t)14) == 14) {
        int16_t ax_raw = (Wire.read() << 8) | Wire.read();
        int16_t ay_raw = (Wire.read() << 8) | Wire.read();
        int16_t az_raw = (Wire.read() << 8) | Wire.read();
        (void)((Wire.read() << 8) | Wire.read()); // bỏ qua nhiệt độ chip
        int16_t gx_raw = (Wire.read() << 8) | Wire.read();
        int16_t gy_raw = (Wire.read() << 8) | Wire.read();
        int16_t gz_raw = (Wire.read() << 8) | Wire.read();

        const float acc_scale = 9.80665f / 16384.0f;
        const float gyro_scale = (PI / 180.0f) / 131.0f;

        imu.ax = ax_raw * acc_scale;
        imu.ay = ay_raw * acc_scale;
        imu.az = az_raw * acc_scale;
        imu.gx = gx_raw * gyro_scale;
        imu.gy = gy_raw * gyro_scale;
        imu.gz = gz_raw * gyro_scale - imu.gz_bias;
    }
}

// --- AMG8833 (Grid-EYE 8x8) ---
inline bool initAMG8833(ThermalData& thm) {
    if (!i2cDevicePresent(AMG8833_ADDR)) {
        thm.ok = false;
        return false;
    }
    // Normal mode
    Wire.beginTransmission(AMG8833_ADDR);
    Wire.write(0x00);
    Wire.write(0x00);
    Wire.endTransmission(true);

    // Initial reset
    Wire.beginTransmission(AMG8833_ADDR);
    Wire.write(0x01);
    Wire.write(0x3F);
    Wire.endTransmission(true);

    // 10 FPS
    Wire.beginTransmission(AMG8833_ADDR);
    Wire.write(0x02);
    Wire.write(0x00);
    Wire.endTransmission(true);

    thm.ok = true;
    return true;
}

inline void readAMG8833(ThermalData& thm) {
    if (!thm.ok) return;

    float max_t = -100.0f;
    float sum_t = 0.0f;

    // Đọc 4 block, mỗi block 16 pixels (32 bytes) để an toàn với buffer Wire 128B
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

// --- Cảm biến dò line 5 kênh ---
inline void initLineSensor() {
    pinMode(LINE_PIN_1, INPUT);
    pinMode(LINE_PIN_2, INPUT);
    pinMode(LINE_PIN_3, INPUT);
    pinMode(LINE_PIN_4, INPUT);
    pinMode(LINE_PIN_5, INPUT);
}

inline uint8_t readLineMask() {
    const int pins[5] = {LINE_PIN_1, LINE_PIN_2, LINE_PIN_3, LINE_PIN_4, LINE_PIN_5};
    uint8_t mask = 0;
    for (int i = 0; i < 5; i++) {
        int val = digitalRead(pins[i]);
        bool active = LINE_ACTIVE_LOW ? (val == LOW) : (val == HIGH);
        if (active) mask |= (1 << i);
    }
    return mask; // Bit 0 = S1 (trái) ... Bit 4 = S5 (phải)
}


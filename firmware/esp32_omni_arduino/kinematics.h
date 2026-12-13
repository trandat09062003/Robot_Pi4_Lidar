#pragma once
#include <math.h>
#include "config.h"

// ============================================================================
// ĐỘNG HỌC ROBOT OMNI 4 BÁNH (BỐ TRÍ X-CONFIGURATION 45 ĐỘ TẠI 4 GÓC)
// Hệ trục tọa độ chuẩn ROS (REP-103):
//   +X: Tiến về phía trước
//   +Y: Trượt sang trái (strafe left)
//   +Z: Quay ngược chiều kim đồng hồ (CCW)
// ============================================================================

struct ChassisVelocity {
    float vx;   // m/s
    float vy;   // m/s
    float wz;   // rad/s
};

struct WheelSpeeds {
    float fl;   // rad/s (Front-Left)
    float fr;   // rad/s (Front-Right)
    float rl;   // rad/s (Rear-Left)
    float rr;   // rad/s (Rear-Right)
};

// Bán kính hiệu dụng cho mô hình X-Omni 45 độ
constexpr float SQRT2_INV = 0.70710678f;
constexpr float SQRT2_HALF = 0.70710678f;
constexpr float ROBOT_R_EFF = (ROBOT_LX + ROBOT_LY) * SQRT2_INV;

/**
 * Động học nghịch: Từ vận tốc thân xe (vx, vy, wz) -> vận tốc góc 4 bánh (rad/s)
 */
inline WheelSpeeds inverseKinematics(const ChassisVelocity& vel) {
    WheelSpeeds w;
    float v_fl = SQRT2_HALF * (vel.vx - vel.vy) - ROBOT_R_EFF * vel.wz;
    float v_fr = SQRT2_HALF * (vel.vx + vel.vy) + ROBOT_R_EFF * vel.wz;
    float v_rl = SQRT2_HALF * (vel.vx + vel.vy) - ROBOT_R_EFF * vel.wz;
    float v_rr = SQRT2_HALF * (vel.vx - vel.vy) + ROBOT_R_EFF * vel.wz;

    w.fl = v_fl / WHEEL_RADIUS;
    w.fr = v_fr / WHEEL_RADIUS;
    w.rl = v_rl / WHEEL_RADIUS;
    w.rr = v_rr / WHEEL_RADIUS;

    // Giữ tỉ lệ nếu vượt quá MAX_WHEEL_RAD_S
    float max_w = fmaxf(fmaxf(fabsf(w.fl), fabsf(w.fr)), fmaxf(fabsf(w.rl), fabsf(w.rr)));
    if (max_w > MAX_WHEEL_RAD_S && max_w > 0.001f) {
        float scale = MAX_WHEEL_RAD_S / max_w;
        w.fl *= scale;
        w.fr *= scale;
        w.rl *= scale;
        w.rr *= scale;
    }
    return w;
}

/**
 * Động học thuận: Từ vận tốc góc 4 bánh đo từ encoder (rad/s) -> (vx, vy, wz)
 */
inline ChassisVelocity forwardKinematics(const WheelSpeeds& w) {
    float v_fl = w.fl * WHEEL_RADIUS;
    float v_fr = w.fr * WHEEL_RADIUS;
    float v_rl = w.rl * WHEEL_RADIUS;
    float v_rr = w.rr * WHEEL_RADIUS;

    ChassisVelocity vel;
    const float k = 1.41421356f / 4.0f; // sqrt(2) / 4
    vel.vx = k * (v_fl + v_fr + v_rl + v_rr);
    vel.vy = k * (-v_fl + v_fr + v_rl - v_rr);
    vel.wz = (1.0f / (4.0f * ROBOT_R_EFF)) * (-v_fl + v_fr - v_rl + v_rr);
    return vel;
}


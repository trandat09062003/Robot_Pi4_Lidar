#pragma once
#include <math.h>
#include "config.h"

// ============================================================================
// ĐỘNG HỌC ROBOT 2 BÁNH VI SAI (DIFFERENTIAL DRIVE)
// Hệ trục tọa độ chuẩn ROS (REP-103):
//   +X: Tiến về phía trước (m/s)
//   +Y: 0 (xe 2 bánh không trượt ngang)
//   +Z: Quay ngược chiều kim đồng hồ CCW (rad/s) -> Rẽ Trái dương, Rẽ Phải âm
// ============================================================================

struct ChassisVelocity {
    float vx;   // m/s
    float vy;   // m/s (luôn = 0 trên xe 2 bánh)
    float wz;   // rad/s
};

struct WheelLinearSpeeds {
    float left;   // m/s
    float right;  // m/s
};

inline float normalizeAngle(float a) {
    while (a > PI)  a -= 2.0f * PI;
    while (a < -PI) a += 2.0f * PI;
    return a;
}

/**
 * Động học nghịch: Từ (vx, wz) -> vận tốc dài 2 bánh (m/s), giữ tỉ lệ khi bão hòa
 */
inline WheelLinearSpeeds inverseDiffKinematics(float vx, float wz) {
    WheelLinearSpeeds w;
    w.left  = vx - 0.5f * wz * WHEEL_BASE;
    w.right = vx + 0.5f * wz * WHEEL_BASE;

    float max_v = fmaxf(fabsf(w.left), fabsf(w.right));
    if (max_v > MAX_LINEAR_VEL && max_v > 0.001f) {
        float scale = MAX_LINEAR_VEL / max_v;
        w.left  *= scale;
        w.right *= scale;
    }
    return w;
}

/**
 * Động học thuận: Từ vận tốc 2 bánh đo được (m/s) -> (vx, vy=0, wz)
 */
inline ChassisVelocity forwardDiffKinematics(float v_left, float v_right) {
    ChassisVelocity vel;
    vel.vx = 0.5f * (v_left + v_right);
    vel.vy = 0.0f;
    vel.wz = (v_right - v_left) / WHEEL_BASE;
    return vel;
}

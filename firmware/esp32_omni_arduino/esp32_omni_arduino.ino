#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiMulti.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <math.h>
#include "config.h"
#include "kinematics.h"
#include "sensors.h"

// ============================================================================
// FIRMWARE ESP32 ROBOT 2 BÁNH CHỦ ĐỘNG + 2 BÁNH ĐIỀU HƯỚNG (DIFF DRIVE)
// Chân phần cứng theo xe.txt + Giao tiếp Pi 4 (USB Serial / Wi-Fi UDP / UART2)
// Khắc phục triệt để lỗi đi sai hướng, xoay tròn, lệch 1 bên & giật PID
// ============================================================================

struct PIDController {
    float kp, ki, kd;
    float integral;
    float prevError;
    float prevMeas;
    float dFiltered;
    float dAlpha;
    bool  initialized;
    float outMin, outMax, intLimit;

    void init(float p, float i, float d, float minOut, float maxOut, float iLim, float derivAlpha = 0.25f) {
        kp = p; ki = i; kd = d;
        outMin = minOut; outMax = maxOut; intLimit = iLim;
        dAlpha = constrain(derivAlpha, 0.05f, 1.0f);
        reset();
    }

    void reset() {
        integral = 0.0f;
        prevError = 0.0f;
        prevMeas = 0.0f;
        dFiltered = 0.0f;
        initialized = false;
    }

    float compute(float setpoint, float measurement, float dt, bool freezeIntegral = false) {
        if (dt <= 0.0f) return 0.0f;
        float error = setpoint - measurement;

        // Tránh derivative kick ở chu kỳ đầu sau reset() hoặc khi vừa bắt lại vạch line
        float rawDeriv = 0.0f;
        if (!initialized) {
            prevMeas = measurement;
            dFiltered = 0.0f;
            initialized = true;
        } else {
            rawDeriv = -(measurement - prevMeas) / dt;
            dFiltered = dAlpha * rawDeriv + (1.0f - dAlpha) * dFiltered;
        }

        float nextIntegral = integral;
        if (!freezeIntegral) {
            nextIntegral = constrain(integral + error * dt, -intLimit, intLimit);
        }
        float rawOut = kp * error + ki * nextIntegral + kd * dFiltered;
        // Anti-windup: chỉ tích phân khi đầu ra chưa bão hòa cùng chiều với sai số
        bool satHigh = (rawOut > outMax) && (error > 0.0f);
        bool satLow  = (rawOut < outMin) && (error < 0.0f);
        if (!freezeIntegral && !satHigh && !satLow) {
            integral = nextIntegral;
        }
        prevMeas = measurement;
        prevError = error;
        float out = kp * error + ki * integral + kd * dFiltered;
        return constrain(out, outMin, outMax);
    }

    float computeAngleError(float angleError, float angularRateMeas, float dt) {
        if (dt <= 0.0f) return 0.0f;
        float nextIntegral = constrain(integral + angleError * dt, -intLimit, intLimit);
        float rawOut = kp * angleError + ki * nextIntegral - kd * angularRateMeas;
        bool satHigh = (rawOut > outMax) && (angleError > 0.0f);
        bool satLow  = (rawOut < outMin) && (angleError < 0.0f);
        if (!satHigh && !satLow) {
            integral = nextIntegral;
        }
        prevError = angleError;
        float out = kp * angleError + ki * integral - kd * angularRateMeas;
        return constrain(out, outMin, outMax);
    }
};

enum ControlMode {
    MODE_MANUAL   = 1,
    MODE_LINE     = 2,
    MODE_WAYPOINT = 3,
    MODE_ROS_CMD  = 4
};

PIDController pidVelL, pidVelR, pidYaw, pidDist, pidLine;
Preferences prefs;

// Hướng Motor, Encoder & Gyro (lưu NVS Flash, đảo ngay trên Web nếu lệch chiều)
int motorLeftDirSign  = MOTOR_L_DIR_DEF;
int motorRightDirSign = MOTOR_R_DIR_DEF;
volatile int encLeftDirSign  = ENC_L_DIR_DEF;
volatile int encRightDirSign = ENC_R_DIR_DEF;
int gyroZDirSign      = GYRO_Z_DIR_DEF;
int minPwmDrive       = MIN_PWM_DRIVE_DEF;
int motorTrimPct      = 0;      // -30..+30 (% bù lệch tốc độ Trái/Phải)

bool useVelPid        = true;
bool straightAssist   = false;  // Mặc định TẮT để tránh tự xoay nếu MPU đặt ngược trục
bool gyroAutoDisabled = false;
bool rosWasStraight   = false;
int  rosPrevDirSign   = 0;

ControlMode currentMode = MODE_MANUAL;
char manualDir        = 'S';
int  manualPct        = 80;
float holdTargetYaw   = 0.0f;

// Trạng thái dò line & waypoint
unsigned long lineLostSinceMs = 0;
int  lastLineTurnSign = 1;      // Ghi nhớ chiều rẽ cuối cùng khi mất vạch giữa đường
bool wpTurningInPlace = false;

// Test từng bánh độc lập (tránh nhầm chân hoặc lệch lực L298N)
int testWheelSide = 0;  // 0=off, 1=Left, 2=Right
int testWheelDir  = 0;  // +1=Tiến, -1=Lùi
unsigned long testWheelUntilMs = 0;

// Encoder counts (bảo vệ critical section an toàn 2 core ESP32)
portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;
volatile long encLeftCount  = 0;
volatile long encRightCount = 0;
long prevEncLeft  = 0;
long prevEncRight = 0;

float measVelL = 0.0f, measVelR = 0.0f;
float cmdVelL  = 0.0f, cmdVelR  = 0.0f;
float targetRosVx = 0.0f, targetRosWz = 0.0f;

// Trạng thái xung kích thắng ma sát tĩnh (kickstart) khi bắt đầu chạy hoặc đảo chiều quay
unsigned long kickUntilMsL = 0, kickUntilMsR = 0;
int kickSignL = 0, kickSignR = 0;
bool prevTurningInPlace = false;
float turnStallMsL = 0.0f, turnStallMsR = 0.0f;

// Bảo vệ mất xung / ngược pha Encoder để không gây xoay tròn
float stuckMsL = 0.0f, stuckMsR = 0.0f;
float revMsL   = 0.0f, revMsR   = 0.0f;
bool encWarnL  = false, encWarnR = false;
bool encMissL  = false, encMissR = false;

// Odometry & Cảm biến
ImuData imu;
ThermalData thermal;
float yawRad = 0.0f, yawDeg = 0.0f;
float posX   = 0.0f, posY   = 0.0f;

float targetX = 1.0f, targetY = 0.0f;
bool  goalReached = false;

int lineADC[5]    = {0, 0, 0, 0, 0};
int sampleLine[5] = {3000, 3000, 3000, 3000, 3000};
int sampleBg[5]   = {1000, 1000, 1000, 1000, 1000};
int threshLine[5] = {2000, 2000, 2000, 2000, 2000};
uint8_t lastLineMask = 0;
float lastLineErr = 0.0f;

bool obstacleAlert = false;
bool manualAlert   = false;

unsigned long lastControlUs   = 0;
unsigned long lastTelMs       = 0;
unsigned long lastThmMs       = 0;
unsigned long lastCmdMs       = 0;
unsigned long lastWebManualMs = 0;
unsigned long lastSerialRxMs  = 0;
unsigned long lastUdpPeerMs   = 0;
unsigned long lastWifiRetryMs = 0;
unsigned long lastWifiLogMs   = 0;

String serialBuf;
String uart2Buf;

WiFiMulti wifiMulti;
WiFiUDP udp;
WebServer httpServer(ESP32_HTTP_PORT);
IPAddress piUdpIp;
uint16_t piUdpPort = 0;
bool hasPiPeer = false;
bool netServicesStarted = false;
bool apModeActive = false;

// ============================================================================
// NGẮT ENCODER VUÔNG PHA (A + B) & PWM L298N
// ============================================================================
void IRAM_ATTR isrEncLeft() {
    int a = digitalRead(ENC_L_A);
    int b = digitalRead(ENC_L_B);
    portENTER_CRITICAL_ISR(&encMux);
    encLeftCount += (a == b) ? encLeftDirSign : -encLeftDirSign;
    portEXIT_CRITICAL_ISR(&encMux);
}

void IRAM_ATTR isrEncRight() {
    int a = digitalRead(ENC_R_A);
    int b = digitalRead(ENC_R_B);
    portENTER_CRITICAL_ISR(&encMux);
    encRightCount += (a == b) ? encRightDirSign : -encRightDirSign;
    portEXIT_CRITICAL_ISR(&encMux);
}

inline void setupPWM() {
#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
    ledcAttach(ENA_PIN, PWM_FREQ, PWM_RES_BITS);
    ledcAttach(ENB_PIN, PWM_FREQ, PWM_RES_BITS);
#else
    ledcSetup(0, PWM_FREQ, PWM_RES_BITS);
    ledcSetup(1, PWM_FREQ, PWM_RES_BITS);
    ledcAttachPin(ENA_PIN, 0);
    ledcAttachPin(ENB_PIN, 1);
#endif
}

inline void writePWM(int pin, int channel, int duty) {
    duty = constrain(duty, 0, PWM_MAX);
#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
    (void)channel;
    ledcWrite(pin, duty);
#else
    ledcWrite(channel, duty);
#endif
}

// Mô hình nghịch động cơ tuyến tính hóa: bù ma sát tĩnh tăng dần liên tục từ 0..VEL_FF_RAMP_SPEED
// để tránh nhảy vọt PWM khi chạy chậm và giữ tuyến tính cho vòng PID.
float wheelVelocityToFF(float v, float trimScale, bool isTurningInPlace) {
    float magV = fabsf(v);
    if (magV < CTRL_STOP_DEADBAND) return 0.0f;
    float sign = (v > 0.0f) ? 1.0f : -1.0f;
    int baseMin = isTurningInPlace ? max(minPwmDrive, MIN_PWM_TURN_DEF) : minPwmDrive;
    float minP = (float)constrain(baseMin, 0, 210);
    float ramp = constrain(magV / VEL_FF_RAMP_SPEED, 0.0f, 1.0f);
    float ff   = (minP * ramp) + (magV / MAX_LINEAR_VEL) * ((float)PWM_MAX - minP);
    return sign * constrain(ff * trimScale, 0.0f, (float)PWM_MAX);
}

void setMotorPWM(int leftPwm, int rightPwm) {
    leftPwm  = constrain(leftPwm, -PWM_MAX, PWM_MAX) * motorLeftDirSign;
    rightPwm = constrain(rightPwm, -PWM_MAX, PWM_MAX) * motorRightDirSign;

    // Bánh Trái (ENA, IN1, IN2)
    if (leftPwm > 0) {
        digitalWrite(IN1_PIN, LOW);
        digitalWrite(IN2_PIN, HIGH);
        writePWM(ENA_PIN, 0, leftPwm);
    } else if (leftPwm < 0) {
        digitalWrite(IN1_PIN, HIGH);
        digitalWrite(IN2_PIN, LOW);
        writePWM(ENA_PIN, 0, -leftPwm);
    } else {
        digitalWrite(IN1_PIN, LOW);
        digitalWrite(IN2_PIN, LOW);
        writePWM(ENA_PIN, 0, 0);
    }

    // Bánh Phải (ENB, IN3, IN4)
    if (rightPwm > 0) {
        digitalWrite(IN3_PIN, HIGH);
        digitalWrite(IN4_PIN, LOW);
        writePWM(ENB_PIN, 1, rightPwm);
    } else if (rightPwm < 0) {
        digitalWrite(IN3_PIN, LOW);
        digitalWrite(IN4_PIN, HIGH);
        writePWM(ENB_PIN, 1, -rightPwm);
    } else {
        digitalWrite(IN3_PIN, LOW);
        digitalWrite(IN4_PIN, LOW);
        writePWM(ENB_PIN, 1, 0);
    }
}

void stopAllMotors() {
    cmdVelL = 0.0f;
    cmdVelR = 0.0f;
    targetRosVx = 0.0f;
    targetRosWz = 0.0f;
    rosWasStraight = false;
    rosPrevDirSign = 0;
    wpTurningInPlace = false;
    lineLostSinceMs = 0;
    stuckMsL = stuckMsR = 0.0f;
    revMsL   = revMsR   = 0.0f;
    kickUntilMsL = kickUntilMsR = 0;
    kickSignL = kickSignR = 0;
    prevTurningInPlace = false;
    turnStallMsL = turnStallMsR = 0.0f;
    pidVelL.reset();
    pidVelR.reset();
    pidYaw.reset();
    pidDist.reset();
    pidLine.reset();
    setMotorPWM(0, 0);
}

// ============================================================================
// LƯU / NẠP CẤU HÌNH CHIỀU QUAY, PID & HIỆU CHUẨN LINE VÀO NVS FLASH
// ============================================================================
void saveDirectionPrefs() {
    prefs.begin("robot_cfg", false);
    prefs.putInt("mL", motorLeftDirSign);
    prefs.putInt("mR", motorRightDirSign);
    prefs.putInt("eL", (int)encLeftDirSign);
    prefs.putInt("eR", (int)encRightDirSign);
    prefs.putInt("gZ", gyroZDirSign);
    prefs.putInt("minP", minPwmDrive);
    prefs.putInt("trim", motorTrimPct);
    prefs.putBool("vPid", useVelPid);
    prefs.end();
}

void savePidPrefs() {
    prefs.begin("robot_cfg", false);
    prefs.putFloat("vkp", pidVelL.kp);
    prefs.putFloat("vki", pidVelL.ki);
    prefs.putFloat("vkd", pidVelL.kd);
    prefs.putFloat("ykp", pidYaw.kp);
    prefs.putFloat("yki", pidYaw.ki);
    prefs.putFloat("ykd", pidYaw.kd);
    prefs.putFloat("lkp", pidLine.kp);
    prefs.putFloat("lki", pidLine.ki);
    prefs.putFloat("lkd", pidLine.kd);
    prefs.putInt("minP", minPwmDrive);
    prefs.end();
}

void saveLineCalPrefs() {
    prefs.begin("robot_cfg", false);
    prefs.putBytes("sLine", sampleLine, sizeof(sampleLine));
    prefs.putBytes("sBg",   sampleBg,   sizeof(sampleBg));
    prefs.putBytes("tLine", threshLine, sizeof(threshLine));
    prefs.end();
}

void loadDirectionPrefs() {
    prefs.begin("robot_cfg", true);
    motorLeftDirSign  = (prefs.getInt("mL", MOTOR_L_DIR_DEF) >= 0) ? 1 : -1;
    motorRightDirSign = (prefs.getInt("mR", MOTOR_R_DIR_DEF) >= 0) ? 1 : -1;
    encLeftDirSign    = (prefs.getInt("eL", ENC_L_DIR_DEF) >= 0) ? 1 : -1;
    encRightDirSign   = (prefs.getInt("eR", ENC_R_DIR_DEF) >= 0) ? 1 : -1;
    gyroZDirSign      = (prefs.getInt("gZ", GYRO_Z_DIR_DEF) >= 0) ? 1 : -1;
    minPwmDrive       = constrain(prefs.getInt("minP", MIN_PWM_DRIVE_DEF), 0, 200);
    motorTrimPct      = constrain(prefs.getInt("trim", 0), -30, 30);
    useVelPid         = prefs.getBool("vPid", true);
    if (prefs.getBytesLength("sLine") == sizeof(sampleLine)) {
        prefs.getBytes("sLine", sampleLine, sizeof(sampleLine));
    }
    if (prefs.getBytesLength("sBg") == sizeof(sampleBg)) {
        prefs.getBytes("sBg", sampleBg, sizeof(sampleBg));
    }
    if (prefs.getBytesLength("tLine") == sizeof(threshLine)) {
        prefs.getBytes("tLine", threshLine, sizeof(threshLine));
    }
    prefs.end();
}

void loadPidPrefs() {
    prefs.begin("robot_cfg", true);
    pidVelL.kp = pidVelR.kp = prefs.getFloat("vkp", VEL_KP_DEF);
    pidVelL.ki = pidVelR.ki = prefs.getFloat("vki", VEL_KI_DEF);
    pidVelL.kd = pidVelR.kd = prefs.getFloat("vkd", VEL_KD_DEF);
    pidYaw.kp  = prefs.getFloat("ykp", YAW_KP_DEF);
    pidYaw.ki  = prefs.getFloat("yki", YAW_KI_DEF);
    pidYaw.kd  = prefs.getFloat("ykd", YAW_KD_DEF);
    pidLine.kp = prefs.getFloat("lkp", LINE_KP_DEF);
    pidLine.ki = prefs.getFloat("lki", LINE_KI_DEF);
    pidLine.kd = prefs.getFloat("lkd", LINE_KD_DEF);
    prefs.end();
}

// ============================================================================
// CẬP NHẬT ODOMETRY & CẢM BIẾN
// ============================================================================
void updateOdometryAndSensors(float dt) {
    readMPU6050(imu, dt, gyroZDirSign);

    portENTER_CRITICAL(&encMux);
    long curL = encLeftCount;
    long curR = encRightCount;
    portEXIT_CRITICAL(&encMux);

    long dTicksL = curL - prevEncLeft;
    long dTicksR = curR - prevEncRight;
    prevEncLeft  = curL;
    prevEncRight = curR;

    float dDistL = (float)dTicksL * METERS_PER_TICK;
    float dDistR = (float)dTicksR * METERS_PER_TICK;

    float rawVelL = dDistL / dt;
    float rawVelR = dDistR / dt;
    measVelL = 0.50f * measVelL + 0.50f * rawVelL;
    measVelR = 0.50f * measVelR + 0.50f * rawVelR;

    // Cập nhật góc Yaw: ưu tiên Gyro Z nếu có MPU6050, fallback dùng vi sai 2 encoder
    float dYaw = imu.ok ? (imu.gz * dt) : ((dDistR - dDistL) / WHEEL_BASE);
    float dCenter = 0.5f * (dDistL + dDistR);

    // Tích phân Odometry cung tròn chính xác (RK2+ chuẩn ros2_control / TurtleBot3)
    integratePoseRK2(posX, posY, yawRad, dCenter, dYaw);
    yawDeg = yawRad * 180.0f / PI;

    readLineADC(lineADC);
    lastLineMask = computeLineMask(lineADC, sampleLine, sampleBg, threshLine, lastLineMask, 80);
}

// ============================================================================
// VÒNG TRONG: PID VẬN TỐC 2 BÁNH (SLEW BẤT ĐỐI XỨNG + FF TUYẾN TÍNH + BẢO VỆ ENCODER)
// ============================================================================
float slewTowardAsym(float current, float target, float accel, float decel, float dt) {
    float diff = target - current;
    bool accelerating = (fabsf(target) > fabsf(current)) && (target * current >= 0.0f);
    float maxDelta = (accelerating ? accel : decel) * dt;
    if (diff > maxDelta)  return current + maxDelta;
    if (diff < -maxDelta) return current - maxDelta;
    return target;
}

void updateEncoderHealth(float slewCmdV, float measV, float& stuckMs, float& revMs,
                         bool& encWarn, bool& encMiss, float dt) {
    if (fabsf(slewCmdV) < 0.08f) {
        stuckMs = 0.0f;
        revMs = 0.0f;
        encWarn = false;
        encMiss = false;
        return;
    }

    // Chỉ báo mất xung khi lệnh đã đủ lớn (>0.10 m/s) mà encoder đứng im > 500ms
    if (fabsf(slewCmdV) > 0.10f && fabsf(measV) < 0.008f) {
        stuckMs += dt * 1000.0f;
    } else {
        stuckMs = 0.0f;
    }

    // Chỉ báo ngược pha khi cả lệnh đã slew và tốc độ đo đều rõ rệt ngược dấu > 350ms
    bool oppSign = (slewCmdV > 0.08f && measV < -0.03f) ||
                   (slewCmdV < -0.08f && measV > 0.03f);
    if (oppSign) {
        revMs += dt * 1000.0f;
    } else {
        revMs = 0.0f;
    }

    encMiss = (stuckMs > 500.0f);
    encWarn = (revMs > 350.0f);
}

int computeSingleWheelPWM(float targetV, float& slewCmdV, float measV,
                          PIDController& pid, float trimScale, bool forceOpenLoop,
                          bool isTurningInPlace, bool enterTurnInPlace,
                          unsigned long& kickUntilMs, int& kickSign, float& turnStallMs, float dt) {
    float clampedTarget = constrain(targetV, -MAX_LINEAR_VEL, MAX_LINEAR_VEL);
    unsigned long nowMs = millis();

    // Giảm tốc êm về 0 thay vì giật ngắt PWM đột ngột (dừng khẩn cấp sẽ gọi stopAllMotors trực tiếp)
    if (fabsf(clampedTarget) < CTRL_STOP_DEADBAND) {
        slewCmdV = slewTowardAsym(slewCmdV, 0.0f, MAX_WHEEL_ACCEL, MAX_WHEEL_DECEL, dt);
        kickUntilMs = 0;
        kickSign = 0;
        turnStallMs = 0.0f;
        if (fabsf(slewCmdV) < CTRL_STOP_DEADBAND) {
            slewCmdV = 0.0f;
            pid.reset();
            return 0;
        }
    } else {
        int tgtSign = (clampedTarget > 0.0f) ? 1 : -1;
        bool startingFromRest = (fabsf(slewCmdV) < 0.03f && fabsf(measV) < 0.04f);
        bool reversing = (slewCmdV > CTRL_STOP_DEADBAND && clampedTarget < -CTRL_STOP_DEADBAND) ||
                         (slewCmdV < -CTRL_STOP_DEADBAND && clampedTarget > CTRL_STOP_DEADBAND);
        if (startingFromRest || reversing || enterTurnInPlace) {
            pid.reset();
            kickSign = tgtSign;
            kickUntilMs = nowMs + KICK_DURATION_MS;
            if (reversing) {
                // Nhảy qua 0 ngay khi đảo chiều để xung kích phát đủ lực tức thì (không bị kẹp về 0 PWM)
                slewCmdV = 0.0f;
            }
            if (enterTurnInPlace) {
                turnStallMs = 0.0f;
            }
        }
        slewCmdV = slewTowardAsym(slewCmdV, clampedTarget, MAX_WHEEL_ACCEL, MAX_WHEEL_DECEL, dt);
    }

    float ff = wheelVelocityToFF(slewCmdV, trimScale, isTurningInPlace);
    float u = ff;
    bool kickActive = (kickSign != 0) && ((long)(kickUntilMs - nowMs) > 0);

    // Tự động tăng lực khi quay tại chỗ mà bánh vẫn kẹt/đứng im (thắng ma sát bánh tự lựa)
    if (isTurningInPlace && fabsf(clampedTarget) >= CTRL_STOP_DEADBAND && fabsf(measV) < 0.015f) {
        turnStallMs = fminf(turnStallMs + dt * 1000.0f, 1000.0f);
    } else {
        turnStallMs = 0.0f;
    }

    if (!useVelPid || forceOpenLoop) {
        // Đối xứng cả 2 bánh: nếu 1 encoder lỗi/ngược -> chạy thuần feed-forward cho CẢ 2 bánh!
        pid.reset();
    } else {
        // Đóng băng tích phân trong lúc xung kích để tránh windup/vọt lố
        float pidOut = pid.compute(slewCmdV, measV, dt, kickActive);
        u = ff + pidOut;
    }

    // Áp xung kích khởi động thắng ma sát tĩnh (đặc biệt mạnh tối đa khi quay tại chỗ)
    if (kickActive && fabsf(clampedTarget) >= CTRL_STOP_DEADBAND) {
        float kickMin = (float)(isTurningInPlace ? KICK_PWM_TURN : KICK_PWM_DRIVE) * trimScale;
        kickMin = constrain(kickMin, 0.0f, (float)PWM_MAX);
        if (fabsf(u) < kickMin || (u * (float)kickSign < 0.0f)) {
            u = (float)kickSign * kickMin;
        }
    } else if (!kickActive) {
        kickSign = 0;
        // Nếu hết xung kích mà quay tại chỗ vẫn bị kẹt > 120ms -> đẩy bù lực dần lên 255 PWM
        if (isTurningInPlace && turnStallMs > 120.0f && fabsf(clampedTarget) >= CTRL_STOP_DEADBAND) {
            int tgtSign = (clampedTarget > 0.0f) ? 1 : -1;
            float boost = fminf((turnStallMs - 120.0f) * 0.25f, (float)PWM_MAX);
            float minTurn = constrain((float)MIN_PWM_TURN_DEF + boost, 0.0f, (float)PWM_MAX);
            if (fabsf(u) < minTurn) {
                u = (float)tgtSign * minTurn;
            }
        }
    }

    // Không cho PID đảo ngược chiều quay so với lệnh đang chạy (trừ khi đang xung kích đảo chiều)
    if (!kickActive) {
        if (slewCmdV > CTRL_STOP_DEADBAND && u < 0.0f)  u = 0.0f;
        if (slewCmdV < -CTRL_STOP_DEADBAND && u > 0.0f) u = 0.0f;
    }

    return (int)roundf(constrain(u, -(float)PWM_MAX, (float)PWM_MAX));
}

void setRobotTwist(float linearV, float angularW, float dt) {
    WheelLinearSpeeds w = inverseDiffKinematics(linearV, angularW);
    bool isTurningInPlace = (fabsf(linearV) < 0.05f && fabsf(angularW) > 0.15f);
    bool enterTurnInPlace = isTurningInPlace && !prevTurningInPlace;
    prevTurningInPlace = isTurningInPlace;
    // Trim CHỈ bù lực Feed-Forward (cân bằng ma sát/sụt áp 2 motor)
    // Không làm lệch vận tốc đặt khi PID đóng vòng!
    float trimL = constrain(1.0f - (motorTrimPct * 0.005f), 0.70f, 1.30f);
    float trimR = constrain(1.0f + (motorTrimPct * 0.005f), 0.70f, 1.30f);

    // Kiểm tra sức khỏe encoder dựa trên vận tốc ĐÃ SLEW (tránh báo giả khi đổi hướng đột ngột)
    updateEncoderHealth(cmdVelL, measVelL, stuckMsL, revMsL, encWarnL, encMissL, dt);
    updateEncoderHealth(cmdVelR, measVelR, stuckMsR, revMsR, encWarnR, encMissR, dt);

    // Nếu MỘT trong hai encoder lỗi/mất xung/ngược chiều -> tắt PID trên CẢ 2 bánh để tránh quay tròn
    bool forceOpenLoop = encWarnL || encWarnR || encMissL || encMissR;

    int pwmL = computeSingleWheelPWM(w.left,  cmdVelL, measVelL, pidVelL, trimL, forceOpenLoop, isTurningInPlace, enterTurnInPlace, kickUntilMsL, kickSignL, turnStallMsL, dt);
    int pwmR = computeSingleWheelPWM(w.right, cmdVelR, measVelR, pidVelR, trimR, forceOpenLoop, isTurningInPlace, enterTurnInPlace, kickUntilMsR, kickSignR, turnStallMsR, dt);
    setMotorPWM(pwmL, pwmR);
}

float computeStraightAssistW(float dt) {
    if (!straightAssist || !imu.ok) return 0.0f;
    float yawErr = normalizeAngle(holdTargetYaw - yawRad);
    if (fabsf(yawErr) > 0.55f) {
        // Tự ngắt nếu góc lệch vọt > 31° (dấu hiệu MPU6050 ngược trục gây phản hồi dương)
        straightAssist = false;
        gyroAutoDisabled = true;
        pidYaw.reset();
        return 0.0f;
    }
    return pidYaw.computeAngleError(yawErr, imu.gz, dt);
}

// ============================================================================
// CÁC CHẾ ĐỘ ĐIỀU KHIỂN
// ============================================================================
void runManualMode(float dt) {
    if (manualDir != 'S' && (millis() - lastWebManualMs > WEB_MANUAL_MS)) {
        manualDir = 'S';
        setRobotTwist(0.0f, 0.0f, dt);
        return;
    }

    float scale = (float)manualPct / 100.0f;
    float vRef  = MAX_LINEAR_VEL * scale;
    float wRef  = MAX_ANGULAR_VEL * scale;

    if (manualDir == 'F') {
        setRobotTwist(vRef, computeStraightAssistW(dt), dt);
    } else if (manualDir == 'B') {
        setRobotTwist(-vRef, computeStraightAssistW(dt), dt);
    } else if (manualDir == 'L') {
        setRobotTwist(0.0f, wRef, dt);
    } else if (manualDir == 'R') {
        setRobotTwist(0.0f, -wRef, dt);
    } else {
        setRobotTwist(0.0f, 0.0f, dt);
    }
}

void runLineMode(float dt) {
    const float weights[5] = {-2.0f, -1.0f, 0.0f, 1.0f, 2.0f};
    float weightedSum = 0.0f;
    int activeCount = 0;

    for (int i = 0; i < 5; i++) {
        if (lastLineMask & (1 << i)) {
            weightedSum += weights[i];
            activeCount++;
        }
    }

    float baseV = MAX_LINEAR_VEL * ((float)manualPct / 100.0f) * 0.55f;
    if (activeCount > 0) {
        lineLostSinceMs = 0;
        float error = weightedSum / (float)activeCount;
        lastLineErr = error;
        if (fabsf(error) > 0.2f) {
            lastLineTurnSign = (error > 0.0f) ? -1 : 1;
        }
        float angularW = pidLine.compute(0.0f, error, dt);
        float absErr = fabsf(error);
        // Giảm tốc độ tiến liên tục theo độ cong (chuẩn Pololu / AGV, không giật ở ngưỡng cứng)
        float speedFactor = constrain(1.0f - 0.42f * absErr, 0.18f, 1.0f);
        setRobotTwist(baseV * speedFactor, angularW, dt);
    } else {
        // Mất vạch: reset PID (tránh derivative kick khi bắt lại vạch),
        // đi thẳng qua khe đứt ngắn (<220ms), sau đó xoay tìm line theo chiều cuối (<2.8s), rồi dừng an toàn
        pidLine.reset();
        unsigned long now = millis();
        if (lineLostSinceMs == 0) lineLostSinceMs = now;
        unsigned long lostMs = now - lineLostSinceMs;

        if (lostMs < 220 && fabsf(lastLineErr) < 0.9f) {
            setRobotTwist(baseV * 0.5f, 0.0f, dt);
        } else if (lostMs < 2800) {
            setRobotTwist(0.0f, (float)lastLineTurnSign * 1.45f, dt);
        } else {
            setRobotTwist(0.0f, 0.0f, dt);
        }
    }
}

void runWaypointMode(float dt) {
    float dx = targetX - posX;
    float dy = targetY - posY;
    float dist = sqrtf(dx * dx + dy * dy);

    if (dist <= GOAL_TOLERANCE) {
        stopAllMotors();
        goalReached = true;
        currentMode = MODE_MANUAL;
        manualDir = 'S';
        return;
    }

    float desiredYaw = atan2f(dy, dx);
    float angleErr   = normalizeAngle(desiredYaw - yawRad);
    float angularW   = pidYaw.computeAngleError(angleErr, imu.ok ? imu.gz : 0.0f, dt);

    // Hysteresis tránh giật qua lại giữa xoay tại chỗ và chạy thẳng
    if (fabsf(angleErr) > 0.45f) {
        wpTurningInPlace = true;
    } else if (fabsf(angleErr) < 0.18f) {
        wpTurningInPlace = false;
    }

    if (wpTurningInPlace) {
        pidDist.reset();
        // Xoay mượt theo tỷ lệ sai số góc, không ép tối thiểu quá lớn gây vọt lố
        float magW = constrain(fabsf(angularW), 0.55f, 2.00f);
        setRobotTwist(0.0f, (angleErr > 0.0f) ? magW : -magW, dt);
        return;
    }

    // Biên dạng giảm tốc mượt sqrt(2 * a_decel * dist) chuẩn Nav2 RPP tránh lố đích / quay vòng
    float maxV = MAX_LINEAR_VEL * ((float)manualPct / 100.0f);
    float vBrake = sqrtf(2.0f * WAYPOINT_MAX_DECEL * dist);
    float vProp  = pidDist.kp * dist;
    float linearV = fminf(maxV, fminf(vBrake, vProp));
    linearV = fmaxf(linearV, 0.06f) * fmaxf(0.0f, cosf(angleErr));
    setRobotTwist(linearV, angularW, dt);
}

// ============================================================================
// XỬ LÝ LỆNH TỪ PI 4 (SERIAL / UDP / UART2)
// ============================================================================
void applyRosVelocityCommand(float vx, float wz) {
    currentMode = MODE_ROS_CMD;
    manualDir = 'S';
    targetRosVx = vx;
    targetRosWz = wz;
    lastCmdMs = millis();
}

void handleCommandLine(const String& line) {
    if (line.startsWith("CMD,")) {
        float vx = 0.0f, vy = 0.0f, wz = 0.0f;
        if (sscanf(line.c_str() + 4, "%f,%f,%f", &vx, &vy, &wz) == 3) {
            (void)vy; // Xe 2 bánh bỏ qua thành phần ngang vy
            applyRosVelocityCommand(vx, wz);
        }
    } else if (line.startsWith("$CMD,")) {
        // Hỗ trợ định dạng cũ của xe.txt ($CMD,vx,wz,alert)
        float vx = 0.0f, wz = 0.0f;
        int alertFlag = 0;
        if (sscanf(line.c_str() + 5, "%f,%f,%d", &vx, &wz, &alertFlag) >= 2) {
            obstacleAlert = (alertFlag == 1);
            applyRosVelocityCommand(vx, wz);
        }
    } else if (line.startsWith("RLY,")) {
        int val = atoi(line.c_str() + 4);
        manualAlert = (val != 0);
        if (val == 0) obstacleAlert = false;
    } else if (line.startsWith("PID,")) {
        float kp, ki, kd;
        if (sscanf(line.c_str() + 4, "%f,%f,%f", &kp, &ki, &kd) == 3) {
            pidVelL.kp = pidVelR.kp = kp;
            pidVelL.ki = pidVelR.ki = ki;
            pidVelL.kd = pidVelR.kd = kd;
            pidVelL.reset();
            pidVelR.reset();
        }
    } else if (line.startsWith("DIR,")) {
        int mL = 1, mR = 1, eL = -1, eR = 1, gZ = 1;
        int n = sscanf(line.c_str() + 4, "%d,%d,%d,%d,%d", &mL, &mR, &eL, &eR, &gZ);
        if (n >= 4) {
            motorLeftDirSign  = (mL >= 0) ? 1 : -1;
            motorRightDirSign = (mR >= 0) ? 1 : -1;
            encLeftDirSign    = (eL >= 0) ? 1 : -1;
            encRightDirSign   = (eR >= 0) ? 1 : -1;
            if (n == 5) gyroZDirSign = (gZ >= 0) ? 1 : -1;
            pidVelL.reset();
            pidVelR.reset();
            saveDirectionPrefs();
        }
    } else if (line == "HB") {
        // Heartbeat giữ kết nối UDP với Pi mà không chiếm quyền điều khiển Web ESP32
        return;
    } else if (line == "RST") {
        posX = posY = yawRad = yawDeg = holdTargetYaw = 0.0f;
        portENTER_CRITICAL(&encMux);
        encLeftCount = encRightCount = 0;
        portEXIT_CRITICAL(&encMux);
        prevEncLeft = prevEncRight = 0;
    } else if (line == "IP" || line == "NET") {
        if (WiFi.status() == WL_CONNECTED) {
            Serial.printf("NET,READY,%s,%s,http://%s.local\n",
                          WiFi.SSID().c_str(),
                          WiFi.localIP().toString().c_str(),
                          ESP32_MDNS_NAME);
        } else {
            Serial.printf("NET,AP,%s,%s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
        }
    }
}

void sendPacketToOutputs(const char* data, size_t len) {
    Serial.write((const uint8_t*)data, len);
    if (WIFI_ENABLED && netServicesStarted && WiFi.status() == WL_CONNECTED &&
        hasPiPeer && (millis() - lastUdpPeerMs < 5000)) {
        udp.beginPacket(piUdpIp, piUdpPort);
        udp.write((const uint8_t*)data, len);
        udp.endPacket();
    }
}

// ============================================================================
// GIAO DIỆN WEB TRỰC TIẾP TRÊN ESP32 (ĐIỀU KHIỂN + HIỆU CHỈNH CHIỀU QUAY)
// ============================================================================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no">
<title>ESP32 2-Wheel PID Controller</title>
<style>
  * { box-sizing: border-box; -webkit-user-select: none; user-select: none; -webkit-tap-highlight-color: transparent; }
  input { -webkit-user-select: text; user-select: text; }
  body { font-family: system-ui, Arial, sans-serif; background: #0f172a; color: #f8fafc; margin: 0; padding: 12px; }
  .wrap { max-width: 560px; margin: 0 auto; }
  .card { background: #1e293b; border: 1px solid #334155; border-radius: 12px; padding: 12px; margin-bottom: 10px; }
  h2 { margin: 0 0 8px 0; font-size: 15px; color: #38bdf8; }
  .tabs { display: grid; grid-template-columns: repeat(3, 1fr); gap: 6px; }
  .tab-btn { padding: 10px 4px; border: 2px solid #475569; border-radius: 8px; background: #0f172a; color: #cbd5e1; font-weight: bold; font-size: 12px; cursor: pointer; }
  .tab-btn.active { border-color: #22c55e; background: #15803d; color: #fff; }
  .btn-estop { width: 100%; padding: 12px; border: none; border-radius: 8px; background: #dc2626; color: #fff; font-weight: bold; font-size: 14px; cursor: pointer; margin-top: 8px; }
  .dpad { display: grid; grid-template-columns: repeat(3, 1fr); gap: 10px; max-width: 320px; margin: 12px auto; }
  .dpad button { height: 58px; border: none; border-radius: 12px; color: #fff; font-weight: bold; font-size: 15px; cursor: pointer; touch-action: none; }
  .btn-fwd { background: #16a34a; } .btn-back { background: #ea580c; } .btn-turn { background: #2563eb; } .stop-btn { background: #dc2626; }
  .dpad button.active-key { filter: brightness(1.3); transform: scale(0.96); }
  .row { display: flex; gap: 8px; margin-bottom: 8px; flex-wrap: wrap; }
  .row > div { flex: 1; min-width: 120px; }
  .row input { width: 100%; padding: 8px; border-radius: 6px; border: 1px solid #475569; background: #0f172a; color: #fff; font-size: 14px; }
  .btn-action { flex: 1; padding: 10px; border: none; border-radius: 8px; font-weight: bold; font-size: 13px; cursor: pointer; color: #fff; background: #2563eb; }
  .btn-sub { flex: 1; padding: 9px 6px; border: 1px solid #475569; border-radius: 8px; font-weight: bold; font-size: 12px; cursor: pointer; color: #fff; background: #334155; }
  .btn-on { background: #15803d; border-color: #22c55e; } .btn-off { background: #475569; }
  .grid-2 { display: grid; grid-template-columns: repeat(2, 1fr); gap: 8px; text-align: center; }
  .grid-3 { display: grid; grid-template-columns: repeat(3, 1fr); gap: 6px; text-align: center; }
  .box { background: #0f172a; border: 1px solid #334155; padding: 8px 6px; border-radius: 8px; font-size: 12px; }
  .box b { display: block; font-size: 13px; color: #38bdf8; margin-top: 2px; }
  .inv-btn { width: 100%; margin-top: 5px; padding: 6px; border: 1px solid #475569; border-radius: 6px; background: #1e293b; color: #fbbf24; font-size: 11px; font-weight: bold; cursor: pointer; }
  .warn { background: #7f1d1d; border: 1px solid #ef4444; color: #fecaca; padding: 8px; border-radius: 8px; font-size: 12px; margin-bottom: 8px; display: none; }
  .adc-grid { display: grid; grid-template-columns: repeat(5, 1fr); gap: 5px; text-align: center; margin-top: 6px; }
  .adc-card { background: #0f172a; border: 1px solid #334155; padding: 6px 2px; border-radius: 8px; font-size: 11px; }
  .adc-card b { display: block; font-size: 13px; color: #4ade80; }
  .s-btn { width: 100%; padding: 5px 1px; margin-top: 2px; border: none; border-radius: 4px; font-size: 10px; font-weight: bold; cursor: pointer; color: #fff; }
  .pid-row { display: grid; grid-template-columns: 78px repeat(3, 1fr); gap: 5px; align-items: center; margin-bottom: 6px; font-size: 12px; }
  .pid-row input { width: 100%; padding: 6px 4px; border-radius: 5px; border: 1px solid #475569; background: #0f172a; color: #fbbf24; font-size: 13px; text-align: center; }
  .stat { font-size: 12px; margin: 4px 0; color: #cbd5e1; }
</style>
</head>
<body>
<div class="wrap">
  <div class="card">
    <h2>Robot 2 Bánh + Pi 4 (Kiểm tra &amp; Chỉnh hướng)</h2>
    <div class="stat" id="netInfo">Đang kết nối...</div>
    <div class="tabs">
      <button id="tab1" class="tab-btn active" onclick="selectMode(1)">1. Điều khiển tay</button>
      <button id="tab2" class="tab-btn" onclick="selectMode(2)">2. Dò line PID</button>
      <button id="tab3" class="tab-btn" onclick="selectMode(3)">3. Chạy tọa độ</button>
    </div>
    <button class="btn-estop" onclick="emergencyStop()">DỪNG KHẨN CẤP (STOP)</button>
  </div>

  <div id="warnBox" class="warn"></div>

  <div id="panel1" class="card">
    <h2>Chế độ 1: Điều khiển tay</h2>
    <div class="stat">Công suất: <b id="pctVal" style="color:#38bdf8;">80%</b>
      <input type="range" id="pctSlider" min="30" max="100" value="80" style="width:100%;" oninput="pctVal.innerText=this.value+'%'">
    </div>
    <div class="row" style="margin-top:6px;">
      <button id="btnVelPid" class="btn-sub btn-on" onclick="fetch('/toggle_vpid').then(updateStatus)">PID Vận tốc: BẬT</button>
      <button id="btnHold" class="btn-sub btn-off" onclick="fetch('/hold').then(updateStatus)">Giữ thẳng MPU: TẮT</button>
    </div>
    <div class="dpad">
      <div></div>
      <button id="btnF" class="btn-fwd" ontouchstart="startDrive(event,'F')" ontouchend="stopDrive(event)" ontouchcancel="stopDrive(event)" onmousedown="startDrive(event,'F')" onmouseup="stopDrive(event)" onmouseleave="stopDrive(event)">TIẾN</button>
      <div></div>
      <button id="btnL" class="btn-turn" ontouchstart="startDrive(event,'L')" ontouchend="stopDrive(event)" ontouchcancel="stopDrive(event)" onmousedown="startDrive(event,'L')" onmouseup="stopDrive(event)" onmouseleave="stopDrive(event)">RẼ TRÁI</button>
      <button id="btnS" class="stop-btn" ontouchstart="stopDrive(event)" onmousedown="stopDrive(event)">DỪNG</button>
      <button id="btnR" class="btn-turn" ontouchstart="startDrive(event,'R')" ontouchend="stopDrive(event)" ontouchcancel="stopDrive(event)" onmousedown="startDrive(event,'R')" onmouseup="stopDrive(event)" onmouseleave="stopDrive(event)">RẼ PHẢI</button>
      <div></div>
      <button id="btnB" class="btn-back" ontouchstart="startDrive(event,'B')" ontouchend="stopDrive(event)" ontouchcancel="stopDrive(event)" onmousedown="startDrive(event,'B')" onmouseup="stopDrive(event)" onmouseleave="stopDrive(event)">LÙI</button>
      <div></div>
    </div>
  </div>

  <div id="panel2" class="card" style="display:none;">
    <h2>Chế độ 2: Dò line PID &amp; Lấy mẫu 5 mắt</h2>
    <div class="adc-grid">
      <div class="adc-card">S1<b id="a0">0</b><small id="t0">2000</small><button class="s-btn" style="background:#16a34a" onclick="sampleSensor(0,'line')">Line</button><button class="s-btn" style="background:#0284c7" onclick="sampleSensor(0,'bg')">Nền</button></div>
      <div class="adc-card">S2<b id="a1">0</b><small id="t1">2000</small><button class="s-btn" style="background:#16a34a" onclick="sampleSensor(1,'line')">Line</button><button class="s-btn" style="background:#0284c7" onclick="sampleSensor(1,'bg')">Nền</button></div>
      <div class="adc-card">S3<b id="a2">0</b><small id="t2">2000</small><button class="s-btn" style="background:#16a34a" onclick="sampleSensor(2,'line')">Line</button><button class="s-btn" style="background:#0284c7" onclick="sampleSensor(2,'bg')">Nền</button></div>
      <div class="adc-card">S4<b id="a3">0</b><small id="t3">2000</small><button class="s-btn" style="background:#16a34a" onclick="sampleSensor(3,'line')">Line</button><button class="s-btn" style="background:#0284c7" onclick="sampleSensor(3,'bg')">Nền</button></div>
      <div class="adc-card">S5<b id="a4">0</b><small id="t4">2000</small><button class="s-btn" style="background:#16a34a" onclick="sampleSensor(4,'line')">Line</button><button class="s-btn" style="background:#0284c7" onclick="sampleSensor(4,'bg')">Nền</button></div>
    </div>
  </div>

  <div id="panel3" class="card" style="display:none;">
    <h2>Chế độ 3: Chạy theo tọa độ (m)</h2>
    <div class="row">
      <div><label style="font-size:12px;">X đích (m)</label><input type="number" id="tx" step="0.1" value="1.0"></div>
      <div><label style="font-size:12px;">Y đích (m)</label><input type="number" id="ty" step="0.1" value="0.0"></div>
    </div>
    <div class="row">
      <button class="btn-action" onclick="goWaypoint()">CHẠY TỚI TỌA ĐỘ</button>
      <button class="btn-sub" onclick="fetch('/reset').then(updateStatus)">Reset (0, 0)</button>
    </div>
    <div class="stat">Vị trí: <b id="pos" style="color:#4ade80;">X: 0.00 | Y: 0.00 m</b></div>
  </div>

  <div class="card">
    <h2>Đảo chiều Motor, Encoder &amp; Test từng bánh</h2>
    <div class="grid-2">
      <div class="box">
        <div>Bánh Trái (<span id="el">0</span> xung)</div>
        <b id="vl">Đặt: 0.00 | Đo: 0.00 m/s</b>
        <button class="inv-btn" onclick="fetch('/inv_motor?side=L').then(updateStatus)">Đảo chiều Motor Trái (<span id="ml">+1</span>)</button>
        <button class="inv-btn" onclick="fetch('/inv?side=L').then(updateStatus)">Đảo chiều Enc Trái (<span id="sl">-1</span>)</button>
        <div class="row" style="margin-top:5px;margin-bottom:0;gap:4px;">
          <button class="inv-btn" style="margin:0;color:#4ade80;" onclick="fetch('/test_wheel?side=L&dir=1')">Test Trái Tiến</button>
          <button class="inv-btn" style="margin:0;color:#fb923c;" onclick="fetch('/test_wheel?side=L&dir=-1')">Test Trái Lùi</button>
        </div>
      </div>
      <div class="box">
        <div>Bánh Phải (<span id="er">0</span> xung)</div>
        <b id="vr">Đặt: 0.00 | Đo: 0.00 m/s</b>
        <button class="inv-btn" onclick="fetch('/inv_motor?side=R').then(updateStatus)">Đảo chiều Motor Phải (<span id="mr">+1</span>)</button>
        <button class="inv-btn" onclick="fetch('/inv?side=R').then(updateStatus)">Đảo chiều Enc Phải (<span id="sr">+1</span>)</button>
        <div class="row" style="margin-top:5px;margin-bottom:0;gap:4px;">
          <button class="inv-btn" style="margin:0;color:#4ade80;" onclick="fetch('/test_wheel?side=R&dir=1')">Test Phải Tiến</button>
          <button class="inv-btn" style="margin:0;color:#fb923c;" onclick="fetch('/test_wheel?side=R&dir=-1')">Test Phải Lùi</button>
        </div>
      </div>
    </div>
    <div class="stat" style="margin-top:8px;">
      Bù lệch Trái/Phải (Trim): <b id="trimVal" style="color:#38bdf8;">0%</b> <small>(Âm: tăng lực Trái | Dương: tăng lực Phải)</small>
      <input type="range" id="trimSlider" min="-30" max="30" step="1" value="0" style="width:100%;" oninput="trimVal.innerText=this.value+'%'" onchange="fetch('/trim?val='+this.value).then(updateStatus)">
    </div>
    <div class="row" style="margin-top:8px; margin-bottom:0;">
      <button class="btn-sub" onclick="fetch('/inv_gyro').then(updateStatus)">Đảo dấu Gyro Z (<span id="gzs">+1</span>)</button>
      <button class="btn-sub" onclick="fetch('/reset').then(updateStatus)">Reset Odom</button>
      <button class="btn-sub" style="background:#7c3aed;" onclick="fetch('/alert').then(updateStatus)">Đèn/Còi: <span id="alertTxt">TẮT</span></button>
    </div>
  </div>

  <div class="card">
    <h2>MPU6050 &amp; Tinh chỉnh PID</h2>
    <div class="grid-3" style="margin-bottom:8px;">
      <div class="box">Yaw (Z)<b id="yaw" style="color:#fbbf24;">0.0°</b></div>
      <div class="box">Gyro Z<b id="gz" style="color:#fbbf24;">0.0°/s</b></div>
      <div class="box">Min PWM<b id="minp" style="color:#fbbf24;">95</b></div>
    </div>
    <div class="pid-row" style="color:#94a3b8; font-weight:bold; text-align:center;">
      <div style="text-align:left;">PID</div><div>Kp</div><div>Ki</div><div>Kd</div>
    </div>
    <div class="pid-row">
      <div>Bánh xe</div>
      <input type="number" id="vkp" step="10" value="180">
      <input type="number" id="vki" step="10" value="140">
      <input type="number" id="vkd" step="0.5" value="1.5">
    </div>
    <div class="pid-row">
      <div>Góc Yaw</div>
      <input type="number" id="ykp" step="0.2" value="2.6">
      <input type="number" id="yki" step="0.05" value="0.05">
      <input type="number" id="ykd" step="0.05" value="0.22">
    </div>
    <div class="pid-row">
      <div>Dò line</div>
      <input type="number" id="lkp" step="0.1" value="1.2">
      <input type="number" id="lki" step="0.05" value="0.0">
      <input type="number" id="lkd" step="0.05" value="0.28">
    </div>
    <div class="row" style="margin-top:6px;">
      <div><label style="font-size:11px;">Min PWM (0..180)</label><input type="number" id="minPwmIn" value="110"></div>
      <div style="display:flex;align-items:end;"><button class="btn-action" style="background:#15803d;" onclick="savePID()">LƯU PID &amp; PWM</button></div>
    </div>
  </div>
</div>

<script>
let activeMode = 1, curDir = 'S', driveTimer = null, lastSwitchMs = 0, pidSynced = false;

function showPanel(m) {
  activeMode = m;
  for (let i = 1; i <= 3; i++) {
    document.getElementById('tab' + i).classList.toggle('active', i === m);
    document.getElementById('panel' + i).style.display = (i === m) ? 'block' : 'none';
  }
}
function selectMode(m) {
  lastSwitchMs = Date.now(); curDir = 'S';
  if (driveTimer) { clearInterval(driveTimer); driveTimer = null; }
  showPanel(m);
  fetch('/mode?m=' + m);
}
function emergencyStop() {
  lastSwitchMs = Date.now(); curDir = 'S';
  if (driveTimer) { clearInterval(driveTimer); driveTimer = null; }
  highlightBtn('S'); showPanel(1); fetch('/stop');
}
function highlightBtn(dir) {
  ['F','B','L','R'].forEach(d => {
    const el = document.getElementById('btn' + d);
    if (el) el.classList.toggle('active-key', d === dir);
  });
}
function sendManualDir(dir) {
  fetch(`/manual?dir=${dir}&pct=${document.getElementById('pctSlider').value}`).catch(()=>{});
}
function startDrive(e, dir) {
  if (e) e.preventDefault();
  curDir = dir; highlightBtn(dir);
  sendManualDir(dir);
  if (driveTimer) clearInterval(driveTimer);
  driveTimer = setInterval(() => sendManualDir(dir), 200);
}
function stopDrive(e) {
  if (e) e.preventDefault();
  if (driveTimer) { clearInterval(driveTimer); driveTimer = null; }
  curDir = 'S'; highlightBtn('S');
  fetch('/manual?dir=S').catch(()=>{});
}
window.addEventListener('touchend', () => { if (curDir !== 'S') stopDrive(); });

function sampleSensor(ch, type) { fetch(`/sample?ch=${ch}&type=${type}`).then(updateStatus); }
function goWaypoint() {
  lastSwitchMs = Date.now();
  fetch(`/waypoint?x=${document.getElementById('tx').value}&y=${document.getElementById('ty').value}`).then(updateStatus);
}
function savePID() {
  const q = `vkp=${vkp.value}&vki=${vki.value}&vkd=${vkd.value}` +
            `&ykp=${ykp.value}&yki=${yki.value}&ykd=${ykd.value}` +
            `&lkp=${lkp.value}&lki=${lki.value}&lkd=${lkd.value}&minp=${minPwmIn.value}`;
  fetch('/pid?' + q).then(() => { updateStatus(); alert('Đã lưu PID & Min PWM!'); });
}
function updateStatus() {
  fetch('/status').then(r => r.json()).then(d => {
    const uiMode = (d.mode === 4) ? 1 : d.mode;
    if (Date.now() - lastSwitchMs > 1000 && uiMode !== activeMode) showPanel(uiMode);

    document.getElementById('netInfo').textContent =
      `IP: ${d.ip} | Pi UDP: ${d.pi ? 'Đã nối' : 'Chờ'} | Mode: ${d.mode === 4 ? 'ROS 2 / Pi' : 'Web ESP32'}`;

    const wb = document.getElementById('warnBox');
    let warns = [];
    if (d.ewl) warns.push('Cảnh báo: Encoder TRÁI đếm ngược chiều với Motor Trái -> hãy bấm "Đảo chiều Enc Trái"!');
    if (d.ewr) warns.push('Cảnh báo: Encoder PHẢI đếm ngược chiều với Motor Phải -> hãy bấm "Đảo chiều Enc Phải"!');
    if (d.eml) warns.push('Cảnh báo: Encoder TRÁI đang mất xung (0 xung khi quay) -> kiểm tra dây chân 32/18!');
    if (d.emr) warns.push('Cảnh báo: Encoder PHẢI đang mất xung (0 xung khi quay) -> kiểm tra dây chân 19/23!');
    if (d.gad) warns.push('Đã tự TẮT Giữ thẳng MPU do góc lệch tăng bất thường (hãy bấm "Đảo dấu Gyro Z" trước khi bật lại).');
    wb.style.display = warns.length ? 'block' : 'none';
    wb.innerHTML = warns.join('<br>');

    if (document.activeElement !== trimSlider) {
      trimSlider.value = d.trim;
      trimVal.innerText = d.trim + '%';
    }

    btnHold.innerText = 'Giữ thẳng MPU: ' + (d.hold ? 'BẬT' : 'TẮT');
    btnHold.className = 'btn-sub ' + (d.hold ? 'btn-on' : 'btn-off');
    btnVelPid.innerText = 'PID Vận tốc: ' + (d.vpid ? 'BẬT' : 'TẮT');
    btnVelPid.className = 'btn-sub ' + (d.vpid ? 'btn-on' : 'btn-off');

    el.innerText = d.el; er.innerText = d.er;
    ml.innerText = d.ml > 0 ? '+1' : '-1'; mr.innerText = d.mr > 0 ? '+1' : '-1';
    sl.innerText = d.sl > 0 ? '+1' : '-1'; sr.innerText = d.sr > 0 ? '+1' : '-1';
    gzs.innerText = d.gzs > 0 ? '+1' : '-1';
    vl.innerText = `Đặt:${d.cvl.toFixed(2)} | Đo:${d.mvl.toFixed(2)} m/s`;
    vr.innerText = `Đặt:${d.cvr.toFixed(2)} | Đo:${d.mvr.toFixed(2)} m/s`;

    yaw.innerText = d.yaw.toFixed(1) + '°';
    gz.innerText  = d.gz.toFixed(1) + '°/s';
    minp.innerText = d.minp;
    if (!pidSynced && d.vkp !== undefined) {
      vkp.value = d.vkp; vki.value = d.vki; vkd.value = d.vkd;
      ykp.value = d.ykp; yki.value = d.yki; ykd.value = d.ykd;
      lkp.value = d.lkp; lki.value = d.lki; lkd.value = d.lkd;
      minPwmIn.value = d.minp;
      pidSynced = true;
    }
    pos.innerText = `X: ${d.x.toFixed(2)} | Y: ${d.y.toFixed(2)} m` + (d.goal ? ' (TỚI ĐÍCH)' : '');
    alertTxt.innerText = d.alert ? 'BẬT' : 'TẮT';
    for (let i = 0; i < 5; i++) {
      document.getElementById('a' + i).innerText = d.adc[i];
      document.getElementById('t' + i).innerText = d.th[i];
    }
  }).catch(()=>{});
}
setInterval(updateStatus, 350);
updateStatus();
</script>
</body>
</html>
)rawliteral";

void setupWebServer() {
    httpServer.on("/", HTTP_GET, []() {
        httpServer.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
    });

    httpServer.on("/api/ping", HTTP_GET, []() {
        httpServer.send(200, "application/json", "{\"ok\":true,\"device\":\"esp32_diff_2w\"}");
    });

    // API tương thích cũ & từ Pi / trình duyệt
    httpServer.on("/api/cmd", HTTP_GET, []() {
        float vx = httpServer.hasArg("vx") ? httpServer.arg("vx").toFloat() : 0.0f;
        float wz = httpServer.hasArg("wz") ? httpServer.arg("wz").toFloat() : 0.0f;
        applyRosVelocityCommand(vx, wz);
        httpServer.send(200, "application/json", "{\"ok\":true}");
    });

    httpServer.on("/api/alarm", HTTP_GET, []() {
        if (httpServer.hasArg("on")) {
            String v = httpServer.arg("on");
            manualAlert = (v == "1" || v == "true");
        }
        bool st = (obstacleAlert || manualAlert);
        httpServer.send(200, "application/json", String("{\"ok\":true,\"alarm\":") + (st ? "true" : "false") + "}");
    });

    httpServer.on("/api/state", HTTP_GET, []() {
        ChassisVelocity vel = forwardDiffKinematics(measVelL, measVelR);
        bool piLinked = hasPiPeer && (millis() - lastUdpPeerMs < 5000);
        bool st = (obstacleAlert || manualAlert);
        char buf[340];
        snprintf(buf, sizeof(buf),
                 "{\"ip\":\"%s\",\"rssi\":%d,\"pi_linked\":%s,"
                 "\"vx\":%.2f,\"vy\":0.00,\"wz\":%.2f,"
                 "\"max_temp\":%.2f,\"avg_temp\":%.2f,"
                 "\"line_mask\":%u,\"alarm\":%s}",
                 apModeActive ? WiFi.softAPIP().toString().c_str() : WiFi.localIP().toString().c_str(),
                 apModeActive ? 0 : WiFi.RSSI(),
                 piLinked ? "true" : "false",
                 vel.vx, vel.wz,
                 thermal.max_temp, thermal.avg_temp,
                 lastLineMask,
                 st ? "true" : "false");
        httpServer.send(200, "application/json", buf);
    });

    httpServer.on("/mode", HTTP_GET, []() {
        if (httpServer.hasArg("m")) {
            int m = httpServer.arg("m").toInt();
            goalReached = false;
            manualDir = 'S';
            stopAllMotors();
            if (m == 2) currentMode = MODE_LINE;
            else if (m == 3) currentMode = MODE_WAYPOINT;
            else currentMode = MODE_MANUAL;
        }
        httpServer.send(200, "text/plain", "OK");
    });

    httpServer.on("/stop", HTTP_GET, []() {
        currentMode = MODE_MANUAL;
        manualDir = 'S';
        goalReached = false;
        stopAllMotors();
        httpServer.send(200, "text/plain", "OK");
    });

    httpServer.on("/inv_motor", HTTP_GET, []() {
        if (httpServer.hasArg("side")) {
            String s = httpServer.arg("side");
            if (s == "L") motorLeftDirSign  = -motorLeftDirSign;
            if (s == "R") motorRightDirSign = -motorRightDirSign;
            stopAllMotors();
            saveDirectionPrefs();
        }
        httpServer.send(200, "text/plain", "OK");
    });

    httpServer.on("/inv", HTTP_GET, []() {
        if (httpServer.hasArg("side")) {
            String s = httpServer.arg("side");
            if (s == "L") encLeftDirSign  = -encLeftDirSign;
            if (s == "R") encRightDirSign = -encRightDirSign;
            pidVelL.reset();
            pidVelR.reset();
            saveDirectionPrefs();
        }
        httpServer.send(200, "text/plain", "OK");
    });

    httpServer.on("/inv_gyro", HTTP_GET, []() {
        gyroZDirSign = -gyroZDirSign;
        pidYaw.reset();
        saveDirectionPrefs();
        httpServer.send(200, "text/plain", "OK");
    });

    httpServer.on("/toggle_vpid", HTTP_GET, []() {
        useVelPid = !useVelPid;
        pidVelL.reset();
        pidVelR.reset();
        saveDirectionPrefs();
        httpServer.send(200, "text/plain", "OK");
    });

    httpServer.on("/hold", HTTP_GET, []() {
        straightAssist = !straightAssist;
        gyroAutoDisabled = false;
        if (straightAssist) {
            holdTargetYaw = yawRad;
            pidYaw.reset();
        }
        httpServer.send(200, "text/plain", "OK");
    });

    httpServer.on("/trim", HTTP_GET, []() {
        if (httpServer.hasArg("val")) {
            motorTrimPct = constrain(httpServer.arg("val").toInt(), -30, 30);
            saveDirectionPrefs();
        }
        httpServer.send(200, "text/plain", "OK");
    });

    httpServer.on("/test_wheel", HTTP_GET, []() {
        if (httpServer.hasArg("side") && httpServer.hasArg("dir")) {
            String s = httpServer.arg("side");
            int d = httpServer.arg("dir").toInt();
            testWheelSide = (s == "L") ? 1 : ((s == "R") ? 2 : 0);
            testWheelDir  = (d >= 0) ? 1 : -1;
            testWheelUntilMs = millis() + 1000;
        }
        httpServer.send(200, "text/plain", "OK");
    });

    httpServer.on("/manual", HTTP_GET, []() {
        currentMode = MODE_MANUAL;
        lastWebManualMs = millis();
        if (httpServer.hasArg("pct")) {
            manualPct = constrain(httpServer.arg("pct").toInt(), 20, 100);
        }
        if (httpServer.hasArg("dir") && httpServer.arg("dir").length() > 0) {
            char newDir = httpServer.arg("dir")[0];
            if ((newDir == 'F' || newDir == 'B') && newDir != manualDir) {
                holdTargetYaw = yawRad;
                pidYaw.reset();
            }
            manualDir = newDir;
        }
        httpServer.send(200, "text/plain", "OK");
    });

    httpServer.on("/pid", HTTP_GET, []() {
        if (httpServer.hasArg("vkp")) {
            pidVelL.kp = pidVelR.kp = httpServer.arg("vkp").toFloat();
            pidVelL.ki = pidVelR.ki = httpServer.arg("vki").toFloat();
            pidVelL.kd = pidVelR.kd = httpServer.arg("vkd").toFloat();
        }
        if (httpServer.hasArg("ykp")) {
            pidYaw.kp = httpServer.arg("ykp").toFloat();
            pidYaw.ki = httpServer.arg("yki").toFloat();
            pidYaw.kd = httpServer.arg("ykd").toFloat();
        }
        if (httpServer.hasArg("lkp")) {
            pidLine.kp = httpServer.arg("lkp").toFloat();
            pidLine.ki = httpServer.arg("lki").toFloat();
            pidLine.kd = httpServer.arg("lkd").toFloat();
        }
        if (httpServer.hasArg("minp")) {
            minPwmDrive = constrain(httpServer.arg("minp").toInt(), 0, 200);
        }
        savePidPrefs();
        pidVelL.reset(); pidVelR.reset(); pidYaw.reset(); pidLine.reset();
        httpServer.send(200, "text/plain", "OK");
    });

    httpServer.on("/sample", HTTP_GET, []() {
        if (httpServer.hasArg("ch") && httpServer.hasArg("type")) {
            int ch = httpServer.arg("ch").toInt();
            String type = httpServer.arg("type");
            if (ch >= 0 && ch < 5) {
                int val = analogRead(LINE_PINS[ch]);
                if (type == "line") sampleLine[ch] = val;
                else if (type == "bg") sampleBg[ch] = val;
                threshLine[ch] = (sampleLine[ch] + sampleBg[ch]) / 2;
                saveLineCalPrefs();
            }
        }
        httpServer.send(200, "text/plain", "OK");
    });

    httpServer.on("/waypoint", HTTP_GET, []() {
        if (httpServer.hasArg("x") && httpServer.hasArg("y")) {
            targetX = httpServer.arg("x").toFloat();
            targetY = httpServer.arg("y").toFloat();
            goalReached = false;
            stopAllMotors();
            currentMode = MODE_WAYPOINT;
        }
        httpServer.send(200, "text/plain", "OK");
    });

    httpServer.on("/reset", HTTP_GET, []() {
        posX = posY = yawRad = yawDeg = holdTargetYaw = 0.0f;
        goalReached = false;
        portENTER_CRITICAL(&encMux);
        encLeftCount = encRightCount = 0;
        portEXIT_CRITICAL(&encMux);
        prevEncLeft = prevEncRight = 0;
        stopAllMotors();
        httpServer.send(200, "text/plain", "OK");
    });

    httpServer.on("/alert", HTTP_GET, []() {
        manualAlert = !manualAlert;
        httpServer.send(200, "text/plain", "OK");
    });

    httpServer.on("/status", HTTP_GET, []() {
        bool piLinked = hasPiPeer && (millis() - lastUdpPeerMs < 5000);
        String ipStr = apModeActive ? WiFi.softAPIP().toString() : WiFi.localIP().toString();
        String json = "{";
        json += "\"ip\":\"" + ipStr + "\",";
        json += "\"pi\":" + String(piLinked ? "true" : "false") + ",";
        json += "\"mode\":" + String((int)currentMode) + ",";
        json += "\"goal\":" + String(goalReached ? "true" : "false") + ",";
        json += "\"hold\":" + String(straightAssist ? "true" : "false") + ",";
        json += "\"vpid\":" + String(useVelPid ? "true" : "false") + ",";
        json += "\"x\":" + String(posX, 3) + ",";
        json += "\"y\":" + String(posY, 3) + ",";
        json += "\"yaw\":" + String(yawDeg, 1) + ",";
        json += "\"gz\":" + String(imu.gz_dps, 1) + ",";
        json += "\"el\":" + String(encLeftCount) + ",";
        json += "\"er\":" + String(encRightCount) + ",";
        json += "\"ml\":" + String(motorLeftDirSign) + ",";
        json += "\"mr\":" + String(motorRightDirSign) + ",";
        json += "\"sl\":" + String((int)encLeftDirSign) + ",";
        json += "\"sr\":" + String((int)encRightDirSign) + ",";
        json += "\"gzs\":" + String(gyroZDirSign) + ",";
        json += "\"minp\":" + String(minPwmDrive) + ",";
        json += "\"trim\":" + String(motorTrimPct) + ",";
        json += "\"vkp\":" + String(pidVelL.kp, 1) + ",\"vki\":" + String(pidVelL.ki, 1) + ",\"vkd\":" + String(pidVelL.kd, 2) + ",";
        json += "\"ykp\":" + String(pidYaw.kp, 2) + ",\"yki\":" + String(pidYaw.ki, 2) + ",\"ykd\":" + String(pidYaw.kd, 2) + ",";
        json += "\"lkp\":" + String(pidLine.kp, 2) + ",\"lki\":" + String(pidLine.ki, 2) + ",\"lkd\":" + String(pidLine.kd, 2) + ",";
        json += "\"gad\":" + String(gyroAutoDisabled ? "true" : "false") + ",";
        json += "\"ewl\":" + String(encWarnL ? "true" : "false") + ",";
        json += "\"ewr\":" + String(encWarnR ? "true" : "false") + ",";
        json += "\"eml\":" + String(encMissL ? "true" : "false") + ",";
        json += "\"emr\":" + String(encMissR ? "true" : "false") + ",";
        json += "\"cvl\":" + String(cmdVelL, 2) + ",";
        json += "\"mvl\":" + String(measVelL, 2) + ",";
        json += "\"cvr\":" + String(cmdVelR, 2) + ",";
        json += "\"mvr\":" + String(measVelR, 2) + ",";
        json += "\"alert\":" + String((obstacleAlert || manualAlert) ? "true" : "false") + ",";
        json += "\"adc\":[" + String(lineADC[0]) + "," + String(lineADC[1]) + "," +
                String(lineADC[2]) + "," + String(lineADC[3]) + "," + String(lineADC[4]) + "],";
        json += "\"th\":[" + String(threshLine[0]) + "," + String(threshLine[1]) + "," +
                String(threshLine[2]) + "," + String(threshLine[3]) + "," + String(threshLine[4]) + "]";
        json += "}";
        httpServer.send(200, "application/json", json);
    });

    httpServer.begin();
}

void startNetworkServices() {
    if (netServicesStarted) return;

    if (MDNS.begin(ESP32_MDNS_NAME)) {
        MDNS.addService("http", "tcp", ESP32_HTTP_PORT);
        MDNS.addService("udp", "udp", ESP32_UDP_PORT);
    }

    udp.begin(ESP32_UDP_PORT);
    setupWebServer();
    netServicesStarted = true;
}

void initWiFi() {
    if (!WIFI_ENABLED) return;
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);

    if (WIFI_USE_STATIC_IP) {
        IPAddress ip(ESP32_STATIC_IP);
        IPAddress gw(ESP32_GATEWAY);
        IPAddress sn(ESP32_SUBNET);
        WiFi.config(ip, gw, sn);
    }

    wifiMulti.addAP(WIFI_SSID, WIFI_PASS);
    if (strlen(WIFI_SSID_2) > 0) {
        wifiMulti.addAP(WIFI_SSID_2, WIFI_PASS_2);
    }

    Serial.println("WIFI,CONNECTING...");
    unsigned long startMs = millis();
    while (wifiMulti.run() != WL_CONNECTED && millis() - startMs < 4500) {
        if (Serial.available() > 0) break;
        delay(200);
    }
    lastWifiRetryMs = millis();

    if (WiFi.status() == WL_CONNECTED) {
        apModeActive = false;
        startNetworkServices();
        Serial.printf("NET,READY,%s,%s,%d,%d\n",
                      WiFi.SSID().c_str(),
                      WiFi.localIP().toString().c_str(),
                      ESP32_UDP_PORT,
                      ESP32_HTTP_PORT);
    } else if (AP_FALLBACK_ENABLED) {
        WiFi.mode(WIFI_AP_STA);
        WiFi.softAP(AP_SSID, AP_PASS);
        apModeActive = true;
        startNetworkServices();
        Serial.printf("NET,AP_FALLBACK,%s,%s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
    }
}

// ============================================================================
// SETUP & LOOP CHÍNH (50 Hz)
// ============================================================================
inline void setBuzzer(bool on) {
    digitalWrite(BUZZER_PIN, (on ^ BUZZER_ACTIVE_LOW) ? HIGH : LOW);
}

void setup() {
    Serial.begin(SERIAL_BAUDRATE);
    Serial2.begin(SERIAL_BAUDRATE, SERIAL_8N1, UART2_RX_PIN, UART2_TX_PIN);

    loadDirectionPrefs();

    pinMode(IN1_PIN, OUTPUT);
    pinMode(IN2_PIN, OUTPUT);
    pinMode(IN3_PIN, OUTPUT);
    pinMode(IN4_PIN, OUTPUT);
    setupPWM();
    setMotorPWM(0, 0);

    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);
    setBuzzer(false);
    pinMode(BUZZER_PIN, OUTPUT);
    setBuzzer(false);

    initLineSensor();

    pinMode(ENC_L_A, INPUT_PULLUP);
    pinMode(ENC_L_B, INPUT_PULLUP);
    pinMode(ENC_R_A, INPUT_PULLUP);
    pinMode(ENC_R_B, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrEncLeft, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrEncRight, CHANGE);

    pidVelL.init(VEL_KP_DEF, VEL_KI_DEF, VEL_KD_DEF, -150.0f, 150.0f, 1.0f, 0.25f);
    pidVelR.init(VEL_KP_DEF, VEL_KI_DEF, VEL_KD_DEF, -150.0f, 150.0f, 1.0f, 0.25f);
    pidYaw.init (YAW_KP_DEF, YAW_KI_DEF, YAW_KD_DEF, -MAX_ANGULAR_VEL, MAX_ANGULAR_VEL, 0.4f, 0.25f);
    pidDist.init(DIST_KP_DEF, DIST_KI_DEF, DIST_KD_DEF, -MAX_LINEAR_VEL, MAX_LINEAR_VEL, 0.2f, 0.25f);
    pidLine.init(LINE_KP_DEF, LINE_KI_DEF, LINE_KD_DEF, -MAX_ANGULAR_VEL, MAX_ANGULAR_VEL, 0.4f, 0.25f);
    loadPidPrefs();

    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
    Wire.setClock(400000);
    initMPU6050(imu);
    initAMG8833(thermal);

    initWiFi();

    // Kêu còi 1 tiếng báo khởi động xong
    setBuzzer(true);
    delay(150);
    setBuzzer(false);

    lastControlUs   = micros();
    lastTelMs       = millis();
    lastThmMs       = millis();
    lastCmdMs       = millis();
    lastWebManualMs = millis();
}

void loop() {
    unsigned long now = millis();

    // 0. Wi-Fi / WebServer / UDP
    if (WIFI_ENABLED) {
        if (netServicesStarted) {
            httpServer.handleClient();
        }
        if (WiFi.status() == WL_CONNECTED) {
            if (apModeActive) {
                WiFi.softAPdisconnect(true);
                WiFi.mode(WIFI_STA);
                apModeActive = false;
            }
            if (!netServicesStarted) startNetworkServices();

            int pktLen = udp.parsePacket();
            if (pktLen > 0) {
                char udpBuf[160];
                int n = udp.read(udpBuf, sizeof(udpBuf) - 1);
                if (n > 0) {
                    udpBuf[n] = '\0';
                    piUdpIp = udp.remoteIP();
                    piUdpPort = udp.remotePort();
                    hasPiPeer = true;
                    lastUdpPeerMs = now;

                    String msg(udpBuf);
                    int start = 0;
                    while (start < (int)msg.length()) {
                        int nl = msg.indexOf('\n', start);
                        String line = (nl >= 0) ? msg.substring(start, nl) : msg.substring(start);
                        line.trim();
                        if (line.length() > 0) handleCommandLine(line);
                        if (nl < 0) break;
                        start = nl + 1;
                    }
                }
            }
        } else {
            bool usbActive = (lastSerialRxMs > 0) && (now - lastSerialRxMs < 3000);
            bool motorsIdle = (fabsf(cmdVelL) < CTRL_STOP_DEADBAND && fabsf(cmdVelR) < CTRL_STOP_DEADBAND);
            // Chỉ retry wifiMulti.run() (có thể block 1-3s) khi xe đang đứng yên để không đóng băng vòng PID
            if (!usbActive && motorsIdle && (now - lastWifiRetryMs >= 20000)) {
                lastWifiRetryMs = now;
                if (wifiMulti.run() == WL_CONNECTED) {
                    apModeActive = false;
                    if (!netServicesStarted) startNetworkServices();
                }
            }
        }
    }

    if (WIFI_ENABLED && (now - lastWifiLogMs >= 3000)) {
        lastWifiLogMs = now;
        if (WiFi.status() == WL_CONNECTED) {
            Serial.printf("WIFI,OK,SSID=%s,IP=%s,http://%s.local\n",
                          WiFi.SSID().c_str(),
                          WiFi.localIP().toString().c_str(),
                          ESP32_MDNS_NAME);
        } else {
            Serial.printf("WIFI,AP=%s,IP=%s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
        }
    }

    // 1. Đọc USB Serial từ Raspberry Pi 4
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\n') {
            serialBuf.trim();
            if (serialBuf.length() > 0) {
                lastSerialRxMs = now;
                handleCommandLine(serialBuf);
            }
            serialBuf = "";
        } else if (c != '\r' && serialBuf.length() < 120) {
            serialBuf += c;
        }
    }

    // 1b. Đọc UART2 nếu đấu dây qua GPIO 16/17
    while (Serial2.available()) {
        char c = (char)Serial2.read();
        if (c == '\n') {
            uart2Buf.trim();
            if (uart2Buf.length() > 0) handleCommandLine(uart2Buf);
            uart2Buf = "";
        } else if (c != '\r' && uart2Buf.length() < 120) {
            uart2Buf += c;
        }
    }

    // 2. Điều khiển Đèn & Còi
    bool activeAlert = obstacleAlert || manualAlert;
    digitalWrite(LED_PIN, activeAlert ? HIGH : LOW);
    setBuzzer(activeAlert);

    // 3. Vòng lặp PID & Odometry 50 Hz (dùng micros() giảm jitter tính vận tốc & đạo hàm)
    unsigned long nowUs = micros();
    if (nowUs - lastControlUs >= (unsigned long)(CTRL_LOOP_MS * 1000UL)) {
        float dt = (nowUs - lastControlUs) / 1000000.0f;
        if (dt <= 0.0f || dt > 0.2f) dt = 0.02f;
        lastControlUs = nowUs;

        updateOdometryAndSensors(dt);

        if (testWheelSide != 0 && now < testWheelUntilMs) {
            int p = (int)(0.55f * PWM_MAX) * testWheelDir;
            setMotorPWM(testWheelSide == 1 ? p : 0, testWheelSide == 2 ? p : 0);
        } else {
            testWheelSide = 0;
            if (currentMode == MODE_ROS_CMD) {
                if (now - lastCmdMs > CMD_TIMEOUT_MS) {
                    rosWasStraight = false;
                    rosPrevDirSign = 0;
                    stopAllMotors();
                } else if (fabsf(targetRosVx) < CTRL_STOP_DEADBAND && fabsf(targetRosWz) < 0.02f) {
                    rosWasStraight = false;
                    rosPrevDirSign = 0;
                    // Giảm tốc mượt về 0 khi lệnh dừng thường
                    setRobotTwist(0.0f, 0.0f, dt);
                } else {
                    float wzUse = targetRosWz;
                    int dirSign = (targetRosVx > 0.05f) ? 1 : ((targetRosVx < -0.05f) ? -1 : 0);
                    bool isStraight = (dirSign != 0 && fabsf(targetRosWz) < 0.02f);
                    if (isStraight) {
                        if (!rosWasStraight || dirSign != rosPrevDirSign) {
                            holdTargetYaw = yawRad;
                            pidYaw.reset();
                            rosWasStraight = true;
                            rosPrevDirSign = dirSign;
                        }
                        wzUse = computeStraightAssistW(dt);
                    } else {
                        rosWasStraight = false;
                        rosPrevDirSign = 0;
                    }
                    setRobotTwist(targetRosVx, wzUse, dt);
                }
            } else if (obstacleAlert && currentMode != MODE_MANUAL) {
                stopAllMotors();
            } else if (currentMode == MODE_MANUAL) {
                runManualMode(dt);
            } else if (currentMode == MODE_LINE) {
                runLineMode(dt);
            } else if (currentMode == MODE_WAYPOINT) {
                runWaypointMode(dt);
            } else {
                stopAllMotors();
            }
        }
    }

    // 4. Gửi Telemetry 20 Hz cho Pi 4 (Serial + UDP + UART2)
    // Giữ nguyên 13 trường đầu để tương thích ngược, bổ sung posX, posY, yawRad (RK2 từ ESP32) ở cuối
    if (now - lastTelMs >= TELEMETRY_MS) {
        lastTelMs = now;
        ChassisVelocity vel = forwardDiffKinematics(measVelL, measVelR);
        bool relayState = (obstacleAlert || manualAlert);

        char telBuf[224];
        int len = snprintf(telBuf, sizeof(telBuf),
                           "TEL,%.4f,0.0000,%.4f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%u,%.2f,%.2f,%d,%.4f,%.4f,%.5f\n",
                           vel.vx, vel.wz,
                           imu.ax, imu.ay, imu.az,
                           imu.gx, imu.gy, imu.gz,
                           lastLineMask,
                           thermal.max_temp, thermal.avg_temp,
                           relayState ? 1 : 0,
                           posX, posY, yawRad);
        if (len > 0) {
            sendPacketToOutputs(telBuf, (size_t)len);
        }
        Serial2.printf("$ODO,%.3f,%.3f,%.3f,%d,%.3f,%.3f\n",
                       posX, posY, yawRad, (int)currentMode, targetX, targetY);
    }

    // 5. Gửi ma trận nhiệt AMG8833 (nếu có gắn)
    if (now - lastThmMs >= THERMAL_SEND_MS) {
        lastThmMs = now;
        if (thermal.ok) {
            readAMG8833(thermal);
            if (AUTO_THERMAL_ALARM && thermal.max_temp >= THERMAL_ALARM_C) {
                obstacleAlert = true;
            }
            char thmBuf[640];
            int pos = snprintf(thmBuf, sizeof(thmBuf), "THM");
            for (int i = 0; i < 64 && pos < (int)sizeof(thmBuf) - 12; i++) {
                pos += snprintf(thmBuf + pos, sizeof(thmBuf) - pos, ",%.2f", thermal.pixels[i]);
            }
            if (pos < (int)sizeof(thmBuf) - 2) {
                thmBuf[pos++] = '\n';
                thmBuf[pos] = '\0';
                sendPacketToOutputs(thmBuf, (size_t)pos);
            }
        }
    }
}

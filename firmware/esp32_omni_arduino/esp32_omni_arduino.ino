#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiMulti.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include "config.h"
#include "kinematics.h"
#include "sensors.h"

// ============================================================================
// FIRMWARE ESP32 ĐIỀU KHIỂN ĐỘNG CƠ PID + CẢM BIẾN ROBOT OMNI 4 BÁNH
// Hỗ trợ SONG SONG cả USB Serial VÀ Không dây Wi-Fi/IP (UDP 8888 + WebServer 80):
//   Nhận (Serial / UDP):
//     CMD,<vx>,<vy>,<wz>   -> Đặt vận tốc thân xe (m/s, m/s, rad/s)
//     RLY,<0|1>            -> Bật/tắt Relay đèn còi cảnh báo 12V
//     PID,<kp>,<ki>,<kd>   -> Cập nhật hệ số PID khi chạy
//     RST                  -> Reset bộ đếm encoder
//   Gửi (Serial / UDP tới Pi):
//     TEL,<vx>,<vy>,<wz>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>,<line_mask>,<tmax>,<tavg>,<relay>
//     THM,<p0>,<p1>,...,<p63>
//   WebServer trên IP ESP32 (port 80):
//     GET /                -> Giao diện Web điều khiển trực tiếp ESP32
//     GET /api/state       -> JSON trạng thái robot
//     GET /api/cmd?vx=&vy=&wz= -> Đặt vận tốc
//     GET /api/alarm?on=0|1    -> Bật/tắt còi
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
ChassisVelocity actual_vel = {0.0f, 0.0f, 0.0f};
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
uint8_t last_line_mask = 0;
bool manual_relay = false;
bool auto_relay = false;

String serial_buf;

// Wi-Fi / UDP / WebServer
WiFiMulti wifi_multi;
WiFiUDP udp;
WebServer http_server(ESP32_HTTP_PORT);
IPAddress pi_udp_ip;
uint16_t pi_udp_port = 0;
bool has_pi_peer = false;
unsigned long last_udp_peer_ms = 0;
unsigned long last_serial_rx_ms = 0;
unsigned long last_wifi_retry_ms = 0;
unsigned long last_wifi_log_ms = 0;
bool net_services_started = false;

const char ESP_WEB_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="vi"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP32 Omni Controller</title>
<style>
body{margin:0;font-family:system-ui,sans-serif;background:#0f172a;color:#e2e8f0;display:flex;justify-content:center;padding:16px}
.box{max-width:460px;width:100%;background:#1e293b;border:1px solid #334155;border-radius:14px;padding:16px}
h2{margin:0 0 6px;font-size:1.1rem;color:#38bdf8}.sub{font-size:.82rem;color:#94a3b8;margin-bottom:12px}
.grid{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin:12px 0}
button{padding:14px 8px;border:1px solid #334155;border-radius:10px;background:#0f172a;color:#f8fafc;font-weight:700;font-size:.95rem;cursor:pointer;user-select:none;touch-action:none}
button:active{background:#0284c7}.stop{background:#7f1d1d;border-color:#ef4444}
.row{display:flex;justify-content:space-between;align-items:center;gap:8px;margin:8px 0;font-size:.88rem}
.stat{background:#0f172a;border:1px solid #334155;border-radius:8px;padding:10px;font-size:.84rem;line-height:1.6}
</style></head><body><div class="box">
<h2>ESP32 Omni WebServer (IP Trực Tiếp)</h2>
<div class="sub" id="net">Đang kết nối...</div>
<div class="row"><span>Tốc độ: <b id="spv">0.30</b> m/s</span><input id="sp" type="range" min="0.1" max="0.8" step="0.05" value="0.30" oninput="spv.textContent=(+this.value).toFixed(2)"></div>
<div class="grid">
  <button data-c="1,1,0">↖ Tiến-Trái</button><button data-c="1,0,0">↑ Tiến</button><button data-c="1,-1,0">↗ Tiến-Phải</button>
  <button data-c="0,1,0">← Ngang Trái</button><button class="stop" onclick="sendCmd(0,0,0)">■ DỪNG</button><button data-c="0,-1,0">→ Ngang Phải</button>
  <button data-c="-1,1,0">↙ Lùi-Trái</button><button data-c="-1,0,0">↓ Lùi</button><button data-c="-1,-1,0">↘ Lùi-Phải</button>
  <button data-c="0,0,1">↺ Xoay Trái</button><button id="rly" onclick="toggleAlarm()">🔔 Còi: TẮT</button><button data-c="0,0,-1">↻ Xoay Phải</button>
</div>
<div class="stat" id="st">Đang tải dữ liệu cảm biến...</div>
</div>
<script>
let hold=null, alarmOn=false;
function sendCmd(kx,ky,kz){
  const s=parseFloat(document.getElementById('sp').value);
  fetch(`/api/cmd?vx=${(kx*s).toFixed(2)}&vy=${(ky*s).toFixed(2)}&wz=${(kz*s*2.5).toFixed(2)}`).catch(()=>{});
}
document.querySelectorAll('button[data-c]').forEach(b=>{
  const [kx,ky,kz]=b.dataset.c.split(',').map(Number);
  const start=e=>{e.preventDefault();if(hold)clearInterval(hold);sendCmd(kx,ky,kz);hold=setInterval(()=>sendCmd(kx,ky,kz),200);};
  const end=()=>{if(hold){clearInterval(hold);hold=null;}sendCmd(0,0,0);};
  b.addEventListener('mousedown',start);b.addEventListener('touchstart',start,{passive:false});
  b.addEventListener('mouseup',end);b.addEventListener('mouseleave',end);b.addEventListener('touchend',end);b.addEventListener('touchcancel',end);
});
function toggleAlarm(){
  fetch(`/api/alarm?on=${alarmOn?0:1}`).then(r=>r.json()).then(d=>{alarmOn=d.alarm;refreshBtn();}).catch(()=>{});
}
function refreshBtn(){
  const btn=document.getElementById('rly');
  btn.textContent=alarmOn?'🔔 Còi: BẬT':'🔔 Còi: TẮT';
  btn.style.background=alarmOn?'#b45309':'#0f172a';
}
setInterval(()=>{
  fetch('/api/state').then(r=>r.json()).then(d=>{
    alarmOn=d.alarm;refreshBtn();
    document.getElementById('net').textContent=`IP: ${d.ip} | RSSI: ${d.rssi} dBm | UDP Pi: ${d.pi_linked?'Đã nối':'Chưa'}`;
    document.getElementById('st').innerHTML=
      `Vận tốc: vx=${d.vx} vy=${d.vy} wz=${d.wz}<br>`+
      `Nhiệt AMG8833 max: <b>${d.max_temp}°C</b> (avg ${d.avg_temp}°C)<br>`+
      `Dò line (5 bit): <b>${d.line_mask.toString(2).padStart(5,'0')}</b> | Còi: <b>${d.alarm?'BẬT':'TẮT'}</b>`;
  }).catch(()=>{});
},300);
</script></body></html>)rawliteral";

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

void applyVelocityCommand(float vx, float vy, float wz) {
    target_vel.vx = vx;
    target_vel.vy = vy;
    target_vel.wz = wz;
    target_wheel = inverseKinematics(target_vel);
    last_cmd_ms = millis();
}

void handleCommandLine(const String& line) {
    if (line.startsWith("CMD,")) {
        float vx = 0, vy = 0, wz = 0;
        if (sscanf(line.c_str() + 4, "%f,%f,%f", &vx, &vy, &wz) == 3) {
            applyVelocityCommand(vx, vy, wz);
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
    } else if (line == "IP" || line == "NET") {
        if (WiFi.status() == WL_CONNECTED) {
            Serial.printf("NET,READY,%s,%s,http://%s.local\n",
                          WiFi.SSID().c_str(),
                          WiFi.localIP().toString().c_str(),
                          ESP32_MDNS_NAME);
        } else {
            Serial.printf("NET,DISCONNECTED,status=%d\n", (int)WiFi.status());
        }
    }
}

void startNetworkServices() {
    if (net_services_started) return;

    if (MDNS.begin(ESP32_MDNS_NAME)) {
        MDNS.addService("http", "tcp", ESP32_HTTP_PORT);
        MDNS.addService("udp", "udp", ESP32_UDP_PORT);
    }

    udp.begin(ESP32_UDP_PORT);

    http_server.on("/", HTTP_GET, []() {
        http_server.send_P(200, "text/html; charset=utf-8", ESP_WEB_HTML);
    });

    http_server.on("/api/ping", HTTP_GET, []() {
        http_server.send(200, "application/json", "{\"ok\":true,\"device\":\"esp32_omni\"}");
    });

    http_server.on("/api/cmd", HTTP_GET, []() {
        float vx = http_server.hasArg("vx") ? http_server.arg("vx").toFloat() : 0.0f;
        float vy = http_server.hasArg("vy") ? http_server.arg("vy").toFloat() : 0.0f;
        float wz = http_server.hasArg("wz") ? http_server.arg("wz").toFloat() : 0.0f;
        applyVelocityCommand(vx, vy, wz);
        http_server.send(200, "application/json", "{\"ok\":true}");
    });

    http_server.on("/api/alarm", HTTP_GET, []() {
        if (http_server.hasArg("on")) {
            String v = http_server.arg("on");
            manual_relay = (v == "1" || v == "true");
            setRelay(manual_relay || auto_relay);
        }
        bool relay_state = (manual_relay || auto_relay);
        String res = String("{\"ok\":true,\"alarm\":") + (relay_state ? "true" : "false") + "}";
        http_server.send(200, "application/json", res);
    });

    http_server.on("/api/state", HTTP_GET, []() {
        bool relay_state = (manual_relay || auto_relay);
        bool pi_linked = has_pi_peer && (millis() - last_udp_peer_ms < 5000);
        char json_buf[360];
        snprintf(json_buf, sizeof(json_buf),
                 "{\"ip\":\"%s\",\"rssi\":%d,\"pi_linked\":%s,"
                 "\"vx\":%.2f,\"vy\":%.2f,\"wz\":%.2f,"
                 "\"max_temp\":%.2f,\"avg_temp\":%.2f,"
                 "\"line_mask\":%u,\"alarm\":%s}",
                 WiFi.localIP().toString().c_str(),
                 WiFi.RSSI(),
                 pi_linked ? "true" : "false",
                 actual_vel.vx, actual_vel.vy, actual_vel.wz,
                 thermal.max_temp, thermal.avg_temp,
                 last_line_mask,
                 relay_state ? "true" : "false");
        http_server.send(200, "application/json", json_buf);
    });

    http_server.begin();
    net_services_started = true;
    Serial.printf("NET,READY,%s,%s,%d,%d\n",
                  WiFi.SSID().c_str(),
                  WiFi.localIP().toString().c_str(),
                  ESP32_UDP_PORT,
                  ESP32_HTTP_PORT);
}

void initWiFi() {
    if (!WIFI_ENABLED) return;
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);  // Tắt tiết kiệm pin Wi-Fi để UDP/HTTP phản hồi tức thì

    if (WIFI_USE_STATIC_IP) {
        IPAddress ip(ESP32_STATIC_IP);
        IPAddress gw(ESP32_GATEWAY);
        IPAddress sn(ESP32_SUBNET);
        WiFi.config(ip, gw, sn);
    }

    wifi_multi.addAP(WIFI_SSID, WIFI_PASS);
    if (strlen(WIFI_SSID_2) > 0) {
        wifi_multi.addAP(WIFI_SSID_2, WIFI_PASS_2);
    }

    Serial.println("WIFI,CONNECTING...");
    unsigned long start_ms = millis();
    while (wifi_multi.run() != WL_CONNECTED && millis() - start_ms < 4500) {
        if (Serial.available() > 0) {
            Serial.println("NET,SKIP,Dang uu tien cap USB");
            break;
        }
        delay(200);
    }
    last_wifi_retry_ms = millis();
    if (WiFi.status() == WL_CONNECTED) {
        startNetworkServices();
    } else {
        Serial.println("NET,WAIT,Bo qua Wi-Fi tam thoi - chay qua USB neu co");
    }
}

void sendPacketToOutputs(const char* data, size_t len) {
    Serial.write((const uint8_t*)data, len);
    if (WIFI_ENABLED && net_services_started && WiFi.status() == WL_CONNECTED &&
        has_pi_peer && (millis() - last_udp_peer_ms < 5000)) {
        udp.beginPacket(pi_udp_ip, pi_udp_port);
        udp.write((const uint8_t*)data, len);
        udp.endPacket();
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

    // Khởi tạo Wi-Fi / UDP / WebServer
    initWiFi();

    last_cmd_ms = millis();
    last_ctrl_ms = millis();
    last_tel_ms = millis();
    last_thm_ms = millis();
}

void loop() {
    unsigned long now = millis();

    // 0. Duy trì kết nối Wi-Fi & xử lý WebServer / UDP
    if (WIFI_ENABLED) {
        if (WiFi.status() == WL_CONNECTED) {
            if (!net_services_started) {
                startNetworkServices();
            }
            http_server.handleClient();

            int pkt_len = udp.parsePacket();
            if (pkt_len > 0) {
                char udp_buf[160];
                int n = udp.read(udp_buf, sizeof(udp_buf) - 1);
                if (n > 0) {
                    udp_buf[n] = '\0';
                    pi_udp_ip = udp.remoteIP();
                    pi_udp_port = udp.remotePort();
                    has_pi_peer = true;
                    last_udp_peer_ms = now;

                    String msg(udp_buf);
                    int start = 0;
                    while (start < (int)msg.length()) {
                        int nl = msg.indexOf('\n', start);
                        String line = (nl >= 0) ? msg.substring(start, nl) : msg.substring(start);
                        line.trim();
                        if (line.length() > 0) {
                            handleCommandLine(line);
                        }
                        if (nl < 0) break;
                        start = nl + 1;
                    }
                }
            }
        } else {
            bool usb_active = (last_serial_rx_ms > 0) && (now - last_serial_rx_ms < 3000);
            if (!usb_active && (now - last_wifi_retry_ms >= 20000)) {
                last_wifi_retry_ms = now;
                if (wifi_multi.run() == WL_CONNECTED && !net_services_started) {
                    startNetworkServices();
                }
            }
        }
    }

    // 0b. In trang thai Wi-Fi moi 3 giay len Serial Monitor de de theo doi (khong bi TEL troi mat)
    if (WIFI_ENABLED && (now - last_wifi_log_ms >= 3000)) {
        last_wifi_log_ms = now;
        if (WiFi.status() == WL_CONNECTED) {
            Serial.printf("WIFI,OK,SSID=%s,IP=%s,http://%s.local\n",
                          WiFi.SSID().c_str(),
                          WiFi.localIP().toString().c_str(),
                          ESP32_MDNS_NAME);
        } else {
            Serial.printf("WIFI,NO,status=%d (%s / %s)\n",
                          (int)WiFi.status(), WIFI_SSID, WIFI_SSID_2);
        }
    }

    // 1. Đọc lệnh Serial (USB) từ Raspberry Pi 4 (dùng song song / dự phòng)
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\n') {
            serial_buf.trim();
            if (serial_buf.length() > 0) {
                last_serial_rx_ms = now;
                handleCommandLine(serial_buf);
            }
            serial_buf = "";
        } else if (c != '\r') {
            if (serial_buf.length() < 120) serial_buf += c;
        }
    }

    // 2. Watchdog an toàn nếu mất kết nối từ Pi / Web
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

    // 4. Gửi Telemetry 20Hz lên Pi (qua cả Serial & Wi-Fi UDP)
    if (now - last_tel_ms >= TELEMETRY_MS) {
        last_tel_ms = now;
        readMPU6050(imu);
        last_line_mask = readLineMask();
        actual_vel = forwardKinematics(actual_wheel);

        bool relay_state = (manual_relay || auto_relay);
        char tel_buf[192];
        int len = snprintf(tel_buf, sizeof(tel_buf),
                           "TEL,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%u,%.2f,%.2f,%d\n",
                           actual_vel.vx, actual_vel.vy, actual_vel.wz,
                           imu.ax, imu.ay, imu.az,
                           imu.gx, imu.gy, imu.gz,
                           last_line_mask,
                           thermal.max_temp, thermal.avg_temp,
                           relay_state ? 1 : 0);
        if (len > 0) {
            sendPacketToOutputs(tel_buf, (size_t)len);
        }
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
            char thm_buf[640];
            int pos = snprintf(thm_buf, sizeof(thm_buf), "THM");
            for (int i = 0; i < 64 && pos < (int)sizeof(thm_buf) - 12; i++) {
                pos += snprintf(thm_buf + pos, sizeof(thm_buf) - pos, ",%.2f", thermal.pixels[i]);
            }
            if (pos < (int)sizeof(thm_buf) - 2) {
                thm_buf[pos++] = '\n';
                thm_buf[pos] = '\0';
                sendPacketToOutputs(thm_buf, (size_t)pos);
            }
        }
    }
}

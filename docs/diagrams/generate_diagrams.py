#!/usr/bin/env python3
"""Generate clean architecture, algorithm, and per-mode flow diagrams as PNGs."""

import os
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

OUT_DIR = os.path.dirname(os.path.abspath(__file__))

plt.rcParams['font.sans-serif'] = ['Segoe UI', 'Arial', 'DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False

BG = '#0b1220'
CARD_BG = '#111a2e'
TEXT = '#f8fafc'
MUTED = '#94a3b8'

BLUE = ('#0f2942', '#38bdf8')
GREEN = ('#0d2e22', '#22c55e')
AMBER = ('#33240c', '#f59e0b')
RED = ('#361318', '#ef4444')
PURPLE = ('#24163b', '#a78bfa')
SLATE = ('#162033', '#64748b')


def new_fig(title: str, subtitle: str, w: float = 17.0, h: float = 10.2):
    fig, ax = plt.subplots(figsize=(w, h), dpi=160)
    fig.patch.set_facecolor(BG)
    ax.set_facecolor(BG)
    ax.set_xlim(0, 100)
    ax.set_ylim(0, 100)
    ax.axis('off')
    ax.text(50, 96.5, title, ha='center', va='center', fontsize=16.5, fontweight='bold', color=TEXT)
    ax.text(50, 93.0, subtitle, ha='center', va='center', fontsize=10.2, color=MUTED)
    return fig, ax


def draw_group(ax, x, y, w, h, title, color='#38bdf8'):
    box = FancyBboxPatch(
        (x, y), w, h,
        boxstyle='round,pad=0.35,rounding_size=1.3',
        facecolor=CARD_BG, edgecolor=color, linewidth=1.3, linestyle='--', alpha=0.90, zorder=1
    )
    ax.add_patch(box)
    ax.text(x + 1.3, y + h - 1.1, title, ha='left', va='top', fontsize=9.8, fontweight='bold', color=color, zorder=2)


def draw_box(ax, x, y, w, h, title, body='', theme=BLUE, title_size=10.0, body_size=8.4, radius=1.1):
    fc, ec = theme
    box = FancyBboxPatch(
        (x, y), w, h,
        boxstyle=f'round,pad=0.3,rounding_size={radius}',
        facecolor=fc, edgecolor=ec, linewidth=1.7, zorder=3
    )
    ax.add_patch(box)
    cx = x + w / 2.0
    if body:
        title_y = y + h - 1.4
        ax.text(cx, title_y, title, ha='center', va='top', fontsize=title_size, fontweight='bold', color=TEXT, zorder=4)
        body_cy = y + (h - 2.6) * 0.46
        ax.text(cx, body_cy, body, ha='center', va='center', fontsize=body_size, color='#cbd5e1', linespacing=1.32, zorder=4)
    else:
        ax.text(cx, y + h / 2.0, title, ha='center', va='center', fontsize=title_size, fontweight='bold', color=TEXT, linespacing=1.3, zorder=4)


def draw_diamond(ax, cx, cy, w, h, label, theme=AMBER, fontsize=9.0):
    fc, ec = theme
    hw, hh = w / 2.0, h / 2.0
    poly = plt.Polygon(
        [(cx, cy + hh), (cx + hw, cy), (cx, cy - hh), (cx - hw, cy)],
        closed=True, facecolor=fc, edgecolor=ec, linewidth=1.7, zorder=3
    )
    ax.add_patch(poly)
    ax.text(cx, cy, label, ha='center', va='center', fontsize=fontsize, fontweight='bold', color=TEXT, linespacing=1.25, zorder=4)


def arrow(ax, x1, y1, x2, y2, label='', color='#94a3b8', rad=0.0, lx=None, ly=None, fontsize=8.2):
    arr = FancyArrowPatch(
        (x1, y1), (x2, y2),
        connectionstyle=f'arc3,rad={rad}',
        arrowstyle='-|>,head_length=5.5,head_width=3.3',
        color=color, linewidth=1.55, zorder=2
    )
    ax.add_patch(arr)
    if label:
        mx = (x1 + x2) / 2.0 if lx is None else lx
        my = (y1 + y2) / 2.0 if ly is None else ly
        ax.text(
            mx, my, label, ha='center', va='center', fontsize=fontsize,
            color=color, fontweight='bold',
            bbox=dict(boxstyle='round,pad=0.22', facecolor=BG, edgecolor='none', alpha=0.92),
            zorder=5
        )


def ortho_arrow(ax, pts, label='', color='#94a3b8', lx=None, ly=None, fontsize=8.2):
    """Draw clean orthogonal polyline through pts[:-1] and arrowhead on last segment."""
    if len(pts) >= 3:
        xs = [p[0] for p in pts[:-1]]
        ys = [p[1] for p in pts[:-1]]
        ax.plot(xs, ys, color=color, linewidth=1.55, solid_capstyle='round', zorder=2)
    x1, y1 = pts[-2]
    x2, y2 = pts[-1]
    arr = FancyArrowPatch(
        (x1, y1), (x2, y2),
        arrowstyle='-|>,head_length=5.5,head_width=3.3',
        color=color, linewidth=1.55, zorder=2
    )
    ax.add_patch(arr)
    if label:
        mx = pts[len(pts) // 2][0] if lx is None else lx
        my = pts[len(pts) // 2][1] if ly is None else ly
        ax.text(
            mx, my, label, ha='center', va='center', fontsize=fontsize,
            color=color, fontweight='bold',
            bbox=dict(boxstyle='round,pad=0.22', facecolor=BG, edgecolor='none', alpha=0.92),
            zorder=5
        )


def save(fig, filename):
    path = os.path.join(OUT_DIR, filename)
    fig.savefig(path, dpi=160, bbox_inches='tight', facecolor=BG)
    plt.close(fig)
    print(f'Generated: {path}')


def gen_01_system_architecture():
    fig, ax = new_fig(
        'SƠ ĐỒ CHỨC NĂNG & KIẾN TRÚC TOÀN HỆ THỐNG ROBOT',
        'Raspberry Pi 4 (ROS 2 Humble) + ESP32-WROOM-32 + YDLIDAR X4 + Camera AI + Cảm biến & Chấp hành',
        w=17.5, h=10.6
    )

    # 1. Power block
    draw_group(ax, 2, 70, 38, 20, '1. KHỐI NGUỒN (PIN 3S -> 12V / 5V / 3.3V)', '#f59e0b')
    draw_box(ax, 3.5, 79.0, 16.5, 7.2, 'Pin LiPo 3S (11.1–12.6V)', 'Qua công tắc tổng 20A\nCấp nguồn 12V trực tiếp', AMBER, 9.5, 8.0)
    draw_box(ax, 21.8, 79.0, 16.7, 7.2, 'Hạ áp XL4015 (5V - 5A)', 'Cấp nguồn ổn định USB-C\nhoặc chân 5V cho Pi 4', AMBER, 9.5, 8.0)
    draw_box(ax, 3.5, 71.0, 16.5, 6.8, 'Hạ áp LM2596 (5.0V)', 'Cấp VIN ESP32 & cổng\nUSB_PWR của LiDAR', AMBER, 9.5, 8.0)
    draw_box(ax, 21.8, 71.0, 16.7, 6.8, 'Nhánh 12V Trực tiếp', 'Cấp +12V cho cầu H L298N\n(Motor Trái/Phải) & Còi', AMBER, 9.5, 8.0)

    # 2. Low-level ESP32
    draw_group(ax, 2, 5, 38, 62, '2. KHỐI CHẤP HÀNH & CẢM BIẾN CẤP THẤP (ESP32 - 50Hz)', '#22c55e')
    draw_box(ax, 3.5, 50.5, 35, 12.2, 'ESP32-WROOM-32 DevKit V1',
             'PID vận tốc 2 bánh 50Hz + Feedforward tuyến tính + Turn Kick\nTích phân Odometry RK2+ | Giao tiếp USB / UDP:8888 / UART2\nWebServer cục bộ (port 80) + AP dự phòng Robot_ESP32_Test', GREEN, 10.0, 8.2)
    draw_box(ax, 3.5, 35.5, 16.8, 11.5, 'Cầu H L298N (2kHz PWM)',
             'Trái: ENA(25), IN1(26), IN2(27)\nPhải: ENB(14), IN3(13), IN4(2)\nĐiều khiển 2 bánh chủ động', BLUE, 9.4, 8.0)
    draw_box(ax, 21.7, 35.5, 16.8, 11.5, '2x Encoder Vuông Pha',
             'Trái: A(32), B(18) | Phải: A(19), B(23)\nĐọc 2 sườn CHANGE (660 xung)\nTự tắt PID nếu 1 kênh lỗi', BLUE, 9.4, 8.0)
    draw_box(ax, 3.5, 20.5, 16.8, 11.5, 'Bus I2C (SDA 21 / SCL 22)',
             'MPU6050 (0x68): Gyro Z + Accel\nAMG8833 (0x69): Nhiệt 8x8\nCảnh báo nhiệt >= 45.0 °C', PURPLE, 9.4, 8.0)
    draw_box(ax, 21.7, 20.5, 16.8, 11.5, 'Thanh Dò Line 5 Kênh',
             'ADC1: GPIO 36, 39, 34, 35, 33\nHiệu chuẩn Nền/Vạch lưu NVS\nĐiều khiển PD + cứu line', PURPLE, 9.4, 8.0)
    draw_box(ax, 3.5, 7.0, 35, 10.2, 'Đèn & Còi Cảnh Báo (GPIO 4 & GPIO 5 - Active HIGH)',
             'Kêu 150ms báo khởi động | Nhận lệnh RLY,1/0 từ Pi hoặc nhiệt AMG8833\nHỗ trợ nút Cưỡng chế tắt còi (/api/alarm/silence) từ Web Dashboard', RED, 9.6, 8.1)

    # 3. High-level Pi 4
    draw_group(ax, 44, 24, 54, 66, '3. KHỐI XỬ LÝ TRUNG TÂM RASPBERRY PI 4 (ROS 2 HUMBLE)', '#38bdf8')
    draw_box(ax, 46, 73.0, 24, 12.8, 'esp32_bridge_node',
             'Auto: ưu tiên USB (/dev/esp32) <-> UDP:8888\nPublish: /odom, /imu/data_raw, /line_sensor,\n/thermal/*, /alarm_state | Sub: /cmd_vel, /alarm_cmd', BLUE, 9.8, 8.1)
    draw_box(ax, 72, 73.0, 24, 12.8, 'YDLIDAR X4 Driver (/dev/ydlidar)',
             'Quét Laser 360° (7–9 Hz) -> /scan\nQua adapter EAI CP2102 (đã vá DTR)\nBật/tắt quay trực tiếp từ Web Dashboard', BLUE, 9.8, 8.1)
    draw_box(ax, 46, 56.5, 24, 12.8, 'line_follower & avoidance.py',
             'line_follower: PD 5 kênh + cứu line 3 bước\navoidance.py: Lọc tia, lùi lấy góc,\nquay chốt hướng + TurnKickHelper', GREEN, 9.8, 8.1)
    draw_box(ax, 72, 56.5, 24, 12.8, 'map_patrol & SLAM Toolbox',
             'Vẽ bản đồ 2D OccupancyGrid (/map)\nLưu/nạp file .pgm + .yaml\nTuần tra tuần tự theo danh sách Waypoint', GREEN, 9.8, 8.1)
    draw_box(ax, 46, 40.5, 24, 12.5, 'vision_detector (Camera AI)',
             'Hot-plug CSI / USB (/dev/video0, MJPG)\nYOLOv4-tiny (fallback OpenCV HOG)\nLưu 30 ảnh cảnh báo + tự kích còi', PURPLE, 9.8, 8.1)
    draw_box(ax, 72, 40.5, 24, 12.5, 'web_dashboard_node (:8000)',
             'HTTP Server + REST API + MJPEG Stream\nĐiều khiển Manual / Line / Avoid / Patrol\nTích hợp trang Wi-Fi & nút Tắt còi khẩn', BLUE, 9.8, 8.1)
    draw_box(ax, 46, 26.0, 24, 11.2, 'pirobot-wifi.service (:8088)',
             'Watchdog mất Wi-Fi -> Phát PiRobot-Setup\nĐiều hướng port 80 -> 8000 / 8088\nPublish mDNS wifi.local & pirobot.local', AMBER, 9.8, 8.1)
    draw_box(ax, 72, 26.0, 24, 11.2, 'mqtt_telemetry & URDF / TF',
             'mqtt_telemetry: Stream JSON cho PC GUI\nrobot_state_publisher: Cây TF chuẩn\nmap -> odom -> base_footprint -> laser', SLATE, 9.8, 8.1)

    # 4. User block
    draw_group(ax, 44, 5, 54, 14.5, '4. NGƯỜI DÙNG & NGOẠI VI', '#a78bfa')
    draw_box(ax, 46, 6.6, 24, 9.0, 'Trình duyệt PC / Điện thoại',
             'http://pirobot.local (Dashboard Robot)\nhttp://wifi.local (Cấu hình Wi-Fi khi mất mạng)', PURPLE, 9.8, 8.1)
    draw_box(ax, 72, 6.6, 24, 9.0, 'RViz2 / Nav2 / App MQTT',
             'ROS_DOMAIN_ID=30 | Topic /scan, /map\nMQTT omni_robot/telemetry & cmd_vel', SLATE, 9.8, 8.1)

    # Clean orthogonal arrows along whitespace channels
    ortho_arrow(ax, [(38.5, 82.6), (42.0, 82.6), (42.0, 82.6), (46.0, 82.6)], '5V USB-C', '#f59e0b', lx=42.2, ly=85.5)
    ortho_arrow(ax, [(38.5, 57.5), (42.0, 57.5), (42.0, 77.0), (46.0, 77.0)], 'USB / UDP', '#38bdf8', lx=42.0, ly=68.5)
    arrow(ax, 11.9, 50.5, 11.9, 47.0, 'PWM', '#22c55e', lx=14.6, ly=48.8)
    arrow(ax, 30.1, 47.0, 30.1, 50.5, 'ISR 2x', '#38bdf8', lx=33.3, ly=48.8)
    # I2C and ADC routed outside left/right margins inside group 2
    ortho_arrow(ax, [(3.5, 26.2), (2.7, 26.2), (2.7, 54.0), (3.5, 54.0)], 'I2C', '#a78bfa', lx=2.7, ly=41.5)
    ortho_arrow(ax, [(38.5, 26.2), (39.3, 26.2), (39.3, 54.0), (38.5, 54.0)], 'ADC1', '#a78bfa', lx=39.3, ly=41.5)
    ortho_arrow(ax, [(20.9, 50.5), (20.9, 17.2)], 'GPIO 4,5', '#ef4444', lx=20.9, ly=33.5)

    arrow(ax, 84, 73.0, 84, 69.3, '/scan', '#38bdf8', lx=86.8, ly=71.2)
    arrow(ax, 72.0, 62.9, 70.0, 62.9, '', '#22c55e')
    arrow(ax, 84, 56.5, 84, 53.0, 'Map', '#38bdf8', lx=86.6, ly=54.8)
    arrow(ax, 70.0, 46.8, 72.0, 46.8, '', '#a78bfa')
    # Port 80 routes cleanly around Group 4 title into Web Browser box
    ortho_arrow(ax, [(60.5, 26.0), (60.5, 15.6)], 'Port 80 -> 8088', '#f59e0b', lx=55.0, ly=21.8)
    ortho_arrow(ax, [(71.0, 46.8), (71.0, 21.8), (66.5, 21.8), (66.5, 15.6)], 'Port 80 -> 8000', '#38bdf8', lx=76.5, ly=21.8)

    save(fig, '01_kien_truc_he_thong.png')


def gen_02_motor_pid_odom():
    fig, ax = new_fig(
        'THUẬT TOÁN ĐIỀU KHIỂN ĐỘNG CƠ 50Hz & ODOMETRY RK2+ (ESP32)',
        'Động học vi sai + Slew bất đối xứng + Feedforward tuyến tính + PID vận tốc + Bảo vệ Encoder + RK2',
        w=17.5, h=10.2
    )

    # Top row (y = 74..87)
    draw_box(ax, 3, 74, 15.5, 13, '1. Lệnh (vx, wz)', 'Từ ROS /cmd_vel,\nManual, Line, Waypoint\n(Deadband 0.015 m/s)', BLUE, 9.8, 8.2)
    draw_box(ax, 21.5, 74, 17.5, 13, '2. Động học nghịch', 'vL = vx - 0.5*wz*L\nvR = vx + 0.5*wz*L\nGiữ tỉ lệ khi bão hòa', BLUE, 9.8, 8.2)
    draw_box(ax, 42, 74, 18, 13, '3. Slew bất đối xứng', 'Tăng tốc: 1.8 m/s²\nPhanh: 3.0 m/s²\nĐảo chiều: nhảy qua 0', GREEN, 9.8, 8.2)
    draw_box(ax, 63, 74, 18, 13, '4. Feedforward + Trim', 'Ramp 0 -> 0.04 m/s\nMinPWM: 120 (thẳng),\n185 (quay tại chỗ)', GREEN, 9.8, 8.2)
    draw_box(ax, 84, 74, 13, 13, '5. L298N PWM', 'Tần số 2 kHz\n8-bit (0..255)\nIN1..4 chiều quay', AMBER, 9.8, 8.2)

    arrow(ax, 18.5, 80.5, 21.5, 80.5, color='#38bdf8')
    arrow(ax, 39.0, 80.5, 42.0, 80.5, color='#22c55e')
    arrow(ax, 60.0, 80.5, 63.0, 80.5, color='#22c55e')
    arrow(ax, 81.0, 80.5, 84.0, 80.5, 'u=FF+PID', '#f59e0b', ly=83.8)

    # Middle row (y = 45..64)
    draw_box(ax, 3, 45, 28.5, 19, 'Xung kích & Chống kẹt (Kick / Stall Boost)',
             'Khởi động từ 0 / Đảo chiều / Bắt đầu quay tại chỗ:\n'
             '• Phát xung 220ms: KICK_DRIVE=215 | KICK_TURN=255\n'
             '• Đóng băng tích phân PID chống vọt lố trong lúc kích\n'
             '• Hết 220ms mà bánh đứng im >120ms -> đẩy lên 255', AMBER, 9.6, 8.2)

    draw_box(ax, 35, 45, 29, 19, 'PID Vận tốc 2 bánh (50 Hz - micros)',
             'Kp=180, Ki=140, Kd=1.5 | Lọc D thông thấp alpha=0.25\n'
             'Anti-windup: Back-calculation / clamping [-150..+150]\n'
             'Chống đảo ngược chiều PWM so với lệnh đang chạy\n'
             'Straight Assist: Bù wz bằng Gyro Z (tự ngắt >31°)', GREEN, 9.6, 8.2)

    draw_box(ax, 67.5, 45, 29.5, 19, 'Bảo vệ sức khỏe Encoder (Symmetric Guard)',
             'Kiểm tra theo vận tốc đã slew (tránh báo giả):\n'
             '• Mất xung: |cmdV|>0.10 & |measV|<0.008 (>500ms)\n'
             '• Ngược pha: cmdV và measV ngược dấu (>350ms)\n'
             '-> Nếu 1 bánh lỗi: TẮT PID CẢ 2 BÁNH (Open-Loop FF)', RED, 9.6, 8.2)

    # Orthogonal routes in gap y = 66..73
    ortho_arrow(ax, [(51.0, 74.0), (51.0, 64.0)], 'slewCmdV', '#22c55e', lx=47.0, ly=69.5)
    ortho_arrow(ax, [(17.0, 64.0), (17.0, 69.0), (72.0, 69.0), (72.0, 74.0)], 'Kick / Boost', '#f59e0b', lx=30.0, ly=69.0)
    ortho_arrow(ax, [(56.5, 64.0), (56.5, 71.0), (76.0, 71.0), (76.0, 74.0)], 'pidOut', '#22c55e', lx=65.0, ly=71.0)
    ortho_arrow(ax, [(67.5, 54.5), (64.0, 54.5)], 'forceOpenLoop', '#ef4444', lx=65.8, ly=58.0)

    # Bottom row (y = 10..33)
    draw_box(ax, 3, 10, 28.5, 22, 'Đọc Encoder & Lọc vận tốc',
             'Ngắt 2 sườn (CHANGE) kênh A + đọc kênh B\n'
             '660 xung/vòng -> dDist = dTicks * (PI*0.065)/660\n'
             'Lọc EMA: measV = 0.5*measV + 0.5*(dDist/dt)', PURPLE, 9.6, 8.2)

    draw_box(ax, 35, 10, 29, 22, 'Cảm biến MPU6050 (I2C 400kHz)',
             'Calib offset Gyro lúc khởi động (200 mẫu)\n'
             'Deadband nhiễu tĩnh < 0.35 deg/s\n'
             'Nếu MPU6050 sẵn sàng: dYaw = imu.gz * dt\n'
             'Fallback vi sai: dYaw = (dDistR - dDistL)/0.180', PURPLE, 9.6, 8.2)

    draw_box(ax, 67.5, 10, 29.5, 22, 'Tích phân Odometry cung tròn (RK2+)',
             'Nếu |dYaw| < 1e-6:\n'
             '  x += dC*cos(yaw); y += dC*sin(yaw)\n'
             'Ngược lại (cung tròn chính xác R = dC/dYaw):\n'
             '  x += R*(sin(yaw+dYaw) - sin(yaw))\n'
             '  y -= R*(cos(yaw+dYaw) - cos(yaw))\n'
             'Gửi TEL (20Hz) lên Pi 4: vel, imu, line, temp, x, y, yaw', BLUE, 9.6, 8.1)

    # Feedback lines in channel y = 34..43 and right margin x = 98.5
    ortho_arrow(ax, [(97.0, 80.5), (98.7, 80.5), (98.7, 6.0), (17.2, 6.0), (17.2, 10.0)], 'Chuyển động thực', '#94a3b8', lx=55.0, ly=6.0)
    ortho_arrow(ax, [(17.2, 32.0), (17.2, 39.0), (43.0, 39.0), (43.0, 45.0)], 'measVelL/R', '#a78bfa', lx=28.0, ly=39.0)
    ortho_arrow(ax, [(43.0, 39.0), (82.0, 39.0), (82.0, 45.0)], '', '#a78bfa')
    ortho_arrow(ax, [(31.5, 21.0), (33.3, 21.0), (33.3, 35.5), (80.0, 35.5), (80.0, 32.0)], 'dCenter', '#a78bfa', lx=56.0, ly=35.5)
    arrow(ax, 64.0, 21.0, 67.5, 21.0, 'dYaw', '#a78bfa', ly=23.5)

    save(fig, '02_dieu_khien_dong_co_pid_odom.png')


def gen_03_manual_mode():
    fig, ax = new_fig(
        'SƠ ĐỒ CHỨC NĂNG & LUỒNG XỬ LÝ: CHẾ ĐỘ THỦ CÔNG (MANUAL)',
        'Điều khiển qua Web Dashboard Pi 4 (WASDQE / Nút bấm) hoặc Web cục bộ ESP32 với 2 lớp Watchdog an toàn',
        w=16.5, h=9.2
    )

    draw_box(ax, 4, 65, 24, 18, '1. Người dùng / Web Dashboard',
             'Nút bấm UI hoặc phím WASD / QE\nGửi lặp mỗi 160ms khi giữ phím\nThanh trượt tốc độ dài & xoay\nPhím Space / E-STOP dừng khẩn', PURPLE)

    draw_box(ax, 36, 65, 26, 18, '2. web_dashboard_node (Pi)',
             'Nhận GET /api/cmd?vx&vy&wz\nChỉ nhận lệnh khi mode == "manual"\nVòng lặp 10Hz kiểm tra Watchdog:\nNếu mất lệnh > 0.5s -> gửi (0,0,0)', BLUE)

    draw_box(ax, 70, 65, 26, 18, '3. esp32_bridge_node (25Hz)',
             'Chuyển /cmd_vel -> CMD,vx,vy,wz\nƯu tiên USB (/dev/esp32)\nMất USB -> Tự chuyển Wi-Fi UDP:8888\nWatchdog Pi > 0.5s -> gửi 0', BLUE)

    draw_box(ax, 70, 36, 26, 18, '4. ESP32 MODE_ROS_CMD',
             'Watchdog ESP32 (CMD_TIMEOUT_MS):\nQuá 500ms không có CMD -> stopAllMotors()\nNếu đi thẳng (|vx|>0.05, |wz|<0.02):\nBật giữ hướng Straight Assist (nếu bật)', GREEN)

    draw_box(ax, 36, 36, 26, 18, '5. Web cục bộ ESP32 (Dự phòng)',
             'Truy cập http://robotlidar.local\nhoặc AP 192.168.4.1 (MODE_MANUAL)\nWatchdog riêng WEB_MANUAL_MS = 1200ms\nTest từng bánh độc lập & đảo chiều', AMBER)

    draw_box(ax, 36, 8, 60, 17, '6. Bộ điều khiển động cơ 50Hz -> L298N',
             'Slew Rate bất đối xứng (giúp khởi động & phanh êm) + Linearized FF + Velocity PID\n'
             'Khi dừng thường (vx=0, wz=0): giảm tốc mượt về 0 | Khi bấm E-STOP: cắt PWM tức thì', GREEN)

    draw_box(ax, 4, 36, 24, 18, '7. Cảnh báo & Cưỡng chế tắt còi',
             'Nút [Còi: BẬT/TẮT] -> /api/alarm\nNút [Tắt còi cưỡng chế] -> /api/alarm/silence:\nTắt Tự còi khi thấy người + gửi RLY,0 x2', RED)

    arrow(ax, 28, 74, 36, 74, '/api/cmd', '#a78bfa')
    arrow(ax, 62, 74, 70, 74, '/cmd_vel', '#38bdf8')
    arrow(ax, 83, 65, 83, 54, 'Serial / UDP', '#38bdf8')
    arrow(ax, 83, 36, 83, 25, 'setRobotTwist()', '#22c55e')
    arrow(ax, 49, 36, 49, 25, 'setRobotTwist()', '#f59e0b')
    arrow(ax, 16, 65, 16, 54, '/api/alarm*', '#ef4444')
    # Route RLY,1 / RLY,0 cleanly along channel y=59 above Box 5
    ortho_arrow(ax, [(16.0, 54.0), (16.0, 59.0), (76.0, 59.0), (76.0, 54.0)], 'RLY,1 / RLY,0', '#ef4444', lx=49.0, ly=59.0)

    save(fig, '03_che_do_thu_cong_va_giam_sat.png')


def gen_04_line_follower():
    fig, ax = new_fig(
        'SƠ ĐỒ THUẬT TOÁN CHẾ ĐỘ DÒ LINE 5 KÊNH (PD + CỨU LINE 3 GIAI ĐOẠN)',
        'Hoạt động đồng bộ trên cả ROS 2 node (line_follower_node.py) lẫn firmware dự phòng ESP32 (MODE_LINE)',
        w=16.5, h=9.6
    )

    draw_box(ax, 4, 72, 26, 15, '1. Đọc 5 kênh ADC1 (50 Hz)',
             'GPIO 36, 39, 34, 35, 33 (Trái -> Phải)\nSo sánh với ngưỡng Hysteresis ±80\ndựa trên mẫu Nền & Vạch đã lưu NVS\n-> Tạo bitmask 5 bit (S1..S5)', PURPLE)

    draw_box(ax, 37, 72, 26, 15, '2. Tính sai số có trọng số',
             'Trọng số: [-2.0, -1.0, 0.0, +1.0, +2.0]\nweightedSum = Sum(w[i]) với bit i = 1\ncount = số mắt đang bắt được vạch', BLUE)

    draw_diamond(ax, 82, 79.5, 24, 15, 'count > 0 ?\n(Còn thấy vạch?)', AMBER)

    draw_box(ax, 4, 41, 42, 22, '3A. Điều khiển PD bám vạch & Giảm tốc theo độ cong',
             'err = weightedSum / count  (Âm: lệch trái | Dương: lệch phải)\n'
             'Lưu hướng cuối: last_turn_sign = -1 (err>0) hoặc +1 (err<0)\n'
             'Đạo hàm lọc thông thấp: d_filt = 0.25*raw_d + 0.75*d_filt\n'
             '  (Reset đạo hàm khi vừa bắt lại vạch -> không giật derivative kick)\n'
             'wz = clamp(-Kp*err + Kd*d_filt, -1.80, +1.80)\n'
             'speed_factor = max(0.22, 1.0 - 0.38*|err|)  -> vx = base_v * speed_factor', GREEN)

    draw_box(ax, 54, 46, 42, 17, '3B. Khi mất vạch (count == 0) -> Reset PD & Tính lost_sec',
             'Reset prev_error & d_filtered = 0 | Bắt đầu đếm thời gian mất vạch\n'
             'Phân chia 3 giai đoạn cứu line tùy theo lost_sec & |last_error|:', RED)

    draw_box(ax, 54, 23, 13, 17, 'Giai đoạn 1\nQua khe đứt',
             'lost_sec < 0.25s\n& |last_err| < 0.9\n\nvx = 0.5*base_v\nwz = 0', BLUE)
    draw_box(ax, 68.5, 23, 13.5, 17, 'Giai đoạn 2\nXoay tìm line',
             'lost_sec < 3.0s\n\nvx = 0\nwz = sign * 1.10\n(quay về bên cuối)', AMBER)
    draw_box(ax, 83.5, 23, 12.5, 17, 'Giai đoạn 3\nDừng an toàn',
             'lost_sec >= 3.0s\n\nvx = 0, wz = 0\nChờ bắt lại line', RED)

    draw_box(ax, 22, 6, 56, 11, '4. Xuất lệnh Twist (vx, 0, wz) -> /cmd_vel -> esp32_bridge -> PID 2 bánh',
             'Thoát ngay nếu chuyển mode hoặc bấm E-STOP (/line_follow_enable = false)', GREEN)

    arrow(ax, 30, 79.5, 37, 79.5, 'mask', '#a78bfa')
    arrow(ax, 63, 79.5, 70, 79.5, color='#38bdf8')
    arrow(ax, 74, 73.5, 30, 63, 'CÓ (count > 0)', '#22c55e', lx=50, ly=67.5)
    arrow(ax, 82, 72.0, 82, 63, 'KHÔNG (count == 0)', '#ef4444', lx=89.5, ly=67.5)
    arrow(ax, 60.5, 46, 60.5, 40, color='#38bdf8')
    arrow(ax, 75.2, 46, 75.2, 40, color='#f59e0b')
    arrow(ax, 89.7, 46, 89.7, 40, color='#ef4444')
    arrow(ax, 25, 41, 42, 17, color='#22c55e')
    arrow(ax, 60.5, 23, 52, 17, color='#38bdf8')
    arrow(ax, 75.2, 23, 58, 17, color='#f59e0b')
    arrow(ax, 89.7, 23, 65, 17, color='#ef4444')

    save(fig, '04_che_do_do_line_pd.png')


def gen_05_lidar_avoidance():
    fig, ax = new_fig(
        'SƠ ĐỒ THUẬT TOÁN TỰ HÀNH TRÁNH VẬT CẢN LIDAR 360° (avoidance.py)',
        'Lọc nhiễu 1 tia + Phân vùng hành lang thân xe + Lùi lấy góc + Quay chốt hướng + TurnKickHelper',
        w=17.0, h=10.2
    )

    draw_box(ax, 3, 73, 25, 15, '1. Lọc quét YDLIDAR X4',
             'compute_scan_sectors() (REP-103):\n'
             '• Hành lang trước/sau (|y| <= 0.24m)\n'
             '• Front (±28°), FL/FR (25..75°)\n'
             '• Left/Right (28..110°), Rear (>135°)\n'
             'Dùng _robust_min() bỏ tia nhiễu đơn lẻ', BLUE)

    draw_box(ax, 32, 73, 30, 15, '2. Chọn hướng thoát (_pick_dir)',
             'Tính left_clear & right_clear bằng\n'
             '50% min thứ 2 + 50% phân vị thứ 10%\n'
             'Nếu 1 bên sát (<0.36m) -> chọn bên kia\n'
             'CHỐT hướng _avoid_dir cho đến khi thoáng\n'
             '(Chống lắc lư đầu trái/phải qua lại)', PURPLE)

    draw_box(ax, 66, 73, 31, 15, '3. Pha đang chạy theo Timer',
             'Ưu tiên kiểm tra trước:\n'
             '• now < _backup_until & rear > 0.32m:\n'
             '  Tiếp tục lùi vx = -0.22 m/s\n'
             '• now < _turn_until:\n'
             '  Quay tại chỗ + TurnKick (2.75..3.20 rad/s)', AMBER)

    draw_diamond(ax, 15, 51, 22, 13, 'Sát trước < 0.34m\nhoặc FL/FR < 0.24m?', RED)
    draw_diamond(ax, 42, 51, 22, 13, 'Chặn trước < 0.56m\nhoặc FL/FR < 0.30m?', AMBER)
    draw_diamond(ax, 69, 51, 21, 13, 'Vùng giảm tốc\nfront_eff < 0.88m?', BLUE)
    draw_box(ax, 84, 44.5, 13, 13, 'Thoát / Tách lề', 'Giữ hướng né 0.45s\nNếu sát tường bên\n(<0.36m) tách 0.65\nElse chạy thẳng', GREEN)

    draw_box(ax, 3, 22, 24, 17, 'BACKUP + PIVOT (Hoặc BLOCKED)',
             'Nếu phía sau > 0.32m:\n'
             '  Lùi 0.65s (-0.22 m/s) -> Quay 0.70s\n'
             'Nếu cả trước & sau đều bị chặn:\n'
             '  Quay tại chỗ mạnh (TurnKick 3.20)\n'
             '  Trạng thái: backup / blocked', RED)

    draw_box(ax, 30, 22, 25, 17, 'TURN_AVOID (+ Thoát kẹt góc)',
             'Quay tại chỗ 2.75 rad/s + TurnKick\n'
             '• Vào sát <0.52m lần đầu & sau >0.44m:\n'
             '  Lùi ngắn 0.45s để lấy góc quay đầu\n'
             '• Nếu quay cùng 1 chỗ > 2.4s:\n'
             '  Lùi sâu 0.75s & đổi góc thoát kẹt', AMBER)

    draw_box(ax, 58, 22, 24, 17, 'STEER (Ôm cua giữ 2 bánh chạy)',
             'Giảm dần theo tỷ lệ khoảng cách:\n'
             '  vx >= 0.22 m/s (không dừng đột ngột)\n'
             '  wz trong [0.55..1.05] rad/s\n'
             'Đảm bảo bánh trong không bị PWM=0\n'
             'Giữ _hold_until = now + 0.45s', BLUE)

    draw_box(ax, 84, 22, 13, 17, 'CLEAR',
             'Giải phóng chốt hướng\n_avoid_dir = 0\n\nvx = cruise_vx\nwz = 0 (hoặc tách)', GREEN)

    draw_box(ax, 14, 5, 72, 10, '4. Xuất (vx, wz) -> /cmd_vel (10Hz) | Dùng chung cho cả auto_avoid và map_patrol',
             'TurnKickHelper: kích 3.20 rad/s trong 0.25s khi bắt đầu xoay hoặc đảo chiều xoay để thắng ma sát bánh tự lựa', GREEN)

    arrow(ax, 28, 80.5, 32, 80.5, color='#38bdf8')
    arrow(ax, 62, 80.5, 66, 80.5, color='#a78bfa')
    arrow(ax, 15, 73, 15, 57.5, color='#94a3b8')
    arrow(ax, 26, 51, 31, 51, 'Không', '#94a3b8')
    arrow(ax, 53, 51, 58.5, 51, 'Không', '#94a3b8')
    arrow(ax, 79.5, 51, 84, 51, 'Không', '#22c55e')
    arrow(ax, 15, 44.5, 15, 39, 'Có', '#ef4444')
    arrow(ax, 42, 44.5, 42, 39, 'Có', '#f59e0b')
    arrow(ax, 69, 44.5, 69, 39, 'Có', '#38bdf8')
    arrow(ax, 90.5, 44.5, 90.5, 39, color='#22c55e')
    arrow(ax, 15, 22, 30, 15, color='#ef4444')
    arrow(ax, 42.5, 22, 45, 15, color='#f59e0b')
    arrow(ax, 70, 22, 60, 15, color='#38bdf8')
    arrow(ax, 90.5, 22, 75, 15, color='#22c55e')

    save(fig, '05_che_do_tu_hanh_lidar.png')


def gen_06_patrol_ai_wifi():
    fig, ax = new_fig(
        'SƠ ĐỒ TUẦN TRA BẢN ĐỒ SLAM, CAMERA AI AN NINH & TỰ PHÁT WI-FI',
        'Ba luồng nghiệp vụ song song trên Raspberry Pi 4: map_patrol.py + vision_detector.py + pirobot_wifi_service.py',
        w=17.5, h=10.2
    )

    # Column 1: Map Patrol
    draw_group(ax, 2, 6, 36, 82, 'LUỒNG A: SLAM & TUẦN TRA WAYPOINT (10Hz)', '#38bdf8')
    draw_box(ax, 4, 73, 32, 10.5, 'SLAM Toolbox / Nạp bản đồ .yaml+.pgm',
             'Tạo OccupancyGrid (-1, 0..100), tính diện tích m²\nChọn Waypoints P1..Pn trên Canvas Web', BLUE)
    draw_diamond(ax, 20, 61, 24, 10, 'Tới điểm Pn?\n(dist < 0.22m)', GREEN)
    draw_box(ax, 4, 42.5, 32, 10.5, 'Tăng idx -> P(n+1) (hoặc Loop / Kết thúc)',
             'Kiểm tra ObstacleAvoider (scan < 1.5s)\nNếu đang né -> ưu tiên lệnh avoidance.py', AMBER)
    draw_diamond(ax, 20, 30.5, 24, 10, 'Quay tại chỗ?\n|err|>0.42 / <0.16', PURPLE)
    draw_box(ax, 4, 9.5, 15, 13, 'TURNING', 'vx = 0\nwz = TurnKick\n(2.5..3.0 rad/s)', PURPLE)
    draw_box(ax, 21, 9.5, 15, 13, 'MOVING', 'v = min(spd,\nsqrt(2*0.45*d))\n* cos(err)', GREEN)

    arrow(ax, 20, 73, 20, 66, color='#38bdf8')
    arrow(ax, 20, 56, 20, 53, 'Chuyển điểm / Né', '#f59e0b')
    arrow(ax, 20, 42.5, 20, 35.5, 'Đường thoáng', '#38bdf8')
    arrow(ax, 13, 26.5, 11.5, 22.5, 'Có', '#a78bfa')
    arrow(ax, 27, 26.5, 28.5, 22.5, 'Không', '#22c55e')

    # Column 2: Camera AI & Alarm
    draw_group(ax, 40, 6, 28, 82, 'LUỒNG B: CAMERA AI & CÒI BÁO ĐỘNG', '#a78bfa')
    draw_box(ax, 42, 73, 24, 10.5, 'Hot-plug Camera (/dev/video*)',
             'Ưu tiên MJPG 640x480 @ 15fps\nStream MJPEG -> /api/camera.mjpg', PURPLE)
    draw_box(ax, 42, 56.5, 24, 11.5, 'YOLOv4-tiny (OpenCV DNN CPU)',
             'Fallback OpenCV HOG nếu thiếu weights\nVẽ khung + % tin cậy + tọa độ (x, y)', PURPLE)
    draw_diamond(ax, 54, 42.5, 21, 10, 'Phát hiện người?\n(Mỗi 4s lưu 1 ảnh)', RED)
    draw_box(ax, 42, 23.5, 24, 11.5, 'Lưu JPEG & Kích còi tự động',
             'Lưu tối đa 30 ảnh nhật ký cảnh báo\nTự tắt còi sau 10s không thấy người', RED)
    draw_box(ax, 42, 9.5, 24, 10.0, 'Nút [Tắt còi cưỡng chế]',
             'GET /api/alarm/silence:\nTắt auto_alarm + gửi RLY,0 x2 lần', AMBER)

    arrow(ax, 54, 73, 54, 68, color='#a78bfa')
    arrow(ax, 54, 56.5, 54, 47.5, color='#a78bfa')
    arrow(ax, 54, 37.5, 54, 35, 'Có', '#ef4444')
    ortho_arrow(ax, [(66.0, 29.0), (67.3, 29.0), (67.3, 14.5), (66.0, 14.5)], 'Tắt khẩn', '#f59e0b', lx=64.0, ly=21.5)

    # Column 3: Auto-Hotspot & wifi.local
    draw_group(ax, 70, 6, 28, 82, 'LUỒNG C: TỰ PHÁT WI-FI & wifi.local', '#22c55e')
    draw_box(ax, 72, 73, 24, 10.5, 'pirobot-wifi.service (Watchdog 5s)',
             'Đợi 25s lúc boot cho Pi tự bắt Wi-Fi cũ\nĐiều hướng port 80 -> 8000 / 8088', GREEN)
    draw_diamond(ax, 84, 58.5, 21, 10, 'wlan0 mất mạng\n> 15s liên tục?', AMBER)
    draw_box(ax, 72, 39.5, 24, 12.5, 'Bật Hotspot: PiRobot-Setup',
             'Quét trước DS Wi-Fi (cache)\nIP 10.42.0.1 | MK: 12345678\ndnsmasq trỏ wifi.local -> 10.42.0.1', AMBER)
    draw_box(ax, 72, 23.5, 24, 11.5, 'Người dùng mở http://wifi.local',
             'Chọn Wi-Fi sẵn có & nhập mật khẩu\nPOST /api/wifi/connect (chạy ngầm)', BLUE)
    draw_box(ax, 72, 9.5, 24, 10.0, 'Kết nối thành công / Thất bại',
             'OK -> vào LAN, publish mDNS wifi.local\nLỗi -> tự bật lại PiRobot-Setup', GREEN)

    arrow(ax, 84, 73, 84, 63.5, color='#22c55e')
    arrow(ax, 84, 53.5, 84, 52, 'Có', '#f59e0b')
    arrow(ax, 84, 39.5, 84, 35, color='#38bdf8')
    arrow(ax, 84, 23.5, 84, 19.5, color='#22c55e')

    save(fig, '06_che_do_tuan_tra_slam_va_ai_wifi.png')


def main():
    gen_01_system_architecture()
    gen_02_motor_pid_odom()
    gen_03_manual_mode()
    gen_04_line_follower()
    gen_05_lidar_avoidance()
    gen_06_patrol_ai_wifi()


if __name__ == '__main__':
    main()

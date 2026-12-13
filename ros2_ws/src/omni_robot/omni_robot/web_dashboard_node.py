import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, Float32MultiArray, Int32, String


DASHBOARD_HTML = r"""<!DOCTYPE html>
<html lang="vi">
<head>
  <meta charset="UTF-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no" />
  <title>Robot Omni — WebServer Điều Khiển & Giám Sát</title>
  <style>
    :root {
      --bg: #0b1120; --panel: #162033; --panel2: #0f172a; --border: #334155;
      --text: #e2e8f0; --muted: #94a3b8; --blue: #38bdf8; --green: #22c55e;
      --red: #f87171; --yellow: #facc15;
    }
    * { box-sizing: border-box; }
    body {
      margin: 0; font-family: "Segoe UI", system-ui, sans-serif;
      background: var(--bg); color: var(--text); padding: 14px;
    }
    .wrap { max-width: 1180px; margin: 0 auto; }
    .topbar {
      display: flex; flex-wrap: wrap; justify-content: space-between; align-items: center;
      gap: 10px; background: var(--panel); border: 1px solid var(--border);
      border-radius: 12px; padding: 12px 16px; margin-bottom: 14px;
    }
    .title { font-size: 1.15rem; font-weight: 700; color: #f8fafc; }
    .pill {
      padding: 4px 10px; border-radius: 999px; font-size: 0.82rem; font-weight: 600;
      background: rgba(56,189,248,.14); border: 1px solid rgba(56,189,248,.4); color: var(--blue);
    }
    .pill.ok { background: rgba(34,197,94,.14); border-color: rgba(34,197,94,.4); color: var(--green); }
    .pill.bad { background: rgba(248,113,113,.14); border-color: rgba(248,113,113,.4); color: var(--red); }

    .grid {
      display: grid; grid-template-columns: repeat(auto-fit, minmax(330px, 1fr)); gap: 14px;
    }
    .card {
      background: var(--panel); border: 1px solid var(--border);
      border-radius: 12px; padding: 14px;
    }
    .card h3 { margin: 0 0 10px; font-size: 1rem; color: var(--blue); }

    .pad {
      display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; margin: 10px 0;
    }
    button.ctrl {
      padding: 15px 8px; border-radius: 10px; border: 1px solid var(--border);
      background: var(--panel2); color: #f8fafc; font-weight: 700; font-size: 0.92rem;
      cursor: pointer; user-select: none; touch-action: none;
    }
    button.ctrl:active, button.ctrl.pressed { background: #0284c7; border-color: var(--blue); }
    button.stop { background: #7f1d1d; border-color: #ef4444; }
    button.stop:active { background: #dc2626; }
    button.alarm-on { background: #b45309; border-color: var(--yellow); color: #fef08a; }

    .slider-row {
      display: flex; align-items: center; justify-content: space-between;
      gap: 10px; margin: 8px 0; font-size: 0.9rem;
    }
    input[type=range] { flex: 1; }

    canvas#lidar {
      width: 100%; max-width: 380px; aspect-ratio: 1 / 1; display: block;
      margin: 0 auto; background: #060a14; border: 1px solid var(--border); border-radius: 10px;
    }
    .heatmap {
      display: grid; grid-template-columns: repeat(8, 1fr); gap: 3px;
      max-width: 300px; margin: 8px auto;
    }
    .cell {
      aspect-ratio: 1 / 1; border-radius: 4px; display: flex; align-items: center;
      justify-content: center; font-size: 0.68rem; font-weight: 700; color: #0f172a;
    }
    .line-bits { display: flex; gap: 8px; justify-content: center; margin: 10px 0; }
    .bit {
      width: 38px; height: 38px; border-radius: 8px; display: flex; align-items: center;
      justify-content: center; font-weight: 700; border: 1px solid var(--border); background: var(--panel2);
    }
    .bit.on { background: var(--green); color: #052e16; border-color: #86efac; }
    .kv {
      display: grid; grid-template-columns: 1fr 1fr; gap: 6px;
      background: var(--panel2); border: 1px solid var(--border);
      border-radius: 8px; padding: 10px; font-size: 0.88rem;
    }
    .hint { font-size: 0.8rem; color: var(--muted); margin-top: 8px; }
  </style>
</head>
<body>
<div class="wrap">
  <div class="topbar">
    <div>
      <div class="title">Robot Omni 4 Bánh — WebServer Điều Khiển &amp; Giám Sát</div>
      <div class="hint" style="margin:2px 0 0;">Hỗ trợ nhấn giữ cảm ứng hoặc phím bàn phím: <code>W A S D</code> (tiến/lùi/trượt ngang), <code>Q E</code> (xoay), <code>Space</code> (dừng)</div>
    </div>
    <div style="display:flex;gap:8px;flex-wrap:wrap;">
      <span id="webStatus" class="pill ok">WebServer: Online</span>
      <span id="espLink" class="pill">ESP32: Đang chờ...</span>
      <span id="tempBadge" class="pill">Nhiệt Max: -- °C</span>
    </div>
  </div>

  <div class="grid">
    <!-- CONTROL PAD -->
    <div class="card">
      <h3>1. Điều khiển Omni (8 hướng + Xoay)</h3>
      <div class="slider-row">
        <span>Tốc độ dài: <b id="linVal">0.30</b> m/s</span>
        <input id="linSp" type="range" min="0.10" max="0.80" step="0.05" value="0.30" oninput="linVal.textContent=(+this.value).toFixed(2)" />
      </div>
      <div class="slider-row">
        <span>Tốc độ xoay: <b id="angVal">0.80</b> rad/s</span>
        <input id="angSp" type="range" min="0.20" max="2.00" step="0.10" value="0.80" oninput="angVal.textContent=(+this.value).toFixed(2)" />
      </div>

      <div class="pad">
        <button class="ctrl" data-c="1,1,0">↖ Tiến-Trái</button>
        <button class="ctrl" data-c="1,0,0">↑ Tiến (W)</button>
        <button class="ctrl" data-c="1,-1,0">↗ Tiến-Phải</button>

        <button class="ctrl" data-c="0,1,0">← Trượt Trái (A)</button>
        <button class="ctrl stop" onclick="stopNow()">■ DỪNG (Space)</button>
        <button class="ctrl" data-c="0,-1,0">→ Trượt Phải (D)</button>

        <button class="ctrl" data-c="-1,1,0">↙ Lùi-Trái</button>
        <button class="ctrl" data-c="-1,0,0">↓ Lùi (S)</button>
        <button class="ctrl" data-c="-1,-1,0">↘ Lùi-Phải</button>

        <button class="ctrl" data-c="0,0,1">↺ Xoay Trái (Q)</button>
        <button id="alarmBtn" class="ctrl" onclick="toggleAlarm()">🔔 Còi: TẮT</button>
        <button class="ctrl" data-c="0,0,-1">↻ Xoay Phải (E)</button>
      </div>

      <div class="kv">
        <div>Vị trí X: <b id="ox">0.00</b> m</div>
        <div>Vị trí Y: <b id="oy">0.00</b> m</div>
        <div>Góc Yaw: <b id="oyaw">0.0</b>°</div>
        <div>Vận tốc: <b id="ovel">0.00, 0.00</b></div>
      </div>
    </div>

    <!-- LIDAR RADAR -->
    <div class="card">
      <h3>2. Radar Quét 360° (YDLIDAR X4 — /scan)</h3>
      <canvas id="lidar" width="380" height="380"></canvas>
      <div class="hint" id="scanInfo">Đang chờ dữ liệu /scan... (Vòng tròn ngoài = 4m, mũi tên = hướng đầu robot)</div>
    </div>

    <!-- THERMAL & LINE -->
    <div class="card">
      <h3>3. Camera Nhiệt AMG8833 (8×8) &amp; Dò Line</h3>
      <div id="heatmap" class="heatmap"></div>
      <div class="hint" style="text-align:center;">
        Max: <b id="tmax">--</b> °C | Avg: <b id="tavg">--</b> °C
      </div>
      <h3 style="margin-top:14px;">Thanh cảm biến dò line 5 kênh</h3>
      <div class="line-bits">
        <div class="bit" id="b0">S1</div>
        <div class="bit" id="b1">S2</div>
        <div class="bit" id="b2">S3</div>
        <div class="bit" id="b3">S4</div>
        <div class="bit" id="b4">S5</div>
      </div>
    </div>
  </div>
</div>

<script>
  let holdTimer = null;
  let alarmOn = false;
  const activeKeys = new Set();

  function sendVel(kx, ky, kz) {
    const lin = parseFloat(document.getElementById('linSp').value);
    const ang = parseFloat(document.getElementById('angSp').value);
    const vx = (kx * lin).toFixed(3);
    const vy = (ky * lin).toFixed(3);
    const wz = (kz * ang).toFixed(3);
    fetch(`/api/cmd?vx=${vx}&vy=${vy}&wz=${wz}`).catch(() => {});
  }

  function stopNow() {
    if (holdTimer) { clearInterval(holdTimer); holdTimer = null; }
    fetch('/api/cmd?vx=0&vy=0&wz=0').catch(() => {});
  }

  document.querySelectorAll('button[data-c]').forEach(btn => {
    const [kx, ky, kz] = btn.dataset.c.split(',').map(Number);
    const start = (e) => {
      e.preventDefault();
      if (holdTimer) clearInterval(holdTimer);
      btn.classList.add('pressed');
      sendVel(kx, ky, kz);
      holdTimer = setInterval(() => sendVel(kx, ky, kz), 180);
    };
    const end = () => {
      btn.classList.remove('pressed');
      stopNow();
    };
    btn.addEventListener('mousedown', start);
    btn.addEventListener('touchstart', start, { passive: false });
    btn.addEventListener('mouseup', end);
    btn.addEventListener('mouseleave', end);
    btn.addEventListener('touchend', end);
    btn.addEventListener('touchcancel', end);
  });

  function updateKeyDrive() {
    let kx = 0, ky = 0, kz = 0;
    if (activeKeys.has('w')) kx += 1;
    if (activeKeys.has('s')) kx -= 1;
    if (activeKeys.has('a')) ky += 1;
    if (activeKeys.has('d')) ky -= 1;
    if (activeKeys.has('q')) kz += 1;
    if (activeKeys.has('e')) kz -= 1;
    if (kx === 0 && ky === 0 && kz === 0) stopNow();
    else sendVel(kx, ky, kz);
  }

  window.addEventListener('keydown', (e) => {
    const k = e.key.toLowerCase();
    if (k === ' ') { e.preventDefault(); activeKeys.clear(); stopNow(); return; }
    if ('wasdqe'.includes(k) && !activeKeys.has(k)) {
      activeKeys.add(k);
      updateKeyDrive();
      if (!holdTimer) holdTimer = setInterval(updateKeyDrive, 180);
    }
  });
  window.addEventListener('keyup', (e) => {
    const k = e.key.toLowerCase();
    if (activeKeys.has(k)) {
      activeKeys.delete(k);
      updateKeyDrive();
    }
  });

  function toggleAlarm() {
    fetch(`/api/alarm?on=${alarmOn ? 0 : 1}`)
      .then(r => r.json())
      .then(d => { alarmOn = d.alarm; renderAlarmBtn(); })
      .catch(() => {});
  }

  function renderAlarmBtn() {
    const btn = document.getElementById('alarmBtn');
    btn.textContent = alarmOn ? '🔔 Còi: BẬT' : '🔔 Còi: TẮT';
    btn.className = alarmOn ? 'ctrl alarm-on' : 'ctrl';
  }

  // Init 64 heatmap cells
  const hm = document.getElementById('heatmap');
  for (let i = 0; i < 64; i++) {
    const c = document.createElement('div');
    c.className = 'cell';
    c.textContent = '--';
    c.style.background = '#1e293b';
    c.style.color = '#94a3b8';
    hm.appendChild(c);
  }

  function tempToColor(t) {
    const ratio = Math.max(0, Math.min(1, (t - 22) / 28)); // 22°C -> 50°C
    const r = Math.round(ratio < 0.5 ? ratio * 2 * 255 : 255);
    const g = Math.round(ratio < 0.5 ? 160 + ratio * 2 * 95 : 255 - (ratio - 0.5) * 2 * 210);
    const b = Math.round(ratio < 0.5 ? 255 - ratio * 2 * 200 : 30);
    return `rgb(${r},${g},${b})`;
  }

  function drawLidar(points) {
    const canvas = document.getElementById('lidar');
    const ctx = canvas.getContext('2d');
    const w = canvas.width, h = canvas.height;
    const cx = w / 2, cy = h / 2;
    const maxRange = 4.0;
    const scale = (w * 0.45) / maxRange;

    ctx.clearRect(0, 0, w, h);

    // Rings 1m..4m
    ctx.strokeStyle = '#1e293b';
    ctx.lineWidth = 1;
    for (let r = 1; r <= 4; r++) {
      ctx.beginPath();
      ctx.arc(cx, cy, r * scale, 0, Math.PI * 2);
      ctx.stroke();
    }
    // Crosshair
    ctx.beginPath();
    ctx.moveTo(cx, 10); ctx.lineTo(cx, h - 10);
    ctx.moveTo(10, cy); ctx.lineTo(w - 10, cy);
    ctx.stroke();

    // Robot center + forward arrow (+X is UP on radar)
    ctx.fillStyle = '#22c55e';
    ctx.beginPath();
    ctx.arc(cx, cy, 5, 0, Math.PI * 2);
    ctx.fill();
    ctx.strokeStyle = '#22c55e';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(cx, cy - 22);
    ctx.stroke();

    // Laser points (ROS: +X forward -> UP, +Y left -> LEFT)
    ctx.fillStyle = '#38bdf8';
    for (let i = 0; i < points.length; i++) {
      const px = cx - points[i][1] * scale;
      const py = cy - points[i][0] * scale;
      ctx.fillRect(px - 1.5, py - 1.5, 3, 3);
    }
  }

  async function pollState() {
    try {
      const r = await fetch('/api/state');
      const d = await r.json();
      document.getElementById('webStatus').textContent = 'WebServer: Online';
      document.getElementById('webStatus').className = 'pill ok';

      const elLink = document.getElementById('espLink');
      if (d.esp32_link === 'serial') {
        elLink.textContent = 'ESP32: USB Vật Lý';
        elLink.className = 'pill ok';
      } else if (d.esp32_link === 'wifi') {
        elLink.textContent = 'ESP32: Wi-Fi IP';
        elLink.className = 'pill';
      } else {
        elLink.textContent = 'ESP32: Mất kết nối';
        elLink.className = 'pill bad';
      }

      document.getElementById('ox').textContent = d.x.toFixed(2);
      document.getElementById('oy').textContent = d.y.toFixed(2);
      document.getElementById('oyaw').textContent = (d.yaw * 180 / Math.PI).toFixed(1);
      document.getElementById('ovel').textContent = `${d.vx.toFixed(2)}, ${d.vy.toFixed(2)}`;

      alarmOn = d.alarm;
      renderAlarmBtn();

      document.getElementById('tmax').textContent = d.max_temp.toFixed(1);
      document.getElementById('tavg').textContent = d.avg_temp.toFixed(1);
      const tb = document.getElementById('tempBadge');
      tb.textContent = `Nhiệt Max: ${d.max_temp.toFixed(1)} °C`;
      tb.className = d.max_temp >= 45 ? 'pill bad' : 'pill';

      const cells = document.getElementById('heatmap').children;
      if (d.thermal && d.thermal.length === 64) {
        for (let i = 0; i < 64; i++) {
          const t = d.thermal[i];
          cells[i].style.background = tempToColor(t);
          cells[i].style.color = '#0f172a';
          cells[i].textContent = Math.round(t);
        }
      }

      for (let i = 0; i < 5; i++) {
        const el = document.getElementById('b' + i);
        el.className = ((d.line_mask >> i) & 1) ? 'bit on' : 'bit';
      }

      drawLidar(d.scan_pts || []);
      document.getElementById('scanInfo').textContent =
        `Số điểm LiDAR hiển thị: ${(d.scan_pts || []).length} điểm (Vòng ngoài = 4m)`;
    } catch (e) {
      document.getElementById('webStatus').textContent = 'WebServer: Mất kết nối';
      document.getElementById('webStatus').className = 'pill bad';
    }
  }

  setInterval(pollState, 180);
  pollState();
</script>
</body>
</html>
"""


class WebDashboardNode(Node):
    def __init__(self):
        super().__init__('web_dashboard')
        self.declare_parameter('host', '0.0.0.0')
        self.declare_parameter('port', 8000)

        self.host = str(self.get_parameter('host').value)
        self.port = int(self.get_parameter('port').value)

        self.lock = threading.Lock()
        self.state = {
            'x': 0.0, 'y': 0.0, 'yaw': 0.0,
            'vx': 0.0, 'vy': 0.0, 'wz': 0.0,
            'max_temp': 0.0, 'avg_temp': 0.0,
            'thermal': [0.0] * 64,
            'line_mask': 0,
            'alarm': False,
            'esp32_link': 'disconnected',
            'scan_pts': [],
        }

        self.web_vx = 0.0
        self.web_vy = 0.0
        self.web_wz = 0.0
        self.last_web_cmd_time = 0.0
        self.web_active = False

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.alarm_pub = self.create_publisher(Bool, 'alarm_cmd', 10)

        self.create_subscription(Odometry, 'odom', self._odom_cb, 10)
        self.create_subscription(LaserScan, 'scan', self._scan_cb, qos_profile_sensor_data)
        self.create_subscription(Float32, 'thermal/max_temp', self._tmax_cb, 10)
        self.create_subscription(Float32MultiArray, 'thermal/raw', self._traw_cb, 10)
        self.create_subscription(Int32, 'line_sensor', self._line_cb, 10)
        self.create_subscription(Bool, 'alarm_state', self._alarm_cb, 10)
        self.create_subscription(String, 'esp32_transport', self._link_cb, 10)

        self.create_timer(0.1, self._cmd_watchdog_cb)

        node_ref = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, format, *args):
                pass  # Tránh spam log HTTP ra terminal ROS

            def _send_json(self, obj, code=200):
                body = json.dumps(obj).encode('utf-8')
                self.send_response(code)
                self.send_header('Content-Type', 'application/json; charset=utf-8')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                parsed = urlparse(self.path)
                if parsed.path == '/':
                    body = DASHBOARD_HTML.encode('utf-8')
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/html; charset=utf-8')
                    self.send_header('Content-Length', str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                elif parsed.path == '/api/state':
                    with node_ref.lock:
                        snap = dict(node_ref.state)
                    self._send_json(snap)
                elif parsed.path == '/api/cmd':
                    qs = parse_qs(parsed.query)
                    try:
                        vx = float(qs.get('vx', ['0'])[0])
                        vy = float(qs.get('vy', ['0'])[0])
                        wz = float(qs.get('wz', ['0'])[0])
                    except ValueError:
                        self._send_json({'error': 'invalid numbers'}, code=400)
                        return
                    node_ref.set_web_cmd(vx, vy, wz)
                    self._send_json({'ok': True})
                elif parsed.path == '/api/alarm':
                    qs = parse_qs(parsed.query)
                    on_str = qs.get('on', ['0'])[0].lower()
                    on_val = on_str in ('1', 'true', 'yes')
                    node_ref.alarm_pub.publish(Bool(data=on_val))
                    self._send_json({'ok': True, 'alarm': on_val})
                else:
                    self._send_json({'error': 'not found'}, code=404)

        self.httpd = ThreadingHTTPServer((self.host, self.port), Handler)
        self.http_thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)
        self.http_thread.start()
        self.get_logger().info(f'WebServer đang chạy tại http://{self.host}:{self.port}')

    def set_web_cmd(self, vx: float, vy: float, wz: float):
        with self.lock:
            self.web_vx = vx
            self.web_vy = vy
            self.web_wz = wz
            self.last_web_cmd_time = time.monotonic()
            self.web_active = True
        self._publish_twist(vx, vy, wz)

    def _publish_twist(self, vx: float, vy: float, wz: float):
        msg = Twist()
        msg.linear.x = vx
        msg.linear.y = vy
        msg.angular.z = wz
        self.cmd_pub.publish(msg)

    def _cmd_watchdog_cb(self):
        with self.lock:
            if not self.web_active:
                return
            elapsed = time.monotonic() - self.last_web_cmd_time
            vx, vy, wz = self.web_vx, self.web_vy, self.web_wz
            if elapsed > 0.5:
                self.web_active = False
                self.web_vx = self.web_vy = self.web_wz = 0.0
                stop_needed = True
            else:
                stop_needed = False

        if stop_needed:
            self._publish_twist(0.0, 0.0, 0.0)
        elif abs(vx) > 1e-3 or abs(vy) > 1e-3 or abs(wz) > 1e-3:
            self._publish_twist(vx, vy, wz)

    def _odom_cb(self, msg: Odometry):
        qz = msg.pose.pose.orientation.z
        qw = msg.pose.pose.orientation.w
        yaw = 2.0 * math.atan2(qz, qw)
        with self.lock:
            self.state['x'] = round(msg.pose.pose.position.x, 3)
            self.state['y'] = round(msg.pose.pose.position.y, 3)
            self.state['yaw'] = round(yaw, 3)
            self.state['vx'] = round(msg.twist.twist.linear.x, 3)
            self.state['vy'] = round(msg.twist.twist.linear.y, 3)
            self.state['wz'] = round(msg.twist.twist.angular.z, 3)

    def _scan_cb(self, msg: LaserScan):
        n = len(msg.ranges)
        if n == 0:
            return
        step = max(1, n // 180)
        pts = []
        for i in range(0, n, step):
            r = msg.ranges[i]
            ang = msg.angle_min + i * msg.angle_increment
            if msg.range_min <= r <= min(msg.range_max, 6.0) and math.isfinite(r):
                pts.append([round(r * math.cos(ang), 2), round(r * math.sin(ang), 2)])
        with self.lock:
            self.state['scan_pts'] = pts

    def _tmax_cb(self, msg: Float32):
        with self.lock:
            self.state['max_temp'] = round(float(msg.data), 2)

    def _traw_cb(self, msg: Float32MultiArray):
        if len(msg.data) == 64:
            avg = sum(msg.data) / 64.0
            with self.lock:
                self.state['thermal'] = [round(float(v), 1) for v in msg.data]
                self.state['avg_temp'] = round(avg, 2)

    def _line_cb(self, msg: Int32):
        with self.lock:
            self.state['line_mask'] = int(msg.data)

    def _alarm_cb(self, msg: Bool):
        with self.lock:
            self.state['alarm'] = bool(msg.data)

    def _link_cb(self, msg: String):
        with self.lock:
            self.state['esp32_link'] = str(msg.data)

    def destroy_node(self):
        self.httpd.shutdown()
        self.httpd.server_close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = WebDashboardNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

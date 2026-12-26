import json
import math
import os
import signal
import subprocess
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, Float32MultiArray, Int32, String
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformListener

from omni_robot.avoidance import ObstacleAvoider, TurnKickHelper, compute_scan_sectors
from omni_robot.map_patrol import MapPatrolManager
from omni_robot.vision_detector import CameraVisionManager
from omni_robot import wifi_manager


class WebDashboardNode(Node):
    def __init__(self):
        super().__init__('web_dashboard')
        self.declare_parameter('host', '0.0.0.0')
        self.declare_parameter('port', 8000)

        self.host = str(self.get_parameter('host').value)
        self.port = int(self.get_parameter('port').value)

        pkg_share = get_package_share_directory('omni_robot')
        self.html_path = os.path.join(pkg_share, 'web', 'dashboard.html')
        self.wifi_html_path = os.path.join(pkg_share, 'web', 'wifi.html')
        self.lidar_params_file = os.path.join(pkg_share, 'config', 'ydlidar_x4.yaml')
        slam_params_file = os.path.join(pkg_share, 'config', 'slam_toolbox.yaml')
        models_dir = os.path.join(pkg_share, 'models')

        # Persistent writable directories for saved maps & alert snapshots
        ws_omni_dir = os.path.expanduser('~/Downloads/Robot_Pi4_Lidar/ros2_ws/src/omni_robot')
        maps_dir = os.path.join(ws_omni_dir, 'maps') if os.path.isdir(ws_omni_dir) else os.path.expanduser('~/.omni_robot/maps')
        alerts_dir = os.path.join(ws_omni_dir, 'alerts') if os.path.isdir(ws_omni_dir) else os.path.expanduser('~/.omni_robot/alerts')

        self.lock = threading.Lock()
        self.start_time = time.monotonic()
        self.lidar_lock = threading.Lock()
        self.lidar_proc = None
        self.lidar_user_disabled = False
        self.lidar_retry_count = 0
        self.lidar_max_retries = 2
        self.last_lidar_retry_time = 0.0
        self.lidar_ever_seen_service = False
        self.last_scan_time = 0.0
        self.prev_scan_cb_time = 0.0
        self.scan_hz = 0.0

        self.mode = 'manual'
        self.auto_speed = 0.24
        self.sectors = {
            'front': 99.0, 'corridor_front': 99.0,
            'front_left': 99.0, 'front_right': 99.0,
            'left': 99.0, 'right': 99.0,
            'rear': 99.0, 'corridor_rear': 99.0,
            'left_clear': 2.5, 'right_clear': 2.5,
        }
        self.avoider = ObstacleAvoider()
        self.manual_turn_kick = TurnKickHelper(kick_wz=3.20, kick_duration=0.22, min_turn_wz=2.50)
        self._prev_auto_vx = 0.0
        self._prev_auto_wz = 0.0

        self.state = {
            'x': 0.0, 'y': 0.0, 'yaw': 0.0,
            'map_x': 0.0, 'map_y': 0.0, 'map_yaw': 0.0,
            'pose_frame': 'odom',
            'vx': 0.0, 'vy': 0.0, 'wz': 0.0,
            'max_temp': 0.0, 'avg_temp': 0.0,
            'thermal': [0.0] * 64,
            'line_mask': 0,
            'alarm': False,
            'esp32_link': 'disconnected',
            'scan_pts': [],
            'scan_total': 0,
            'scan_hz': 0.0,
            'scan_nearest': None,
            'scan_nearest_deg': 0,
            'scan_sectors': {'front': None, 'corridor_front': None, 'front_left': None, 'front_right': None, 'rear': None, 'left': None, 'right': None},
            'lidar_on': False,
            'lidar_status': 'stopped',
            'lidar_msg': '',
            'avoid_status': 'idle',
            'avoid_msg': '',
            'mode': 'manual',
        }

        self.web_vx = 0.0
        self.web_vy = 0.0
        self.web_wz = 0.0
        self.last_web_cmd_time = 0.0
        self.web_active = False

        # Tự tắt còi sau 10s kể từ lần cuối phát hiện người (chỉ áp dụng cho còi tự động)
        self.person_alarm_timeout_sec = 10.0
        self.person_alarm_active = False
        self.person_alarm_until = 0.0
        self.person_alarm_off_retries = 0

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.alarm_pub = self.create_publisher(Bool, 'alarm_cmd', 10)
        self.line_enable_pub = self.create_publisher(Bool, 'line_follow_enable', 10)
        self.start_scan_cli = self.create_client(Empty, 'start_scan')
        self.stop_scan_cli = self.create_client(Empty, 'stop_scan')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(OccupancyGrid, 'map', self._map_cb, map_qos)
        self.create_subscription(Odometry, 'odom', self._odom_cb, 10)
        self.create_subscription(LaserScan, 'scan', self._scan_cb, qos_profile_sensor_data)
        self.create_subscription(Float32, 'thermal/max_temp', self._tmax_cb, 10)
        self.create_subscription(Float32MultiArray, 'thermal/raw', self._traw_cb, 10)
        self.create_subscription(Int32, 'line_sensor', self._line_cb, 10)
        self.create_subscription(Bool, 'alarm_state', self._alarm_cb, 10)
        self.create_subscription(String, 'esp32_transport', self._link_cb, 10)

        self.cam_mgr = CameraVisionManager(
            self.get_logger(),
            models_dir=models_dir,
            alerts_dir=alerts_dir,
            get_pose_cb=self._get_robot_pose,
            on_person_cb=self._on_person_detected,
        )
        self.map_mgr = MapPatrolManager(
            self.get_logger(),
            maps_dir=maps_dir,
            slam_params_file=slam_params_file,
        )

        self.create_timer(0.1, self._control_loop_cb)
        self.create_timer(0.5, self._monitor_cb)

        node_ref = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, format, *args):
                pass

            def _send_json(self, obj, code=200):
                body = json.dumps(obj).encode('utf-8')
                try:
                    self.send_response(code)
                    self.send_header('Content-Type', 'application/json; charset=utf-8')
                    self.send_header('Cache-Control', 'no-store')
                    self.send_header('Content-Length', str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
                    pass

            def do_HEAD(self):
                parsed = urlparse(self.path)
                try:
                    if parsed.path == '/':
                        self.send_response(200)
                        self.send_header('Content-Type', 'text/html; charset=utf-8')
                        self.send_header('Cache-Control', 'no-store')
                        self.end_headers()
                    else:
                        self.send_response(200 if parsed.path.startswith('/api/') else 404)
                        self.end_headers()
                except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
                    pass

            def _read_json_body(self):
                length = int(self.headers.get('Content-Length', '0'))
                if length <= 0 or length > 1024 * 256:
                    return {}
                raw = self.rfile.read(length)
                try:
                    return json.loads(raw.decode('utf-8'))
                except Exception:
                    return {}

            def do_POST(self):
                parsed = urlparse(self.path)
                body = self._read_json_body()
                if parsed.path == '/api/patrol/waypoints':
                    res = node_ref.map_mgr.set_waypoints(body.get('waypoints', []), body.get('loop', True))
                    self._send_json(res)
                elif parsed.path == '/api/patrol/start':
                    res = node_ref.start_patrol(
                        body.get('waypoints'),
                        body.get('loop', True),
                        body.get('speed', 0.24),
                    )
                    self._send_json(res)
                elif parsed.path == '/api/wifi/connect':
                    res = wifi_manager.connect_wifi_async(body.get('ssid', ''), body.get('password', ''))
                    self._send_json(res)
                elif parsed.path == '/api/wifi/hotspot':
                    self._send_json(wifi_manager.start_hotspot())
                elif parsed.path == '/api/wifi/forget':
                    self._send_json(wifi_manager.forget_network(body.get('ssid', '')))
                else:
                    self._send_json({'error': 'not found'}, code=404)

            def do_GET(self):
                parsed = urlparse(self.path)
                qs = parse_qs(parsed.query)
                host_hdr = (self.headers.get('Host') or '').split(':')[0].strip().lower()

                if parsed.path == '/wifi' or (parsed.path == '/' and host_hdr == 'wifi.local'):
                    try:
                        with open(node_ref.wifi_html_path, 'rb') as f:
                            body = f.read()
                    except OSError:
                        body = b'<h1>wifi.html not found</h1>'
                    try:
                        self.send_response(200)
                        self.send_header('Content-Type', 'text/html; charset=utf-8')
                        self.send_header('Cache-Control', 'no-store')
                        self.send_header('Content-Length', str(len(body)))
                        self.end_headers()
                        self.wfile.write(body)
                    except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
                        pass

                elif parsed.path in ('/', '/dashboard'):
                    try:
                        with open(node_ref.html_path, 'rb') as f:
                            body = f.read()
                    except OSError:
                        body = b'<h1>dashboard.html not found</h1>'
                    try:
                        self.send_response(200)
                        self.send_header('Content-Type', 'text/html; charset=utf-8')
                        self.send_header('Cache-Control', 'no-store')
                        self.send_header('Content-Length', str(len(body)))
                        self.end_headers()
                        self.wfile.write(body)
                    except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
                        pass

                elif parsed.path == '/api/wifi/status':
                    self._send_json(wifi_manager.get_status())

                elif parsed.path == '/api/wifi/scan':
                    self._send_json(wifi_manager.scan_networks(rescan=True))

                elif parsed.path == '/api/state':
                    cam_st = node_ref.cam_mgr.get_status()
                    map_st = node_ref.map_mgr.get_status()
                    with node_ref.lock:
                        snap = dict(node_ref.state)
                    snap.update(cam_st)
                    snap.update(map_st)
                    self._send_json(snap)

                elif parsed.path == '/api/cmd':
                    try:
                        vx = float(qs.get('vx', ['0'])[0])
                        vy = float(qs.get('vy', ['0'])[0])
                        wz = float(qs.get('wz', ['0'])[0])
                    except ValueError:
                        self._send_json({'error': 'invalid numbers'}, code=400)
                        return
                    node_ref.set_web_cmd(vx, vy, wz)
                    self._send_json({'ok': True})

                elif parsed.path == '/api/mode':
                    mode = qs.get('mode', ['manual'])[0].strip().lower()
                    try:
                        speed = float(qs.get('speed', ['0.24'])[0])
                    except ValueError:
                        speed = 0.24
                    self._send_json(node_ref.set_mode(mode, speed))

                elif parsed.path == '/api/estop':
                    self._send_json(node_ref.emergency_stop())

                elif parsed.path == '/api/alarm':
                    on_val = qs.get('on', ['0'])[0].lower() in ('1', 'true', 'yes')
                    with node_ref.lock:
                        node_ref.person_alarm_active = False
                        node_ref.person_alarm_until = 0.0
                        node_ref.person_alarm_off_retries = 0
                    node_ref.alarm_pub.publish(Bool(data=on_val))
                    self._send_json({'ok': True, 'alarm': on_val})

                elif parsed.path == '/api/alarm/silence':
                    self._send_json(node_ref.force_silence_alarm())

                elif parsed.path == '/api/lidar':
                    on_val = qs.get('on', ['1'])[0].lower() in ('1', 'true', 'yes')
                    self._send_json(node_ref.set_lidar_running(on_val))

                elif parsed.path == '/api/vision':
                    en = qs.get('enabled', ['1'])[0].lower() in ('1', 'true', 'yes')
                    aa = qs.get('auto_alarm', ['1'])[0].lower() in ('1', 'true', 'yes')
                    self._send_json(node_ref.cam_mgr.set_config(en, aa))

                elif parsed.path == '/api/alerts':
                    self._send_json({'alerts': node_ref.cam_mgr.get_alerts()})

                elif parsed.path == '/api/alerts/clear':
                    node_ref.cam_mgr.clear_alerts()
                    self._send_json({'ok': True})

                elif parsed.path.startswith('/api/alerts/'):
                    fname = parsed.path[len('/api/alerts/'):]
                    img = node_ref.cam_mgr.get_alert_image(fname)
                    if img is None:
                        self._send_json({'error': 'not found'}, code=404)
                        return
                    self.send_response(200)
                    self.send_header('Content-Type', 'image/jpeg')
                    self.send_header('Content-Length', str(len(img)))
                    self.end_headers()
                    self.wfile.write(img)

                elif parsed.path == '/api/slam':
                    on_val = qs.get('on', ['1'])[0].lower() in ('1', 'true', 'yes')
                    if on_val:
                        self._send_json(node_ref.map_mgr.start_slam())
                    else:
                        self._send_json(node_ref.map_mgr.stop_slam())

                elif parsed.path == '/api/map/save':
                    name = qs.get('name', ['my_map'])[0]
                    self._send_json(node_ref.map_mgr.save_current_map(name))

                elif parsed.path == '/api/map/load':
                    name = qs.get('name', [''])[0]
                    self._send_json(node_ref.map_mgr.load_saved_map(name))

                elif parsed.path == '/api/map.png':
                    png = node_ref.map_mgr.get_map_png()
                    if not png:
                        self._send_json({'error': 'no map yet'}, code=404)
                        return
                    self.send_response(200)
                    self.send_header('Content-Type', 'image/png')
                    self.send_header('Cache-Control', 'no-store')
                    self.send_header('Content-Length', str(len(png)))
                    self.end_headers()
                    self.wfile.write(png)

                elif parsed.path == '/api/camera/snapshot.jpg':
                    ok, jpg = node_ref.cam_mgr.get_snapshot()
                    if not ok or not jpg:
                        self._send_json({'error': 'camera not ready'}, code=503)
                        return
                    self.send_response(200)
                    self.send_header('Content-Type', 'image/jpeg')
                    self.send_header('Cache-Control', 'no-store')
                    self.send_header('Content-Length', str(len(jpg)))
                    self.end_headers()
                    self.wfile.write(jpg)

                elif parsed.path == '/api/camera.mjpg':
                    self.send_response(200)
                    self.send_header('Age', '0')
                    self.send_header('Cache-Control', 'no-cache, private')
                    self.send_header('Pragma', 'no-cache')
                    self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=FRAME')
                    self.end_headers()
                    try:
                        while True:
                            ok, jpg = node_ref.cam_mgr.get_snapshot()
                            if ok and jpg:
                                self.wfile.write(b'--FRAME\r\n')
                                self.wfile.write(b'Content-Type: image/jpeg\r\n')
                                self.wfile.write(f'Content-Length: {len(jpg)}\r\n\r\n'.encode('ascii'))
                                self.wfile.write(jpg)
                                self.wfile.write(b'\r\n')
                            else:
                                time.sleep(0.2)
                                continue
                            time.sleep(0.06)
                    except (BrokenPipeError, ConnectionResetError, OSError):
                        pass

                else:
                    self._send_json({'error': 'not found'}, code=404)

        class RobustHTTPServer(ThreadingHTTPServer):
            allow_reuse_address = True
            daemon_threads = True
            request_queue_size = 64

            def handle_error(self, request, client_address):
                import sys
                exc = sys.exc_info()[1]
                if isinstance(exc, (BrokenPipeError, ConnectionResetError, TimeoutError)):
                    return
                super().handle_error(request, client_address)

        self.httpd = RobustHTTPServer((self.host, self.port), Handler)
        self.http_thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)
        self.http_thread.start()
        self.get_logger().info(f'WebServer đang chạy tại http://{self.host}:{self.port}')

    def _get_robot_pose(self):
        with self.lock:
            return self.state['map_x'], self.state['map_y'], self.state['map_yaw']

    def _on_person_detected(self, alert_entry, trigger_alarm: bool):
        if trigger_alarm:
            now = time.monotonic()
            with self.lock:
                self.person_alarm_active = True
                self.person_alarm_until = now + self.person_alarm_timeout_sec
                self.person_alarm_off_retries = 0
            self.alarm_pub.publish(Bool(data=True))

    def _map_cb(self, msg: OccupancyGrid):
        self.map_mgr.update_from_occupancy_grid(msg)

    def start_patrol(self, waypoints, loop: bool, speed: float) -> dict:
        res = self.map_mgr.start_patrol(waypoints, loop, speed)
        if not res.get('ok'):
            return res
        with self.lock:
            self.mode = 'patrol'
            self.web_active = False
            self.state['mode'] = 'patrol'
        self.line_enable_pub.publish(Bool(data=False))
        self.get_logger().info(f'Bắt đầu tuần tra {res["count"]} điểm (loop={loop})')
        return {'ok': True, 'mode': 'patrol', 'count': res['count']}

    def set_mode(self, mode: str, speed: float = 0.24) -> dict:
        if mode not in ('manual', 'auto_line', 'auto_avoid', 'patrol'):
            return {'ok': False, 'error': 'Chế độ không hợp lệ', 'mode': self.mode}

        if mode == 'auto_avoid':
            with self.lock:
                scan_fresh = self.last_scan_time > 0.0 and (time.monotonic() - self.last_scan_time) < 2.5
            if not scan_fresh:
                return {
                    'ok': False,
                    'error': 'Cần bật quay LiDAR (có dữ liệu /scan) trước khi chạy Tự hành LiDAR!',
                    'mode': self.mode,
                }

        self.map_mgr.stop_patrol()
        with self.lock:
            self.mode = mode
            self.auto_speed = max(0.12, min(0.50, speed))
            self.web_active = False
            self.web_vx = self.web_vy = self.web_wz = 0.0
            self.avoider.reset()
            self.manual_turn_kick.reset()
            self._prev_auto_vx = 0.0
            self._prev_auto_wz = 0.0
            self.state['avoid_status'] = 'idle'
            self.state['avoid_msg'] = ''
            self.state['mode'] = mode

        self.line_enable_pub.publish(Bool(data=(mode == 'auto_line')))
        if mode == 'manual':
            self._publish_twist(0.0, 0.0, 0.0)
        self.get_logger().info(f'Chuyển chế độ vận hành -> {mode}')
        return {'ok': True, 'mode': mode}

    def emergency_stop(self) -> dict:
        self.map_mgr.stop_patrol()
        with self.lock:
            self.mode = 'manual'
            self.web_active = False
            self.web_vx = self.web_vy = self.web_wz = 0.0
            self.avoider.reset()
            self.manual_turn_kick.reset()
            self._prev_auto_vx = 0.0
            self._prev_auto_wz = 0.0
            self.state['avoid_status'] = 'idle'
            self.state['avoid_msg'] = ''
            self.state['mode'] = 'manual'
        self.line_enable_pub.publish(Bool(data=False))
        self._publish_twist(0.0, 0.0, 0.0)
        return {'ok': True, 'mode': 'manual'}

    def force_silence_alarm(self) -> dict:
        with self.cam_mgr.lock:
            vision_en = self.cam_mgr.vision_enabled
        self.cam_mgr.set_config(vision_en, False)
        self.alarm_pub.publish(Bool(data=False))
        with self.lock:
            self.person_alarm_active = False
            self.person_alarm_until = 0.0
            self.person_alarm_off_retries = 0
            self.state['alarm'] = False

        def _confirm_off():
            time.sleep(0.15)
            self.alarm_pub.publish(Bool(data=False))

        threading.Thread(target=_confirm_off, daemon=True).start()
        self.get_logger().info('Cưỡng chế tắt còi & tắt tự hú khi thấy người')
        return {'ok': True, 'alarm': False, 'auto_alarm_on_person': False}

    def set_web_cmd(self, vx: float, vy: float, wz: float):
        vx = max(-0.55, min(0.55, float(vx)))
        wz = max(-4.50, min(4.50, float(wz)))
        now = time.monotonic()
        with self.lock:
            if self.mode != 'manual':
                return
            wz_out = self.manual_turn_kick.apply(vx, wz, now) if (abs(vx) > 1e-3 or abs(wz) > 1e-3) else 0.0
            if abs(vx) <= 1e-3 and abs(wz) <= 1e-3:
                self.manual_turn_kick.reset()
            self.web_vx = vx
            self.web_vy = 0.0  # Robot 2 bánh vi sai không có vy
            self.web_wz = wz_out
            self.last_web_cmd_time = now
            self.web_active = True
        self._publish_twist(vx, 0.0, wz_out)

    def _publish_twist(self, vx: float, vy: float, wz: float):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.angular.z = float(wz)
        self.cmd_pub.publish(msg)

    def _update_map_pose_from_tf(self):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            qz = tf.transform.rotation.z
            qw = tf.transform.rotation.w
            yaw = 2.0 * math.atan2(qz, qw)
            with self.lock:
                self.state['map_x'] = round(tf.transform.translation.x, 3)
                self.state['map_y'] = round(tf.transform.translation.y, 3)
                self.state['map_yaw'] = round(yaw, 3)
                self.state['pose_frame'] = 'map'
        except Exception:
            with self.lock:
                self.state['map_x'] = self.state['x']
                self.state['map_y'] = self.state['y']
                self.state['map_yaw'] = self.state['yaw']
                self.state['pose_frame'] = 'odom'

    def _control_loop_cb(self):
        self._update_map_pose_from_tf()
        with self.lock:
            mode = self.mode
            auto_spd = self.auto_speed
            rx = self.state['map_x']
            ry = self.state['map_y']
            ryaw = self.state['map_yaw']
            scan_age = time.monotonic() - self.last_scan_time if self.last_scan_time > 0.0 else 999.0
            sec = dict(self.sectors)
            web_active = self.web_active
            elapsed = time.monotonic() - self.last_web_cmd_time
            vx, vy, wz = self.web_vx, self.web_vy, self.web_wz

        if mode == 'auto_line':
            return

        if mode == 'patrol':
            pvx, pvy, pwz, active = self.map_mgr.compute_patrol_cmd(rx, ry, ryaw, sec, scan_age)
            self._publish_twist(pvx, pvy, pwz)
            if not active:
                with self.lock:
                    self.mode = 'manual'
                    self.state['mode'] = 'manual'
            return

        if mode == 'auto_avoid':
            if scan_age > 1.5:
                with self.lock:
                    self._prev_auto_vx = 0.0
                    self._prev_auto_wz = 0.0
                    self.avoider.reset()
                    self.state['avoid_status'] = 'no_scan'
                    self.state['avoid_msg'] = 'Mất tín hiệu /scan từ LiDAR -> Tạm dừng an toàn!'
                self._publish_twist(0.0, 0.0, 0.0)
                return
            now = time.monotonic()
            with self.lock:
                tgt_vx, tgt_wz, astate, amsg, _ = self.avoider.step(sec, auto_spd, now)
                # Slew nhẹ cho vx để êm, nhưng cho phép wz đạt đủ lực kích quay ngay khi bắt đầu né
                dv_max = 0.14
                out_vx = self._prev_auto_vx + max(-dv_max, min(dv_max, tgt_vx - self._prev_auto_vx))
                out_wz = tgt_wz
                self._prev_auto_vx = out_vx
                self._prev_auto_wz = out_wz
                self.state['avoid_status'] = astate
                self.state['avoid_msg'] = amsg

            self._publish_twist(out_vx, 0.0, out_wz)
            return

        if not web_active:
            return
        if elapsed > 0.5:
            with self.lock:
                self.web_active = False
                self.web_vx = self.web_vy = self.web_wz = 0.0
                self.manual_turn_kick.reset()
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
        now = time.monotonic()
        if self.prev_scan_cb_time > 0.0:
            dt = now - self.prev_scan_cb_time
            if 0.02 < dt < 2.0:
                inst_hz = 1.0 / dt
                self.scan_hz = inst_hz if self.scan_hz == 0.0 else (0.75 * self.scan_hz + 0.25 * inst_hz)
        self.prev_scan_cb_time = now

        sectors, pts, valid_total, nearest, nearest_deg = compute_scan_sectors(
            msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max, max_pts=220
        )

        def _r(val):
            return round(val, 2) if val < 50.0 else None

        with self.lock:
            self.last_scan_time = now
            self.sectors = sectors
            self.state['scan_pts'] = pts
            self.state['scan_total'] = valid_total
            self.state['scan_hz'] = round(self.scan_hz, 1)
            self.state['scan_nearest'] = round(nearest, 2) if nearest < 50.0 else None
            self.state['scan_nearest_deg'] = nearest_deg
            self.state['scan_sectors'] = {
                'front': _r(min(sectors['front'], sectors['corridor_front'])),
                'corridor_front': _r(sectors['corridor_front']),
                'front_left': _r(sectors['front_left']),
                'front_right': _r(sectors['front_right']),
                'rear': _r(sectors['rear']),
                'left': _r(sectors['left']),
                'right': _r(sectors['right']),
            }
            self.state['lidar_on'] = True
            self.state['lidar_status'] = 'running'
            self.state['lidar_msg'] = ''

    def set_lidar_running(self, enable: bool) -> dict:
        with self.lidar_lock:
            if enable:
                self.lidar_user_disabled = False
                self.lidar_retry_count = 0
                if self.lidar_proc is not None and self.lidar_proc.poll() is None:
                    return {'ok': True, 'lidar_on': True, 'lidar_status': self.state['lidar_status']}
                if self.start_scan_cli.service_is_ready():
                    self.start_scan_cli.call_async(Empty.Request())
                    self.last_lidar_retry_time = time.monotonic()
                    with self.lock:
                        self.state['lidar_on'] = True
                        self.state['lidar_status'] = 'starting'
                        self.state['lidar_msg'] = ''
                    return {'ok': True, 'lidar_on': True, 'lidar_status': 'starting'}
                self._spawn_lidar_proc()
                return {'ok': True, 'lidar_on': True, 'lidar_status': 'starting'}

            self.lidar_user_disabled = True
            self._stop_lidar_proc()
            if self.stop_scan_cli.service_is_ready():
                self.stop_scan_cli.call_async(Empty.Request())
            with self.lock:
                self.last_scan_time = 0.0
                self.scan_hz = 0.0
                self.state['scan_pts'] = []
                self.state['scan_total'] = 0
                self.state['scan_hz'] = 0.0
                self.state['scan_nearest'] = None
                self.state['scan_sectors'] = {'front': None, 'corridor_front': None, 'front_left': None, 'front_right': None, 'rear': None, 'left': None, 'right': None}
                self.state['lidar_on'] = False
                self.state['lidar_status'] = 'stopped'
                self.state['lidar_msg'] = ''
                if self.mode == 'auto_avoid':
                    self.mode = 'manual'
                    self.state['mode'] = 'manual'
                    self.state['avoid_status'] = 'idle'
                    self.state['avoid_msg'] = ''
                    self.avoider.reset()
                    self._publish_twist(0.0, 0.0, 0.0)
            return {'ok': True, 'lidar_on': False, 'lidar_status': 'stopped'}

    def _spawn_lidar_proc(self):
        cmd = [
            'ros2', 'run', 'ydlidar_ros2_driver', 'ydlidar_ros2_driver_node',
            '--ros-args', '--params-file', self.lidar_params_file,
        ]
        self.lidar_proc = subprocess.Popen(
            cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True
        )
        proc = self.lidar_proc
        tail_lines = deque(maxlen=12)

        def _watch():
            if proc.stdout:
                for line in proc.stdout:
                    txt = line.strip()
                    if txt:
                        tail_lines.append(txt)
            rc = proc.wait()
            with self.lidar_lock:
                if self.lidar_proc is proc:
                    self.lidar_proc = None
            err_hint = ''
            for ln in reversed(tail_lines):
                if 'error' in ln.lower() or 'fail' in ln.lower():
                    err_hint = ln
                    break
            if rc != 0 or err_hint:
                with self.lock:
                    self.state['lidar_on'] = False
                    self.state['lidar_status'] = 'error'
                    self.state['lidar_msg'] = err_hint or f'LiDAR thoát mã {rc}'

        threading.Thread(target=_watch, daemon=True).start()
        with self.lock:
            self.state['lidar_on'] = True
            self.state['lidar_status'] = 'starting'
            self.state['lidar_msg'] = ''

    def _stop_lidar_proc(self):
        proc = self.lidar_proc
        self.lidar_proc = None
        if proc is None or proc.poll() is not None:
            return
        try:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            proc.terminate()

    def _monitor_cb(self):
        now = time.monotonic()
        # Tự tắt còi sau 10s không còn phát hiện người (chỉ khi còi do AI phát hiện người bật)
        cam_st = self.cam_mgr.get_status()
        with self.lock:
            if self.person_alarm_active:
                last_seen = cam_st.get('last_person_seen_time', 0.0)
                if cam_st.get('person_detected') or last_seen > (self.person_alarm_until - self.person_alarm_timeout_sec):
                    if last_seen > 0.0:
                        self.person_alarm_until = max(self.person_alarm_until, last_seen + self.person_alarm_timeout_sec)
                if now >= self.person_alarm_until:
                    self.person_alarm_active = False
                    self.person_alarm_off_retries = 3
                    self.alarm_pub.publish(Bool(data=False))
                    self.get_logger().info('Không phát hiện người sau 10s -> Tự động tắt còi')
            elif self.person_alarm_off_retries > 0:
                if self.state.get('alarm'):
                    # Gửi lại tối đa 3 lần nếu ESP32 vẫn báo còi bật (tránh rơi gói UDP)
                    self.alarm_pub.publish(Bool(data=False))
                    self.person_alarm_off_retries -= 1
                else:
                    self.person_alarm_off_retries = 0

        with self.lidar_lock:
            proc_alive = self.lidar_proc is not None and self.lidar_proc.poll() is None
            user_disabled = self.lidar_user_disabled
            last_retry = self.last_lidar_retry_time
            retry_cnt = self.lidar_retry_count
            ever_seen = self.lidar_ever_seen_service
        scan_fresh = self.last_scan_time > 0.0 and (now - self.last_scan_time) < 2.5
        ext_alive = self.stop_scan_cli.service_is_ready()

        if ext_alive:
            with self.lidar_lock:
                self.lidar_ever_seen_service = True
                ever_seen = True

        if scan_fresh:
            with self.lidar_lock:
                self.lidar_retry_count = 0

        # Bounded retry (max 2) if driver node is alive but stopped producing scans unexpectedly
        if not user_disabled and not scan_fresh and ext_alive and self.start_scan_cli.service_is_ready():
            if retry_cnt < self.lidar_max_retries and (now - last_retry) > 15.0:
                with self.lidar_lock:
                    self.last_lidar_retry_time = now
                    self.lidar_retry_count += 1
                self.get_logger().info(f'LiDAR chưa có dữ liệu /scan -> tự động gọi lại /start_scan ({retry_cnt + 1}/{self.lidar_max_retries})')
                self.start_scan_cli.call_async(Empty.Request())

        with self.lock:
            if scan_fresh:
                self.state['lidar_on'] = True
                self.state['lidar_status'] = 'running'
                self.state['lidar_msg'] = ''
            elif user_disabled:
                self.state['scan_pts'] = []
                self.state['scan_total'] = 0
                self.state['scan_hz'] = 0.0
                self.state['scan_nearest'] = None
                self.state['scan_sectors'] = {'front': None, 'corridor_front': None, 'front_left': None, 'front_right': None, 'rear': None, 'left': None, 'right': None}
                self.state['lidar_on'] = False
                self.state['lidar_status'] = 'stopped'
            elif proc_alive or ext_alive:
                self.state['lidar_on'] = True
                self.state['lidar_status'] = 'starting'
            else:
                self.state['scan_pts'] = []
                self.state['scan_total'] = 0
                self.state['scan_hz'] = 0.0
                self.state['scan_nearest'] = None
                self.state['scan_sectors'] = {'front': None, 'corridor_front': None, 'front_left': None, 'front_right': None, 'rear': None, 'left': None, 'right': None}
                self.state['lidar_on'] = False
                if self.state['lidar_status'] != 'error':
                    if not ever_seen and (now - self.start_time) > 15.0 and os.path.exists('/dev/ydlidar'):
                        self.state['lidar_status'] = 'error'
                        self.state['lidar_msg'] = 'LiDAR bị ngắt/không khởi động được (thường do sụt áp/over-current cổng USB Pi 4 — hãy cấp nguồn 5V ngoài vào USB_PWR của YDLIDAR X4)'
                    else:
                        self.state['lidar_status'] = 'stopped'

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
        self.cam_mgr.stop()
        self.map_mgr.stop_slam()
        with self.lidar_lock:
            self._stop_lidar_proc()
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

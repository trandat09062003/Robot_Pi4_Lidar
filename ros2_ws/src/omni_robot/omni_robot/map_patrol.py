import math
import os
import re
import signal
import subprocess
import threading
import time
from collections import deque

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = None
    np = None

from omni_robot.avoidance import ObstacleAvoider, TurnKickHelper


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def _compute_grid_metrics(arr, res: float, ox: float, oy: float):
    """Compute real-world dimensions, explored/free area (m²), and explored bounding box."""
    h, w = arr.shape
    cell_area = float(res) * float(res)
    width_m = round(w * res, 2)
    height_m = round(h * res, 2)
    total_area_m2 = round(width_m * height_m, 2)

    known_mask = arr >= 0
    free_mask = (arr >= 0) & (arr < 50)
    explored_area_m2 = round(float(np.count_nonzero(known_mask)) * cell_area, 2)
    free_area_m2 = round(float(np.count_nonzero(free_mask)) * cell_area, 2)

    ys, xs = np.nonzero(known_mask)
    if len(xs) > 0:
        pad = 2
        x0 = max(0, int(xs.min()) - pad)
        x1 = min(w - 1, int(xs.max()) + pad)
        y0 = max(0, int(ys.min()) - pad)
        y1 = min(h - 1, int(ys.max()) + pad)
        bounds = [
            round(ox + x0 * res, 3),
            round(oy + y0 * res, 3),
            round(ox + (x1 + 1) * res, 3),
            round(oy + (y1 + 1) * res, 3),
        ]
    else:
        bounds = [round(ox, 3), round(oy, 3), round(ox + width_m, 3), round(oy + height_m, 3)]

    return {
        'map_width_m': width_m,
        'map_height_m': height_m,
        'map_area_m2': total_area_m2,
        'explored_area_m2': explored_area_m2,
        'free_area_m2': free_area_m2,
        'content_bounds': bounds,
    }


class MapPatrolManager:
    """2D SLAM map manager (slam_toolbox + saved .pgm/.yaml) and waypoint patrol with obstacle avoidance."""

    def __init__(self, logger, maps_dir: str, slam_params_file: str):
        self.logger = logger
        self.maps_dir = maps_dir
        self.slam_params_file = slam_params_file
        os.makedirs(self.maps_dir, exist_ok=True)

        self.lock = threading.Lock()
        self.slam_lock = threading.Lock()
        self.slam_proc = None
        self.slam_error = ''

        # Current 2D map data
        self.map_raw_grid = None  # numpy int16 (H, W) in ROS OccupancyGrid row order (bottom-up)
        self.map_width = 0
        self.map_height = 0
        self.map_res = 0.05
        self.origin_x = 0.0
        self.origin_y = 0.0
        self.map_width_m = 0.0
        self.map_height_m = 0.0
        self.map_area_m2 = 0.0
        self.explored_area_m2 = 0.0
        self.free_area_m2 = 0.0
        self.content_bounds = None
        self.map_png = None
        self.map_version = 0
        self.map_source = 'none'  # 'slam', 'saved:<name>', 'none'

        # Patrol state
        self.waypoints = []  # [{'x': float, 'y': float}, ...]
        self.waypoints_version = 0
        self.patrol_active = False
        self.patrol_loop = True
        self.patrol_idx = 0
        self.patrol_speed = 0.24
        self.patrol_status = 'idle'  # 'idle', 'moving', 'turning', 'avoiding', 'completed'
        self.patrol_msg = ''

        # Shared obstacle avoidance + turn-kick helpers
        self._turning_in_place = False
        self._avoider = ObstacleAvoider(
            critical_dist=0.34,
            stop_dist=0.56,
            slow_dist=0.88,
            side_guard=0.34,
            rear_safe=0.32,
            backup_vx=-0.22,
            turn_wz=2.75,
            steer_vx=0.22,
            steer_wz=0.90,
        )
        self._turn_kick = TurnKickHelper(kick_wz=3.20, kick_duration=0.25, min_turn_wz=2.50)

    def start_slam(self) -> dict:
        with self.slam_lock:
            if self.slam_proc is not None and self.slam_proc.poll() is None:
                return {'ok': True, 'slam_on': True}
            self.slam_error = ''
            cmd = [
                'ros2', 'launch', 'slam_toolbox', 'online_async_launch.py',
                f'slam_params_file:={self.slam_params_file}',
                'use_sim_time:=false',
            ]
            self.logger.info('Khởi động SLAM Toolbox (online_async_launch.py)...')
            try:
                proc = subprocess.Popen(
                    cmd,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    start_new_session=True,
                )
            except Exception as e:
                self.slam_error = f'Không khởi động được slam_toolbox: {e}'
                self.logger.error(self.slam_error)
                return {'ok': False, 'slam_on': False, 'error': self.slam_error}
            self.slam_proc = proc

        tail = deque(maxlen=15)

        def _watch():
            if proc.stdout:
                for line in proc.stdout:
                    txt = line.strip()
                    if txt:
                        tail.append(txt)
            rc = proc.wait()
            with self.slam_lock:
                if self.slam_proc is proc:
                    self.slam_proc = None
                    if rc not in (0, -signal.SIGINT, -signal.SIGTERM):
                        hint = next(
                            (ln for ln in reversed(tail) if 'error' in ln.lower() or 'not found' in ln.lower() or 'fail' in ln.lower()),
                            tail[-1] if tail else f'SLAM thoát mã {rc}',
                        )
                        self.slam_error = hint
                        self.logger.error(f'SLAM Toolbox dừng lỗi: {hint}')

        threading.Thread(target=_watch, daemon=True).start()
        with self.lock:
            self.map_source = 'slam'
        return {'ok': True, 'slam_on': True}

    def stop_slam(self) -> dict:
        with self.slam_lock:
            proc = self.slam_proc
            self.slam_proc = None
            self.slam_error = ''
        if proc is not None and proc.poll() is None:
            def _kill_pg():
                try:
                    os.killpg(proc.pid, signal.SIGINT)
                    proc.wait(timeout=3.0)
                except Exception:
                    try:
                        os.killpg(proc.pid, signal.SIGKILL)
                    except Exception:
                        pass
            threading.Thread(target=_kill_pg, daemon=True).start()
        return {'ok': True, 'slam_on': False}

    def is_slam_running(self) -> bool:
        with self.slam_lock:
            return self.slam_proc is not None and self.slam_proc.poll() is None

    def update_from_occupancy_grid(self, msg):
        if np is None or cv2 is None:
            return
        w = int(msg.info.width)
        h = int(msg.info.height)
        if w <= 0 or h <= 0:
            return
        res = float(msg.info.resolution)
        ox = float(msg.info.origin.position.x)
        oy = float(msg.info.origin.position.y)
        arr = np.array(msg.data, dtype=np.int16).reshape((h, w))
        png = self._render_grid_to_png(arr)
        metrics = _compute_grid_metrics(arr, res, ox, oy)
        with self.lock:
            self.map_raw_grid = arr
            self.map_width = w
            self.map_height = h
            self.map_res = res
            self.origin_x = ox
            self.origin_y = oy
            self.map_width_m = metrics['map_width_m']
            self.map_height_m = metrics['map_height_m']
            self.map_area_m2 = metrics['map_area_m2']
            self.explored_area_m2 = metrics['explored_area_m2']
            self.free_area_m2 = metrics['free_area_m2']
            self.content_bounds = metrics['content_bounds']
            self.map_png = png
            self.map_version += 1
            self.map_source = 'slam'

    def _render_grid_to_png(self, arr):
        # arr: (H, W) with -1 unknown, 0 free, 100 occupied
        h, w = arr.shape
        rgb = np.zeros((h, w, 3), dtype=np.uint8)
        rgb[:, :] = (22, 15, 10)  # BGR: unknown (#0a0f16)
        rgb[(arr >= 0) & (arr < 50)] = (66, 48, 34)  # BGR: free floor (#223042)
        rgb[(arr >= 50) & (arr < 65)] = (105, 80, 56)  # BGR: uncertain edge
        rgb[arr >= 65] = (248, 189, 56)  # BGR: walls/obstacles (#38bdf8 cyan)
        # Flip vertically so +Y points UP on canvas
        flipped = cv2.flip(rgb, 0)
        ok, buf = cv2.imencode('.png', flipped)
        return buf.tobytes() if ok else None

    def check_point(self, wx: float, wy: float) -> str:
        """Return 'no_map', 'outside', 'unknown', 'occupied', or 'free'."""
        with self.lock:
            arr = self.map_raw_grid
            if arr is None or self.map_width == 0 or self.map_height == 0 or self.map_res <= 0:
                return 'no_map'
            gx = int(math.floor((wx - self.origin_x) / self.map_res))
            gy = int(math.floor((wy - self.origin_y) / self.map_res))
            if gx < 0 or gx >= self.map_width or gy < 0 or gy >= self.map_height:
                return 'outside'
            val = int(arr[gy, gx])
        if val < 0:
            return 'unknown'
        if val >= 65:
            return 'occupied'
        return 'free'

    def save_current_map(self, name: str = 'my_map') -> dict:
        clean = re.sub(r'[^a-zA-Z0-9_-]', '_', name.strip()) or 'my_map'
        with self.lock:
            arr = self.map_raw_grid.copy() if self.map_raw_grid is not None else None
            w = self.map_width
            h = self.map_height
            res = self.map_res
            ox = self.origin_x
            oy = self.origin_y
            explored = self.explored_area_m2

        if arr is None or w == 0 or h == 0:
            return {'ok': False, 'error': 'Chưa có bản đồ 2D nào để lưu (hãy bật SLAM và quét phòng trước)!'}

        pgm_name = f'{clean}.pgm'
        pgm_path = os.path.join(self.maps_dir, pgm_name)
        yaml_path = os.path.join(self.maps_dir, f'{clean}.yaml')

        # Standard ROS map_server PGM: top-down, 254=free, 0=occupied, 205=unknown
        pgm = np.full((h, w), 205, dtype=np.uint8)
        pgm[(arr >= 0) & (arr < 25)] = 254
        pgm[arr >= 65] = 0
        pgm_flipped = np.flipud(pgm)

        with open(pgm_path, 'wb') as f:
            header = f'P5\n{w} {h}\n255\n'.encode('ascii')
            f.write(header)
            f.write(pgm_flipped.tobytes())

        with open(yaml_path, 'w', encoding='utf-8') as f:
            f.write(
                f'image: {pgm_name}\n'
                f'mode: trinary\n'
                f'resolution: {res:.6f}\n'
                f'origin: [{ox:.6f}, {oy:.6f}, 0.0]\n'
                f'negate: 0\n'
                f'occupied_thresh: 0.65\n'
                f'free_thresh: 0.25\n'
            )
        self.logger.info(f'Đã lưu bản đồ 2D: {yaml_path} ({w * res:.2f}x{h * res:.2f}m, đã quét {explored:.2f}m²)')
        return {'ok': True, 'name': clean, 'yaml': yaml_path}

    def list_maps(self):
        try:
            return sorted(
                f[:-5] for f in os.listdir(self.maps_dir) if f.endswith('.yaml')
            )
        except OSError:
            return []

    def load_saved_map(self, name: str) -> dict:
        if np is None or cv2 is None:
            return {'ok': False, 'error': 'Thiếu OpenCV/NumPy'}
        clean = re.sub(r'[^a-zA-Z0-9_-]', '_', name.strip())
        yaml_path = os.path.join(self.maps_dir, f'{clean}.yaml')
        if not os.path.isfile(yaml_path):
            return {'ok': False, 'error': f'Không tìm thấy bản đồ {clean}.yaml'}

        res = 0.05
        ox, oy = 0.0, 0.0
        img_file = f'{clean}.pgm'
        with open(yaml_path, 'r', encoding='utf-8') as f:
            for line in f:
                line = line.strip()
                if line.startswith('image:'):
                    img_file = line.split(':', 1)[1].strip()
                elif line.startswith('resolution:'):
                    res = float(line.split(':', 1)[1].strip())
                elif line.startswith('origin:'):
                    nums = line.split(':', 1)[1].strip().strip('[]').split(',')
                    if len(nums) >= 2:
                        ox = float(nums[0])
                        oy = float(nums[1])

        pgm_path = os.path.join(self.maps_dir, img_file)
        gray = cv2.imread(pgm_path, cv2.IMREAD_GRAYSCALE)
        if gray is None:
            return {'ok': False, 'error': f'Không đọc được file ảnh {img_file}'}

        # Convert top-down PGM back to bottom-up OccupancyGrid int16
        pgm_bot = np.flipud(gray)
        h, w = pgm_bot.shape
        arr = np.full((h, w), -1, dtype=np.int16)
        arr[pgm_bot >= 230] = 0
        arr[pgm_bot <= 50] = 100
        png = self._render_grid_to_png(arr)
        metrics = _compute_grid_metrics(arr, res, ox, oy)

        with self.lock:
            self.map_raw_grid = arr
            self.map_width = int(w)
            self.map_height = int(h)
            self.map_res = res
            self.origin_x = ox
            self.origin_y = oy
            self.map_width_m = metrics['map_width_m']
            self.map_height_m = metrics['map_height_m']
            self.map_area_m2 = metrics['map_area_m2']
            self.explored_area_m2 = metrics['explored_area_m2']
            self.free_area_m2 = metrics['free_area_m2']
            self.content_bounds = metrics['content_bounds']
            self.map_png = png
            self.map_version += 1
            self.map_source = f'saved:{clean}'
        return {'ok': True, 'name': clean, **metrics}

    def get_map_png(self):
        with self.lock:
            return self.map_png

    def set_waypoints(self, pts: list, loop: bool = True) -> dict:
        clean_pts = []
        warnings = []
        for idx, p in enumerate(pts):
            try:
                x = round(float(p['x']), 3)
                y = round(float(p['y']), 3)
            except (KeyError, TypeError, ValueError):
                continue
            if not (math.isfinite(x) and math.isfinite(y)):
                continue
            cell = self.check_point(x, y)
            clean_pts.append({'x': x, 'y': y})
            if cell == 'occupied':
                warnings.append(f'P{len(clean_pts)} nằm trên tường/vật cản!')
            elif cell == 'outside':
                warnings.append(f'P{len(clean_pts)} nằm ngoài phạm vi bản đồ!')

        with self.lock:
            self.waypoints = clean_pts
            self.waypoints_version += 1
            self.patrol_loop = bool(loop)
            if self.patrol_idx >= len(self.waypoints):
                self.patrol_idx = 0
            wp_ver = self.waypoints_version
        return {
            'ok': True,
            'waypoints': clean_pts,
            'waypoints_version': wp_ver,
            'loop': bool(loop),
            'warnings': warnings,
        }

    def start_patrol(self, pts: list = None, loop: bool = True, speed: float = 0.24) -> dict:
        if pts is not None:
            self.set_waypoints(pts, loop)
        with self.lock:
            if len(self.waypoints) == 0:
                return {'ok': False, 'error': 'Hãy chọn ít nhất 1 điểm trên bản đồ để tuần tra!'}
            self.patrol_loop = bool(loop)
            self.patrol_speed = _clamp(float(speed), 0.14, 0.45)
            self.patrol_idx = 0
            self.patrol_active = True
            self.patrol_status = 'moving'
            self.patrol_msg = f'Bắt đầu đi tới P1 ({len(self.waypoints)} điểm)'
            self._turning_in_place = False
            self._avoider.reset()
            self._turn_kick.reset()
            wp_ver = self.waypoints_version
        return {
            'ok': True,
            'patrol_active': True,
            'count': len(self.waypoints),
            'waypoints_version': wp_ver,
        }

    def stop_patrol(self):
        with self.lock:
            self.patrol_active = False
            self.patrol_status = 'idle'
            self.patrol_msg = ''
            self._turning_in_place = False
            self._avoider.reset()
            self._turn_kick.reset()

    def compute_patrol_cmd(self, rx: float, ry: float, ryaw: float, sectors: dict, scan_age: float, now: float = None):
        """Return (vx, vy, wz, active) for 10Hz waypoint patrol with backup + turn-kick obstacle avoidance."""
        if now is None:
            now = time.monotonic()
        with self.lock:
            if not self.patrol_active or not self.waypoints:
                return 0.0, 0.0, 0.0, False
            target = self.waypoints[self.patrol_idx]
            dx = target['x'] - rx
            dy = target['y'] - ry
            dist = math.hypot(dx, dy)

            if dist < 0.22:
                self._turning_in_place = False
                self._turn_kick.reset()
                if self.patrol_idx + 1 < len(self.waypoints):
                    self.patrol_idx += 1
                elif self.patrol_loop:
                    self.patrol_idx = 0
                else:
                    self.patrol_active = False
                    self.patrol_status = 'completed'
                    self.patrol_msg = 'Đã hoàn thành toàn bộ lộ trình tuần tra!'
                    return 0.0, 0.0, 0.0, False
                target = self.waypoints[self.patrol_idx]
                dx = target['x'] - rx
                dy = target['y'] - ry
                dist = math.hypot(dx, dy)

            wp_num = self.patrol_idx + 1
            speed = self.patrol_speed

        # Obstacle avoidance using shared LiDAR avoider (backup + strong pivot + turn kick)
        if scan_age < 1.5:
            avx, awz, astate, amsg, overriding = self._avoider.step(sectors, speed, now)
            if overriding:
                with self.lock:
                    self.patrol_status = 'avoiding'
                    self.patrol_msg = f'[P{wp_num}] {amsg}'
                    self._turning_in_place = False
                self._turn_kick.reset()
                return _clamp(avx, -0.28, 0.45), 0.0, _clamp(awz, -4.0, 4.0), True

        target_yaw = math.atan2(dy, dx)
        heading_err = math.atan2(math.sin(target_yaw - ryaw), math.cos(target_yaw - ryaw))
        deg_err = math.degrees(heading_err)
        wz = _clamp(2.40 * heading_err, -2.90, 2.90)

        with self.lock:
            turning = self._turning_in_place
            if abs(heading_err) > 0.42:
                turning = True
            elif abs(heading_err) < 0.16:
                turning = False
            self._turning_in_place = turning

        if turning:
            dir_sign = 1.0 if heading_err >= 0.0 else -1.0
            mag_w = _clamp(abs(wz), 2.50, 3.00)
            out_w = self._turn_kick.apply(0.0, mag_w * dir_sign, now)
            with self.lock:
                self.patrol_status = 'turning'
                self.patrol_msg = f'Đang xoay hướng tới P{wp_num} ({deg_err:+.0f}°, cách {dist:.2f}m)'
            return 0.0, 0.0, _clamp(out_w, -4.0, 4.0), True

        self._turn_kick.reset()
        # Smooth deceleration profile sqrt(2 * a * dist) when approaching waypoint
        v_brake = math.sqrt(2.0 * 0.45 * max(dist, 0.0))
        v_scale = max(0.10, min(speed, v_brake))
        vx = v_scale * max(0.0, math.cos(heading_err))
        with self.lock:
            self.patrol_status = 'moving'
            self.patrol_msg = f'Đang đi tới P{wp_num} (cách {dist:.2f}m, lệch {deg_err:+.0f}°)'
        return _clamp(vx, 0.0, 0.45), 0.0, wz, True

    def get_status(self):
        slam_on = self.is_slam_running()
        with self.slam_lock:
            slam_err = self.slam_error
        with self.lock:
            return {
                'slam_on': slam_on,
                'slam_error': slam_err,
                'map_version': self.map_version,
                'map_width': self.map_width,
                'map_height': self.map_height,
                'map_res': self.map_res,
                'map_width_m': self.map_width_m,
                'map_height_m': self.map_height_m,
                'map_area_m2': self.map_area_m2,
                'explored_area_m2': self.explored_area_m2,
                'free_area_m2': self.free_area_m2,
                'content_bounds': self.content_bounds,
                'origin_x': self.origin_x,
                'origin_y': self.origin_y,
                'map_source': self.map_source,
                'saved_maps': self.list_maps(),
                'waypoints': list(self.waypoints),
                'waypoints_version': self.waypoints_version,
                'patrol_active': self.patrol_active,
                'patrol_loop': self.patrol_loop,
                'patrol_idx': self.patrol_idx,
                'patrol_status': self.patrol_status,
                'patrol_msg': self.patrol_msg,
            }

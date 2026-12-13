import math
import os
import re
import signal
import subprocess
import threading
import time

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = None
    np = None


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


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

        # Current 2D map data
        self.map_raw_grid = None  # numpy int8 (H, W) in ROS OccupancyGrid row order (bottom-up)
        self.map_width = 0
        self.map_height = 0
        self.map_res = 0.05
        self.origin_x = 0.0
        self.origin_y = 0.0
        self.map_png = None
        self.map_version = 0
        self.map_source = 'none'  # 'slam', 'saved:<name>', 'none'

        # Patrol state
        self.waypoints = []  # [{'x': float, 'y': float}, ...]
        self.patrol_active = False
        self.patrol_loop = True
        self.patrol_idx = 0
        self.patrol_speed = 0.24
        self.patrol_status = 'idle'  # 'idle', 'moving', 'avoiding', 'completed'

    def start_slam(self) -> dict:
        with self.slam_lock:
            if self.slam_proc is not None and self.slam_proc.poll() is None:
                return {'ok': True, 'slam_on': True}
            cmd = [
                'ros2', 'launch', 'slam_toolbox', 'online_async_launch.py',
                f'slam_params_file:={self.slam_params_file}',
                'use_sim_time:=false',
            ]
            self.logger.info('Khởi động SLAM Toolbox (online_async_launch.py)...')
            self.slam_proc = subprocess.Popen(
                cmd,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        with self.lock:
            self.map_source = 'slam'
        return {'ok': True, 'slam_on': True}

    def stop_slam(self) -> dict:
        with self.slam_lock:
            proc = self.slam_proc
            self.slam_proc = None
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
        arr = np.array(msg.data, dtype=np.int16).reshape((h, w))
        png = self._render_grid_to_png(arr)
        with self.lock:
            self.map_raw_grid = arr
            self.map_width = w
            self.map_height = h
            self.map_res = float(msg.info.resolution)
            self.origin_x = float(msg.info.origin.position.x)
            self.origin_y = float(msg.info.origin.position.y)
            self.map_png = png
            self.map_version += 1
            self.map_source = 'slam'

    def _render_grid_to_png(self, arr):
        # arr: (H, W) with -1 unknown, 0 free, 100 occupied
        h, w = arr.shape
        rgb = np.zeros((h, w, 3), dtype=np.uint8)
        rgb[:, :] = (28, 18, 11)  # BGR: unknown (#0b121c)
        rgb[arr == 0] = (62, 43, 30)  # BGR: free floor (#1e2b3e)
        rgb[(arr > 0) & (arr < 50)] = (85, 65, 45)
        rgb[arr >= 50] = (248, 189, 56)  # BGR: walls/obstacles (#38bdf8 cyan)
        # Flip vertically so +Y points UP on canvas
        flipped = cv2.flip(rgb, 0)
        ok, buf = cv2.imencode('.png', flipped)
        return buf.tobytes() if ok else None

    def save_current_map(self, name: str = 'my_map') -> dict:
        clean = re.sub(r'[^a-zA-Z0-9_-]', '_', name.strip()) or 'my_map'
        with self.lock:
            arr = self.map_raw_grid.copy() if self.map_raw_grid is not None else None
            w = self.map_width
            h = self.map_height
            res = self.map_res
            ox = self.origin_x
            oy = self.origin_y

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
        self.logger.info(f'Đã lưu bản đồ 2D: {yaml_path}')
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

        with self.lock:
            self.map_raw_grid = arr
            self.map_width = int(w)
            self.map_height = int(h)
            self.map_res = res
            self.origin_x = ox
            self.origin_y = oy
            self.map_png = png
            self.map_version += 1
            self.map_source = f'saved:{clean}'
        return {'ok': True, 'name': clean}

    def get_map_png(self):
        with self.lock:
            return self.map_png

    def set_waypoints(self, pts: list, loop: bool = True) -> dict:
        clean_pts = []
        for p in pts:
            try:
                clean_pts.append({'x': round(float(p['x']), 3), 'y': round(float(p['y']), 3)})
            except (KeyError, TypeError, ValueError):
                continue
        with self.lock:
            self.waypoints = clean_pts
            self.loop_patrol = bool(loop)
            if self.patrol_idx >= len(self.waypoints):
                self.patrol_idx = 0
        return {'ok': True, 'waypoints': clean_pts, 'loop': bool(loop)}

    def start_patrol(self, pts: list = None, loop: bool = True, speed: float = 0.24) -> dict:
        if pts is not None:
            self.set_waypoints(pts, loop)
        with self.lock:
            if len(self.waypoints) == 0:
                return {'ok': False, 'error': 'Hãy chọn ít nhất 1 điểm trên bản đồ để tuần tra!'}
            self.loop_patrol = bool(loop)
            self.patrol_speed = _clamp(float(speed), 0.12, 0.45)
            self.patrol_idx = 0
            self.patrol_active = True
            self.patrol_status = 'moving'
        return {'ok': True, 'patrol_active': True, 'count': len(self.waypoints)}

    def stop_patrol(self):
        with self.lock:
            self.patrol_active = False
            self.patrol_status = 'idle'

    def compute_patrol_cmd(self, rx: float, ry: float, ryaw: float, sectors: dict, scan_age: float):
        """Return (vx, vy, wz, active) for 10Hz waypoint patrol with real-time LiDAR obstacle avoidance."""
        with self.lock:
            if not self.patrol_active or not self.waypoints:
                return 0.0, 0.0, 0.0, False
            target = self.waypoints[self.patrol_idx]
            dx = target['x'] - rx
            dy = target['y'] - ry
            dist = math.hypot(dx, dy)

            if dist < 0.20:
                if self.patrol_idx + 1 < len(self.waypoints):
                    self.patrol_idx += 1
                elif self.loop_patrol:
                    self.patrol_idx = 0
                else:
                    self.patrol_active = False
                    self.patrol_status = 'completed'
                    return 0.0, 0.0, 0.0, False
                target = self.waypoints[self.patrol_idx]
                dx = target['x'] - rx
                dy = target['y'] - ry
                dist = math.hypot(dx, dy)

            speed = self.patrol_speed

        # Obstacle avoidance using live LiDAR
        if scan_age < 1.5:
            front = sectors.get('front', 99.0)
            left = sectors.get('left', 99.0)
            right = sectors.get('right', 99.0)
            if front < 0.35:
                with self.lock:
                    self.patrol_status = 'avoiding'
                turn = -0.70 if left < right else 0.70
                return 0.0, 0.0, turn, True
            if front < 0.62:
                with self.lock:
                    self.patrol_status = 'avoiding'
                dir_sign = -1.0 if left < right else 1.0
                return 0.06, 0.16 * dir_sign, 0.50 * dir_sign, True

        with self.lock:
            self.patrol_status = 'moving'

        target_yaw = math.atan2(dy, dx)
        heading_err = math.atan2(math.sin(target_yaw - ryaw), math.cos(target_yaw - ryaw))
        wz = _clamp(1.1 * heading_err, -0.8, 0.8)

        # World velocity -> Robot frame (Omni can move smoothly even while rotating)
        v_scale = speed if dist > 0.45 else max(0.12, speed * (dist / 0.45))
        if abs(heading_err) > 1.0:
            v_scale *= 0.35  # Rotate first when facing away
        ux = (dx / max(dist, 1e-6)) * v_scale
        uy = (dy / max(dist, 1e-6)) * v_scale
        vx = ux * math.cos(ryaw) + uy * math.sin(ryaw)
        vy = -ux * math.sin(ryaw) + uy * math.cos(ryaw)
        return _clamp(vx, -0.45, 0.45), _clamp(vy, -0.35, 0.35), wz, True

    def get_status(self):
        slam_on = self.is_slam_running()
        with self.lock:
            return {
                'slam_on': slam_on,
                'map_version': self.map_version,
                'map_width': self.map_width,
                'map_height': self.map_height,
                'map_res': self.map_res,
                'origin_x': self.origin_x,
                'origin_y': self.origin_y,
                'map_source': self.map_source,
                'saved_maps': self.list_maps(),
                'waypoints': list(self.waypoints),
                'patrol_active': self.patrol_active,
                'patrol_loop': self.patrol_loop,
                'patrol_idx': self.patrol_idx,
                'patrol_status': self.patrol_status,
            }

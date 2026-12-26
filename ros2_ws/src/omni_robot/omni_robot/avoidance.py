import math


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def _robust_min(samples: list, default: float = 99.0) -> float:
    """Reject isolated 1-ray LiDAR glitches while keeping thin legs/walls."""
    if not samples:
        return default
    if len(samples) == 1:
        return samples[0]
    # Use 2nd-smallest reading to suppress single stray reflections
    s = sorted(samples)
    return s[1]


def _open_clearance(samples: list, cap: float = 2.5, default: float = 2.5) -> float:
    """Estimate how open a side sector is (penalizes real close obstacles while ignoring 1-ray noise)."""
    if not samples:
        return default
    capped = sorted(min(v, cap) for v in samples)
    rob_min = capped[1] if len(capped) > 1 else capped[0]
    pct_idx = max(0, min(len(capped) - 1, len(capped) // 10))
    return 0.5 * rob_min + 0.5 * capped[pct_idx]


def compute_scan_sectors(
    ranges,
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    max_pts: int = 220,
    corridor_half_width: float = 0.24,
):
    """Parse a LaserScan into noise-filtered robot-centric sectors and radar points.

    Coordinate convention (ROS REP-103):
      0 deg   = straight ahead (+X)
      +90 deg = left (+Y)
      -90 deg = right (-Y)
      ±180    = rear (-X)
    """
    n = len(ranges)
    if n == 0:
        empty = {
            'front': 99.0,
            'corridor_front': 99.0,
            'front_left': 99.0,
            'front_right': 99.0,
            'left': 99.0,
            'right': 99.0,
            'rear': 99.0,
            'corridor_rear': 99.0,
            'left_clear': 2.5,
            'right_clear': 2.5,
        }
        return empty, [], 0, 99.0, 0

    eff_min = max(float(range_min), 0.12)
    eff_max = float(range_max)
    step = max(1, n // max_pts)

    s_front = []
    s_corridor_front = []
    s_fl = []
    s_fr = []
    s_left = []
    s_right = []
    s_rear = []
    s_corridor_rear = []
    pts = []
    valid_total = 0
    nearest = 99.0
    nearest_deg = 0

    for i in range(n):
        r = ranges[i]
        if not (eff_min <= r <= eff_max and math.isfinite(r)):
            continue
        valid_total += 1
        ang = angle_min + i * angle_increment
        deg = math.degrees(math.atan2(math.sin(ang), math.cos(ang)))
        px = r * math.cos(ang)
        py = r * math.sin(ang)

        if r < nearest:
            nearest = r
            nearest_deg = int(round(deg))

        if px > 0.04 and abs(py) <= corridor_half_width:
            s_corridor_front.append(px)
        elif px < -0.04 and abs(py) <= corridor_half_width:
            s_corridor_rear.append(-px)

        adeg = abs(deg)
        if adeg <= 28.0:
            s_front.append(r)
        if 25.0 < deg <= 75.0:
            s_fl.append(r)
        elif -75.0 <= deg < -25.0:
            s_fr.append(r)

        # Exclude rear half (> 110°) when judging which side is better to turn into
        if 28.0 < deg <= 110.0:
            s_left.append(r)
        elif -110.0 <= deg < -28.0:
            s_right.append(r)
        elif adeg > 135.0:
            s_rear.append(r)

        if i % step == 0 and r <= 12.0:
            pts.append([round(px, 2), round(py, 2)])

    sectors = {
        'front': _robust_min(s_front),
        'corridor_front': _robust_min(s_corridor_front),
        'front_left': _robust_min(s_fl),
        'front_right': _robust_min(s_fr),
        'left': _robust_min(s_left),
        'right': _robust_min(s_right),
        'rear': _robust_min(s_rear),
        'corridor_rear': _robust_min(s_corridor_rear),
        # Prefer forward-diagonal + side clearance when deciding escape direction
        'left_clear': _open_clearance(s_fl + s_left),
        'right_clear': _open_clearance(s_fr + s_right),
    }
    return sectors, pts, valid_total, nearest, nearest_deg


class TurnKickHelper:
    """Brief static-friction kickstart pulse when starting a turn or reversing turn direction."""

    def __init__(self, kick_wz: float = 3.20, kick_duration: float = 0.25, min_turn_wz: float = 2.50):
        self.kick_wz = kick_wz
        self.kick_duration = kick_duration
        self.min_turn_wz = min_turn_wz
        self._kick_until = 0.0
        self._last_dir = 0

    def reset(self):
        self._kick_until = 0.0
        self._last_dir = 0

    def apply(self, vx: float, wz: float, now: float) -> float:
        is_pivot = abs(vx) < 0.06 and abs(wz) > 0.15
        if not is_pivot:
            self._last_dir = 0
            self._kick_until = 0.0
            return wz

        cur_dir = 1 if wz > 0.0 else -1
        if cur_dir != self._last_dir:
            self._last_dir = cur_dir
            self._kick_until = now + self.kick_duration

        mag = max(abs(wz), self.min_turn_wz)
        if now < self._kick_until:
            mag = max(mag, self.kick_wz)
        return mag * cur_dir


class ObstacleAvoider:
    """Stateful LiDAR obstacle avoidance with backup recovery, latched turns, and motor turn kick."""

    def __init__(
        self,
        critical_dist: float = 0.34,
        stop_dist: float = 0.56,
        slow_dist: float = 0.88,
        side_guard: float = 0.36,
        rear_safe: float = 0.32,
        backup_vx: float = -0.22,
        turn_wz: float = 2.75,
        steer_vx: float = 0.22,
        steer_wz: float = 0.90,
    ):
        self.critical_dist = critical_dist
        self.stop_dist = stop_dist
        self.slow_dist = slow_dist
        self.side_guard = side_guard
        self.rear_safe = rear_safe
        self.backup_vx = backup_vx
        self.turn_wz = turn_wz
        self.steer_vx = steer_vx
        self.steer_wz = steer_wz

        self._turn_kick = TurnKickHelper(kick_wz=3.20, kick_duration=0.25, min_turn_wz=2.50)
        self.reset()

    def reset(self):
        self._avoid_dir = 0.0
        self._state = 'clear'  # 'clear', 'steer', 'turn_avoid', 'backup', 'blocked'
        self._backup_until = 0.0
        self._turn_until = 0.0
        self._hold_until = 0.0
        self._turn_started_at = 0.0
        self._turn_kick.reset()

    def _pick_dir(self, sectors: dict) -> float:
        left_score = sectors.get('left_clear', sectors.get('left', 2.5))
        right_score = sectors.get('right_clear', sectors.get('right', 2.5))
        # Also reward having immediate diagonal space
        left_min = min(sectors.get('front_left', 99.0), sectors.get('left', 99.0))
        right_min = min(sectors.get('front_right', 99.0), sectors.get('right', 99.0))
        if left_min < self.side_guard and right_min >= self.side_guard:
            return -1.0
        if right_min < self.side_guard and left_min >= self.side_guard:
            return 1.0
        return 1.0 if left_score >= right_score else -1.0

    def _side_label(self, turn_dir: float) -> str:
        return 'trái' if turn_dir >= 0.0 else 'phải'

    def step(self, sectors: dict, cruise_vx: float, now: float):
        """Return (vx, wz, state_code, message_vi, overriding)."""
        front = min(sectors.get('front', 99.0), sectors.get('corridor_front', 99.0))
        fl = sectors.get('front_left', 99.0)
        fr = sectors.get('front_right', 99.0)
        front_eff = min(front, fl * 1.15, fr * 1.15)
        rear = min(sectors.get('rear', 99.0), sectors.get('corridor_rear', 99.0))

        # 1. Active backup phase: reverse cleanly away from obstacle before pivoting
        if now < self._backup_until:
            if rear > self.rear_safe:
                self._state = 'backup'
                return self.backup_vx, 0.0, 'backup', f'Đang lùi tránh vật cản ({front:.2f}m)', True
            # Rear got blocked while backing up -> immediately switch to pivot turn
            self._backup_until = 0.0
            if self._avoid_dir == 0.0:
                self._avoid_dir = self._pick_dir(sectors)
            self._turn_until = now + 0.65
            self._turn_started_at = now

        # 2. Active post-backup pivot turn phase
        if now < self._turn_until:
            if self._avoid_dir == 0.0:
                self._avoid_dir = self._pick_dir(sectors)
            wz = self._turn_kick.apply(0.0, self.turn_wz * self._avoid_dir, now)
            self._state = 'turn_avoid'
            return 0.0, wz, 'turn_avoid', f'Đang quay {self._side_label(self._avoid_dir)} đổi hướng ({front:.2f}m)', True

        # 3. Critical obstacle right in front -> BACK UP first if rear is open, else pivot hard
        if front < self.critical_dist or fl < 0.24 or fr < 0.24:
            if self._avoid_dir == 0.0:
                self._avoid_dir = self._pick_dir(sectors)
            if rear > self.rear_safe:
                self._backup_until = now + 0.65
                self._turn_until = self._backup_until + 0.70
                self._turn_started_at = now
                self._state = 'backup'
                return self.backup_vx, 0.0, 'backup', f'Vật cản sát ({front:.2f}m) -> Lùi & quay {self._side_label(self._avoid_dir)}', True
            wz = self._turn_kick.apply(0.0, self.turn_wz * self._avoid_dir, now)
            self._state = 'blocked'
            return 0.0, wz, 'blocked', f'Sát trước ({front:.2f}m) & sau ({rear:.2f}m) -> Xoay tại chỗ {self._side_label(self._avoid_dir)}', True

        # 4. Obstacle within stop distance -> back up slightly (if very close & room behind) or pivot turn
        if front < self.stop_dist or min(fl, fr) < 0.30:
            if self._avoid_dir == 0.0:
                self._avoid_dir = self._pick_dir(sectors)
                self._turn_started_at = now
            # Escape if stuck turning in the same spot for > 2.4s
            if (now - self._turn_started_at) > 2.4 and rear > self.rear_safe:
                self._backup_until = now + 0.75
                self._turn_until = self._backup_until + 0.75
                self._avoid_dir = self._pick_dir(sectors)
                self._turn_started_at = now
                self._state = 'backup'
                return self.backup_vx, 0.0, 'backup', f'Kẹt góc -> Lùi sâu & quay {self._side_label(self._avoid_dir)}', True

            # Back up briefly once on approach to tight front obstacles so chassis swings clear
            if self._state not in ('turn_avoid', 'backup') and front < self.stop_dist - 0.04 and rear > self.rear_safe + 0.12:
                self._backup_until = now + 0.45
                self._turn_until = self._backup_until + 0.60
                self._turn_started_at = now
                self._state = 'backup'
                return self.backup_vx, 0.0, 'backup', f'Phát hiện vật cản ({front:.2f}m) -> Lùi lấy góc quay', True

            self._hold_until = now + 0.55
            wz = self._turn_kick.apply(0.0, self.turn_wz * self._avoid_dir, now)
            self._state = 'turn_avoid'
            return 0.0, wz, 'turn_avoid', f'Chặn phía trước ({front:.2f}m) -> Xoay {self._side_label(self._avoid_dir)}', True

        # 5. Moderate distance ahead -> keep BOTH wheels moving cleanly while arcing toward clearer side
        if front_eff < self.slow_dist:
            if self._avoid_dir == 0.0:
                self._avoid_dir = self._pick_dir(sectors)
            self._hold_until = now + 0.45
            ratio = _clamp((front_eff - self.stop_dist) / max(0.05, self.slow_dist - self.stop_dist), 0.0, 1.0)
            vx = max(self.steer_vx, cruise_vx * (0.75 + 0.25 * ratio))
            # Limit wz <= 1.0 so inner wheel (vx - 0.5*wz*WHEEL_BASE) never drops dead at 0 PWM
            wz = self._avoid_dir * _clamp(self.steer_wz * (0.70 + 0.30 * (1.0 - ratio)), 0.55, 1.05)
            self._turn_kick.reset()
            self._state = 'steer'
            return vx, wz, 'steer', f'Phát hiện vật cản ({front:.2f}m) -> Né {self._side_label(self._avoid_dir)}', True

        # 6. Hysteresis hold after clearing nose so robot doesn't snap right back into obstacle
        if self._avoid_dir != 0.0 and now < self._hold_until:
            self._turn_kick.reset()
            self._state = 'steer'
            return max(self.steer_vx, cruise_vx), 0.55 * self._avoid_dir, 'steer', f'Hoàn tất né {self._side_label(self._avoid_dir)}', True

        # 7. Clear ahead: release latch, optional gentle push away from close side walls
        self._avoid_dir = 0.0
        self._turn_started_at = 0.0
        self._turn_kick.reset()
        self._state = 'clear'
        wz_adj = 0.0
        if fl < self.side_guard and fl < fr:
            wz_adj = -0.65
        elif fr < self.side_guard and fr < fl:
            wz_adj = 0.65
        if abs(wz_adj) > 0.0:
            side_txt = 'trái' if wz_adj < 0 else 'phải'
            return max(self.steer_vx, cruise_vx), wz_adj, 'steer', f'Sát vật cản bên {side_txt} -> Tách nhẹ', False
        return cruise_vx, 0.0, 'clear', f'Thoáng (trước {front:.2f}m) -> Đi thẳng', False

import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Int32


class LineFollowerNode(Node):
    """Node dò line 5 kênh chuẩn PD (lọc đạo hàm, giảm tốc theo độ cong, cứu line 3 giai đoạn)."""

    def __init__(self):
        super().__init__('line_follower')
        self.declare_parameter('forward_speed', 0.22)
        self.declare_parameter('kp_angular', 0.65)
        self.declare_parameter('kd_angular', 0.14)
        self.declare_parameter('max_angular', 1.80)
        self.declare_parameter('search_angular', 1.10)
        self.declare_parameter('gap_coast_sec', 0.25)
        self.declare_parameter('search_timeout_sec', 3.0)

        self.enabled = False
        self.last_error = 0.0
        self.prev_error = None
        self.d_filtered = 0.0
        self.last_turn_sign = 1.0
        self.last_cb_time = None
        self.lost_since = None

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Bool, 'line_follow_enable', self.enable_cb, 10)
        self.create_subscription(Int32, 'line_sensor', self.line_cb, 10)
        self.get_logger().info('LineFollower PD ready (disabled by default; publish True to /line_follow_enable)')

    def _reset_state(self):
        self.prev_error = None
        self.d_filtered = 0.0
        self.last_cb_time = None
        self.lost_since = None

    def enable_cb(self, msg: Bool):
        self.enabled = bool(msg.data)
        self._reset_state()
        if not self.enabled:
            self.cmd_pub.publish(Twist())
        self.get_logger().info(f'Line follower {"ENABLED" if self.enabled else "DISABLED"}')

    def compute_twist(self, mask: int, now: float) -> Twist:
        mask = mask & 0x1F
        weights = (-2.0, -1.0, 0.0, 1.0, 2.0)
        active_sum = 0.0
        count = 0
        for i in range(5):
            if mask & (1 << i):
                active_sum += weights[i]
                count += 1

        base_v = float(self.get_parameter('forward_speed').value)
        kp = float(self.get_parameter('kp_angular').value)
        kd = float(self.get_parameter('kd_angular').value)
        max_w = float(self.get_parameter('max_angular').value)
        search_w = float(self.get_parameter('search_angular').value)
        gap_coast = float(self.get_parameter('gap_coast_sec').value)
        search_timeout = float(self.get_parameter('search_timeout_sec').value)

        twist = Twist()
        if count > 0:
            self.lost_since = None
            err = active_sum / count  # Âm = lệch trái, Dương = lệch phải
            self.last_error = err
            if abs(err) > 0.2:
                self.last_turn_sign = -1.0 if err > 0.0 else 1.0

            # Đạo hàm có lọc thông thấp + tránh derivative kick khi mới bắt lại vạch
            if self.prev_error is None or self.last_cb_time is None:
                self.d_filtered = 0.0
            else:
                dt = now - self.last_cb_time
                if 0.005 < dt < 0.5:
                    raw_d = -(err - self.prev_error) / dt
                    self.d_filtered = 0.25 * raw_d + 0.75 * self.d_filtered
                else:
                    self.d_filtered = 0.0

            self.prev_error = err
            self.last_cb_time = now

            wz = -kp * err + kd * self.d_filtered
            wz = max(-max_w, min(max_w, wz))

            # Giảm tốc độ tiến liên tục theo độ cong (chuẩn Pololu / AGV)
            speed_factor = max(0.22, min(1.0, 1.0 - 0.38 * abs(err)))
            twist.linear.x = base_v * speed_factor
            twist.linear.y = 0.0
            twist.angular.z = wz
        else:
            # Mất vạch: reset đạo hàm để tránh giật khi bắt lại vạch
            self.prev_error = None
            self.d_filtered = 0.0
            self.last_cb_time = None
            if self.lost_since is None:
                self.lost_since = now
            lost_sec = now - self.lost_since

            if lost_sec < gap_coast and abs(self.last_error) < 0.9:
                # 1. Đi thẳng nhẹ qua khe đứt ngắn của băng dính
                twist.linear.x = base_v * 0.5
                twist.angular.z = 0.0
            elif lost_sec < search_timeout:
                # 2. Xoay tìm line về phía cuối cùng thấy vạch
                twist.linear.x = 0.0
                twist.angular.z = self.last_turn_sign * search_w
            else:
                # 3. Dừng an toàn nếu mất vạch quá thời gian chờ
                twist.linear.x = 0.0
                twist.angular.z = 0.0

        return twist

    def line_cb(self, msg: Int32):
        if not self.enabled:
            return
        self.cmd_pub.publish(self.compute_twist(msg.data, time.monotonic()))


def main(args=None):
    rclpy.init(args=args)
    node = LineFollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

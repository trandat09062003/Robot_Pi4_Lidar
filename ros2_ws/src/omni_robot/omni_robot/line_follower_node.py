import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Int32


class LineFollowerNode(Node):
    """Node dò line 5 kênh cho robot Omni (bật/tắt qua topic /line_follow_enable)."""

    def __init__(self):
        super().__init__('line_follower')
        self.declare_parameter('forward_speed', 0.22)
        self.declare_parameter('kp_angular', 0.65)
        self.declare_parameter('kp_strafe', 0.12)

        self.enabled = False
        self.last_error = 0.0

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Bool, 'line_follow_enable', self.enable_cb, 10)
        self.create_subscription(Int32, 'line_sensor', self.line_cb, 10)
        self.get_logger().info('LineFollower ready (disabled by default; publish True to /line_follow_enable)')

    def enable_cb(self, msg: Bool):
        self.enabled = bool(msg.data)
        if not self.enabled:
            self.cmd_pub.publish(Twist())
        self.get_logger().info(f'Line follower {"ENABLED" if self.enabled else "DISABLED"}')

    def line_cb(self, msg: Int32):
        if not self.enabled:
            return

        mask = msg.data & 0x1F
        weights = [-2.0, -1.0, 0.0, 1.0, 2.0]
        active_sum = 0.0
        count = 0
        for i in range(5):
            if mask & (1 << i):
                active_sum += weights[i]
                count += 1

        twist = Twist()
        if count > 0:
            err = active_sum / count  # Âm = lệch trái, Dương = lệch phải
            self.last_error = err
            twist.linear.x = float(self.get_parameter('forward_speed').value)
            twist.linear.y = -float(self.get_parameter('kp_strafe').value) * err
            twist.angular.z = -float(self.get_parameter('kp_angular').value) * err
        else:
            # Mất line -> xoay nhẹ theo hướng lỗi gần nhất để tìm lại
            twist.linear.x = 0.0
            twist.angular.z = -0.35 if self.last_error >= 0 else 0.35

        self.cmd_pub.publish(twist)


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


import math
import threading
import time

import rclpy
from rclpy.node import Node
import serial

from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, Image
from std_msgs.msg import Bool, Float32, Float32MultiArray, Int32
from tf2_ros import TransformBroadcaster


class Esp32BridgeNode(Node):
    def __init__(self):
        super().__init__('esp32_bridge')

        self.declare_parameter('serial_port', '/dev/esp32')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('imu_frame', 'imu_link')
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('use_imu_yaw', False)
        self.declare_parameter('cmd_rate_hz', 25.0)

        self.port_name = self.get_parameter('serial_port').value
        self.baudrate = int(self.get_parameter('baudrate').value)
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.imu_frame = self.get_parameter('imu_frame').value
        self.publish_tf = bool(self.get_parameter('publish_tf').value)
        self.use_imu_yaw = bool(self.get_parameter('use_imu_yaw').value)
        cmd_rate = float(self.get_parameter('cmd_rate_hz').value)

        # Publishers
        self.odom_pub = self.create_publisher(Odometry, 'odom', 20)
        self.imu_pub = self.create_publisher(Imu, 'imu/data_raw', 20)
        self.line_pub = self.create_publisher(Int32, 'line_sensor', 10)
        self.temp_max_pub = self.create_publisher(Float32, 'thermal/max_temp', 10)
        self.temp_raw_pub = self.create_publisher(Float32MultiArray, 'thermal/raw', 10)
        self.temp_img_pub = self.create_publisher(Image, 'thermal/image', 10)
        self.alarm_state_pub = self.create_publisher(Bool, 'alarm_state', 10)

        self.tf_broadcaster = TransformBroadcaster(self)

        # Subscribers
        self.cmd_sub = self.create_subscription(Twist, 'cmd_vel', self.cmd_vel_cb, 10)
        self.alarm_sub = self.create_subscription(Bool, 'alarm_cmd', self.alarm_cb, 10)

        # Robot state
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.last_tel_time = time.monotonic()

        self.target_vx = 0.0
        self.target_vy = 0.0
        self.target_wz = 0.0
        self.last_cmd_time = time.monotonic()

        # Serial connection
        self.ser = None
        self.ser_lock = threading.Lock()
        self.running = True

        self.reader_thread = threading.Thread(target=self._serial_loop, daemon=True)
        self.reader_thread.start()

        self.cmd_timer = self.create_timer(1.0 / cmd_rate, self._send_cmd_timer)
        self.get_logger().info(f'ESP32 Bridge started (port={self.port_name}, baud={self.baudrate})')

    def _connect_serial(self):
        while self.running and rclpy.ok():
            try:
                ser = serial.Serial(self.port_name, self.baudrate, timeout=0.1)
                time.sleep(1.5)  # Chờ ESP32 ổn định sau khi mở cổng Serial
                ser.reset_input_buffer()
                with self.ser_lock:
                    self.ser = ser
                self.get_logger().info(f'Connected to ESP32 on {self.port_name}')
                return
            except serial.SerialException as e:
                self.get_logger().warn(f'Waiting for ESP32 ({self.port_name}): {e}', throttle_duration_sec=5.0)
                time.sleep(2.0)

    def _serial_loop(self):
        while self.running and rclpy.ok():
            if self.ser is None or not self.ser.is_open:
                self._connect_serial()
                continue
            try:
                line = self.ser.readline().decode('utf-8', errors='ignore').strip()
                if line:
                    self._parse_line(line)
            except (serial.SerialException, OSError) as e:
                self.get_logger().error(f'Serial error: {e}. Reconnecting...')
                with self.ser_lock:
                    if self.ser:
                        try:
                            self.ser.close()
                        except Exception:
                            pass
                        self.ser = None
                time.sleep(1.0)

    def _send_serial(self, msg: str):
        with self.ser_lock:
            if self.ser and self.ser.is_open:
                try:
                    self.ser.write((msg + '\n').encode('utf-8'))
                except (serial.SerialException, OSError):
                    pass

    def cmd_vel_cb(self, msg: Twist):
        self.target_vx = float(msg.linear.x)
        self.target_vy = float(msg.linear.y)
        self.target_wz = float(msg.angular.z)
        self.last_cmd_time = time.monotonic()

    def alarm_cb(self, msg: Bool):
        self._send_serial(f'RLY,{1 if msg.data else 0}')

    def _send_cmd_timer(self):
        # Watchdog phía Pi: nếu quá 0.5s không có cmd_vel mới -> gửi 0
        if time.monotonic() - self.last_cmd_time > 0.5:
            vx, vy, wz = 0.0, 0.0, 0.0
        else:
            vx, vy, wz = self.target_vx, self.target_vy, self.target_wz
        self._send_serial(f'CMD,{vx:.3f},{vy:.3f},{wz:.3f}')

    def _parse_line(self, line: str):
        if line.startswith('TEL,'):
            parts = line[4:].split(',')
            if len(parts) < 14:
                return
            try:
                vx = float(parts[0])
                vy = float(parts[1])
                wz = float(parts[2])
                ax = float(parts[3])
                ay = float(parts[4])
                az = float(parts[5])
                gx = float(parts[6])
                gy = float(parts[7])
                gz = float(parts[8])
                line_mask = int(parts[9])
                tmax = float(parts[10])
                # tavg = float(parts[11])
                relay_on = int(parts[12]) != 0 if len(parts) == 13 else int(parts[13]) != 0
            except ValueError:
                return

            now_mono = time.monotonic()
            dt = now_mono - self.last_tel_time
            self.last_tel_time = now_mono
            if dt <= 0.0 or dt > 0.5:
                dt = 0.05

            yaw_rate = gz if self.use_imu_yaw else wz
            self.theta += yaw_rate * dt
            self.theta = math.atan2(math.sin(self.theta), math.cos(self.theta))
            self.x += (vx * math.cos(self.theta) - vy * math.sin(self.theta)) * dt
            self.y += (vx * math.sin(self.theta) + vy * math.cos(self.theta)) * dt

            stamp = self.get_clock().now().to_msg()
            qz = math.sin(self.theta / 2.0)
            qw = math.cos(self.theta / 2.0)

            # 1. Publish TF odom -> base_footprint
            if self.publish_tf:
                t = TransformStamped()
                t.header.stamp = stamp
                t.header.frame_id = self.odom_frame
                t.child_frame_id = self.base_frame
                t.transform.translation.x = self.x
                t.transform.translation.y = self.y
                t.transform.translation.z = 0.0
                t.transform.rotation.z = qz
                t.transform.rotation.w = qw
                self.tf_broadcaster.sendTransform(t)

            # 2. Publish Odometry
            odom = Odometry()
            odom.header.stamp = stamp
            odom.header.frame_id = self.odom_frame
            odom.child_frame_id = self.base_frame
            odom.pose.pose.position.x = self.x
            odom.pose.pose.position.y = self.y
            odom.pose.pose.orientation.z = qz
            odom.pose.pose.orientation.w = qw
            odom.twist.twist.linear.x = vx
            odom.twist.twist.linear.y = vy
            odom.twist.twist.angular.z = yaw_rate
            self.odom_pub.publish(odom)

            # 3. Publish IMU
            imu_msg = Imu()
            imu_msg.header.stamp = stamp
            imu_msg.header.frame_id = self.imu_frame
            imu_msg.linear_acceleration.x = ax
            imu_msg.linear_acceleration.y = ay
            imu_msg.linear_acceleration.z = az
            imu_msg.angular_velocity.x = gx
            imu_msg.angular_velocity.y = gy
            imu_msg.angular_velocity.z = gz
            imu_msg.orientation_covariance[0] = -1.0  # Chưa tính orientation trên MPU6050
            self.imu_pub.publish(imu_msg)

            # 4. Publish Line, Max Temp, Alarm state
            self.line_pub.publish(Int32(data=line_mask))
            self.temp_max_pub.publish(Float32(data=tmax))
            self.alarm_state_pub.publish(Bool(data=relay_on))

        elif line.startswith('THM,'):
            parts = line[4:].split(',')
            if len(parts) != 64:
                return
            try:
                pixels = [float(p) for p in parts]
            except ValueError:
                return

            arr = Float32MultiArray()
            arr.data = pixels
            self.temp_raw_pub.publish(arr)

            # Chuyển sang ảnh 8x8 mono8 (20°C..60°C -> 0..255) để xem trực tiếp trên RViz2
            img = Image()
            img.header.stamp = self.get_clock().now().to_msg()
            img.header.frame_id = 'thermal_link'
            img.height = 8
            img.width = 8
            img.encoding = 'mono8'
            img.is_bigendian = 0
            img.step = 8
            img.data = [max(0, min(255, int((t - 20.0) / 40.0 * 255.0))) for t in pixels]
            self.temp_img_pub.publish(img)

    def destroy_node(self):
        self.running = False
        self._send_serial('CMD,0.0,0.0,0.0')
        with self.ser_lock:
            if self.ser and self.ser.is_open:
                self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Esp32BridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()


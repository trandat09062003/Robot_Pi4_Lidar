import math
import socket
import threading
import time

import rclpy
from rclpy.node import Node
import serial

from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, Image
from std_msgs.msg import Bool, Empty, Float32, Float32MultiArray, Int32, String
from tf2_ros import TransformBroadcaster


class Esp32BridgeNode(Node):
    def __init__(self):
        super().__init__('esp32_bridge')

        # 'auto': ưu tiên USB vật lý (/dev/esp32) nếu có, không có hoặc rút dây -> tự chuyển sang Wi-Fi/IP
        # 'serial': chỉ dùng USB | 'wifi': chỉ dùng Wi-Fi/IP
        self.declare_parameter('transport', 'auto')
        self.declare_parameter('esp32_host', 'robotlidar.local')
        self.declare_parameter('esp32_port', 8888)
        self.declare_parameter('serial_port', '/dev/esp32')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('imu_frame', 'imu_link')
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('use_imu_yaw', False)
        self.declare_parameter('cmd_rate_hz', 25.0)
        self.declare_parameter('max_linear_vel', 0.55)
        self.declare_parameter('max_angular_vel', 4.50)
        self.declare_parameter('use_mcu_pose', True)

        self.transport = str(self.get_parameter('transport').value).strip().lower()
        if self.transport not in ('auto', 'serial', 'wifi'):
            self.transport = 'auto'
        self.esp32_host = str(self.get_parameter('esp32_host').value).strip()
        self.esp32_port = int(self.get_parameter('esp32_port').value)
        self.port_name = self.get_parameter('serial_port').value
        self.baudrate = int(self.get_parameter('baudrate').value)
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.imu_frame = self.get_parameter('imu_frame').value
        self.publish_tf = bool(self.get_parameter('publish_tf').value)
        self.use_imu_yaw = bool(self.get_parameter('use_imu_yaw').value)
        self.max_linear_vel = float(self.get_parameter('max_linear_vel').value)
        self.max_angular_vel = float(self.get_parameter('max_angular_vel').value)
        self.use_mcu_pose = bool(self.get_parameter('use_mcu_pose').value)
        cmd_rate = float(self.get_parameter('cmd_rate_hz').value)

        # Publishers
        self.odom_pub = self.create_publisher(Odometry, 'odom', 20)
        self.imu_pub = self.create_publisher(Imu, 'imu/data_raw', 20)
        self.line_pub = self.create_publisher(Int32, 'line_sensor', 10)
        self.temp_max_pub = self.create_publisher(Float32, 'thermal/max_temp', 10)
        self.temp_raw_pub = self.create_publisher(Float32MultiArray, 'thermal/raw', 10)
        self.temp_img_pub = self.create_publisher(Image, 'thermal/image', 10)
        self.alarm_state_pub = self.create_publisher(Bool, 'alarm_state', 10)
        self.link_pub = self.create_publisher(String, 'esp32_transport', 10)

        self.tf_broadcaster = TransformBroadcaster(self)

        # Subscribers
        self.cmd_sub = self.create_subscription(Twist, 'cmd_vel', self.cmd_vel_cb, 10)
        self.alarm_sub = self.create_subscription(Bool, 'alarm_cmd', self.alarm_cb, 10)
        self.reset_odom_sub = self.create_subscription(Empty, 'reset_odom', self.reset_odom_cb, 10)

        # Robot state
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.last_tel_time = time.monotonic()

        self.target_vx = 0.0
        self.target_vy = 0.0
        self.target_wz = 0.0
        self.last_cmd_time = 0.0
        self.ros_cmd_active = False
        self.zero_sent_count = 0
        self.last_hb_time = 0.0

        # Transport state
        self.ser = None
        self.ser_lock = threading.Lock()
        self.parse_lock = threading.Lock()
        self.udp_sock = None
        self.esp32_ip = None
        self.last_resolve_time = 0.0
        self.last_serial_rx = 0.0
        self.last_udp_rx = 0.0
        self.active_link = 'disconnected'
        self.running = True

        use_serial = self.transport in ('auto', 'serial')
        use_wifi = self.transport in ('auto', 'wifi')

        if use_wifi:
            self.udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.udp_sock.settimeout(0.5)
            self.udp_thread = threading.Thread(target=self._udp_loop, daemon=True)
            self.udp_thread.start()

        if use_serial:
            self.serial_thread = threading.Thread(target=self._serial_loop, daemon=True)
            self.serial_thread.start()

        self.get_logger().info(
            f'ESP32 Bridge started (mode={self.transport}, usb={self.port_name}, wifi={self.esp32_host}:{self.esp32_port})'
        )

        self.cmd_timer = self.create_timer(1.0 / cmd_rate, self._send_cmd_timer)
        self.status_timer = self.create_timer(0.5, self._publish_link_status)

    def _is_serial_ready(self) -> bool:
        with self.ser_lock:
            ser_open = self.ser is not None and self.ser.is_open
        if not ser_open:
            return False
        # Trong chế độ auto, ưu tiên USB ngay khi cổng đã mở và chưa bị timeout mất dữ liệu > 1.5s
        if self.last_serial_rx == 0.0:
            return True
        return (time.monotonic() - self.last_serial_rx) < 1.5

    def _select_active_link(self) -> str:
        now = time.monotonic()
        if self.transport == 'serial':
            return 'serial' if (now - self.last_serial_rx) < 2.0 else 'disconnected'
        if self.transport == 'wifi':
            return 'wifi' if (now - self.last_udp_rx) < 2.0 else 'disconnected'

        # Chế độ 'auto': Ưu tiên kết nối vật lý USB nếu có, mất USB -> chuyển sang Wi-Fi IP
        if self._is_serial_ready():
            new_link = 'serial'
        elif (now - self.last_udp_rx) < 2.0 or self.esp32_ip is not None:
            new_link = 'wifi'
        else:
            new_link = 'disconnected'

        if new_link != self.active_link:
            if new_link == 'serial':
                self.get_logger().info(f'Đang ưu tiên kết nối vật lý USB ({self.port_name})')
            elif new_link == 'wifi':
                self.get_logger().info(f'Không thấy USB -> Chuyển sang kết nối Wi-Fi IP ({self.esp32_host})')
            else:
                self.get_logger().warn('Chưa kết nối được ESP32 qua cả USB lẫn Wi-Fi IP')
            self.active_link = new_link
        return new_link

    def _publish_link_status(self):
        link = self._select_active_link()
        if self.transport == 'serial':
            self.active_link = link
        elif self.transport == 'wifi':
            self.active_link = link
        self.link_pub.publish(String(data=link))

    def _resolve_esp32_ip(self):
        now = time.monotonic()
        if self.esp32_ip is not None and (now - self.last_udp_rx) < 5.0:
            return self.esp32_ip
        if (now - self.last_resolve_time) < 3.0 and self.esp32_ip is None:
            return None
        if (now - self.last_resolve_time) < 5.0 and self.esp32_ip is not None:
            return self.esp32_ip

        self.last_resolve_time = now
        try:
            ip = socket.gethostbyname(self.esp32_host)
            if ip != self.esp32_ip:
                self.get_logger().info(f'Resolved ESP32 {self.esp32_host} -> {ip}:{self.esp32_port}')
            self.esp32_ip = ip
        except socket.gaierror as e:
            self.get_logger().warn(
                f'Chưa phân giải được IP ESP32 ({self.esp32_host}): {e}',
                throttle_duration_sec=8.0,
            )
        return self.esp32_ip

    def _udp_loop(self):
        while self.running and rclpy.ok():
            try:
                data, addr = self.udp_sock.recvfrom(2048)
                if not data:
                    continue
                first_udp = (self.last_udp_rx == 0.0)
                self.last_udp_rx = time.monotonic()
                if first_udp:
                    self.get_logger().info(f'Nhận được gói Wi-Fi IP từ ESP32 ({addr[0]}:{addr[1]})')

                # Trong chế độ auto: nếu USB đang hoạt động thì bỏ qua gói UDP để tránh cộng odom 2 lần
                if self.transport == 'auto' and self._is_serial_ready() and (time.monotonic() - self.last_serial_rx) < 1.5:
                    continue

                text = data.decode('utf-8', errors='ignore')
                for line in text.splitlines():
                    line = line.strip()
                    if line:
                        self._parse_line(line)
            except socket.timeout:
                continue
            except OSError as e:
                if self.running:
                    self.get_logger().warn(f'UDP receive error: {e}', throttle_duration_sec=5.0)
                time.sleep(0.5)

    def _connect_serial(self):
        while self.running and rclpy.ok():
            try:
                ser = serial.Serial(self.port_name, self.baudrate, timeout=0.1)
                time.sleep(1.5)  # Chờ ESP32 ổn định sau khi mở cổng Serial
                ser.reset_input_buffer()
                with self.ser_lock:
                    self.ser = ser
                self.last_serial_rx = time.monotonic()
                self.get_logger().info(f'Đã kết nối vật lý USB tới ESP32 ({self.port_name})')
                return
            except serial.SerialException as e:
                if self.transport == 'serial':
                    self.get_logger().warn(f'Đang chờ USB ESP32 ({self.port_name}): {e}', throttle_duration_sec=5.0)
                time.sleep(2.0)

    def _serial_loop(self):
        while self.running and rclpy.ok():
            if self.ser is None or not self.ser.is_open:
                self._connect_serial()
                continue
            try:
                line = self.ser.readline().decode('utf-8', errors='ignore').strip()
                if line:
                    self.last_serial_rx = time.monotonic()
                    self._parse_line(line)
            except (serial.SerialException, OSError) as e:
                self.get_logger().warn(f'Mất kết nối USB ({e}) -> chuyển dự phòng Wi-Fi IP nếu có')
                with self.ser_lock:
                    if self.ser:
                        try:
                            self.ser.close()
                        except Exception:
                            pass
                        self.ser = None
                self.last_serial_rx = 0.0
                time.sleep(1.0)

    def _send_transport(self, msg: str):
        payload = (msg + '\n').encode('utf-8')
        sent_serial = False

        # Ưu tiên gửi qua USB vật lý nếu cổng mở và đang nhận dữ liệu ổn định
        if self.transport == 'serial' or (self.transport == 'auto' and self._is_serial_ready()):
            with self.ser_lock:
                if self.ser and self.ser.is_open:
                    try:
                        self.ser.write(payload)
                        sent_serial = True
                    except (serial.SerialException, OSError):
                        pass

        # Nếu là mode 'wifi' hoặc mode 'auto' khi KHÔNG có USB -> gửi qua Wi-Fi IP (UDP)
        if self.transport == 'wifi' or (self.transport == 'auto' and not sent_serial):
            ip = self._resolve_esp32_ip()
            if ip and self.udp_sock:
                try:
                    self.udp_sock.sendto(payload, (ip, self.esp32_port))
                except OSError as e:
                    self.get_logger().warn(f'UDP send error ({ip}): {e}', throttle_duration_sec=5.0)

    def cmd_vel_cb(self, msg: Twist):
        vx = max(-self.max_linear_vel, min(self.max_linear_vel, float(msg.linear.x)))
        wz = max(-self.max_angular_vel, min(self.max_angular_vel, float(msg.angular.z)))
        self.target_vx = vx
        self.target_vy = 0.0  # Robot 2 bánh vi sai không có thành phần trượt ngang vy
        self.target_wz = wz
        self.last_cmd_time = time.monotonic()
        self.ros_cmd_active = True
        self.zero_sent_count = 0

    def reset_odom_cb(self, _msg: Empty):
        with self.parse_lock:
            self.x = 0.0
            self.y = 0.0
            self.theta = 0.0
            self.last_tel_time = time.monotonic()
        self._send_transport('RST')

    def alarm_cb(self, msg: Bool):
        self._send_transport(f'RLY,{1 if msg.data else 0}')

    def _send_cmd_timer(self):
        now = time.monotonic()
        # Chỉ phát lệnh CMD khi ROS thực sự đang điều khiển; sau khi idle gửi dừng 3 lần rồi
        # chuyển sang Heartbeat (HB) 2Hz để KHÔNG chiếm quyền Web UI trên ESP32!
        if not self.ros_cmd_active:
            if (now - self.last_hb_time) >= 0.5:
                self.last_hb_time = now
                self._send_transport('HB')
            return

        if (now - self.last_cmd_time) > 0.5:
            self._send_transport('CMD,0.000,0.000,0.000')
            self.zero_sent_count += 1
            if self.zero_sent_count >= 3:
                self.target_vx = 0.0
                self.target_vy = 0.0
                self.target_wz = 0.0
                self.ros_cmd_active = False
                self.last_hb_time = now
            return

        self._send_transport(f'CMD,{self.target_vx:.3f},0.000,{self.target_wz:.3f}')

    def _parse_line(self, line: str):
        with self.parse_lock:
            if line.startswith('TEL,'):
                parts = line[4:].split(',')
                if len(parts) < 13:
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
                    relay_on = int(parts[12]) != 0
                except ValueError:
                    return

                now_mono = time.monotonic()
                dt = now_mono - self.last_tel_time
                self.last_tel_time = now_mono
                if dt <= 0.0 or dt > 0.5:
                    dt = 0.05

                yaw_rate = gz if self.use_imu_yaw else wz

                # Ưu tiên pose RK2 tích phân 50Hz trực tiếp trên ESP32 (nếu có 16 trường)
                # để tránh sai số trôi do jitter Serial/UDP!
                mcu_pose_used = False
                if self.use_mcu_pose and len(parts) >= 16:
                    try:
                        mx = float(parts[13])
                        my = float(parts[14])
                        myaw = float(parts[15])
                        if math.isfinite(mx) and math.isfinite(my) and math.isfinite(myaw):
                            self.x = mx
                            self.y = my
                            self.theta = math.atan2(math.sin(myaw), math.cos(myaw))
                            mcu_pose_used = True
                    except ValueError:
                        mcu_pose_used = False

                if not mcu_pose_used:
                    # Fallback RK2 midpoint integration (không dùng Euler yaw cuối)
                    d_yaw = yaw_rate * dt
                    mid_theta = self.theta + 0.5 * d_yaw
                    self.x += (vx * math.cos(mid_theta) - vy * math.sin(mid_theta)) * dt
                    self.y += (vx * math.sin(mid_theta) + vy * math.cos(mid_theta)) * dt
                    self.theta = math.atan2(math.sin(self.theta + d_yaw), math.cos(self.theta + d_yaw))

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

                # 2. Publish Odometry (kèm covariance hợp lệ cho SLAM Toolbox / Nav2 / EKF)
                odom = Odometry()
                odom.header.stamp = stamp
                odom.header.frame_id = self.odom_frame
                odom.child_frame_id = self.base_frame
                odom.pose.pose.position.x = self.x
                odom.pose.pose.position.y = self.y
                odom.pose.pose.orientation.z = qz
                odom.pose.pose.orientation.w = qw
                odom.pose.covariance = [
                    0.02, 0.0, 0.0, 0.0, 0.0, 0.0,
                    0.0, 0.02, 0.0, 0.0, 0.0, 0.0,
                    0.0, 0.0, 1e6, 0.0, 0.0, 0.0,
                    0.0, 0.0, 0.0, 1e6, 0.0, 0.0,
                    0.0, 0.0, 0.0, 0.0, 1e6, 0.0,
                    0.0, 0.0, 0.0, 0.0, 0.0, 0.05,
                ]
                odom.twist.twist.linear.x = vx
                odom.twist.twist.linear.y = 0.0
                odom.twist.twist.angular.z = yaw_rate
                odom.twist.covariance = [
                    0.01, 0.0, 0.0, 0.0, 0.0, 0.0,
                    0.0, 1e6, 0.0, 0.0, 0.0, 0.0,
                    0.0, 0.0, 1e6, 0.0, 0.0, 0.0,
                    0.0, 0.0, 0.0, 1e6, 0.0, 0.0,
                    0.0, 0.0, 0.0, 0.0, 1e6, 0.0,
                    0.0, 0.0, 0.0, 0.0, 0.0, 0.04,
                ]
                self.odom_pub.publish(odom)

                # 3. Publish IMU (kèm covariance hợp lệ)
                imu_msg = Imu()
                imu_msg.header.stamp = stamp
                imu_msg.header.frame_id = self.imu_frame
                imu_msg.linear_acceleration.x = ax
                imu_msg.linear_acceleration.y = ay
                imu_msg.linear_acceleration.z = az
                imu_msg.linear_acceleration_covariance = [
                    0.04, 0.0, 0.0,
                    0.0, 0.04, 0.0,
                    0.0, 0.0, 0.04,
                ]
                imu_msg.angular_velocity.x = gx
                imu_msg.angular_velocity.y = gy
                imu_msg.angular_velocity.z = gz
                imu_msg.angular_velocity_covariance = [
                    0.002, 0.0, 0.0,
                    0.0, 0.002, 0.0,
                    0.0, 0.0, 0.002,
                ]
                imu_msg.orientation_covariance[0] = -1.0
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
        self._send_transport('CMD,0.0,0.0,0.0')
        with self.ser_lock:
            if self.ser and self.ser.is_open:
                self.ser.close()
        if self.udp_sock:
            try:
                self.udp_sock.close()
            except Exception:
                pass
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

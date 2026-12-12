import json
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32, Int32

try:
    import paho.mqtt.client as mqtt
    MQTT_AVAILABLE = True
except ImportError:
    MQTT_AVAILABLE = False


class MqttTelemetryNode(Node):
    """Stream telemetry (odom, nhiệt độ AMG8833, line, alarm) qua MQTT cho GUI PyQt5 / C# Winform."""

    def __init__(self):
        super().__init__('mqtt_telemetry')

        self.declare_parameter('broker_host', '127.0.0.1')
        self.declare_parameter('broker_port', 1883)
        self.declare_parameter('topic_prefix', 'omni_robot')

        if not MQTT_AVAILABLE:
            self.get_logger().error('Thư viện paho-mqtt chưa được cài! Chạy: pip3 install paho-mqtt')
            return

        self.host = self.get_parameter('broker_host').value
        self.port = int(self.get_parameter('broker_port').value)
        self.prefix = self.get_parameter('topic_prefix').value

        self.state = {
            'x': 0.0, 'y': 0.0, 'vx': 0.0, 'vy': 0.0, 'wz': 0.0,
            'max_temp': 0.0, 'line_mask': 0, 'alarm': False
        }

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.alarm_pub = self.create_publisher(Bool, 'alarm_cmd', 10)

        self.create_subscription(Odometry, 'odom', self._odom_cb, 10)
        self.create_subscription(Float32, 'thermal/max_temp', self._temp_cb, 10)
        self.create_subscription(Int32, 'line_sensor', self._line_cb, 10)
        self.create_subscription(Bool, 'alarm_state', self._alarm_cb, 10)

        self.client = mqtt.Client()
        self.client.on_connect = self._on_connect
        self.client.on_message = self._on_message
        try:
            self.client.connect_async(self.host, self.port, 60)
            self.client.loop_start()
        except Exception as e:
            self.get_logger().warn(f'Không kết nối được MQTT Broker ({self.host}:{self.port}): {e}')

        self.create_timer(0.2, self._publish_mqtt)

    def _on_connect(self, client, userdata, flags, rc):
        self.get_logger().info(f'MQTT connected (rc={rc}) -> {self.host}:{self.port}')
        client.subscribe(f'{self.prefix}/cmd_vel')
        client.subscribe(f'{self.prefix}/alarm_cmd')

    def _on_message(self, client, userdata, msg):
        try:
            payload = json.loads(msg.payload.decode('utf-8'))
            if msg.topic.endswith('/cmd_vel'):
                t = Twist()
                t.linear.x = float(payload.get('vx', 0.0))
                t.linear.y = float(payload.get('vy', 0.0))
                t.angular.z = float(payload.get('wz', 0.0))
                self.cmd_pub.publish(t)
            elif msg.topic.endswith('/alarm_cmd'):
                self.alarm_pub.publish(Bool(data=bool(payload.get('on', False))))
        except Exception:
            pass

    def _odom_cb(self, msg: Odometry):
        self.state['x'] = round(msg.pose.pose.position.x, 3)
        self.state['y'] = round(msg.pose.pose.position.y, 3)
        self.state['vx'] = round(msg.twist.twist.linear.x, 3)
        self.state['vy'] = round(msg.twist.twist.linear.y, 3)
        self.state['wz'] = round(msg.twist.twist.angular.z, 3)

    def _temp_cb(self, msg: Float32):
        self.state['max_temp'] = round(msg.data, 2)

    def _line_cb(self, msg: Int32):
        self.state['line_mask'] = int(msg.data)

    def _alarm_cb(self, msg: Bool):
        self.state['alarm'] = bool(msg.data)

    def _publish_mqtt(self):
        if MQTT_AVAILABLE and hasattr(self, 'client'):
            self.client.publish(f'{self.prefix}/telemetry', json.dumps(self.state))

    def destroy_node(self):
        if MQTT_AVAILABLE and hasattr(self, 'client'):
            self.client.loop_stop()
            self.client.disconnect()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MqttTelemetryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()


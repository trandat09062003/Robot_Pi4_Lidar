import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_omni = get_package_share_directory('omni_robot')
    pkg_ydlidar = get_package_share_directory('ydlidar_ros2_driver')

    urdf_file = os.path.join(pkg_omni, 'urdf', 'omni_robot.urdf.xacro')
    ydlidar_params = os.path.join(pkg_omni, 'config', 'ydlidar_x4.yaml')

    serial_port_arg = DeclareLaunchArgument(
        'serial_port', default_value='/dev/esp32',
        description='Serial port cho ESP32 (mac dinh /dev/esp32)')
    enable_lidar_arg = DeclareLaunchArgument(
        'enable_lidar', default_value='true',
        description='Bat/tat driver YDLIDAR X4')
    enable_mqtt_arg = DeclareLaunchArgument(
        'enable_mqtt', default_value='false',
        description='Bat/tat node stream MQTT len GUI')
    enable_line_arg = DeclareLaunchArgument(
        'enable_line_follower', default_value='false',
        description='Bat/tat node do line')
    use_imu_yaw_arg = DeclareLaunchArgument(
        'use_imu_yaw', default_value='false',
        description='Dung gyro Z cua MPU6050 de tinh goc yaw odom')

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': Command(['xacro ', urdf_file])}],
    )

    esp32_bridge = Node(
        package='omni_robot',
        executable='esp32_bridge',
        name='esp32_bridge',
        output='screen',
        parameters=[{
            'serial_port': LaunchConfiguration('serial_port'),
            'baudrate': 115200,
            'use_imu_yaw': LaunchConfiguration('use_imu_yaw'),
        }],
    )

    ydlidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ydlidar, 'launch', 'ydlidar_launch.py')
        ),
        launch_arguments={'params_file': ydlidar_params}.items(),
        condition=IfCondition(LaunchConfiguration('enable_lidar')),
    )

    mqtt_node = Node(
        package='omni_robot',
        executable='mqtt_telemetry',
        name='mqtt_telemetry',
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_mqtt')),
    )

    line_node = Node(
        package='omni_robot',
        executable='line_follower',
        name='line_follower',
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_line_follower')),
    )

    return LaunchDescription([
        serial_port_arg,
        enable_lidar_arg,
        enable_mqtt_arg,
        enable_line_arg,
        use_imu_yaw_arg,
        robot_state_publisher,
        esp32_bridge,
        ydlidar_launch,
        mqtt_node,
        line_node,
    ])


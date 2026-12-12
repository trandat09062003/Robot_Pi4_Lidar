import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_omni = get_package_share_directory('omni_robot')
    pkg_slam = get_package_share_directory('slam_toolbox')

    slam_params_file = os.path.join(pkg_omni, 'config', 'slam_toolbox.yaml')
    serial_port_arg = DeclareLaunchArgument('serial_port', default_value='/dev/esp32')

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_omni, 'launch', 'robot_bringup.launch.py')
        ),
        launch_arguments={'serial_port': LaunchConfiguration('serial_port')}.items(),
    )

    slam_toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_slam, 'launch', 'online_async_launch.py')
        ),
        launch_arguments={
            'slam_params_file': slam_params_file,
            'use_sim_time': 'false',
        }.items(),
    )

    return LaunchDescription([
        serial_port_arg,
        bringup,
        slam_toolbox,
    ])


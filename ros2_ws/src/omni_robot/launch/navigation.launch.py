import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_omni = get_package_share_directory('omni_robot')
    pkg_nav2 = get_package_share_directory('nav2_bringup')

    nav2_params_file = os.path.join(pkg_omni, 'config', 'nav2_params.yaml')
    default_map = os.path.join(pkg_omni, 'maps', 'my_map.yaml')

    map_arg = DeclareLaunchArgument(
        'map', default_value=default_map,
        description='Duong dan day du toi file map.yaml da luu')
    serial_port_arg = DeclareLaunchArgument('serial_port', default_value='/dev/esp32')

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_omni, 'launch', 'robot_bringup.launch.py')
        ),
        launch_arguments={'serial_port': LaunchConfiguration('serial_port')}.items(),
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'use_sim_time': 'false',
            'params_file': nav2_params_file,
        }.items(),
    )

    return LaunchDescription([
        map_arg,
        serial_port_arg,
        bringup,
        nav2,
    ])


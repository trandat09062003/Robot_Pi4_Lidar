from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'omni_robot'

setup(
    name=package_name,
    version='1.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'maps'), [f for f in glob('maps/*') if os.path.isfile(f)]),
        (os.path.join('share', package_name, 'models'), [f for f in glob('models/*') if os.path.isfile(f)]),
        (os.path.join('share', package_name, 'web'), [f for f in glob('web/*') if os.path.isfile(f)]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Tran Dat',
    maintainer_email='trandat09062003@gmail.com',
    description='ROS 2 Humble 4-wheel Omni Robot (Pi 4 + ESP32 + YDLIDAR X4 + YOLO Patrol)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'esp32_bridge = omni_robot.esp32_bridge_node:main',
            'line_follower = omni_robot.line_follower_node:main',
            'mqtt_telemetry = omni_robot.mqtt_telemetry_node:main',
            'web_dashboard = omni_robot.web_dashboard_node:main',
        ],
    },
)

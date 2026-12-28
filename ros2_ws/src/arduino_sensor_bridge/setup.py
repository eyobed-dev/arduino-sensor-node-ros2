from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'arduino_sensor_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Robotics Team',
    maintainer_email='team@university.edu',
    description='Simple ROS 2 bridge for Arduino Mega 2560 (1 encoder + 1 ultrasonic + 1 IMU).',
    license='MIT',
    entry_points={
        'console_scripts': [
            'bridge_node = arduino_sensor_bridge.bridge_node:main',
        ],
    },
)

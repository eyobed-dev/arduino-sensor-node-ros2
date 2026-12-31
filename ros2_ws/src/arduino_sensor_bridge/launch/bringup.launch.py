"""
File:    bringup.launch.py
Project: Arduino Sensor Node for ROS 2 (ROBa, FIT BUT)
Authors: Eyobed Awel Nuri, Adar Otineo, Kapembwa Mupundu
Brief:   Starts the Arduino bridge node, then restarts it automatically after
         2 seconds if the connection drops.
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='arduino_sensor_bridge',
            executable='bridge_node',
            name='arduino_bridge',
            output='screen',
            respawn=True,
            respawn_delay=2.0,
        ),
    ])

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

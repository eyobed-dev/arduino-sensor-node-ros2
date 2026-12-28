from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='arduino_sensor_bridge',
            executable='bridge_node',
            name='arduino_bridge',
            output='screen',
            parameters=[{
                'serial_port': '/dev/ttyACM0',
                'baud_rate': 115200,
                'wheel_radius': 0.033,
                'ticks_per_rev': 768.0,  # Nexus Robot 16002: 12 PPR * 64:1 gear ratio
            }],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_imu_tf',
            arguments=['0', '0', '0.05', '0', '0', '0', 'base_link', 'imu_link'],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_ultrasonic_tf',
            arguments=['0.10', '0', '0.05', '0', '0', '0', 'base_link', 'ultrasonic_link'],
        ),
    ])

from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='wifi_sensing',
            executable='wifi_driver',
            name='wifi_driver_node',
            output='screen',
            parameters=[{
                'serial_port': '/dev/ttyUSB0',
                'baud_rate': 115200,
                'timeout': 1.0,
                'reconnect_delay': 5.0
            }]
        ),
    ])
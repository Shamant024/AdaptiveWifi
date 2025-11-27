#!/usr/bin/env python3
"""
WiFi Processing Launch File
Launches WiFi CSI node for obstacle detection

Author: Shamant Mallikarjunappa
Package: wifi_processing
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    # Launch arguments
    serial_port_arg = DeclareLaunchArgument(
        'serial_port',
        default_value='/dev/ttyUSB1',
        description='ESP32 serial port (e.g., /dev/ttyUSB0, /dev/ttyUSB2)'
    )
    
    baud_rate_arg = DeclareLaunchArgument(
        'baud_rate',
        default_value='115200',
        description='Serial baud rate'
    )
    
    history_size_arg = DeclareLaunchArgument(
        'history_size',
        default_value='50',
        description='Packet history size for variance computation'
    )
    
    motion_threshold_arg = DeclareLaunchArgument(
        'motion_threshold',
        default_value='20.0',
        description='Variance threshold for motion detection'
    )
    
    # WiFi CSI Node
    wifi_csi_node = Node(
        package='wifi_processing',
        executable='wifi_csi_node.py',
        name='wifi_csi_node',
        output='screen',
        parameters=[{
            'serial_port': LaunchConfiguration('serial_port'),
            'baud_rate': LaunchConfiguration('baud_rate'),
            'timeout': 1.0,
            'reconnect_delay': 5.0,
            'history_size': LaunchConfiguration('history_size'),
            'motion_threshold': LaunchConfiguration('motion_threshold'),
            'min_history': 5
        }],
        emulate_tty=True
    )
    
    return LaunchDescription([
        serial_port_arg,
        baud_rate_arg,
        history_size_arg,
        motion_threshold_arg,
        wifi_csi_node,
    ])

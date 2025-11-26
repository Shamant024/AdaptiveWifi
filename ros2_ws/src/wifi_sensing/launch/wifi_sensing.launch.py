#!/usr/bin/env python3
"""
WiFi Sensing Launch File
Launches both WiFi driver and features nodes

Author: Shamant Mallikarjunappa
Date: November 2024
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    # Declare launch arguments
    serial_port_arg = DeclareLaunchArgument(
        'serial_port',
        default_value='/dev/ttyUSB0',
        description='Serial port for ESP32 RX (e.g., /dev/ttyUSB0, /dev/ttyUSB2, /dev/esp32_rx)'
    )
    
    baud_rate_arg = DeclareLaunchArgument(
        'baud_rate',
        default_value='115200',
        description='Serial baud rate'
    )
    
    history_size_arg = DeclareLaunchArgument(
        'history_size',
        default_value='50',
        description='Number of packets to keep in history for variance computation'
    )
    
    motion_threshold_arg = DeclareLaunchArgument(
        'motion_threshold',
        default_value='20.0',
        description='Variance threshold for motion detection'
    )
    
    # WiFi Driver Node
    wifi_driver_node = Node(
        package='wifi_sensing',
        executable='wifi_driver_node.py',
        name='wifi_driver_node',
        output='screen',
        parameters=[{
            'serial_port': LaunchConfiguration('serial_port'),
            'baud_rate': LaunchConfiguration('baud_rate'),
            'timeout': 1.0,
            'reconnect_delay': 5.0
        }],
        emulate_tty=True
    )
    
    # WiFi Features Node
    wifi_features_node = Node(
        package='wifi_sensing',
        executable='wifi_features_node.py',
        name='wifi_features_node',
        output='screen',
        parameters=[{
            'history_size': LaunchConfiguration('history_size'),
            'motion_threshold': LaunchConfiguration('motion_threshold'),
            'min_history_for_variance': 5
        }],
        emulate_tty=True
    )
    
    return LaunchDescription([
        serial_port_arg,
        baud_rate_arg,
        history_size_arg,
        motion_threshold_arg,
        wifi_driver_node,
        wifi_features_node,
    ])
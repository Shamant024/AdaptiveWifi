#!/usr/bin/env python3
"""
WiFi Driver Node - Reads CSI data from ESP32 via serial
Parses packets and publishes to ROS2 topics

Author: Shamant Mallikarjunappa
Date: November 2024
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Header
from wifi_sensing.msg import RawCSI
import serial
import serial.tools.list_ports
import time


class WiFiDriverNode(Node):
    def __init__(self):
        super().__init__('wifi_driver_node')
        
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('timeout', 1.0)
        self.declare_parameter('reconnect_delay', 5.0)
        
        self.serial_port = self.get_parameter('serial_port').value
        self.baud_rate = self.get_parameter('baud_rate').value
        self.timeout = self.get_parameter('timeout').value
        self.reconnect_delay = self.get_parameter('reconnect_delay').value
        
        self.serial_conn = None
        self.packet_count = 0
        self.error_count = 0
        self.last_packet_time = time.time()
        
        # Create publisher for raw CSI data
        self.raw_csi_pub = self.create_publisher(RawCSI, '/wifi/raw', 10)
        
        # Try to connect
        self.connect_serial()
        
        # Create timer to read serial data at high frequency
        self.timer = self.create_timer(0.01, self.read_serial_callback)
        
        # Stats timer
        self.stats_timer = self.create_timer(5.0, self.print_stats)
        
        self.get_logger().info('WiFi Driver Node initialized')
    
    def connect_serial(self):
        """Establish serial connection to ESP32"""
        try:
            if self.serial_conn and self.serial_conn.is_open:
                self.serial_conn.close()
            
            self.get_logger().info(f'Connecting to {self.serial_port} at {self.baud_rate} baud...')
            
            self.serial_conn = serial.Serial(
                port=self.serial_port,
                baudrate=self.baud_rate,
                timeout=self.timeout,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE
            )
            
            time.sleep(2)
            
            if self.serial_conn.is_open:
                self.get_logger().info(f'Successfully connected to {self.serial_port}')
                self.serial_conn.reset_input_buffer()
                return True
            else:
                self.get_logger().error('Failed to open serial port')
                return False
                
        except serial.SerialException as e:
            self.get_logger().error(f'Serial connection error: {e}')
            self.list_available_ports()
            return False
        except Exception as e:
            self.get_logger().error(f'Unexpected error: {e}')
            return False
    
    def list_available_ports(self):
        """List all available serial ports"""
        self.get_logger().info('Available serial ports:')
        ports = serial.tools.list_ports.comports()
        if ports:
            for port in ports:
                self.get_logger().info(f'  - {port.device}: {port.description}')
        else:
            self.get_logger().info('  No serial ports found')
    
    def parse_csi_line(self, line):
        """
        Parse CSI packet line from ESP32
        Format: PKT:1,RSSI:-45,RATE:11,MODE:1,MCS:7,CWB:1,STBC:0,LEN:128,CSI:12,-5,8,-3,...
        """
        try:
            line = line.strip()
            
            if not line.startswith('PKT:'):
                return None
            
            parts = line.split('CSI:')
            if len(parts) != 2:
                return None
            
            metadata_str = parts[0]
            csi_str = parts[1]
            
            metadata = {}
            for item in metadata_str.split(','):
                if ':' in item:
                    key, value = item.split(':', 1)
                    metadata[key.strip()] = value.strip()
            
            csi_values = []
            if csi_str:
                for x in csi_str.split(','):
                    try:
                        if x.strip():
                            csi_values.append(int(x.strip()))
                    except ValueError:
                        pass
            
            # Create ROS message
            msg = RawCSI()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'wifi_csi'
            msg.packet_num = int(metadata.get('PKT', 0))
            msg.rssi = int(metadata.get('RSSI', 0))
            msg.rate = int(metadata.get('RATE', 0))
            msg.sig_mode = int(metadata.get('MODE', 0))
            msg.mcs = int(metadata.get('MCS', 0))
            msg.cwb = int(metadata.get('CWB', 0))
            msg.stbc = int(metadata.get('STBC', 0))
            msg.csi_data = csi_values
            
            return msg
            
        except ValueError as e:
            self.error_count += 1
            return None
        except Exception as e:
            self.error_count += 1
            return None
    
    def read_serial_callback(self):
        """Read data from serial port"""
        if not self.serial_conn or not self.serial_conn.is_open:
            elapsed = time.time() - self.last_packet_time
            if elapsed > self.reconnect_delay:
                self.get_logger().info('Attempting to reconnect...')
                self.connect_serial()
                self.last_packet_time = time.time()
            return
        
        try:
            if self.serial_conn.in_waiting > 0:
                line = self.serial_conn.readline().decode('utf-8', errors='ignore').strip()
                
                if line:
                    msg = self.parse_csi_line(line)
                    
                    if msg:
                        self.packet_count += 1
                        self.last_packet_time = time.time()
                        
                        # Publish to ROS topic
                        self.raw_csi_pub.publish(msg)
                        
                        if self.packet_count % 100 == 0:
                            self.get_logger().info(
                                f'Received {self.packet_count} packets | '
                                f'Last: PKT={msg.packet_num}, RSSI={msg.rssi}, '
                                f'CSI_len={len(msg.csi_data)}'
                            )
                
        except serial.SerialException as e:
            self.get_logger().error(f'Serial read error: {e}')
            self.serial_conn.close()
            self.serial_conn = None
            
        except UnicodeDecodeError as e:
            self.error_count += 1
            
        except Exception as e:
            self.get_logger().error(f'Unexpected read error: {e}')
            self.error_count += 1
    
    def print_stats(self):
        """Print statistics"""
        elapsed = time.time() - self.last_packet_time
        
        if self.packet_count > 0:
            self.get_logger().info(
                f'Stats: {self.packet_count} packets received, '
                f'{self.error_count} errors, '
                f'last packet {elapsed:.1f}s ago'
            )
        else:
            self.get_logger().warn('No packets received yet')
            if not self.serial_conn or not self.serial_conn.is_open:
                self.get_logger().warn('Serial port not connected')
    
    def destroy_node(self):
        """Cleanup on shutdown"""
        self.get_logger().info('Shutting down WiFi driver node...')
        if self.serial_conn and self.serial_conn.is_open:
            self.serial_conn.close()
            self.get_logger().info('Serial connection closed')
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    
    try:
        node = WiFiDriverNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f'Error in main: {e}')
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
#!/usr/bin/env python3
"""
WiFi CSI Node - Complete WiFi sensing pipeline
Reads ESP32 serial data, processes CSI, publishes features for fusion

Author: Shamant Mallikarjunappa
Package: wifi_processing
Date: November 2024
"""

import rclpy
from rclpy.node import Node
from wifi_processing.msg import WiFiFeatures
import serial
import serial.tools.list_ports
import numpy as np
from collections import deque
import time


class WiFiCSINode(Node):
    def __init__(self):
        super().__init__('wifi_csi_node')
        
        # Serial parameters
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('timeout', 1.0)
        self.declare_parameter('reconnect_delay', 5.0)
        
        # Processing parameters
        self.declare_parameter('history_size', 50)
        self.declare_parameter('motion_threshold', 20.0)
        self.declare_parameter('min_history', 5)
        
        # Get parameters
        self.serial_port = self.get_parameter('serial_port').value
        self.baud_rate = self.get_parameter('baud_rate').value
        self.timeout = self.get_parameter('timeout').value
        self.reconnect_delay = self.get_parameter('reconnect_delay').value
        self.history_size = self.get_parameter('history_size').value
        self.motion_threshold = self.get_parameter('motion_threshold').value
        self.min_history = self.get_parameter('min_history').value
        
        # Serial connection
        self.serial_conn = None
        self.last_packet_time = time.time()
        
        # Processing state
        self.amplitude_history = deque(maxlen=self.history_size)
        self.packet_count = 0
        self.error_count = 0
        self.features_published = 0
        
        # Publisher for WiFi features
        self.features_pub = self.create_publisher(WiFiFeatures, '/wifi/features', 10)
        
        # Connect to ESP32
        self.connect_serial()
        
        # Timer for reading serial
        self.timer = self.create_timer(0.01, self.process_csi_data)
        
        # Stats timer
        self.stats_timer = self.create_timer(10.0, self.print_stats)
        
        self.get_logger().info(
            f'WiFi CSI Node initialized | Port: {self.serial_port}, '
            f'History: {self.history_size}, Threshold: {self.motion_threshold}'
        )
    
    def connect_serial(self):
        """Connect to ESP32 via serial"""
        try:
            if self.serial_conn and self.serial_conn.is_open:
                self.serial_conn.close()
            
            self.get_logger().info(f'Connecting to {self.serial_port}...')
            
            self.serial_conn = serial.Serial(
                port=self.serial_port,
                baudrate=self.baud_rate,
                timeout=self.timeout
            )
            
            time.sleep(2)
            
            if self.serial_conn.is_open:
                self.get_logger().info(f'Connected to {self.serial_port}')
                self.serial_conn.reset_input_buffer()
                return True
            
        except Exception as e:
            self.get_logger().error(f'Connection error: {e}')
            self.list_ports()
            return False
    
    def list_ports(self):
        """List available serial ports"""
        ports = serial.tools.list_ports.comports()
        if ports:
            self.get_logger().info('Available ports:')
            for p in ports:
                self.get_logger().info(f'  {p.device}')
    
    def parse_csi_line(self, line):
        """Parse CSI packet from ESP32"""
        try:
            if not line.startswith('PKT:'):
                return None
            
            parts = line.split('CSI:')
            if len(parts) != 2:
                return None
            
            metadata = {}
            for item in parts[0].split(','):
                if ':' in item:
                    k, v = item.split(':', 1)
                    metadata[k.strip()] = v.strip()
            
            csi_values = []
            for x in parts[1].split(','):
                try:
                    if x.strip():
                        csi_values.append(int(x.strip()))
                except ValueError:
                    pass
            
            return {
                'rssi': int(metadata.get('RSSI', 0)),
                'csi_data': csi_values
            }
            
        except Exception as e:
            self.error_count += 1
            return None
    
    def compute_amplitude(self, csi_data):
        """Compute amplitude from I/Q pairs"""
        if len(csi_data) < 2:
            return np.array([])
        
        if len(csi_data) % 2 != 0:
            csi_data = csi_data[:-1]
        
        pairs = np.array(csi_data, dtype=np.float64).reshape(-1, 2)
        I = pairs[:, 0]
        Q = pairs[:, 1]
        
        return np.sqrt(I**2 + Q**2)
    
    def compute_wifi_reliability(self, variance):
        """
        Compute WiFi reliability based on variance quality
        
        Reliability indicates how much fusion should trust WiFi:
        - Low variance (<5): No signal variation, unreliable
        - Sweet spot (15-40): Clear motion detection, highly reliable
        - Very high (>50): Noisy/interference, unreliable
        
        Args:
            variance: amplitude variance value
        
        Returns:
            reliability: float in [0, 1]
        """
        if variance < 5.0:
            # Too static, probably not detecting anything useful
            reliability = 0.2
        elif variance < 15.0:
            # Ramping up from static to useful signal
            reliability = 0.2 + ((variance - 5.0) / 10.0) * 0.3
        elif variance <= 40.0:
            # Sweet spot - clear motion detection
            reliability = 0.8 + ((40.0 - variance) / 25.0) * 0.2
        else:
            # Too noisy - interference or artifacts
            reliability = max(0.4, 1.0 - ((variance - 40.0) / 40.0) * 0.6)
        
        return float(np.clip(reliability, 0.0, 1.0))
    
    def compute_obstacle_score(self, variance, threshold):
        """
        Compute obstacle score (0-1) from variance
        
        This is the WiFi's confidence that an obstacle/motion is present
        
        Args:
            variance: amplitude variance
            threshold: motion detection threshold
        
        Returns:
            score: float in [0, 1]
        """
        max_variance = threshold * 3.0
        score = min(variance / max_variance, 1.0)
        return float(score)
    
    def process_csi_data(self):
        """Main processing loop - read serial and publish features"""
        if not self.serial_conn or not self.serial_conn.is_open:
            elapsed = time.time() - self.last_packet_time
            if elapsed > self.reconnect_delay:
                self.connect_serial()
                self.last_packet_time = time.time()
            return
        
        try:
            if self.serial_conn.in_waiting > 0:
                line = self.serial_conn.readline().decode('utf-8', errors='ignore').strip()
                
                if not line:
                    return
                
                packet = self.parse_csi_line(line)
                if not packet:
                    return
                
                self.packet_count += 1
                self.last_packet_time = time.time()
                
                # Compute amplitude from CSI
                amplitudes = self.compute_amplitude(packet['csi_data'])
                if len(amplitudes) == 0:
                    return
                
                # Compute mean amplitude
                mean_amplitude = float(np.mean(amplitudes))
                
                # Store in history
                self.amplitude_history.append(mean_amplitude)
                
                # Compute variance (need enough history)
                if len(self.amplitude_history) >= self.min_history:
                    variance = float(np.var(list(self.amplitude_history)))
                else:
                    variance = 0.0
                
                # Compute WiFi obstacle score
                obstacle_score = self.compute_obstacle_score(
                    variance, 
                    self.motion_threshold
                )
                
                # Compute WiFi reliability
                reliability = self.compute_wifi_reliability(variance)
                
                # Create and publish WiFiFeatures message
                msg = WiFiFeatures()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.header.frame_id = 'wifi_csi'
                msg.wifi_obstacle_score = obstacle_score
                msg.wifi_reliability = reliability
                msg.rssi_mean_dbm = float(packet['rssi'])
                msg.csi_variation_metric = variance
                
                self.features_pub.publish(msg)
                self.features_published += 1
                
                # Log periodically
                if self.features_published % 10 == 0:
                    self.get_logger().info(
                        f'Published {self.features_published} features | '
                        f'Variance={variance:.2f}, Score={obstacle_score:.2f}, '
                        f'Reliability={reliability:.2f}'
                    )
                
        except serial.SerialException as e:
            self.get_logger().error(f'Serial error: {e}')
            self.serial_conn.close()
            self.serial_conn = None
        except Exception as e:
            self.get_logger().error(f'Processing error: {e}')
            self.error_count += 1
    
    def print_stats(self):
        """Print statistics"""
        if self.features_published > 0:
            self.get_logger().info(
                f'Stats: {self.packet_count} packets, '
                f'{self.features_published} features published, '
                f'{self.error_count} errors, '
                f'history: {len(self.amplitude_history)}/{self.history_size}'
            )
        else:
            self.get_logger().warn('No features published yet')
    
    def destroy_node(self):
        """Cleanup"""
        if self.serial_conn and self.serial_conn.is_open:
            self.serial_conn.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    
    try:
        node = WiFiCSINode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
#!/usr/bin/env python3
"""
WiFi Features Node - Processes raw CSI into features for fusion
Subscribes to /wifi/raw and publishes processed features to /wifi/features

Author: Shamant Mallikarjunappa
Date: November 2024
"""

import rclpy
from rclpy.node import Node
from wifi_sensing.msg import RawCSI, WiFiFeatures
from collections import deque
import numpy as np


class CSIProcessor:
    """Helper class with CSI processing functions"""
    
    @staticmethod
    def compute_amplitude(csi_data):
        """Convert I/Q pairs to amplitude per subcarrier"""
        if len(csi_data) < 2:
            return np.array([])
        
        if len(csi_data) % 2 != 0:
            csi_data = csi_data[:-1]
        
        pairs = np.array(csi_data, dtype=np.float64).reshape(-1, 2)
        I = pairs[:, 0]
        Q = pairs[:, 1]
        
        amplitudes = np.sqrt(I**2 + Q**2)
        return amplitudes
    
    @staticmethod
    def compute_phase(csi_data):
        """Convert I/Q pairs to phase per subcarrier"""
        if len(csi_data) < 2:
            return np.array([])
        
        if len(csi_data) % 2 != 0:
            csi_data = csi_data[:-1]
        
        pairs = np.array(csi_data, dtype=np.float64).reshape(-1, 2)
        I = pairs[:, 0]
        Q = pairs[:, 1]
        
        phases = np.arctan2(I, Q)
        return phases
    
    @staticmethod
    def compute_variance(history):
        """Compute variance over time"""
        if len(history) == 0:
            return 0.0
        
        history_array = np.array(history)
        if history_array.ndim == 1:
            return float(np.var(history_array))
        
        var = np.var(history_array, axis=0)
        return float(np.mean(var))
    
    @staticmethod
    def detect_motion(amplitude_variance, threshold=10.0):
        """Detect motion based on amplitude variance"""
        max_variance = threshold * 3.0
        motion_score = min(amplitude_variance / max_variance, 1.0)
        motion_detected = amplitude_variance > threshold
        
        return motion_detected, motion_score


class WiFiFeaturesNode(Node):
    def __init__(self):
        super().__init__('wifi_features_node')
        
        # Parameters
        self.declare_parameter('history_size', 50)
        self.declare_parameter('motion_threshold', 20.0)
        self.declare_parameter('min_history_for_variance', 5)
        
        self.history_size = self.get_parameter('history_size').value
        self.motion_threshold = self.get_parameter('motion_threshold').value
        self.min_history = self.get_parameter('min_history_for_variance').value
        
        # Initialize processor
        self.processor = CSIProcessor()
        
        # History buffers for variance computation
        self.amplitude_history = deque(maxlen=self.history_size)
        self.phase_history = deque(maxlen=self.history_size)
        
        # Statistics
        self.features_count = 0
        self.motion_events = 0
        
        # Subscriber to raw CSI
        self.raw_sub = self.create_subscription(
            RawCSI,
            '/wifi/raw',
            self.csi_callback,
            10
        )
        
        # Publisher for processed features
        self.features_pub = self.create_publisher(
            WiFiFeatures,
            '/wifi/features',
            10
        )
        
        # Stats timer
        self.stats_timer = self.create_timer(10.0, self.print_stats)
        
        self.get_logger().info(
            f'WiFi Features Node initialized | '
            f'History: {self.history_size} packets, '
            f'Motion threshold: {self.motion_threshold}'
        )
    
    def csi_callback(self, msg):
        """Process raw CSI and publish features"""
        try:
            # Extract CSI data from message
            csi_data = msg.csi_data
            
            if len(csi_data) < 2:
                self.get_logger().warn('Received empty CSI data')
                return
            
            # Compute amplitude and phase for each subcarrier
            amplitudes = self.processor.compute_amplitude(csi_data)
            phases = self.processor.compute_phase(csi_data)
            
            if len(amplitudes) == 0:
                self.get_logger().warn('Failed to compute amplitude')
                return
            
            # Compute instantaneous statistics
            mean_amplitude = float(np.mean(amplitudes))
            
            # Store MEAN amplitude/phase for variance (handles varying lengths)
            self.amplitude_history.append(mean_amplitude)
            mean_phase = float(np.mean(phases))
            self.phase_history.append(mean_phase)
            
            # Compute variance over time (requires history)
            if len(self.amplitude_history) >= self.min_history:
                # Variance of mean amplitude over time
                amplitude_variance = float(np.var(list(self.amplitude_history)))
                phase_variance = float(np.var(list(self.phase_history)))
            else:
                # Not enough history yet
                amplitude_variance = 0.0
                phase_variance = 0.0
            
            # Motion detection
            motion_detected, motion_score = self.processor.detect_motion(
                amplitude_variance,
                self.motion_threshold
            )
            
            if motion_detected:
                self.motion_events += 1
            
            # Create WiFiFeatures message
            features_msg = WiFiFeatures()
            features_msg.header.stamp = msg.header.stamp
            features_msg.header.frame_id = 'wifi_csi'
            features_msg.rssi = msg.rssi
            features_msg.amplitude = amplitudes.tolist()
            features_msg.phase = phases.tolist()
            features_msg.mean_amplitude = mean_amplitude
            features_msg.amplitude_variance = amplitude_variance
            features_msg.phase_variance = phase_variance
            features_msg.motion_score = motion_score
            features_msg.motion_detected = motion_detected
            
            # Publish features
            self.features_pub.publish(features_msg)
            
            self.features_count += 1
            
            # Log periodically
            if self.features_count % 100 == 0:
                self.get_logger().info(
                    f'Processed {self.features_count} packets | '
                    f'Amp={mean_amplitude:.2f}, Var={amplitude_variance:.2f}, '
                    f'Motion={motion_detected} (score={motion_score:.2f})'
                )
                
        except Exception as e:
            self.get_logger().error(f'Feature processing error: {e}')
    
    def print_stats(self):
        """Print statistics"""
        if self.features_count > 0:
            motion_rate = (self.motion_events / self.features_count) * 100
            self.get_logger().info(
                f'Statistics: {self.features_count} features processed, '
                f'{self.motion_events} motion events ({motion_rate:.1f}%), '
                f'history size: {len(self.amplitude_history)}/{self.history_size}'
            )
        else:
            self.get_logger().warn('No features processed yet - check /wifi/raw topic')


def main(args=None):
    rclpy.init(args=args)
    
    try:
        node = WiFiFeaturesNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f'Error in main: {e}')
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
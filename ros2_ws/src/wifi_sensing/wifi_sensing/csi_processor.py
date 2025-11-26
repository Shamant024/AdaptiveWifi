#!/usr/bin/env python3
"""
CSI Processing Utilities
Helper functions for WiFi CSI signal processing

Author: Shamant Mallikarjunappa
Date: November 2024
"""

import numpy as np


class CSIProcessor:
    """
    Helper class containing CSI signal processing functions
    Converts raw I/Q CSI data into meaningful features
    """
    
    @staticmethod
    def compute_amplitude(csi_data):
        """
        Convert I/Q pairs to amplitude per subcarrier
        
        CSI data format from ESP32: [I0, Q0, I1, Q1, I2, Q2, ...]
        where I = imaginary component, Q = real component
        
        Args:
            csi_data: List of int8 values (I/Q pairs)
        
        Returns:
            amplitudes: numpy array of amplitude values
                       amplitude = sqrt(I^2 + Q^2) for each subcarrier
        """
        if len(csi_data) < 2:
            return np.array([])
        
        # Ensure even number of values (complete I/Q pairs)
        if len(csi_data) % 2 != 0:
            csi_data = csi_data[:-1]
        
        # Reshape into pairs: [[I0, Q0], [I1, Q1], ...]
        pairs = np.array(csi_data, dtype=np.float64).reshape(-1, 2)
        I = pairs[:, 0]  # Imaginary components
        Q = pairs[:, 1]  # Real components
        
        # Compute amplitude: sqrt(I^2 + Q^2)
        amplitudes = np.sqrt(I**2 + Q**2)
        
        return amplitudes
    
    @staticmethod
    def compute_phase(csi_data):
        """
        Convert I/Q pairs to phase per subcarrier
        
        Args:
            csi_data: List of int8 values (I/Q pairs)
        
        Returns:
            phases: numpy array of phase values in radians [-π, π]
                   phase = atan2(I, Q) for each subcarrier
        """
        if len(csi_data) < 2:
            return np.array([])
        
        if len(csi_data) % 2 != 0:
            csi_data = csi_data[:-1]
        
        pairs = np.array(csi_data, dtype=np.float64).reshape(-1, 2)
        I = pairs[:, 0]
        Q = pairs[:, 1]
        
        # Compute phase: atan2(I, Q)
        phases = np.arctan2(I, Q)
        
        return phases
    
    @staticmethod
    def compute_variance(history, axis=0):
        """
        Compute variance across time or subcarriers
        
        Args:
            history: List or numpy array of amplitude/phase values
                    Shape: (num_packets, num_subcarriers)
            axis: 0 for variance over time (default)
                 1 for variance across subcarriers
        
        Returns:
            variance: float (mean variance) or array (per-subcarrier variance)
        """
        if len(history) == 0:
            return 0.0
        
        history_array = np.array(history)
        
        if history_array.ndim == 1:
            return float(np.var(history_array))
        
        # Compute variance along specified axis
        var = np.var(history_array, axis=axis)
        
        # Return mean variance for simplicity
        return float(np.mean(var))
    
    @staticmethod
    def compute_mean(values):
        """
        Compute mean of values
        
        Args:
            values: numpy array or list
        
        Returns:
            mean: float
        """
        if len(values) == 0:
            return 0.0
        return float(np.mean(values))
    
    @staticmethod
    def compute_std(values):
        """
        Compute standard deviation
        
        Args:
            values: numpy array or list
        
        Returns:
            std: float
        """
        if len(values) == 0:
            return 0.0
        return float(np.std(values))
    
    @staticmethod
    def detect_motion(amplitude_variance, threshold=10.0):
        """
        Detect motion based on CSI amplitude variance
        
        High variance indicates channel changes from movement
        Low variance indicates static environment
        
        Args:
            amplitude_variance: float, variance of CSI amplitudes over time
            threshold: float, variance threshold for motion detection
        
        Returns:
            motion_detected: bool, True if motion detected
            motion_score: float [0, 1], normalized confidence score
        """
        # Normalize variance to 0-1 confidence score
        # Higher variance = higher motion score
        max_variance = threshold * 3.0  # Scale factor
        motion_score = min(amplitude_variance / max_variance, 1.0)
        
        # Binary decision based on threshold
        motion_detected = amplitude_variance > threshold
        
        return motion_detected, motion_score
    
    @staticmethod
    def sanitize_phase(phases):
        """
        Unwrap and sanitize phase data
        
        Phase wraps around at ±π, this unwraps for smoother transitions
        
        Args:
            phases: numpy array of phase values
        
        Returns:
            unwrapped_phases: numpy array of unwrapped phases
        """
        if len(phases) == 0:
            return np.array([])
        
        # Unwrap phase discontinuities
        unwrapped = np.unwrap(phases)
        
        return unwrapped
    
    @staticmethod
    def compute_subcarrier_stats(amplitudes):
        """
        Compute statistics across subcarriers
        
        Args:
            amplitudes: numpy array of amplitude values per subcarrier
        
        Returns:
            stats: dict with mean, max, min, std across subcarriers
        """
        if len(amplitudes) == 0:
            return {
                'mean': 0.0,
                'max': 0.0,
                'min': 0.0,
                'std': 0.0
            }
        
        return {
            'mean': float(np.mean(amplitudes)),
            'max': float(np.max(amplitudes)),
            'min': float(np.min(amplitudes)),
            'std': float(np.std(amplitudes))
        }
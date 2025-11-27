#!/usr/bin/env python3

import json
import os
from typing import List, Optional, Tuple


class BeliefStateEncoder:
    """
    Belief State Encoder (BSE) for Level 3 fusion.

    - Builds a context feature vector x from camera + wifi measurements.
    - Computes fused risk r_L3 = sigmoid(w^T x).
    - Computes context-adaptive trust weights for camera and wifi.
    - In training_mode, performs an online logistic regression update
      using a self-label derived from camera depth geometry.

    Weights are saved to and loaded from ~/.wifi_cam_bse_weights.json
    so training persists across runs.
    """

    def __init__(self,
                 training_mode: bool = False,
                 weights_path: str = '~/.wifi_cam_bse_weights.json',
                 learning_rate: float = 0.05) -> None:
        self.training_mode = training_mode
        self.learning_rate = learning_rate
        self.weights_path = os.path.expanduser(weights_path)

        # feature dimension: 8  -> [bias, rc, rhoc, rw, rhow, occlusion, sector_delta, wifi_activity]
        self.dim = 8

        # initialize weights (will be overwritten if file exists)
        self.w: List[float] = [
            -1.0,  # bias
            2.0,   # camera risk
            0.5,   # camera reliability
            2.0,   # wifi risk
            0.5,   # wifi reliability
            1.0,   # occlusion indicator (occlusion -> more dangerous)
            -0.5,  # sector_delta (center closer than sides -> more dangerous)
            0.8,   # wifi activity (CSI variation)
        ]

        # context scaling and thresholds
        self.valid_min = 0.6      # minimum valid_ratio to trust auto label
        self.near_thresh = 1.0    # m, near obstacle
        self.far_thresh = 2.0     # m, clearly far
        self.csi_scale = 5.0      # scale for CSI variation -> activity in [0,1]
        self.gamma_cam = -0.5     # when occlusion high -> downweight camera
        self.gamma_wifi = 0.5     # when wifi activity high -> upweight wifi
        self.eps = 0.05

        self.update_count = 0

        # try loading existing weights
        self._load_weights_if_exists()

    # ---------- Utility -------------------------------------------------

    @staticmethod
    def _sigmoid(z: float) -> float:
        if z >= 0:
            ez = pow(2.718281828, -z)
            return 1.0 / (1.0 + ez)
        else:
            ez = pow(2.718281828, z)
            return ez / (1.0 + ez)

    @staticmethod
    def _dot(a: List[float], b: List[float]) -> float:
        return sum(x * y for x, y in zip(a, b))

    def _clamp(self, v: float, vmin: float, vmax: float) -> float:
        return max(vmin, min(vmax, v))

    # ---------- Public API ----------------------------------------------

    def predict(self,
                camera_data: List[float],
                wifi_data: Optional[List[float]] = None) -> Tuple[float, float, float]:
        """
        Main entry point.

        Args:
          camera_data: list of floats from /camera/measurement
          wifi_data:   list of floats from /wifi/measurement or None

        Returns:
          fused_risk (L3), camera_weight_L3, wifi_weight_L3
        """
        x, label, rc, rhoc, rw, rhow, occlusion, wifi_activity = \
            self._build_features_and_label(camera_data, wifi_data)

        # fused risk via logistic model
        z = self._dot(self.w, x)
        fused_risk = self._sigmoid(z)

        # optional online training
        if self.training_mode and label is not None:
            self._update_weights(x, fused_risk, label)

        # context-adaptive trust weights
        w_cam, w_wifi = self._compute_context_weights(
            rc, rhoc, rw, rhow, occlusion, wifi_activity
        )

        return fused_risk, w_cam, w_wifi

    def save_weights(self) -> None:
        """Save current weights to JSON file."""
        try:
            data = {
                'w': self.w,
                'update_count': self.update_count,
            }
            with open(self.weights_path, 'w') as f:
                json.dump(data, f)
        except Exception as e:
            print(f'[BSE] Failed to save weights: {e}')

    # ---------- Internal: feature + label construction ------------------

    def _build_features_and_label(
        self,
        cam: List[float],
        wifi: Optional[List[float]],
    ) -> Tuple[List[float], Optional[float], float, float, float, float, float, float]:
        """
        Build feature vector x and auto label (if confident).
        Also returns core scalars for context weighting.
        """

        # --- Camera basic fields (assumes layout as defined in design) ---
        avg_depth = cam[0] if len(cam) > 0 else 3.0
        min_depth = cam[1] if len(cam) > 1 else 3.0
        valid_ratio = cam[2] if len(cam) > 2 else 0.0
        obs_flag = int(round(cam[3])) if len(cam) > 3 else 0
        risk_inst = cam[4] if len(cam) > 4 else 0.0
        rc = cam[5] if len(cam) > 5 else risk_inst  # camera_risk
        rhoc = cam[6] if len(cam) > 6 else 0.5      # camera_reliability
        min_left = cam[7] if len(cam) > 7 else avg_depth
        min_center = cam[8] if len(cam) > 8 else avg_depth
        min_right = cam[9] if len(cam) > 9 else avg_depth

        # sector imbalance: negative if center closer than sides
        sector_delta = max(min_left, min_right) - min_center

        # occlusion proxy
        occlusion = 1.0 - self._clamp(valid_ratio, 0.0, 1.0)

        # --- Wifi basic fields ------------------------------------------
        if wifi is None or len(wifi) < 2:
            rw = 0.0
            rhow = 0.0
            rssi = -90.0
            csi_var = 0.0
        else:
            rw = wifi[0]
            rhow = wifi[1]
            rssi = wifi[2] if len(wifi) > 2 else -70.0
            csi_var = wifi[3] if len(wifi) > 3 else 0.0

        wifi_activity = self._clamp(csi_var / self.csi_scale, 0.0, 1.0)

        # --- Feature vector x -------------------------------------------
        x = [
            1.0,               # bias
            float(rc),
            float(rhoc),
            float(rw),
            float(rhow),
            float(occlusion),
            float(sector_delta),
            float(wifi_activity),
        ]

        # --- Auto label from depth geometry -----------------------------
        label: Optional[float] = None
        if valid_ratio >= self.valid_min:
            # Clear near obstacle
            if min_depth < self.near_thresh:
                label = 1.0
            # Clear far free space
            elif (min_depth > self.far_thresh) and (obs_flag == 0):
                label = 0.0

        return x, label, rc, rhoc, rw, rhow, occlusion, wifi_activity

    # ---------- Internal: training update -------------------------------

    def _update_weights(self, x: List[float], pred: float, label: float) -> None:
        """
        Single gradient descent step for logistic regression.
        pred = sigmoid(w^T x), label in {0,1}
        """
        error = pred - label
        for i in range(self.dim):
            self.w[i] -= self.learning_rate * error * x[i]
        self.update_count += 1

    # ---------- Internal: context trust weights -------------------------

    def _compute_context_weights(
        self,
        rc: float,
        rhoc: float,
        rw: float,
        rhow: float,
        occlusion: float,
        wifi_activity: float,
    ) -> Tuple[float, float]:
        """
        Compute context-adaptive trust weights for camera and wifi.
        """
        # Camera: if occlusion high, reduce its weight (gamma_cam < 0)
        t_cam = self.eps + rhoc * (1.0 + self.gamma_cam * occlusion)

        # Wifi: if wifi_activity high, increase its weight (gamma_wifi > 0)
        t_wifi = self.eps + rhow * (1.0 + self.gamma_wifi * wifi_activity)

        denom = t_cam + t_wifi
        if denom <= 0.0:
            return 0.5, 0.5

        w_cam = t_cam / denom
        w_wifi = t_wifi / denom
        return w_cam, w_wifi

    # ---------- Internal: persistence -----------------------------------

    def _load_weights_if_exists(self) -> None:
        if not os.path.exists(self.weights_path):
            return
        try:
            with open(self.weights_path, 'r') as f:
                data = json.load(f)
            w_loaded = data.get('w', None)
            if isinstance(w_loaded, list) and len(w_loaded) == self.dim:
                self.w = [float(v) for v in w_loaded]
            self.update_count = int(data.get('update_count', 0))
            print(f'[BSE] Loaded weights from {self.weights_path} '
                  f'(updates={self.update_count}).')
        except Exception as e:
            print(f'[BSE] Failed to load weights: {e}')

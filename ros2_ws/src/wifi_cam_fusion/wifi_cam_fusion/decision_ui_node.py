#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float32MultiArray
from typing import Optional, Dict, List


class DecisionUiNode(Node):
    """
    UI node that shows a stable multi-level view at the fusion rate (10 Hz).

    Subscribes to:
      /camera/measurement
      /wifi/measurement
      /fusion/level0_cam/state
      /fusion/level0_wifi/state
      /fusion/level1/state
      /fusion/level2/state
      /fusion/level3/state

    On each fusion message, prints:
      - common camera summary + raw
      - common wifi raw
      - one block per level (L0_cam, L0_wifi, L1, L2, L3) with:
          fused_risk, STOP/GO, weights, and a short reason.
    """

    def __init__(self) -> None:
        super().__init__('decision_ui_node')

        self.camera_topic = '/camera/measurement'
        self.wifi_topic = '/wifi/measurement'

        self.level_topics: Dict[str, str] = {
            'L0_cam':  '/fusion/level0_cam/state',
            'L0_wifi': '/fusion/level0_wifi/state',
            'L1':      '/fusion/level1/state',
            'L2':      '/fusion/level2/state',
            'L3':      '/fusion/level3/state',
        }

        self.last_camera_msg: Optional[Float32MultiArray] = None
        self.last_wifi_msg: Optional[Float32MultiArray] = None
        self.last_level_msgs: Dict[str, Optional[Float32MultiArray]] = {
            key: None for key in self.level_topics.keys()
        }

        self.prev_unsafe_vector: Optional[List[bool]] = None

        # subscriptions
        self.camera_sub = self.create_subscription(
            Float32MultiArray,
            self.camera_topic,
            self.camera_callback,
            10
        )
        self.wifi_sub = self.create_subscription(
            Float32MultiArray,
            self.wifi_topic,
            self.wifi_callback,
            10
        )

        self.level_subs: Dict[str, rclpy.subscription.Subscription] = {}
        for key, topic in self.level_topics.items():
            self.level_subs[key] = self.create_subscription(
                Float32MultiArray,
                topic,
                lambda msg, k=key: self.level_callback(msg, k),
                10
            )

        self.get_logger().info(
            'DecisionUiNode initialized.\n'
            f'  camera_topic={self.camera_topic}\n'
            f'  wifi_topic={self.wifi_topic}\n'
            f'  level_topics={self.level_topics}'
        )

    # ---------- Callbacks -----------------------------------------------

    def camera_callback(self, msg: Float32MultiArray) -> None:
        self.last_camera_msg = msg

    def wifi_callback(self, msg: Float32MultiArray) -> None:
        self.last_wifi_msg = msg

    def level_callback(self, msg: Float32MultiArray, key: str) -> None:
        self.last_level_msgs[key] = msg
        self._print_overview()

    # ---------- Printing logic ------------------------------------------

    def _print_overview(self) -> None:
        # We want all levels to be present before printing a full snapshot
        if any(self.last_level_msgs[k] is None for k in self.level_topics.keys()):
            return

        camera_summary, camera_raw_str = self._format_camera_summary_and_raw()
        wifi_raw_str = self._format_wifi_raw()

        fused_info: Dict[str, Dict] = {}
        unsafe_vec: List[bool] = []

        for key in ['L0_cam', 'L0_wifi', 'L1', 'L2', 'L3']:
            data = list(self.last_level_msgs[key].data)
            if len(data) < 7:
                self.get_logger().warn(
                    f'Fusion vector for {key} has < 7 elements; got {len(data)}.'
                )
                return

            cam_r = float(data[0])
            wifi_r = float(data[1])
            fused_r = float(data[2])
            w_cam = float(data[3])
            w_wifi = float(data[4])
            unsafe = bool(data[5])

            reason = self._build_reason(key, cam_r, wifi_r, fused_r, unsafe)

            fused_info[key] = {
                'cam_r': cam_r,
                'wifi_r': wifi_r,
                'fused_r': fused_r,
                'w_cam': w_cam,
                'w_wifi': w_wifi,
                'unsafe': unsafe,
                'reason': reason,
                'raw_str': self._format_raw_vector(data),
            }
            unsafe_vec.append(unsafe)

        # terminal beep only when STOP/GO pattern changes
        if self.prev_unsafe_vector is None or unsafe_vec != self.prev_unsafe_vector:
            print('\a', end='', flush=True)
        self.prev_unsafe_vector = unsafe_vec

        # ----- Pretty print snapshot ------------------------------------
        self.get_logger().info('\n' + '=' * 80)
        self.get_logger().info(' Multi-level fusion snapshot (L0_cam, L0_wifi, L1, L2, L3)')
        self.get_logger().info('=' * 80)

        self.get_logger().info(f' CAMERA: {camera_summary}')
        self.get_logger().info(f' camera_raw = {camera_raw_str}')
        self.get_logger().info(f' wifi_raw   = {wifi_raw_str}')
        self.get_logger().info('-' * 80)

        for key in ['L0_cam', 'L0_wifi', 'L1', 'L2', 'L3']:
            info = fused_info[key]
            tag = key
            status = 'STOP' if info['unsafe'] else 'GO  '
            self.get_logger().info(
                f' {tag} [{status}] fused={info["fused_r"]:.3f}  '
                f'w_cam={info["w_cam"]:.2f}  w_wifi={info["w_wifi"]:.2f}  '
                f'(cam={info["cam_r"]:.3f}, wifi={info["wifi_r"]:.3f})'
            )
            self.get_logger().info(f'    reason: {info["reason"]}')

        self.get_logger().info('-' * 80 + '\n')

    # ---------- Helpers: summaries --------------------------------------

    def _format_camera_summary_and_raw(self) -> (str, str):
        if self.last_camera_msg is None:
            return 'no camera data yet', 'None'

        d = list(self.last_camera_msg.data)
        if len(d) < 10:
            return 'camera vector incomplete', self._format_raw_vector(d)

        avg_depth = d[0]
        min_depth = d[1]
        valid_ratio = d[2]
        obs_flag = int(round(d[3]))
        risk_inst = d[4]
        risk_smooth = d[5]
        cam_rel = d[6]
        min_left = d[7]
        min_center = d[8]
        min_right = d[9]

        summary = (
            f'avg_depth={avg_depth:.2f}, '
            f'min_depth={min_depth:.2f}, '
            f'valid_ratio={valid_ratio:.2f}, '
            f'obs_flag={obs_flag}, '
            f'risk_inst={risk_inst:.2f}, '
            f'risk_smooth={risk_smooth:.2f}, '
            f'cam_rel={cam_rel:.2f}, '
            f'sectors(min)=[L={min_left:.2f}, C={min_center:.2f}, R={min_right:.2f}]'
        )
        return summary, self._format_raw_vector(d)

    def _format_wifi_raw(self) -> str:
        if self.last_wifi_msg is None:
            return 'None'
        d = list(self.last_wifi_msg.data)
        return self._format_raw_vector(d)

    def _format_raw_vector(self, vec: List[float]) -> str:
        return '[' + ', '.join(f'{v:.3f}' for v in vec) + ']'

    # ---------- Helpers: reasons ----------------------------------------

    def _build_reason(
        self,
        key: str,
        cam_r: float,
        wifi_r: float,
        fused_r: float,
        unsafe: bool,
    ) -> str:
        if not unsafe:
            return (
                f'SAFE: risks below thresholds '
                f'(cam={cam_r:.2f}, wifi={wifi_r:.2f}, fused={fused_r:.2f}).'
            )

        if key == 'L0_cam':
            return f'Camera-only: camera_risk={cam_r:.2f} > tau_cam.'
        if key == 'L0_wifi':
            return f'WiFi-only: wifi_risk={wifi_r:.2f} > tau_wifi.'
        if key == 'L1':
            if cam_r > wifi_r:
                return 'Static OR: camera flag triggered STOP.'
            elif wifi_r > cam_r:
                return 'Static OR: WiFi flag triggered STOP.'
            else:
                return 'Static OR: both camera and WiFi flags high.'
        if key == 'L2':
            return f'Probabilistic: fused_risk={fused_r:.2f} > tau_fused.'
        if key == 'L3':
            return f'BSE: fused_risk={fused_r:.2f} > tau_fused (context-adaptive).'

        return 'Unknown level.'

def main(args=None) -> None:
    rclpy.init(args=args)
    node = DecisionUiNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down DecisionUiNode (Ctrl+C).')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float32MultiArray
from typing import Optional, Dict

from .belief_state_encoder import BeliefStateEncoder


class FusionNode(Node):
    """
    Fusion node that computes five levels at 10 Hz:

      L0_cam: camera-only baseline
      L0_wifi: wifi-only baseline
      L1: static threshold OR fusion
      L2: probabilistic fusion with alpha + reliabilities
      L3: BSE (logistic with context + adaptive trust weights)

    Each level publishes Float32MultiArray:

      data[0] = camera_risk
      data[1] = wifi_risk
      data[2] = fused_risk (for that level)
      data[3] = camera_weight
      data[4] = wifi_weight
      data[5] = unsafe_flag (1.0 or 0.0)
      data[6] = level_id  (0, 0.5, 1, 2, 3)  [we use 0.5 for L0_wifi to distinguish]
    """

    def __init__(self) -> None:
        super().__init__('fusion_node')

        # Parameters
        self.declare_parameter('tau_cam', 0.5)
        self.declare_parameter('tau_wifi', 0.5)
        self.declare_parameter('tau_fused', 0.5)
        self.declare_parameter('alpha', 0.5)
        self.declare_parameter('decision_rate', 10.0)
        self.declare_parameter('training_mode', False)

        self.tau_cam = float(self.get_parameter('tau_cam').value)
        self.tau_wifi = float(self.get_parameter('tau_wifi').value)
        self.tau_fused = float(self.get_parameter('tau_fused').value)
        self.alpha = float(self.get_parameter('alpha').value)
        self.decision_rate = float(self.get_parameter('decision_rate').value)
        self.training_mode = bool(self.get_parameter('training_mode').value)

        self.eps = 0.05

        self.camera_topic = '/camera/measurement'
        self.wifi_topic = '/wifi/measurement'

        # Topics for each level
        self.level_topics: Dict[str, str] = {
            'L0_cam':  '/fusion/level0_cam/state',
            'L0_wifi': '/fusion/level0_wifi/state',
            'L1':      '/fusion/level1/state',
            'L2':      '/fusion/level2/state',
            'L3':      '/fusion/level3/state',
        }

        # last sensor messages
        self.last_camera_msg: Optional[Float32MultiArray] = None
        self.last_wifi_msg: Optional[Float32MultiArray] = None

        # Subscribers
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

        # Publishers
        self.level_pubs: Dict[str, rclpy.publisher.Publisher] = {
            key: self.create_publisher(Float32MultiArray, topic, 10)
            for key, topic in self.level_topics.items()
        }

        # BSE
        self.bse = BeliefStateEncoder(training_mode=self.training_mode)

        # Timer for 10 Hz decision updates
        period = 1.0 / max(self.decision_rate, 1.0)
        self.timer = self.create_timer(period, self.timer_callback)

        self.get_logger().info(
            'FusionNode initialized.\n'
            f'  tau_cam={self.tau_cam}, tau_wifi={self.tau_wifi}, '
            f'tau_fused={self.tau_fused}, alpha={self.alpha}, '
            f'decision_rate={self.decision_rate} Hz, '
            f'training_mode={self.training_mode}\n'
            f'  camera_topic={self.camera_topic}\n'
            f'  wifi_topic={self.wifi_topic}\n'
            f'  level_topics={self.level_topics}'
        )

    # ---------- Callbacks -----------------------------------------------

    def camera_callback(self, msg: Float32MultiArray) -> None:
        self.last_camera_msg = msg

    def wifi_callback(self, msg: Float32MultiArray) -> None:
        self.last_wifi_msg = msg

    # ---------- Timer: main fusion logic --------------------------------

    def timer_callback(self) -> None:
        # Need at least camera data to do anything meaningful
        if self.last_camera_msg is None:
            return

        cam_data = list(self.last_camera_msg.data)
        wifi_data = list(self.last_wifi_msg.data) if self.last_wifi_msg is not None else None

        # basic camera fields
        camera_risk = cam_data[5] if len(cam_data) > 5 else 0.0
        camera_reliability = cam_data[6] if len(cam_data) > 6 else 0.0

        # basic wifi fields
        if wifi_data is None or len(wifi_data) < 2:
            wifi_risk = 0.0
            wifi_reliability = 0.0
        else:
            wifi_risk = wifi_data[0]
            wifi_reliability = wifi_data[1]

        # ---------- L0_cam: camera-only baseline -------------------------
        fused0_cam = float(camera_risk)
        unsafe0_cam = fused0_cam > self.tau_cam
        self._publish_level(
            'L0_cam',
            camera_risk=camera_risk,
            wifi_risk=wifi_risk,
            fused_risk=fused0_cam,
            camera_weight=1.0,
            wifi_weight=0.0,
            unsafe_flag=unsafe0_cam,
            level_id=0.0,
        )

        # ---------- L0_wifi: wifi-only baseline --------------------------
        fused0_wifi = float(wifi_risk)
        unsafe0_wifi = fused0_wifi > self.tau_wifi
        self._publish_level(
            'L0_wifi',
            camera_risk=camera_risk,
            wifi_risk=wifi_risk,
            fused_risk=fused0_wifi,
            camera_weight=0.0,
            wifi_weight=1.0,
            unsafe_flag=unsafe0_wifi,
            level_id=0.5,   # marker for wifi-baseline
        )

        # ---------- L1: static OR thresholds -----------------------------
        cam_flag = camera_risk > self.tau_cam
        wifi_flag = wifi_risk > self.tau_wifi
        unsafe1 = cam_flag or wifi_flag
        fused1 = 1.0 if unsafe1 else 0.0
        self._publish_level(
            'L1',
            camera_risk=camera_risk,
            wifi_risk=wifi_risk,
            fused_risk=fused1,
            camera_weight=0.5,
            wifi_weight=0.5,
            unsafe_flag=unsafe1,
            level_id=1.0,
        )

        # ---------- L2: probabilistic fusion with alpha ------------------
        w_cam_raw = self.alpha * (camera_reliability + self.eps)
        w_wifi_raw = (1.0 - self.alpha) * (wifi_reliability + self.eps)
        denom = w_cam_raw + w_wifi_raw
        if denom <= 0.0:
            w_cam_l2 = 0.5
            w_wifi_l2 = 0.5
        else:
            w_cam_l2 = w_cam_raw / denom
            w_wifi_l2 = w_wifi_raw / denom

        fused2 = w_cam_l2 * camera_risk + w_wifi_l2 * wifi_risk
        unsafe2 = fused2 > self.tau_fused
        self._publish_level(
            'L2',
            camera_risk=camera_risk,
            wifi_risk=wifi_risk,
            fused_risk=fused2,
            camera_weight=w_cam_l2,
            wifi_weight=w_wifi_l2,
            unsafe_flag=unsafe2,
            level_id=2.0,
        )

        # ---------- L3: BSE (context + training) -------------------------
        fused3, w_cam_l3, w_wifi_l3 = self.bse.predict(cam_data, wifi_data)
        unsafe3 = fused3 > self.tau_fused
        self._publish_level(
            'L3',
            camera_risk=camera_risk,
            wifi_risk=wifi_risk,
            fused_risk=fused3,
            camera_weight=w_cam_l3,
            wifi_weight=w_wifi_l3,
            unsafe_flag=unsafe3,
            level_id=3.0,
        )

    # ---------- Helper: publish one level -------------------------------

    def _publish_level(
        self,
        key: str,
        camera_risk: float,
        wifi_risk: float,
        fused_risk: float,
        camera_weight: float,
        wifi_weight: float,
        unsafe_flag: bool,
        level_id: float,
    ) -> None:
        msg = Float32MultiArray()
        msg.data = [
            float(camera_risk),
            float(wifi_risk),
            float(fused_risk),
            float(camera_weight),
            float(wifi_weight),
            float(1.0 if unsafe_flag else 0.0),
            float(level_id),
        ]
        self.level_pubs[key].publish(msg)

    # ---------- Shutdown -----------------------------------------------

    def destroy_node(self):
        # save BSE weights on shutdown
        try:
            self.bse.save_weights()
        except Exception as e:
            self.get_logger().warn(f'Failed to save BSE weights: {e}')
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down FusionNode (Ctrl+C).')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

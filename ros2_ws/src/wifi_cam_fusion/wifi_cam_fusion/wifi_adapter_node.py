#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float32MultiArray
from wifi_processing.msg import WiFiFeatures


class WifiAdapterNode(Node):
    """
    Adapter node to bridge WiFiFeatures → Float32MultiArray for fusion.

    Subscribes:
      /wifi/features  (wifi_processing/msg/WiFiFeatures)

    Publishes:
      /wifi/measurement  (std_msgs/msg/Float32MultiArray)

    Mapping:
      data[0] = wifi_obstacle_score
      data[1] = wifi_reliability
      data[2] = rssi_mean_dbm
      data[3] = csi_variation_metric
    """

    def __init__(self) -> None:
        super().__init__('wifi_adapter_node')

        self.sub = self.create_subscription(
            WiFiFeatures,
            '/wifi/features',
            self.features_callback,
            10
        )

        self.pub = self.create_publisher(
            Float32MultiArray,
            '/wifi/measurement',
            10
        )

        self.get_logger().info(
            'WifiAdapterNode initialized. '
            'Subscribing to /wifi/features and publishing /wifi/measurement.'
        )

    def features_callback(self, msg: WiFiFeatures) -> None:
        out = Float32MultiArray()
        out.data = [
            float(msg.wifi_obstacle_score),
            float(msg.wifi_reliability),
            float(msg.rssi_mean_dbm),
            float(msg.csi_variation_metric),
        ]
        self.pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WifiAdapterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('WifiAdapterNode shutting down (Ctrl+C).')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

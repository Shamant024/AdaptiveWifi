#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray

from cv_bridge import CvBridge
import numpy as np


class CameraFeatureNode(Node):
    # node that subscribes to RealSense depth images, computes depth-based features,
    # and publishes a compact Float32MultiArray for sensor fusion

    def __init__(self) -> None:
        super().__init__('camera_feature_node')

        self.bridge = CvBridge()

        self.depth_topic = '/camera/camera/depth/image_rect_raw'
        self.output_topic = '/camera/measurement'

        self.depth_sub = self.create_subscription(
            Image,
            self.depth_topic,
            self.depth_callback,
            10
        )

        self.measurement_pub = self.create_publisher(
            Float32MultiArray,
            self.output_topic,
            10
        )

        self.obstacle_threshold_m = 2.0
        self.max_valid_depth_m = 10.0

        # smoothing coefficients for risk and reliability signals
        self.alpha_risk = 0.3
        self.alpha_reliability = 0.3

        # state variables for temporal smoothing
        self.risk_roi_smoothed = 0.0
        self.risk_left_smoothed = 0.0
        self.risk_center_smoothed = 0.0
        self.risk_right_smoothed = 0.0
        self.camera_reliability_smoothed = 0.0

        self.get_logger().info(
            f'CameraFeatureNode initialized. Subscribing to {self.depth_topic}, '
            f'publishing measurements on {self.output_topic}.'
        )

    def depth_callback(self, msg: Image) -> None:
        try:
            depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception as e:
            self.get_logger().error(f'Failed to convert depth image: {e}')
            return

        depth_array = np.array(depth_image)

        if depth_array.dtype == np.uint16:
            depth_m = depth_array.astype(np.float32) / 1000.0
        elif depth_array.dtype == np.float32 or depth_array.dtype == np.float64:
            depth_m = depth_array.astype(np.float32)
        else:
            self.get_logger().warn(
                f'Unsupported depth dtype: {depth_array.dtype}. Skipping frame.'
            )
            return

        height, width = depth_m.shape

        # defining the central region-of-interest
        y_start = height // 4
        y_end = 3 * height // 4
        x_start = width // 4
        x_end = 3 * width // 4

        roi = depth_m[y_start:y_end, x_start:x_end]

        valid_mask_roi = (roi > 0.0) & (roi < self.max_valid_depth_m)
        total_pixels_roi = roi.size
        valid_pixels_roi = np.count_nonzero(valid_mask_roi)

        if valid_pixels_roi == 0 or total_pixels_roi == 0:
            avg_depth_m = 0.0
            min_depth_m = 0.0
            valid_ratio = 0.0
            obstacle_flag = 0.0
            risk_inst_roi = 0.0
        else:
            valid_depths_roi = roi[valid_mask_roi]
            avg_depth_m = float(np.mean(valid_depths_roi))
            min_depth_m = float(np.min(valid_depths_roi))
            valid_ratio = float(valid_pixels_roi) / float(total_pixels_roi)

            # computing normalized distance component for risk in [0, 1]
            d_norm = (self.obstacle_threshold_m - min_depth_m) / self.obstacle_threshold_m
            d_norm = np.clip(d_norm, 0.0, 1.0)

            # instantaneous risk combines normalized distance and valid ratio
            risk_inst_roi = float(valid_ratio * d_norm)

            obstacle_flag = 1.0 if min_depth_m < self.obstacle_threshold_m else 0.0

        # temporal smoothing for ROI risk
        self.risk_roi_smoothed = (
            self.alpha_risk * risk_inst_roi
            + (1.0 - self.alpha_risk) * self.risk_roi_smoothed
        )

        # temporal smoothing for camera reliability
        self.camera_reliability_smoothed = (
            self.alpha_reliability * valid_ratio
            + (1.0 - self.alpha_reliability) * self.camera_reliability_smoothed
        )

        # splitting ROI into left, center, and right sectors
        roi_height, roi_width = roi.shape
        third_width = roi_width // 3

        left_roi = roi[:, 0:third_width]
        center_roi = roi[:, third_width:2 * third_width]
        right_roi = roi[:, 2 * third_width:]

        min_left, risk_left_inst = self._sector_min_and_risk(left_roi)
        min_center, risk_center_inst = self._sector_min_and_risk(center_roi)
        min_right, risk_right_inst = self._sector_min_and_risk(right_roi)

        # temporal smoothing for sector risks
        self.risk_left_smoothed = (
            self.alpha_risk * risk_left_inst
            + (1.0 - self.alpha_risk) * self.risk_left_smoothed
        )
        self.risk_center_smoothed = (
            self.alpha_risk * risk_center_inst
            + (1.0 - self.alpha_risk) * self.risk_center_smoothed
        )
        self.risk_right_smoothed = (
            self.alpha_risk * risk_right_inst
            + (1.0 - self.alpha_risk) * self.risk_right_smoothed
        )

        measurement_msg = Float32MultiArray()
        measurement_msg.data = [
            avg_depth_m,
            min_depth_m,
            valid_ratio,
            obstacle_flag,
            risk_inst_roi,
            self.risk_roi_smoothed,
            self.camera_reliability_smoothed,
            min_left,
            min_center,
            min_right,
            self.risk_left_smoothed,
            self.risk_center_smoothed,
            self.risk_right_smoothed,
        ]

        self.measurement_pub.publish(measurement_msg)

    def _sector_min_and_risk(self, sector: np.ndarray) -> tuple:
        # computing minimum depth and instantaneous risk for a single sector

        valid_mask = (sector > 0.0) & (sector < self.max_valid_depth_m)
        total_pixels = sector.size
        valid_pixels = np.count_nonzero(valid_mask)

        if valid_pixels == 0 or total_pixels == 0:
            return 0.0, 0.0

        valid_depths = sector[valid_mask]
        min_depth = float(np.min(valid_depths))
        valid_ratio = float(valid_pixels) / float(total_pixels)

        d_norm = (self.obstacle_threshold_m - min_depth) / self.obstacle_threshold_m
        d_norm = np.clip(d_norm, 0.0, 1.0)

        risk_inst = float(valid_ratio * d_norm)

        return min_depth, risk_inst


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CameraFeatureNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down CameraFeatureNode.')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

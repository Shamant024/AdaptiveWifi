#!/bin/bash

set -e

# Global ROS 2 Jazzy setup
source /opt/ros/jazzy/setup.bash

# Go to ROS 2 workspace inside this repo
cd ~/AdaptiveWifi/ros2_ws

# Build workspace (safe even if already built)
colcon build
source install/setup.bash

echo "============================================"
echo " WiFi + Camera Fusion Experiment Launcher"
echo "============================================"
echo
echo "Launching stack:"
echo "  - RealSense driver"
echo "  - WiFi processing (wifi_processing.launch.py)"
echo "  - Camera feature node (wifi_cam_camera)"
echo "  - WiFi adapter node (features -> measurement)"
echo "  - Fusion node (L0_cam, L0_wifi, L1, L2, L3)"
echo "  - Decision UI node"
echo

sleep 1

# 1) RealSense driver
gnome-terminal -- bash -c "
  source /opt/ros/jazzy/setup.bash;
  cd ~/AdaptiveWifi/ros2_ws;
  source install/setup.bash;
  echo '[RealSense] Launching rs_launch.py...';
  ros2 launch realsense2_camera rs_launch.py;
  exec bash"

# 2) WiFi processing stack (uses /dev/ttyUSB1 as configured)
gnome-terminal -- bash -c "
  source /opt/ros/jazzy/setup.bash;
  cd ~/AdaptiveWifi/ros2_ws;
  source install/setup.bash;
  echo '[WiFi] Launching wifi_processing.launch.py...';
  ros2 launch wifi_processing wifi_processing.launch.py;
  exec bash"

# 3) Camera feature node
gnome-terminal -- bash -c "
  source /opt/ros/jazzy/setup.bash;
  cd ~/AdaptiveWifi/ros2_ws;
  source install/setup.bash;
  echo '[Camera] Running camera_feature_node...';
  ros2 run wifi_cam_camera camera_feature_node;
  exec bash"

# 4) WiFi adapter node (WiFiFeatures -> Float32MultiArray)
gnome-terminal -- bash -c "
  source /opt/ros/jazzy/setup.bash;
  cd ~/AdaptiveWifi/ros2_ws;
  source install/setup.bash;
  echo '[Adapter] Running wifi_adapter_node...';
  ros2 run wifi_cam_fusion wifi_adapter_node;
  exec bash"

# 5) Fusion node
gnome-terminal -- bash -c "
  source /opt/ros/jazzy/setup.bash;
  cd ~/AdaptiveWifi/ros2_ws;
  source install/setup.bash;
  echo '[Fusion] Running fusion_node...';
  ros2 run wifi_cam_fusion fusion_node;
  exec bash"

# 6) Decision UI node
gnome-terminal -- bash -c "
  source /opt/ros/jazzy/setup.bash;
  cd ~/AdaptiveWifi/ros2_ws;
  source install/setup.bash;
  echo '[UI] Running decision_ui_node...';
  ros2 run wifi_cam_fusion decision_ui_node;
  exec bash"


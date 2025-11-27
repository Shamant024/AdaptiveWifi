#!/bin/bash

set -e

echo "============================================"
echo " Configure Fusion Parameters for /fusion_node"
echo "============================================"
echo

# ROS setup
source /opt/ros/jazzy/setup.bash
cd ~/AdaptiveWifi/ros2_ws
source install/setup.bash

# Helper: read with default
read_with_default() {
  local prompt="$1"
  local default="$2"
  local var
  read -p "$prompt [$default]: " var
  if [ -z "$var" ]; then
    var="$default"
  fi
  echo "$var"
}

echo
echo "tau_cam  = camera risk threshold (0–1)."
echo "  • Input: scalar camera_risk in [0,1]."
echo "  • If camera_risk > tau_cam → camera considers scene UNSAFE."
echo "  • Smaller tau_cam  → more sensitive camera (STOP sooner)."
echo "  • Larger tau_cam   → more tolerant camera (requires very high risk to STOP)."
tau_cam=$(read_with_default "Enter tau_cam" "0.5")

echo
echo "tau_wifi = WiFi risk threshold (0–1)."
echo "  • Input: wifi_obstacle_score in [0,1]."
echo "  • If wifi_risk > tau_wifi → WiFi-only (L0_wifi) says UNSAFE."
echo "  • Smaller tau_wifi → more sensitive to NLOS / RF changes."
echo "  • Larger tau_wifi  → ignores mild WiFi anomalies, only strong signals cause STOP."
tau_wifi=$(read_with_default "Enter tau_wifi" "0.5")

echo
echo "tau_fused = fused risk threshold (0–1)."
echo "  • Input: fused_risk from Level 2/3."
echo "  • If fused_risk > tau_fused → L2 & L3 choose STOP."
echo "  • Smaller tau_fused → fusion is conservative (STOP easily)."
echo "  • Larger tau_fused  → fusion is aggressive (GO unless very sure of danger)."
tau_fused=$(read_with_default "Enter tau_fused" "0.5")

echo
echo "alpha = prior weighting between camera and WiFi (0–1)."
echo "  • alpha close to 1.0 → bias towards CAMERA (trust camera more)."
echo "  • alpha close to 0.0 → bias towards WIFI   (trust WiFi more)."
echo "  • alpha = 0.5        → symmetric prior (no strong bias)."
alpha=$(read_with_default "Enter alpha" "0.5")

echo
echo "decision_rate = how often fusion/decisions are updated (Hz)."
echo "  • 10 Hz = decision every 0.1 s (default)."
echo "  • Higher → more responsive but more logs / CPU."
echo "  • Lower  → smoother but slower reaction."
decision_rate=$(read_with_default "Enter decision_rate (Hz)" "10.0")

echo
echo "training_mode flag controls whether BSE is in training or inference mode."
echo "  • false → normal operation (use stored context weights, update slowly)."
echo "  • true  → emphasize updating BSE with new data (for dedicated training runs)."
read -p "Enable training_mode? (y/n) [n]: " train_ans
if [ -z "$train_ans" ]; then
  train_ans="n"
fi
case "$train_ans" in
  y|Y) training_mode="true" ;;
  *)   training_mode="false" ;;
esac

echo
echo "Setting parameters on /fusion_node ..."
ros2 param set /fusion_node tau_cam "$tau_cam"      >/dev/null
ros2 param set /fusion_node tau_wifi "$tau_wifi"    >/dev/null
ros2 param set /fusion_node tau_fused "$tau_fused"  >/dev/null
ros2 param set /fusion_node alpha "$alpha"          >/dev/null
ros2 param set /fusion_node decision_rate "$decision_rate" >/dev/null
ros2 param set /fusion_node training_mode "$training_mode" >/dev/null

echo
echo "Done. Current values on /fusion_node:"
ros2 param get /fusion_node tau_cam
ros2 param get /fusion_node tau_wifi
ros2 param get /fusion_node tau_fused
ros2 param get /fusion_node alpha
ros2 param get /fusion_node decision_rate
ros2 param get /fusion_node training_mode

echo
echo "You can now run / continue your experiment with these settings."

# WiFi CSI features for sensor fusion
# Simplified to match camera_processing interface

std_msgs/Header header

# Obstacle detection score (0-1)
# Higher value = higher confidence of obstacle/motion detected
float32 wifi_obstacle_score

# WiFi reliability/confidence (0-1)
# How much fusion should trust WiFi right now
float32 wifi_reliability

# Mean RSSI in dBm (for analysis/debugging)
float32 rssi_mean_dbm

# CSI variation metric (variance)
# Temporal variance of CSI amplitude
float32 csi_variation_metric
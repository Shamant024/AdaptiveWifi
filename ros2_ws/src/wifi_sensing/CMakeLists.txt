cmake_minimum_required(VERSION 3.8)
project(wifi_sensing)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Generate messages
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RawCSI.msg"
  "msg/WiFiFeatures.msg"
  DEPENDENCIES std_msgs
)

# Install Python scripts directly
install(PROGRAMS
  wifi_sensing/wifi_driver_node.py
  wifi_sensing/wifi_features_node.py
  wifi_sensing/csi_processor.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()

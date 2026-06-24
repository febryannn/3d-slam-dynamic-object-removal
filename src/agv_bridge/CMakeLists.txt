cmake_minimum_required(VERSION 3.8)
project(agv_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(agv_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

include_directories(include)

# ── udp_node ──────────────────────────────────────────────────────────────────
add_executable(udp_node src/udp_node.cpp)
ament_target_dependencies(udp_node
  rclcpp
  agv_msgs
)

# ── imu_bridge_node ────────────────────────────────────────────────────────────
add_executable(imu_bridge_node src/imu_bridge_node.cpp)
ament_target_dependencies(imu_bridge_node
  rclcpp
  agv_msgs
  sensor_msgs
)

# ── wheel_odom_node ───────────────────────────────────────────────────────────
add_executable(wheel_odom_node src/wheel_odom_node.cpp)
ament_target_dependencies(wheel_odom_node
  rclcpp
  agv_msgs
  nav_msgs
  geometry_msgs
  tf2_ros
)

install(TARGETS
  udp_node
  imu_bridge_node
  wheel_odom_node
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/yolo_ws_bridge_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

ament_package()

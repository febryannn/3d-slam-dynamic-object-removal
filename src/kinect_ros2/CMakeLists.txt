cmake_minimum_required(VERSION 3.8)
project(kinect_ros2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

include_directories(include)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(diagnostic_msgs REQUIRED)
# find_package(Threads REQUIRED)

find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBFREENECT REQUIRED libfreenect)
find_package(OpenCV REQUIRED)

find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(camera_info_manager REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters)
find_package(pcl_conversions REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)

add_library(kinect_ros2_component SHARED src/kinect_ros2_component.cpp)
target_compile_definitions(kinect_ros2_component
  PRIVATE "COMPOSITION_BUILDING_DLL")
ament_target_dependencies(kinect_ros2_component
  rclcpp
  sensor_msgs
  std_msgs
  cv_bridge
  camera_info_manager
  rclcpp_components
  ament_index_cpp
  image_transport
  OpenCV
  pcl_conversions)
target_include_directories(kinect_ros2_component PUBLIC
  ${PCL_INCLUDE_DIRS}
  ${LIBFREENECT_INCLUDE_DIRS})
target_link_libraries(kinect_ros2_component
  ${LIBFREENECT_LIBRARIES}
  ${PCL_LIBRARIES})
rclcpp_components_register_nodes(kinect_ros2_component "kinect_ros2::KinectRosComponent")

add_executable(kinect_ros2_node
  src/kinect_ros2_node.cpp)
target_link_libraries(kinect_ros2_node
  kinect_ros2_component)
ament_target_dependencies(kinect_ros2_node
  "rclcpp")

install(TARGETS
  kinect_ros2_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(TARGETS
  kinect_ros2_node
  DESTINATION lib/${PROJECT_NAME})

# ── cloud_merger_node ─────────────────────────────────────────────────────────
add_executable(cloud_merger_node src/cloud_merger_node.cpp)
ament_target_dependencies(cloud_merger_node
  rclcpp
  sensor_msgs
  geometry_msgs
  tf2_ros
  tf2_sensor_msgs
  pcl_conversions
)
target_include_directories(cloud_merger_node PUBLIC ${PCL_INCLUDE_DIRS})
target_link_libraries(cloud_merger_node ${PCL_LIBRARIES})

# ── depth_to_cloud_node ───────────────────────────────────────────────────────
add_executable(depth_to_cloud_node src/depth_to_cloud_node.cpp)
ament_target_dependencies(depth_to_cloud_node
  rclcpp
  sensor_msgs
  cv_bridge
  pcl_conversions
)
target_include_directories(depth_to_cloud_node PUBLIC ${PCL_INCLUDE_DIRS})
target_link_libraries(depth_to_cloud_node ${PCL_LIBRARIES})

add_executable(system_metrics_node src/system_metrics_node.cpp)
ament_target_dependencies(system_metrics_node
  rclcpp
  diagnostic_msgs)

install(TARGETS
  cloud_merger_node
  depth_to_cloud_node
  system_metrics_node
  DESTINATION lib/${PROJECT_NAME})

install(
  DIRECTORY cfg launch rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

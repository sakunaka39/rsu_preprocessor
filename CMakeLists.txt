cmake_minimum_required(VERSION 3.8)
project(rsu_preprocessor)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(vision_msgs REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(builtin_interfaces REQUIRED)
  find_package(autoware_auto_perception_msgs REQUIRED)
  find_package(tf2_ros REQUIRED)
  find_package(tf2_geometry_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(pcl_conversions REQUIRED)
  find_package(visualization_msgs REQUIRED)

  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

add_executable(v2x_sender src/v2x_sender.cpp)
add_executable(rsu_localization src/rsu_localization.cpp)
add_executable(rsu_pose_publisher src/rsu_pose_publisher.cpp)
add_executable(sensor_tf_broadcaster src/sensor_tf_broadcaster.cpp)
add_executable(rsu_pose_marker src/rsu_pose_marker.cpp)

ament_target_dependencies(v2x_sender
  rclcpp
  vision_msgs
  geometry_msgs
  std_msgs
  builtin_interfaces
  autoware_auto_perception_msgs
  tf2_ros
  tf2_geometry_msgs
)

ament_target_dependencies(rsu_localization
  rclcpp
  geometry_msgs
  std_msgs
  sensor_msgs
  pcl_conversions
  visualization_msgs
)

ament_target_dependencies(rsu_pose_publisher
  rclcpp
  geometry_msgs
  visualization_msgs
  tf2_ros
  tf2_geometry_msgs
)

ament_target_dependencies(sensor_tf_broadcaster
  rclcpp
  geometry_msgs
  tf2_ros
  tf2_geometry_msgs
)

ament_target_dependencies(rsu_pose_marker
  rclcpp
  geometry_msgs
  visualization_msgs
)

install(
  TARGETS v2x_sender
  DESTINATION lib/${PROJECT_NAME}
)

install(
  TARGETS rsu_localization
  DESTINATION lib/${PROJECT_NAME}
)

install(
  TARGETS rsu_pose_publisher
  DESTINATION lib/${PROJECT_NAME}
)

install(
  TARGETS sensor_tf_broadcaster
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  rsu_pose_marker
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

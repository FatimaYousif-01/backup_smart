cmake_minimum_required(VERSION 3.8)
project(geo_to_local_path)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(robot_localization REQUIRED)
find_package(GeographicLib REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(geo_to_local_path_node src/geo_to_local_path_node.cpp)
ament_target_dependencies(geo_to_local_path_node
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  robot_localization
  GeographicLib
)

add_executable(px4_to_navsat_transform_msg_converter
  src/px4_to_navsat_transform_msg_converter.cpp
)
ament_target_dependencies(px4_to_navsat_transform_msg_converter
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  nav_msgs
  px4_msgs
  tf2
  tf2_ros
  Eigen3
)

add_executable(datum_publisher src/datum_publisher.cpp)
ament_target_dependencies(datum_publisher
  rclcpp
  sensor_msgs
  robot_localization
)

# Install
install(TARGETS geo_to_local_path_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)
install(TARGETS
  px4_to_navsat_transform_msg_converter
  DESTINATION lib/${PROJECT_NAME}
)
install(TARGETS
  datum_publisher
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

cmake_minimum_required(VERSION 3.8)
project(waypoint_publisher)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(grasp_path_planner REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(kml_ros2_parsing REQUIRED)
find_package(rviz_common REQUIRED)
find_package(pluginlib REQUIRED)

add_executable(waypoint_publisher_node
  src/waypoint_publisher_node.cpp
)

ament_target_dependencies(waypoint_publisher_node
  rclcpp
  grasp_path_planner
  visualization_msgs
  kml_ros2_parsing
)

install(TARGETS
  waypoint_publisher_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

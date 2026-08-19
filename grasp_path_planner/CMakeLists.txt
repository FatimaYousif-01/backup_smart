cmake_minimum_required(VERSION 3.8)
project(grasp_path_planner)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)

# --- Messages ---
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Waypoint.msg"
  "msg/WaypointArray.msg"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)

# --- Planner node (if you have one) ---
add_executable(grasp_path_planner_node
  src/grasp_path_planner_node.cpp
)

ament_target_dependencies(grasp_path_planner_node
  rclcpp
  geometry_msgs
  nav_msgs
  std_srvs
)

# Link generated message interfaces to node
rosidl_target_interfaces(grasp_path_planner_node
  ${PROJECT_NAME} "rosidl_typesupport_cpp"
)

install(TARGETS
  grasp_path_planner_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY 
  config
  launch
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()

# cmake_minimum_required(VERSION 3.8)
# project(tracking_cpp)

# if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
#   add_compile_options(-Wall -Wextra -Wpedantic)
# endif()

# # find dependencies
# find_package(ament_cmake REQUIRED)
# find_package(rclcpp REQUIRED)
# find_package(rclpy REQUIRED)
# find_package(vision_msgs REQUIRED)
# find_package(yolo_msgs REQUIRED)
# find_package(px4_ros2_cpp REQUIRED)
# find_package(px4_msgs REQUIRED)
# find_package(Eigen3 REQUIRED)


# # exec 4 
# add_executable(counter src/counter.cpp)
# ament_target_dependencies(
#   counter
#   rclcpp
#   vision_msgs
#   yolo_msgs
#   px4_ros2_cpp
#   px4_msgs
# )
# target_include_directories(counter PRIVATE ${EIGEN3_INCLUDE_DIRS})
# install(TARGETS counter DESTINATION lib/${PROJECT_NAME})


# add_executable(counter2 src/counter2.cpp)
# ament_target_dependencies(
#   counter2
#   rclcpp
#   vision_msgs
#   yolo_msgs
#   px4_ros2_cpp
#   px4_msgs
# )
# target_include_directories(counter2 PRIVATE ${EIGEN3_INCLUDE_DIRS})
# install(TARGETS counter2 DESTINATION lib/${PROJECT_NAME})



# add_executable(real2 src/real2.cpp)
# ament_target_dependencies(
#   real2
#   rclcpp
#   vision_msgs
#   yolo_msgs
#   px4_ros2_cpp
#   px4_msgs
# )
# target_include_directories(real2 PRIVATE ${EIGEN3_INCLUDE_DIRS})
# install(TARGETS real2 DESTINATION lib/${PROJECT_NAME})


# add_executable(goto src/goto.cpp)
# ament_target_dependencies(
#   goto
#   rclcpp
#   px4_ros2_cpp
#   px4_msgs
# )
# target_include_directories(goto PRIVATE ${EIGEN3_INCLUDE_DIRS})
# install(TARGETS goto DESTINATION lib/${PROJECT_NAME})



# add_executable(real2_backup src/real2_backup.cpp)
# ament_target_dependencies(
#   real2_backup
#   rclcpp
#   vision_msgs
#   yolo_msgs
#   px4_ros2_cpp
#   px4_msgs
# )
# target_include_directories(real2_backup PRIVATE ${EIGEN3_INCLUDE_DIRS})
# install(TARGETS real2_backup DESTINATION lib/${PROJECT_NAME})



# # exec 5
# # add_executable(mot src/mot.cpp)
# # ament_target_dependencies(
# #   mot
# #   rclcpp
# #   vision_msgs
# #   yolo_msgs
# #   px4_ros2_cpp
# #   px4_msgs
# # )
# # target_include_directories(mot PRIVATE ${EIGEN3_INCLUDE_DIRS})
# # install(TARGETS mot DESTINATION lib/${PROJECT_NAME})


# # exec 6
# add_executable(search_only src/search_only.cpp)
# ament_target_dependencies(
#   search_only
#   rclcpp
#   vision_msgs
#   yolo_msgs
#   px4_ros2_cpp
#   px4_msgs
# )
# target_include_directories(search_only PRIVATE ${EIGEN3_INCLUDE_DIRS})
# install(TARGETS search_only DESTINATION lib/${PROJECT_NAME})


# add_executable(real1 src/real1.cpp)
# ament_target_dependencies(
#   real1
#   rclcpp
#   vision_msgs
#   yolo_msgs
#   px4_ros2_cpp
#   px4_msgs
# )
# target_include_directories(real1 PRIVATE ${EIGEN3_INCLUDE_DIRS})
# install(TARGETS real1 DESTINATION lib/${PROJECT_NAME})


# add_executable(example_code src/example_code.cpp)
# ament_target_dependencies(
#   example_code
#   rclcpp
#   vision_msgs
#   yolo_msgs
#   px4_ros2_cpp
#   px4_msgs
# )
# target_include_directories(example_code PRIVATE ${EIGEN3_INCLUDE_DIRS})
# install(TARGETS example_code DESTINATION lib/${PROJECT_NAME})




# # add_executable(params_practice src/params_practice.cpp)
# # ament_target_dependencies(
# #   params_practice
# #   rclcpp
# #   vision_msgs
# #   yolo_msgs
# #   px4_ros2_cpp
# #   px4_msgs
# # )
# # target_include_directories(params_practice PRIVATE ${EIGEN3_INCLUDE_DIRS})
# # install(TARGETS params_practice DESTINATION lib/${PROJECT_NAME})


# install(DIRECTORY config
#   DESTINATION share/${PROJECT_NAME}
# )



# # Install Python launch files
# install(DIRECTORY launch
#   DESTINATION share/${PROJECT_NAME}/
# )

# if(BUILD_TESTING)
#   find_package(ament_lint_auto REQUIRED)
#   # the following line skips the linter which checks for copyrights
#   # comment the line when a copyright and license is added to all source files
#   set(ament_cmake_copyright_FOUND TRUE)
#   # the following line skips cpplint (only works in a git repo)
#   # comment the line when this package is in a git repo and when
#   # a copyright and license is added to all source files
#   set(ament_cmake_cpplint_FOUND TRUE)
#   ament_lint_auto_find_test_dependencies()
# endif()

# ament_package()



# ------------------------------------------------------------

cmake_minimum_required(VERSION 3.8)
project(tracking_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(yolo_msgs REQUIRED)
find_package(px4_ros2_cpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(ultralytics_ros REQUIRED)


# Generate interfaces first
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Plots.msg"
  DEPENDENCIES std_msgs
)

# Export dependencies
ament_export_dependencies(rosidl_default_runtime)
ament_export_dependencies(std_msgs)

# ---------------
# Define all executables that DON'T use custom messages first

# add_executable(goto src/goto.cpp)
# ament_target_dependencies(
#   goto
#   rclcpp
#   px4_ros2_cpp
#   px4_msgs
# )
# target_include_directories(goto PRIVATE ${EIGEN3_INCLUDE_DIRS})
# install(TARGETS goto DESTINATION lib/${PROJECT_NAME})

# Now define executables that use custom messages
# We need to use target_link_libraries for these

# add_executable(counter src/counter.cpp)
# ament_target_dependencies(
#   counter
#   rclcpp
#   vision_msgs
#   yolo_msgs
#   px4_ros2_cpp
#   px4_msgs
# )
# target_link_libraries(counter ${PROJECT_NAME}__rosidl_generator_c ${PROJECT_NAME}__rosidl_typesupport_c)
# target_include_directories(counter PRIVATE ${EIGEN3_INCLUDE_DIRS})
# install(TARGETS counter DESTINATION lib/${PROJECT_NAME})

# add_executable(counter2 src/counter2.cpp)
# ament_target_dependencies(
#   counter2
#   rclcpp
#   vision_msgs
#   yolo_msgs
#   px4_ros2_cpp
#   px4_msgs
# )
# target_link_libraries(counter2 ${PROJECT_NAME}__rosidl_generator_c ${PROJECT_NAME}__rosidl_typesupport_c)
# target_include_directories(counter2 PRIVATE ${EIGEN3_INCLUDE_DIRS})
# install(TARGETS counter2 DESTINATION lib/${PROJECT_NAME})

# add_executable(real2 src/real2.cpp)
# ament_target_dependencies(
#   real2
#   rclcpp
#   vision_msgs
#   yolo_msgs
#   px4_ros2_cpp
#   px4_msgs
# )

# rosidl_target_interfaces(real2
#   ${PROJECT_NAME} "rosidl_typesupport_cpp")

# target_include_directories(real2 PRIVATE ${EIGEN3_INCLUDE_DIRS})

# install(TARGETS real2 DESTINATION lib/${PROJECT_NAME})




add_executable(following22222 src/following22222.cpp)
ament_target_dependencies(
  following22222
  rclcpp
  vision_msgs
  yolo_msgs
  px4_ros2_cpp
  px4_msgs
)

rosidl_target_interfaces(following22222
  ${PROJECT_NAME} "rosidl_typesupport_cpp")

target_include_directories(following22222 PRIVATE ${EIGEN3_INCLUDE_DIRS})

install(TARGETS following22222 DESTINATION lib/${PROJECT_NAME})




# add_executable(plotting src/plotting.cgipp)
# ament_target_dependencies(
#   plotting
#   rclcpp
#   vision_msgs
#   yolo_msgs
#   px4_ros2_cpp
#   px4_msgs
# )

# rosidl_target_interfaces(plotting
#   ${PROJECT_NAME} "rosidl_typesupport_cpp")

# target_include_directories(plotting PRIVATE ${EIGEN3_INCLUDE_DIRS})

# install(TARGETS plotting DESTINATION lib/${PROJECT_NAME})





# add_executable(plots2 src/plots2.cpp)
# ament_target_dependencies(
#   plots2
#   rclcpp
#   vision_msgs
#   yolo_msgs
#   px4_ros2_cpp
#   px4_msgs
# )

# rosidl_target_interfaces(plots2
#   ${PROJECT_NAME} "rosidl_typesupport_cpp")

# target_include_directories(plots2 PRIVATE ${EIGEN3_INCLUDE_DIRS})

# install(TARGETS plots2 DESTINATION lib/${PROJECT_NAME})



# target_link_libraries(real2 ${PROJECT_NAME}__rosidl_generator_c ${PROJECT_NAME}__rosidl_typesupport_c)
# target_include_directories(real2 PRIVATE ${EIGEN3_INCLUDE_DIRS})
# install(TARGETS real2 DESTINATION lib/${PROJECT_NAME})

add_executable(real2_backup src/real2_backup.cpp)
ament_target_dependencies(
  real2_backup
  rclcpp
  vision_msgs
  yolo_msgs
  px4_ros2_cpp
  px4_msgs
)
target_link_libraries(real2_backup ${PROJECT_NAME}__rosidl_generator_c ${PROJECT_NAME}__rosidl_typesupport_c)
target_include_directories(real2_backup PRIVATE ${EIGEN3_INCLUDE_DIRS})
install(TARGETS real2_backup DESTINATION lib/${PROJECT_NAME})

add_executable(gimbal src/gimbal.cpp)
ament_target_dependencies(
  gimbal
  rclcpp
  vision_msgs
  yolo_msgs
  px4_ros2_cpp
  px4_msgs
)
target_link_libraries(gimbal ${PROJECT_NAME}__rosidl_generator_c ${PROJECT_NAME}__rosidl_typesupport_c)
target_include_directories(gimbal PRIVATE ${EIGEN3_INCLUDE_DIRS})
install(TARGETS gimbal DESTINATION lib/${PROJECT_NAME})



add_executable(offboard src/offboard.cpp)
ament_target_dependencies(
  offboard
  rclcpp
  # vision_msgs
  # yolo_msgs
  ultralytics_ros
  # px4_ros2_cpp
  px4_msgs
  nav_msgs      
)
target_link_libraries(offboard ${PROJECT_NAME}__rosidl_generator_c ${PROJECT_NAME}__rosidl_typesupport_c)
target_include_directories(offboard PRIVATE ${EIGEN3_INCLUDE_DIRS})
install(TARGETS offboard DESTINATION lib/${PROJECT_NAME})


add_executable(iou src/iou.cpp)
ament_target_dependencies(
  iou
  rclcpp
  vision_msgs
  yolo_msgs
  px4_ros2_cpp
  px4_msgs
)
target_link_libraries(iou ${PROJECT_NAME}__rosidl_generator_c ${PROJECT_NAME}__rosidl_typesupport_c)
target_include_directories(iou PRIVATE ${EIGEN3_INCLUDE_DIRS})
install(TARGETS iou DESTINATION lib/${PROJECT_NAME})


add_executable(iffs src/iffs.cpp)

ament_target_dependencies(iffs
  rclcpp
  sensor_msgs
  px4_msgs
)

install(TARGETS iffs
  DESTINATION lib/${PROJECT_NAME})


# add_executable(search_only src/search_only.cpp)
# ament_target_dependencies(
#   search_only
#   rclcpp
#   vision_msgs
#   yolo_msgs
#   px4_ros2_cpp
#   px4_msgs
# )
# target_link_libraries(search_only ${PROJECT_NAME}__rosidl_generator_c ${PROJECT_NAME}__rosidl_typesupport_c)
# target_include_directories(search_only PRIVATE ${EIGEN3_INCLUDE_DIRS})
# install(TARGETS search_only DESTINATION lib/${PROJECT_NAME})

add_executable(real1 src/real1.cpp)
ament_target_dependencies(
  real1
  rclcpp
  vision_msgs
  yolo_msgs
  px4_ros2_cpp
  px4_msgs
)
target_link_libraries(real1 ${PROJECT_NAME}__rosidl_generator_c ${PROJECT_NAME}__rosidl_typesupport_c)
target_include_directories(real1 PRIVATE ${EIGEN3_INCLUDE_DIRS})
install(TARGETS real1 DESTINATION lib/${PROJECT_NAME})


add_executable(real1_backup src/real1_backup.cpp)
ament_target_dependencies(
  real1_backup
  rclcpp
  vision_msgs
  yolo_msgs
  px4_ros2_cpp
  px4_msgs
)
target_link_libraries(real1_backup ${PROJECT_NAME}__rosidl_generator_c ${PROJECT_NAME}__rosidl_typesupport_c)
target_include_directories(real1_backup PRIVATE ${EIGEN3_INCLUDE_DIRS})
install(TARGETS real1_backup DESTINATION lib/${PROJECT_NAME})


# add_executable(example_code src/example_code.cpp)
# ament_target_dependencies(
#   example_code
#   rclcpp
#   vision_msgs
#   yolo_msgs
#   px4_ros2_cpp
#   px4_msgs
# )
# target_link_libraries(example_code ${PROJECT_NAME}__rosidl_generator_c ${PROJECT_NAME}__rosidl_typesupport_c)
# target_include_directories(example_code PRIVATE ${EIGEN3_INCLUDE_DIRS})
# install(TARGETS example_code DESTINATION lib/${PROJECT_NAME})

# Export include directories
ament_export_include_directories(include)

# Install Python launch files
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

# install(PROGRAMS
#   src/aruco_iffs.py src/gimbal_track.py
#   DESTINATION lib/${PROJECT_NAME}
# )


# install(PROGRAMS
#   src/fire_aruco.py 
#   DESTINATION lib/${PROJECT_NAME}
# )

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
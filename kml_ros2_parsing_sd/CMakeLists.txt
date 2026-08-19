cmake_minimum_required(VERSION 3.8)
project(kml_ros2_parsing)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(LibKML REQUIRED)
find_package(GeographicLib REQUIRED)
find_package(ament_cmake_ros REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(grasp_path_planner REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

# Include
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include/${PROJECT_NAME})

# GeographicLib
set(GEOGRAPHICLIB_TARGET "")
if(TARGET GeographicLib::GeographicLib)
  set(GEOGRAPHICLIB_TARGET GeographicLib::GeographicLib)
elseif(DEFINED GeographicLib_LIBRARIES)
  set(GEOGRAPHICLIB_TARGET ${GeographicLib_LIBRARIES})
endif()

# yaml-cpp
set(YAMLCPP_TARGET "")
if(TARGET yaml-cpp)
  set(YAMLCPP_TARGET yaml-cpp)
elseif(DEFINED YAML_CPP_LIBRARIES)
  set(YAMLCPP_TARGET ${YAML_CPP_LIBRARIES})
else()
  set(YAMLCPP_TARGET yaml-cpp)
endif()

# LibKML
set(LIBKML_LINK_LIBS "")
if(DEFINED LIBKML_LIBRARIES)
  set(LIBKML_LINK_LIBS ${LIBKML_LIBRARIES})
else()
  find_library(KMLBASE_LIB     NAMES kmlbase)
  find_library(KMLDOM_LIB      NAMES kmldom)
  find_library(KMLENGINE_LIB   NAMES kmlengine)

  if(NOT KMLBASE_LIB OR NOT KMLDOM_LIB OR NOT KMLENGINE_LIB)
    message(FATAL_ERROR
      "LibKML found but could not locate kmlbase/kmldom/kmlengine libraries. "
      "Install libkml-dev (or equivalent) or set CMAKE_PREFIX_PATH."
    )
  endif()

  set(LIBKML_LINK_LIBS ${KMLBASE_LIB} ${KMLDOM_LIB} ${KMLENGINE_LIB})
endif()


# Custom msgs 
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/PolygonArray.msg"
  "msg/WaypointArray.msg"
  DEPENDENCIES std_msgs geometry_msgs 
)

# Custon RViz display plugin
set(CMAKE_AUTOMOC ON)
qt5_wrap_cpp(MOC_FILES
  include/kml_ros2_parsing/polygon_array_rviz_display.hpp
)

add_library(polygon_array_display src/polygon_array_rviz_display.cpp ${MOC_FILES})
target_include_directories(polygon_array_display PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
rosidl_target_interfaces(polygon_array_display ${PROJECT_NAME} "rosidl_typesupport_cpp")

ament_target_dependencies(polygon_array_display
  pluginlib
  rviz_common
)

# Install
install(TARGETS polygon_array_display
        EXPORT export_kml_ros2_parsing
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
)
install(DIRECTORY include/
        DESTINATION include
)
install(FILES rviz_common_plugins.xml
        DESTINATION share/${PROJECT_NAME}
)
install(
  DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)
install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)
install(
  DIRECTORY resources/
  DESTINATION share/${PROJECT_NAME}/resources
)

ament_export_include_directories(include)
ament_export_targets(export_kml_ros2_parsing)
pluginlib_export_plugin_description_file(rviz_common rviz_common_plugins.xml)

# Nodes
add_executable(polygon_parser src/polygon_parser.cpp)
ament_target_dependencies(polygon_parser rclcpp geometry_msgs sensor_msgs GeographicLib LibKML grasp_path_planner)
rosidl_target_interfaces(polygon_parser ${PROJECT_NAME} "rosidl_typesupport_cpp")

target_include_directories(polygon_parser PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(polygon_parser PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17

target_link_libraries(polygon_parser
  ${LIBKML_LINK_LIBS}
  ${GEOGRAPHICLIB_TARGET}
  ${YAMLCPP_TARGET}
)
install(TARGETS polygon_parser
  DESTINATION lib/${PROJECT_NAME})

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

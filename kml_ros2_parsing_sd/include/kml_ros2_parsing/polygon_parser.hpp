#include <iostream>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "kml_ros2_parsing/msg/polygon_array.hpp"
#include "kml_ros2_parsing/msg/waypoint_array.hpp"
#include "std_msgs/msg/header.hpp"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "geometry_msgs/msg/polygon.hpp"
#include "geometry_msgs/msg/point32.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"

#include <GeographicLib/Geocentric.hpp>
#include <GeographicLib/LocalCartesian.hpp>
#include <yaml-cpp/yaml.h>

#include "kml/engine.h"
#include "kml/base/version.h"
#include "kml/base/file.h"
#include "kml/dom.h"

#include "grasp_path_planner/msg/waypoint.hpp"
#include "grasp_path_planner/msg/waypoint_array.hpp"

using namespace std::chrono_literals;

struct WaypointConfig
{
  double radius;
  double reward;
};

class KMLPolygonParser : public rclcpp::Node
{
public:
  KMLPolygonParser()
  : Node("kml_polygon_parser")
  {
    // Get params (.kml file)
    declare_and_get_parameters();

    // Start publishers
    aoi_polygon_pub_ =
      this->create_publisher<geometry_msgs::msg::PolygonStamped>("aoi_polygon", 10);
    nogo_polygons_pub_ = this->create_publisher<kml_ros2_parsing::msg::PolygonArray>(
      "nogo_polygons", 10);
    wp_pub_ = this->create_publisher<grasp_path_planner::msg::WaypointArray>("wp_array", 10);
    datum_pub_ = this->create_publisher<sensor_msgs::msg::NavSatFix>("datum", 10);

    // Parse KML file
    parse_kml_file(kml_file_path);

    // Start timer for regular publishing
    timer_ = this->create_wall_timer(1000ms, std::bind(&KMLPolygonParser::publish, this));
  }

private:
  // Publishers
  rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr aoi_polygon_pub_;
  rclcpp::Publisher<kml_ros2_parsing::msg::PolygonArray>::SharedPtr nogo_polygons_pub_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr datum_pub_;
  rclcpp::Publisher<grasp_path_planner::msg::WaypointArray>::SharedPtr wp_pub_;

  // Functions
  void parse_kml_file(std::string kml_file_path);
  void get_point_coordinates_from_placemark(
    kmldom::PlacemarkPtr placemark,
    kmldom::CoordinatesPtr & coordinates);
  void get_polygon_coordinates_from_placemark(
    kmldom::PlacemarkPtr placemark,
    kmldom::CoordinatesPtr & coordinates);
  void convert_to_local_polygon_msg(
    kmldom::CoordinatesPtr polygon_ptr,
    geometry_msgs::msg::Polygon & local_polygon_msg);
  void convert_to_local_waypoint_msg(
    kmldom::CoordinatesPtr point_ptr,
    grasp_path_planner::msg::Waypoint & waypoint_msg);
  void publish();
  void declare_and_get_parameters();
  void load_waypoint_config(const std::string & config_file_path);

  // Timer
  rclcpp::TimerBase::SharedPtr timer_;

  // Global variables
  std::string kml_file_path;
  std::string kml_sample_file;
  std::vector<double> datum_;
  geometry_msgs::msg::PolygonStamped aoi_polygon_msg_;
  kml_ros2_parsing::msg::PolygonArray nogo_polygons_msg_;
  grasp_path_planner::msg::WaypointArray wp_array_msg_;

  // Waypoint config
  std::string wp_config_file_path;

  std::map<std::string, WaypointConfig> wp_config_;
  double default_radius_{5.0};
  double default_reward_{1.0};
};

#include "kml_ros2_parsing/polygon_parser.hpp"


void KMLPolygonParser::parse_kml_file(std::string kml_file_path)
{
  // Read KML file into a string
  std::string kml_file_content;
  if (!kmlbase::File::ReadFileToString(kml_file_path, &kml_file_content)) {
    std::cout << "Failed to read KML file with path " << kml_file_path << std::endl;
    std::cout << "Exiting node..." << std::endl;
    rclcpp::shutdown();
  }

  // Create KML object from string
  kmlengine::KmlFilePtr kml_file_ptr = kmlengine::KmlFile::CreateFromString(kml_file_content);

  // Find object IDs in string
  std::vector<std::string> object_ids;
  std::size_t curr_search_pos = 0;
  const std::size_t id_length = 20;
  std::string search_string = "Placemark id=";

  while (curr_search_pos < kml_file_content.size()) {
    std::size_t found = kml_file_content.find(search_string, curr_search_pos);
    if (found != std::string::npos) {
      curr_search_pos = found + 1;
      std::string object_id = kml_file_content.substr(
        curr_search_pos + search_string.size(), id_length);
      object_ids.push_back(object_id);
      curr_search_pos += search_string.size() + id_length;
    } else {
      curr_search_pos = kml_file_content.size();
    }
  }

  // Extract area of interest (name starts with aoi) polygon and possible no-go-zone polygons (name starts with nogo)
  std::size_t n_aoi = 0;
  std::string aoi_id = "aoi";

  std::size_t n_nogo = 0;
  std::string nogo_id = "nogo";

  std::size_t n_wp = 0;
  std::string wp_id = "wp";

  for (std::string id : object_ids) {
    // Get object (placemark)
    kmldom::PlacemarkPtr placemark = AsPlacemark(kml_file_ptr->GetObjectById(id));
    std::string object_name = placemark->get_name();

    // If object is the first AOI or any No Go Zone, then extract global polygon and convert it to
    // local polygon msg
    bool is_first_aoi = n_aoi == 0 && placemark->get_name().substr(0, aoi_id.size()) == aoi_id;
    bool is_nogo = placemark->get_name().substr(0, nogo_id.size()) == nogo_id;
    bool is_wp = placemark->get_name().substr(0, wp_id.size()) == wp_id;

    kmldom::CoordinatesPtr polygon_ptr;
    geometry_msgs::msg::Polygon polygon_msg;
    grasp_path_planner::msg::Waypoint waypoint_msg;

    // Save AOI polygon msg for publishing
    if (is_first_aoi) {
      get_polygon_coordinates_from_placemark(placemark, polygon_ptr);
      datum_ = {polygon_ptr->get_coordinates_array_at(0).get_latitude(),
        polygon_ptr->get_coordinates_array_at(0).get_longitude(),
        polygon_ptr->get_coordinates_array_at(0).get_altitude()};
      convert_to_local_polygon_msg(polygon_ptr, polygon_msg);
      aoi_polygon_msg_.polygon = polygon_msg;
      n_aoi++;
    }

    // Save NoGo polygon msgs for publishing
    if (is_nogo) {
      get_polygon_coordinates_from_placemark(placemark, polygon_ptr);
      convert_to_local_polygon_msg(polygon_ptr, polygon_msg);
      nogo_polygons_msg_.polygons.push_back(polygon_msg);
      n_nogo++;
    }

    // Save Waypoints for publishing
    if (is_wp) {
      get_point_coordinates_from_placemark(placemark, polygon_ptr);
      convert_to_local_waypoint_msg(polygon_ptr, waypoint_msg);
      // look up radius & reward via placemark name
      auto it = wp_config_.find(object_name);
      if (it != wp_config_.end()) {
        waypoint_msg.radius = it->second.radius;
        waypoint_msg.reward = it->second.reward;
      } else {
        waypoint_msg.radius = default_radius_;
        waypoint_msg.reward = default_reward_;
      }

      waypoint_msg.name = object_name;  // e.g. "wp_01"
      waypoint_msg.id = n_wp;           // unique ID

      wp_array_msg_.waypoints.push_back(waypoint_msg);
      n_wp++;
    }
  }

  // Check if the AOI polygon is found
  if (n_aoi == 0) {
    std::cout << "Did not find an Area Of Interest polygon, exiting node...";
    rclcpp::shutdown();
  } else {
    std::cout << "Found an Area Of Interest polygon with " << n_nogo << " no-go-zone(s)" <<
      std::endl;
    std::cout << "Publishing..." << std::endl;
  }

  // Check if any waypoints were found
  if (n_wp == 0) {
    std::cout << "Did not find any waypoints in the KML file." << std::endl;
  } else {
    std::cout << "Found " << n_wp << " waypoints." << std::endl;
  }
}

void KMLPolygonParser::load_waypoint_config(const std::string & config_file_path)
{
  if (config_file_path.empty()) {
    RCLCPP_WARN(
      this->get_logger(),
      "No wp_config_file_path provided, using only built-in defaults.");
    return;
  }

  YAML::Node config;
  try {
    config = YAML::LoadFile(config_file_path);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(
      this->get_logger(),
      "Failed to load waypoint config file '%s': %s",
      config_file_path.c_str(), e.what());
    return;
  }

  // Load default radius & reward if present
  if (config["default"]) {
    auto def = config["default"];
    if (def["radius"]) {
      default_radius_ = def["radius"].as<double>();
    }
    if (def["reward"]) {
      default_reward_ = def["reward"].as<double>();
    }
  }

  wp_config_.clear();

  if (!config["waypoints"]) {
    RCLCPP_WARN(
      this->get_logger(),
      "Config file '%s' has no 'waypoints' section; only defaults will be used.",
      config_file_path.c_str());
    return;
  }

  YAML::Node wps = config["waypoints"];
  for (auto it = wps.begin(); it != wps.end(); ++it) {
    const std::string name = it->first.as<std::string>();  // e.g. "wp_01"
    YAML::Node wp_node = it->second;

    WaypointConfig cfg;
    if (wp_node["radius"]) {
      cfg.radius = wp_node["radius"].as<double>();
    } else {
      cfg.radius = default_radius_;
    }

    if (wp_node["reward"]) {
      cfg.reward = wp_node["reward"].as<double>();
    } else {
      cfg.reward = default_reward_;
    }

    wp_config_[name] = cfg;
  }

  RCLCPP_INFO(
    this->get_logger(),
    "Loaded %zu waypoint configs from '%s' (default radius=%.2f, reward=%.2f)",
    wp_config_.size(), config_file_path.c_str(), default_radius_, default_reward_);
}


void KMLPolygonParser::get_polygon_coordinates_from_placemark(
  kmldom::PlacemarkPtr placemark,
  kmldom::CoordinatesPtr & coordinates)
{
  kmldom::PolygonPtr polygon = AsPolygon(placemark->get_geometry());
  kmldom::OuterBoundaryIsPtr outer_boundary = polygon->get_outerboundaryis();
  kmldom::LinearRingPtr linear_ring = outer_boundary->get_linearring();
  coordinates = linear_ring->get_coordinates();
}

void KMLPolygonParser::get_point_coordinates_from_placemark(
  kmldom::PlacemarkPtr placemark,
  kmldom::CoordinatesPtr & coordinates)
{
  kmldom::PointPtr point = AsPoint(placemark->get_geometry());
  coordinates = point->get_coordinates();
}

void KMLPolygonParser::convert_to_local_polygon_msg(
  kmldom::CoordinatesPtr polygon_ptr,
  geometry_msgs::msg::Polygon & local_polygon_msg)
{

  // Earth model
  GeographicLib::Geocentric earth(GeographicLib::Constants::WGS84_a(),
    GeographicLib::Constants::WGS84_f());
  GeographicLib::LocalCartesian projector(datum_[0], datum_[1], datum_[2], earth);

  // Convert all polygon coordinates
  for (size_t i = 1; i < polygon_ptr->get_coordinates_array_size(); i++) {
    geometry_msgs::msg::Point32 point_msg;
    double x, y, z;
    projector.Forward(
      polygon_ptr->get_coordinates_array_at(
        i).get_latitude(), polygon_ptr->get_coordinates_array_at(
        i).get_longitude(),
      polygon_ptr->get_coordinates_array_at(i).get_altitude(), x, y, z);
    point_msg.x = x;
    point_msg.y = y;
    point_msg.z = z;

    local_polygon_msg.points.push_back(point_msg);
  }
}

void KMLPolygonParser::convert_to_local_waypoint_msg(
  kmldom::CoordinatesPtr point_ptr,
  grasp_path_planner::msg::Waypoint & waypoint_msg)
{
  // Earth model
  GeographicLib::Geocentric earth(GeographicLib::Constants::WGS84_a(),
    GeographicLib::Constants::WGS84_f());
  GeographicLib::LocalCartesian projector(datum_[0], datum_[1], datum_[2], earth);

  // Convert waypoint coordinate
  double x, y, z;
  projector.Forward(
    point_ptr->get_coordinates_array_at(0).get_latitude(),
    point_ptr->get_coordinates_array_at(0).get_longitude(),
    point_ptr->get_coordinates_array_at(0).get_altitude(), x, y, z);
  waypoint_msg.x = x;
  waypoint_msg.y = y;
  waypoint_msg.z = z;
}

void KMLPolygonParser::publish()
{
  // Header
  std_msgs::msg::Header header;
  header.stamp = this->now();
  header.frame_id = "map";

  // Pub AOI polygon
  aoi_polygon_msg_.header = header;
  aoi_polygon_pub_->publish(aoi_polygon_msg_);

  // Pub NoGo polygons
  nogo_polygons_msg_.header = header;
  nogo_polygons_pub_->publish(nogo_polygons_msg_);

  // Pub Waypoints
  wp_array_msg_.header = header;
  wp_pub_->publish(wp_array_msg_);

  // Pub datum
  sensor_msgs::msg::NavSatFix datum_msg;
  datum_msg.header = header;
  datum_msg.latitude = datum_[0];
  datum_msg.longitude = datum_[1];
  datum_msg.altitude = datum_[2];
  datum_pub_->publish(datum_msg);
}

void KMLPolygonParser::declare_and_get_parameters()
{
  RCLCPP_INFO(this->get_logger(), "-------------------------------");
  RCLCPP_INFO(this->get_logger(), "Loading ROS params ...");

  // Declare params
  this->declare_parameter<string>("kml_sample_file", "./resources/Multiple_nogo_zones.kml");
  this->declare_parameter<string>("kml_file_path", "");
  this->declare_parameter<string>("wp_config_file_path", "");

  // Get params from .yaml file
  kml_sample_file = this->get_parameter("kml_sample_file").as_string();
  kml_file_path = this->get_parameter("kml_file_path").as_string();
  wp_config_file_path = this->get_parameter("wp_config_file_path").as_string();

  // Use the sample file if no path provided in the params.yaml file
  if (kml_file_path.empty()) {
    kml_file_path = kml_sample_file;
  }

  load_waypoint_config(wp_config_file_path);

  RCLCPP_INFO(this->get_logger(), "kml_file_path: %s", kml_file_path.c_str());
}

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<KMLPolygonParser>());
  rclcpp::shutdown();
  return 0;
}

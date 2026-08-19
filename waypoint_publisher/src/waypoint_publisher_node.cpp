#include "rclcpp/rclcpp.hpp"
#include "grasp_path_planner/msg/waypoint.hpp"
#include "grasp_path_planner/msg/waypoint_array.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include <algorithm>

using namespace std::chrono_literals;

class WaypointPublisherNode : public rclcpp::Node
{
public:
  WaypointPublisherNode()
  : Node("waypoint_publisher")
  {
    this->declare_parameter<int>("reward_decay_interval_sec", 10);

    wp_sub_ = this->create_subscription<grasp_path_planner::msg::WaypointArray>(
      "wp_array", 10, std::bind(
        &WaypointPublisherNode::initialize_waypoints_callback, this,
        std::placeholders::_1));

    publisher_ = this->create_publisher<grasp_path_planner::msg::WaypointArray>(
      "waypoints", 10);

    visited_waypoints_sub_ = this->create_subscription<grasp_path_planner::msg::WaypointArray>(
      "visited_waypoints", 10,
      std::bind(
        &WaypointPublisherNode::update_waypoint_weights_callback, this,
        std::placeholders::_1));

    marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
      "waypoints_markers", 10);

    reward_timer_ = this->create_wall_timer(
      std::chrono::seconds(
        this->get_parameter("reward_decay_interval_sec").as_int()),
      std::bind(&WaypointPublisherNode::reward_timer_callback, this));

    timer_ = this->create_wall_timer(
      1s, std::bind(&WaypointPublisherNode::publish_waypoints, this));

    RCLCPP_INFO(this->get_logger(), "WaypointPublisherNode started");
  }

private:
  bool initialized_ = false;
  void publish_waypoints()
  {
    if (!initialized_ || msg_.waypoints.empty()) {
      return;
    }

    publisher_->publish(msg_);

    // Build MarkerArray for RViz
    visualization_msgs::msg::MarkerArray marker_array;
    rclcpp::Time now = this->now();

    for (const auto & wp : msg_.waypoints) {
      visualization_msgs::msg::Marker m;
      m.header.frame_id = "map";        // or your frame_id param
      m.header.stamp = now;
      m.ns = "waypoints";
      m.id = wp.id;                     // unique per waypoint

      m.type = visualization_msgs::msg::Marker::CYLINDER;
      m.action = visualization_msgs::msg::Marker::ADD;

      m.pose.position.x = wp.x;
      m.pose.position.y = wp.y;
      m.pose.position.z = 0.0;

      // Identity orientation
      m.pose.orientation.x = 0.0;
      m.pose.orientation.y = 0.0;
      m.pose.orientation.z = 0.0;
      m.pose.orientation.w = 1.0;

      // Use radius as circle size (diameter = 2 * radius)
      m.scale.x = 2.0 * wp.radius; // in X
      m.scale.y = 2.0 * wp.radius; // in Y
      m.scale.z = 0.05;            // thin cylinder "disk"

      // Color & transparency based on reward
      float normalized_reward = std::min<float>(
        std::max<float>(static_cast<float>(wp.reward / 10.0f), 0.0f),
        1.0f
      );
      m.color.g = 1.0f - normalized_reward; // Green for low reward
      m.color.r = normalized_reward;       // Red for high reward
      m.color.b = 0.0f;
      m.color.a = 0.8f;

      m.lifetime = rclcpp::Duration(0, 0); // forever

      marker_array.markers.push_back(m);
    }

    marker_pub_->publish(marker_array);
  }

  void initialize_waypoints_callback(
    const grasp_path_planner::msg::WaypointArray::SharedPtr msg)
  {
    if (initialized_) {
      return;
    }

    if (msg->waypoints.empty()) {
      RCLCPP_WARN(this->get_logger(), "Received empty waypoint array.");
      return;
    }

    initial_waypoints_ = *msg;
    msg_ = initial_waypoints_;
    initialized_ = true;
    RCLCPP_INFO(
      this->get_logger(),
      "Initialized with %zu waypoints.",
      msg_.waypoints.size());
  }

  void update_waypoint_weights_callback(
    const grasp_path_planner::msg::WaypointArray::SharedPtr msg)
  {
    // Update weights of waypoints based on visited waypoints
    std::unordered_set<int32_t> visited_ids;
    visited_ids.reserve(msg->waypoints.size());
    for (const auto & wp : msg->waypoints) {
      visited_ids.insert(wp.id);
    }

    for (auto & wp : msg_.waypoints) {
      if (visited_ids.find(wp.id) != visited_ids.end()) {
        wp.reward -= 1.0f; // Decrease reward if visited
      } else {
        wp.reward += 1.0f; // Increase reward if not visited
      }
    }

    RCLCPP_INFO(
      this->get_logger(),
      "Updated waypoint rewards based on %zu visited waypoints.",
      visited_ids.size());
  }


  void reward_timer_callback()
  {
    // Periodically increase rewards of all waypoints
    for (auto & wp : msg_.waypoints) {
      wp.reward += 0.5f;
    }
  }

  rclcpp::Publisher<grasp_path_planner::msg::WaypointArray>::SharedPtr publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Subscription<grasp_path_planner::msg::WaypointArray>::SharedPtr wp_sub_;
  rclcpp::Subscription<grasp_path_planner::msg::WaypointArray>::SharedPtr
    visited_waypoints_sub_;
  rclcpp::TimerBase::SharedPtr reward_timer_;
  rclcpp::TimerBase::SharedPtr timer_;
  grasp_path_planner::msg::WaypointArray msg_;
  grasp_path_planner::msg::WaypointArray initial_waypoints_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<WaypointPublisherNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

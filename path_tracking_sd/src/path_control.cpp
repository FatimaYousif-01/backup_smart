#include "path_tracking/path_control.hpp"

PathControl::PathControl()
: Node("path_control")
{
  RCLCPP_INFO_STREAM(get_logger(), "Init Node");
  RCLCPP_INFO_STREAM(get_logger(), "State transitioned to PREFLIGHT");

  // QoS settings
  rmw_qos_profile_t qos_profile = rmw_qos_profile_sensor_data;
  auto qos = rclcpp::QoS(rclcpp::QoSInitialization(qos_profile.history, 5), qos_profile);

  // Parameter descriptor
  auto frequency_des = rcl_interfaces::msg::ParameterDescriptor{};
  frequency_des.description = "Timer callback frequency [Hz]";

  // Declare default parameters value
  declare_parameter("frequency", 100, frequency_des);   // Hz for timer_callback
  int frequency = get_parameter("frequency").get_parameter_value().get<int>();
  declare_and_get_parameters();

  // Publishers
  offboard_control_publisher_ = create_publisher<px4_msgs::msg::OffboardControlMode>(
    "/fmu/in/offboard_control_mode", 10);
  trajectory_setpoint_publisher_ = create_publisher<px4_msgs::msg::TrajectorySetpoint>(
    "/fmu/in/trajectory_setpoint", 10);
  vehicle_command_publisher_ = create_publisher<px4_msgs::msg::VehicleCommand>(
    "/fmu/in/vehicle_command", 10);
  vehicle_pose_publisher_ = create_publisher<geometry_msgs::msg::PoseStamped>("/vehicle_pose", 10);
  following_debug_publisher_ = create_publisher<path_tracking::msg::FollowingDebug>("/following_debug", 10);

  // Create trigger
  start_mission_planning_client_ = this->create_client<std_srvs::srv::Trigger>("/plan");
  fire_detected_srv_ = this->create_service<std_srvs::srv::Trigger>(
  "/trigger_fire_detection",
  std::bind(&PathControl::handle_operator_approved_fire_detection, this,
            std::placeholders::_1, std::placeholders::_2) 
  );

  // Wait until the service is available
  if (enable_grasp_patrol_){
    while (!start_mission_planning_client_->wait_for_service(1s)) {
      if (!rclcpp::ok()) {
        RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for service.");
        return;
      }
      RCLCPP_INFO(this->get_logger(), "Service not available, waiting again...");
    }
  }

  // Subscribers
  vehicle_odometry_subscriber_ = create_subscription<px4_msgs::msg::VehicleOdometry>(
    "/fmu/out/vehicle_odometry", qos,
    std::bind(&PathControl::vehicle_odometry_callback, this, std::placeholders::_1));
  vehicle_control_mode_subscriber_ = create_subscription<px4_msgs::msg::VehicleControlMode>(
    "/fmu/out/vehicle_control_mode", qos,
    std::bind(&PathControl::vehicle_control_mode_callback, this, std::placeholders::_1));
  vehicle_status_subscriber_ = create_subscription<px4_msgs::msg::VehicleStatus>(
    "/fmu/out/vehicle_status", qos,
    std::bind(&PathControl::vehicle_status_callback, this, std::placeholders::_1));
  path_subscriber_ = create_subscription<nav_msgs::msg::Path>(
    "/navsat_utm_path", qos,
    std::bind(&PathControl::path_callback, this, std::placeholders::_1));
  vehicle_home_pos_subscriber_ = create_subscription<px4_msgs::msg::HomePosition>(
    "/fmu/out/home_position", qos,
    std::bind(&PathControl::home_pos_callback, this, std::placeholders::_1));
    vehicle_gps_subscriber_ = create_subscription<px4_msgs::msg::SensorGps>(
    "/fmu/out/vehicle_gps_position", qos,
    [this](const px4_msgs::msg::SensorGps::UniquePtr msg) { vehicle_gps_ = *msg; });


  if (enable_person_following_){
    if (detection_camera_type_ == "RGB"){
      // subscriber with yolo msg type for RGB images
      detection_subscriber_rgb_ = create_subscription<ultralytics_ros::msg::YoloResult>(
        detection_topic_,
        rclcpp::QoS(10).reliable(),
        std::bind(&PathControl::detection_callback_rgb, this, std::placeholders::_1));
      
    } else if (detection_camera_type_ == "THERMAL"){
      //  subscriber with yolo msg type for thermal images
      detection_subscriber_thermal_ = create_subscription<std_msgs::msg::Float32MultiArray>(
        "/yolo/bbox_info",
        rclcpp::QoS(10).reliable(),
        std::bind(&PathControl::detection_callback_thermal, this, std::placeholders::_1));
    } else {
      RCLCPP_WARN(this->get_logger(), "Invalid detection camera type: %s", detection_camera_type_.c_str());
      // TODO: quit the node.
    }
  }

  // TODO: only do this if we want to
  fire_subscriber_ = create_subscription<std_msgs::msg::Int32MultiArray>(
  "/flir_boson2/fire_bboxes",
  rclcpp::QoS(10).best_effort(),
  std::bind(&PathControl::fire_callback, this, std::placeholders::_1));
  fire_gps_publisher_ = create_publisher<sensor_msgs::msg::NavSatFix>("/fire_gps_loc", 10);

  timer_ =
    create_wall_timer(
    std::chrono::milliseconds(1000 / frequency),
    std::bind(&PathControl::timer_callback, this));

  RCLCPP_INFO(this->get_logger(), "Path Control node initialized.");
}

void PathControl::declare_and_get_parameters()
{
  RCLCPP_INFO(this->get_logger(), "-------------------------------");
  RCLCPP_INFO(this->get_logger(), "Loading ROS params ...");

  // Declare params
  this->declare_parameter<float>("take_off_height", 0.0);
  this->declare_parameter<float>("ppc_velocity", 0.0);        // [m/s] Desired velocity for the pure pursuit controller
  this->declare_parameter<float>("take_off_velocity", 0.0);   // [unitless] Fraction of max_velocity used for turning
  this->declare_parameter<float>("max_acceleration", 0.0);    // [m/s^2] Max acceleration for velocity smoothing
  this->declare_parameter<double>("state_transition_tolerance", 0.0); // [m] Distance to waypoint to consider it reached
  this->declare_parameter<bool>("enable_grasp_patrol", false);
  this->declare_parameter<bool>("enable_person_following", false);
  this->declare_parameter<std::string>("detection_camera_type", "");
  this->declare_parameter<bool>("simulate_fire_detection", false);

  // Get params from .yaml file
  take_off_height_    = this->get_parameter("take_off_height").as_double();
  take_off_velocity_  = this->get_parameter("take_off_velocity").as_double();
  ppc_velocity_       = this->get_parameter("ppc_velocity").as_double();
  max_acceleration_   = this->get_parameter("max_acceleration").as_double();
  position_tolerance_ = this->get_parameter("state_transition_tolerance").as_double();
  enable_grasp_patrol_      = this->get_parameter("enable_grasp_patrol").as_bool();
  enable_person_following_  = this->get_parameter("enable_person_following").as_bool();
  detection_camera_type_  = this->get_parameter("detection_camera_type").as_string();

  RCLCPP_INFO(this->get_logger(), "take_off_height: %f", take_off_height_);
  RCLCPP_INFO(this->get_logger(), "ppc_velocity: %f", ppc_velocity_);
  RCLCPP_INFO(this->get_logger(), "take_off_velocity: %f", take_off_velocity_);
  RCLCPP_INFO(this->get_logger(), "max_acceleration: %f", max_acceleration_);
  RCLCPP_INFO(this->get_logger(), "state_transition_tolerance: %f", position_tolerance_);
  RCLCPP_INFO(this->get_logger(), "enable_grasp_patrol_: %i", enable_grasp_patrol_);
  RCLCPP_INFO(this->get_logger(), "enable_person_following_: %i", enable_person_following_);
  RCLCPP_INFO(this->get_logger(), "detection_camera_type_: %s", detection_camera_type_.c_str());

  // -------------- Person-following params --------------
  
  this->declare_parameter<int>("detection_loss.hover_frames_threshold", 500);
  this->declare_parameter<double>("control.yaw_kp",            0.5);
  this->declare_parameter<double>("control.fire_yaw_kp",       0.5);
  this->declare_parameter<double>("control.distance_kp",       0.8);
  this->declare_parameter<double>("setpoint.search.yaw_rate",  0.3);

  following_hover_threshold_ = this->get_parameter("detection_loss.hover_frames_threshold").as_int();
  following_yaw_kp_          = this->get_parameter("control.yaw_kp").as_double();
  fire_yaw_kp_                = this->get_parameter("control.fire_yaw_kp").as_double();
  following_dist_kp_         = this->get_parameter("control.distance_kp").as_double();
  following_search_yaw_rate_ = this->get_parameter("setpoint.search.yaw_rate").as_double();

  RCLCPP_INFO(this->get_logger(), "following_hover_threshold_: %i",   following_hover_threshold_);
  RCLCPP_INFO(this->get_logger(), "following_yaw_kp_: %f",   following_yaw_kp_);
  RCLCPP_INFO(this->get_logger(), "fire_yaw_kp_: %f",   fire_yaw_kp_);
  RCLCPP_INFO(this->get_logger(), "following_dist_kp_: %f",   following_dist_kp_);
  RCLCPP_INFO(this->get_logger(), "following_search_yaw_rate_: %f",   following_search_yaw_rate_);

  // TODO: Just load different yaml files via launch files
  if (detection_camera_type_ == "RGB"){
    this->declare_parameter<std::string>("rgb_camera.detection_topic", "/yolo_result");
    this->declare_parameter<double>("rgb_camera.center_x",           969.99036);   // cx and cy from calibration_0.3 exp on FLIR camera
    this->declare_parameter<double>("rgb_camera.center_y",           532.19128);
    this->declare_parameter<double>("rgb_camera.desired_target_size", 292.0);  

    this->declare_parameter<double>("rgb_camera.desired_target_size_min", 20.0);    
    this->declare_parameter<double>("rgb_camera.desired_target_size_max", 30.0);    
    following_desired_size_min_ = this->get_parameter("rgb_camera.desired_target_size_min").as_double();    
    following_desired_size_max_ = this->get_parameter("rgb_camera.desired_target_size_max").as_double();

    detection_topic_           = this->get_parameter("rgb_camera.detection_topic").as_string();
    following_center_x_        = this->get_parameter("rgb_camera.center_x").as_double();
    following_center_y_        = this->get_parameter("rgb_camera.center_y").as_double();
    following_desired_size_    = this->get_parameter("rgb_camera.desired_target_size").as_double();
  } else if (detection_camera_type_ == "THERMAL"){
    this->declare_parameter<std::string>("thermal_camera.detection_topic", "/yolo/bbox_info");
    this->declare_parameter<double>("thermal_camera.center_x",           0.0);   
    this->declare_parameter<double>("thermal_camera.center_y",           0.0);
    this->declare_parameter<double>("thermal_camera.desired_target_size", 0.0);       
    
    detection_topic_           = this->get_parameter("thermal_camera.detection_topic").as_string();
    following_center_x_        = this->get_parameter("thermal_camera.center_x").as_double();
    following_center_y_        = this->get_parameter("thermal_camera.center_y").as_double();
    following_desired_size_    = this->get_parameter("thermal_camera.desired_target_size").as_double();
  }
  
  RCLCPP_INFO(this->get_logger(), "detection_topic: %s",          detection_topic_.c_str());
  RCLCPP_INFO(this->get_logger(), "hover_frames_threshold: %d",   following_hover_threshold_);
  RCLCPP_INFO(this->get_logger(), "following_center_x_: %f",   following_center_x_);
  RCLCPP_INFO(this->get_logger(), "following_center_y_: %f",   following_center_y_);
  RCLCPP_INFO(this->get_logger(), "following_desired_size_: %f",   following_desired_size_);

  RCLCPP_INFO(this->get_logger(), "-------------------------------");

  pure_pursuit_.setParameters(ppc_velocity_, max_acceleration_);
}

void PathControl::fire_callback(const std_msgs::msg::Int32MultiArray::SharedPtr msg)
{
  if (msg->data.empty() || msg->data[0] == 0) {
    has_fire_ = false;
    fire_no_det_ctr_++;
    return;
  }

  has_fire_        = true;

  sensor_msgs::msg::NavSatFix gps_msg{};
  gps_msg.header.stamp    = this->get_clock()->now();
  gps_msg.header.frame_id = "map";
  gps_msg.latitude        = vehicle_gps_.latitude_deg;
  gps_msg.longitude       = vehicle_gps_.longitude_deg;
  gps_msg.altitude        = vehicle_gps_.altitude_msl_m;
  // fire_gps_publisher_->publish(gps_msg); // We will actually only send the location once the operator approves
 
  RCLCPP_INFO(this->get_logger(), "Detected Fire at Latitude, longitude: %f.7, %f.7 ",   gps_msg.latitude, gps_msg.longitude);
 
  fire_no_det_ctr_ = 0;

  // 1. Use the first fire bbox
  //   int x = msg->data[1];
  //   int w = msg->data[3];
  //   float fire_center_x = static_cast<float>(x) + static_cast<float>(w) / 2.0f;
 
  // OR 2. Use the largest fire bbox
  int n = msg->data[0];  // number of bboxes

  // Find the largest bbox by area (w*h)
  int best_x = 0, best_w = 0, best_h = 0;
  int best_area = -1;

  for (int i = 0; i < n; ++i) {
    int x = msg->data[1 + i * 4];
    int y = msg->data[2 + i * 4];
    int w = msg->data[3 + i * 4];
    int h = msg->data[4 + i * 4];
    int area = w * h;

    if (area > best_area) {
      best_area = area;
      best_x    = x;
      best_w    = w;
      best_h    = h;
    }
  }

  float fire_center_x = static_cast<float>(best_x) + static_cast<float>(best_w) / 2.0f;

  float err_x      = fire_center_x - static_cast<float>(following_center_x_);
  float norm_err_x = err_x / static_cast<float>(following_center_x_);

  fire_yaw_rate_ = static_cast<float>(fire_yaw_kp_) * norm_err_x;

  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
    "[FIRE] n=%d  largest_area=%d  center_x=%.1f  norm_err=%.3f  yaw_rate=%.3f rad/s",
    n, best_area, fire_center_x, norm_err_x, fire_yaw_rate_);
}

void PathControl::handle_fire_center_state()
{
  check_pilot_state_switch();
  publish_offboard_control_mode_with_yawrate(); // TODO: check if we actually need this. Fatima made this separate offboard publisher callback because apparently she needed to send the yaw rate is doping that here via the body rate; however she was also sending that previously for the person following via the previous offboard publisher, which worked.
  capture_xy_hold_position();

  if (!has_fire_) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
      "[FIRE_CENTER] Fire lost – holding position");
    publish_trajectory_setpoint_with_yawrate(
      {hold_position_x_, hold_position_y_, -mission_height_},
      {0.0f, 0.0f, 0.0f}, 0.0f);
    return;
  }
  
  // Hold NED x/y/z, yaw to center fire
  publish_trajectory_setpoint_with_yawrate(
    {hold_position_x_, hold_position_y_, -mission_height_},
    {0.0f, 0.0f, 0.0f},
    fire_yaw_rate_);
}

void PathControl::vehicle_odometry_callback(const px4_msgs::msg::VehicleOdometry::UniquePtr msg)
{
  // Read PX4 message (PX4 uses NED; quaternion stored as [w, x, y, z])
  vehicle_pose_px4_.header.frame_id = "/map";
  vehicle_pose_px4_.header.stamp = this->get_clock()->now();
  vehicle_pose_px4_.pose.position.x = static_cast<double>(msg->position[0]);   // North (x)
  vehicle_pose_px4_.pose.position.y = static_cast<double>(msg->position[1]);   // East  (y)
  vehicle_pose_px4_.pose.position.z = static_cast<double>(msg->position[2]);   // Down  (z)
  vehicle_pose_px4_.pose.orientation.w = static_cast<double>(msg->q[0]);       // w
  vehicle_pose_px4_.pose.orientation.x = static_cast<double>(msg->q[1]);       // x
  vehicle_pose_px4_.pose.orientation.y = static_cast<double>(msg->q[2]);       // y
  vehicle_pose_px4_.pose.orientation.z = static_cast<double>(msg->q[3]);       // z

  // Convert position (NED) to ROS (ENU) coordinates
  Eigen::Vector3d ned(vehicle_pose_px4_.pose.position.x, vehicle_pose_px4_.pose.position.y,
    vehicle_pose_px4_.pose.position.z);
  const Eigen::Vector3d enu = px4_ros_com::frame_transforms::ned_to_enu_local_frame(ned);

  // Convert orientation (NED) to ROS (ENU) coordinates
  Eigen::Quaterniond q_ned(vehicle_pose_px4_.pose.orientation.w,
    vehicle_pose_px4_.pose.orientation.x, vehicle_pose_px4_.pose.orientation.y,
    vehicle_pose_px4_.pose.orientation.z);
  const Eigen::Quaterniond q_enu = px4_ros_com::frame_transforms::ned_to_enu_orientation(
    q_ned.normalized());

  // // Convert quaternion to yaw angle
  tf2::Quaternion q_tf;
  tf2::fromMsg(vehicle_pose_px4_.pose.orientation, q_tf);
  double roll, pitch, yaw_ned;
  tf2::Matrix3x3(q_tf).getRPY(roll, pitch, yaw_ned);
  drone_yaw_ros_ = -yaw_ned;                              // ENU yaw for path-control setpoints
  drone_yaw_ned_ = static_cast<float>(yaw_ned);           // NED yaw for follow-target

  // Publish ROS vehicle pose
  vehicle_pose_ros_.header.frame_id = "/map";
  vehicle_pose_ros_.header.stamp = this->get_clock()->now();
  vehicle_pose_ros_.pose.position.x = enu.x();
  vehicle_pose_ros_.pose.position.y = enu.y();
  vehicle_pose_ros_.pose.position.z = enu.z();
  vehicle_pose_ros_.pose.orientation.x = q_enu.x();
  vehicle_pose_ros_.pose.orientation.y = q_enu.y();
  vehicle_pose_ros_.pose.orientation.z = q_enu.z();
  vehicle_pose_ros_.pose.orientation.w = q_enu.w();
  vehicle_pose_publisher_->publish(vehicle_pose_ros_);

  vehicle_speed_.x = static_cast<double>(msg->velocity[0]);
  vehicle_speed_.y = static_cast<double>(msg->velocity[1]);
  vehicle_speed_.z = static_cast<double>(msg->velocity[2]);

  flag_vehicle_odometry_ = true;
}


void PathControl::vehicle_control_mode_callback(
  const px4_msgs::msg::VehicleControlMode::UniquePtr msg)
{
  // Save vehicle control state
  vehicle_control_mode_ = *msg;
}

void PathControl::vehicle_status_callback(const px4_msgs::msg::VehicleStatus::UniquePtr msg)
{
  // Save vehicle navigation state
  vehicle_status_ = *msg;
}

void PathControl::path_callback(const nav_msgs::msg::Path msg)
{
  // Copy the incoming path
  path_ = msg;
  flag_mission_ = true;
}

void PathControl::home_pos_callback(const px4_msgs::msg::HomePosition::UniquePtr msg)
{
  home_position_ = *msg;
}

// -----------------------------WITH AVG FOR MOT-----------------------------
void PathControl::detection_callback_rgb(const ultralytics_ros::msg::YoloResult::SharedPtr msg)
{
  // stop RGB callback if a fire is detected.
  if (current_state_ == State::FIRE_CENTER) {
    return;
  }

  const auto &detections = msg->detections.detections;

  if (detections.empty())
  {
    has_detection_ = false;
    no_detection_counter_++;
    return;
  }

  last_detection_count_ = static_cast<int>(detections.size());

  has_detection_     = true;
  no_detection_counter_ = 0;

  // ---- MOT: average bbox position/size over all detections ----
  double sum_x = 0.0, sum_y = 0.0, sum_size = 0.0;
  for (const auto &det : detections) {
    sum_x    += det.bbox.center.position.x;
    sum_y    += det.bbox.center.position.y;
    sum_size += det.bbox.size_y;
  }
  const double n = static_cast<double>(detections.size());

  det_bbox_x_    = sum_x / n;
  det_bbox_y_    = sum_y / n;
  det_bbox_size_ = sum_size / n;

  // Keep the id from the first detection (or leave blank if you don't need it)
  det_target_id_ = detections[0].id;
  // ---------------------------------------------------------------

  float vbx = 0.0f;
  if (det_bbox_size_ < following_desired_size_min_) {
      vbx = following_dist_kp_ *
            (following_desired_size_min_ - det_bbox_size_) / following_desired_size_min_;
  } else if (det_bbox_size_ > following_desired_size_max_) {
      vbx = following_dist_kp_ *
            (following_desired_size_max_ - det_bbox_size_) / following_desired_size_max_;
  }

  following_yaw_rate_ = -following_yaw_kp_ *
                        (following_center_x_ - det_bbox_x_) / following_center_x_;

  following_velocity_x_ = vbx * std::cos(drone_yaw_ned_);
  following_velocity_y_ = vbx * std::sin(drone_yaw_ned_);

  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
    "[FOLLOW-MOT] n:%d  id:%s  vbx:%.2f  yaw_rate:%.2f  avg_tgt(%.0f,%.0f) avg_size:%.0f",
    last_detection_count_, det_target_id_.c_str(), vbx, following_yaw_rate_,
    det_bbox_x_, det_bbox_y_, det_bbox_size_);
}

// -------------------------WITHOUT MOT 
// void PathControl::detection_callback_rgb(const ultralytics_ros::msg::YoloResult::SharedPtr msg)
// {
//   // if (msg->detections.empty()) {
//   //   has_detection_ = false;
//   //   no_detection_counter_++;
//   //   return;
//   // }

//   // const auto & target = msg->detections[0];

//   // stop RGB callback if a fire is detected. THis may need to be changed once we are doing fire detection based on RGB and NNs.
//   if (current_state_ == State::FIRE_CENTER) {
//     return;
//   }

//   const auto &detections=msg->detections.detections;

//   if (detections.empty())
//   {
//     has_detection_     = false;
//     no_detection_counter_++;
//     return;
//   }

//   const auto &target = detections[0];

//   last_detection_count_ = static_cast<int>(detections.size());

//   has_detection_     = true;
//   no_detection_counter_ = 0;

//   det_bbox_x_    = target.bbox.center.position.x;
//   det_bbox_y_    = target.bbox.center.position.y;
//   // det_bbox_size_ = target.bbox.size.y;
//   det_bbox_size_ = target.bbox.size_y;
  
//   det_target_id_ = target.id;

//   // Pre-compute velocity and yaw-rate so handle_following_state() just reads them.
//   // Forward velocity: proportional to (desired_size - actual_size) / desired_size
//   // float vbx = following_dist_kp_ *
//   //             (following_desired_size_ - det_bbox_size_) / following_desired_size_;

//   // ---------------------------------------------------------------------
//   float vbx = 0.0f;
//   if (det_bbox_size_ < following_desired_size_min_) {
//       // Too far — move forward
//       vbx = following_dist_kp_ *
//             (following_desired_size_min_ - det_bbox_size_) / following_desired_size_min_;
//   } else if (det_bbox_size_ > following_desired_size_max_) {
//       // Too close — move backward
//       vbx = following_dist_kp_ *
//             (following_desired_size_max_ - det_bbox_size_) / following_desired_size_max_;
//   }
//   // else: within deadband → vbx stays 0, drone holds position
//   // ---------------------------------------------------------------------


//   // Yaw rate: drive horizontal bbox error to zero
//   following_yaw_rate_ = -following_yaw_kp_ *
//                         (following_center_x_ - det_bbox_x_) / following_center_x_;

//   // Decompose forward velocity into NED x/y using current NED yaw
//   following_velocity_x_ = vbx * std::cos(drone_yaw_ned_);
//   following_velocity_y_ = vbx * std::sin(drone_yaw_ned_);

//   RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
//     "[FOLLOW] id:%s  vbx:%.2f  yaw_rate:%.2f  tgt(%.0f,%.0f) size:%.0f",
//     det_target_id_.c_str(), vbx, following_yaw_rate_,
//     det_bbox_x_, det_bbox_y_, det_bbox_size_);
// }

void PathControl::detection_callback_thermal(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
  {
  if (msg->data.size() < 4)
  {
      has_detection_ = false;
      no_detection_counter_++;
      return;
  }

  has_detection_        = true;
  no_detection_counter_ = 0;

  float det_bbox_x_      = msg->data[0];  // center x
  float det_bbox_y_      = msg->data[1];  // center y
  float det_bbox_size_ = msg->data[3];  // height of bbox

  
  // det_target_id_ = target.id;

  // Pre-compute velocity and yaw-rate so handle_following_state() just reads them.
  // Forward velocity: proportional to (desired_size - actual_size) / desired_size
  float vbx = following_dist_kp_ *
              (following_desired_size_ - det_bbox_size_) / following_desired_size_;

  // Yaw rate: drive horizontal bbox error to zero
  following_yaw_rate_ = -following_yaw_kp_ *
                        (following_center_x_ - det_bbox_x_) / following_center_x_;

  // Decompose forward velocity into NED x/y using current NED yaw
  following_velocity_x_ = vbx * std::cos(drone_yaw_ned_);
  following_velocity_y_ = vbx * std::sin(drone_yaw_ned_);

  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
    "vbx:%.2f  yaw_rate:%.2f  tgt(%.0f,%.0f) size:%.0f", vbx, following_yaw_rate_,
    det_bbox_x_, det_bbox_y_, det_bbox_size_);
}

void PathControl::publish_offboard_control_mode()
{
  if (stop_offboard_output_) {return;}
  px4_msgs::msg::OffboardControlMode msg{};
  msg.position = true;
  msg.velocity = true;
  msg.acceleration = false;
  msg.attitude = true;
  msg.body_rate = false;
  msg.timestamp = get_clock()->now().nanoseconds() / 1000;
  offboard_control_publisher_->publish(msg);
}

void PathControl::publish_offboard_control_mode_with_yawrate()
{
  if (stop_offboard_output_) { return; }
    px4_msgs::msg::OffboardControlMode msg{};
    msg.position     = true;
    msg.velocity     = true;
    msg.acceleration = false;
    msg.attitude     = false;
    msg.body_rate    = true;   // required for yawspeed to work
    msg.timestamp    = get_clock()->now().nanoseconds() / 1000;
    offboard_control_publisher_->publish(msg);
}


void PathControl::publish_trajectory_setpoint(
  std::array<float, 3UL> position, float yaw,
  std::array<float, 3UL> velocity)
{
  if (stop_offboard_output_) {return;}

  // Convert position and velocity from ROS (ENU) to PX4 (NED) frame
  Eigen::Vector3d ros_enu;
  ros_enu << position.at(0), position.at(1), position.at(2);
  Eigen::Vector3d px4_ned;
  px4_ned = px4_ros_com::frame_transforms::enu_to_ned_local_frame(ros_enu);
  position.at(0) = px4_ned(0);
  position.at(1) = px4_ned(1);
  position.at(2) = px4_ned(2);

  // Convert velocity from ROS (ENU) to PX4 (NED) frame
  Eigen::Vector3d ros_enu_vel;
  ros_enu_vel << velocity.at(0), velocity.at(1), velocity.at(2);
  Eigen::Vector3d px4_ned_vel;
  px4_ned_vel = px4_ros_com::frame_transforms::enu_to_ned_local_frame(ros_enu_vel);
  velocity.at(0) = px4_ned_vel(0);
  velocity.at(1) = px4_ned_vel(1);
  velocity.at(2) = px4_ned_vel(2);

  // Convert yaw from ROS (ENU) to PX4 (NED) frame
  // yaw = -drone_yaw_ros_;

  if (current_state_ == State::MISSION) 
  { 
    float mission_yaw = -static_cast<float>(yaw) + static_cast<float>(M_PI / 2.0); 
    yaw=mission_yaw; 
  }

  // Create trajectory setpoint message and publish
  px4_msgs::msg::TrajectorySetpoint msg{};
  msg.position = position;
  msg.velocity = velocity;
  msg.yaw = yaw;
  msg.timestamp = get_clock()->now().nanoseconds() / 1000;
  trajectory_setpoint_publisher_->publish(msg);
}

void PathControl::arm()
{
  publish_vehicle_command(
    px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0);

  RCLCPP_INFO(get_logger(), "Arm command sent.");
}

void PathControl::publish_vehicle_command(
  uint16_t command, float param1, float param2,
  float param3, float param4, float param5,
  float param6, float param7)
{
  if (stop_offboard_output_) {return;}
  px4_msgs::msg::VehicleCommand msg{};
  msg.param1 = param1;
  msg.param2 = param2;
  msg.param3 = param3;
  msg.param4 = param4;
  msg.param5 = param5;
  msg.param6 = param6;
  msg.param7 = param7;
  msg.command = command;
  msg.target_system = 1;
  msg.target_component = 1;
  msg.source_system = 1;
  msg.source_component = 1;
  msg.from_external = true;
  msg.timestamp = get_clock()->now().nanoseconds() / 1000;
  vehicle_command_publisher_->publish(msg);
}

// Function to wait for a certain duration without blocking the main thread
void PathControl::nonBlockingWait(std::chrono::milliseconds duration)
{
  std::thread(
    [this, duration]() {
      std::this_thread::sleep_for(duration);
      {
        std::lock_guard<std::mutex> lock(mutex_);
        flag_timer_done_ = true;
      }
    }).detach();
}

double PathControl::euclidean_distance(
  const geometry_msgs::msg::Point v1,
  const geometry_msgs::msg::Point v2)
{
  return std::sqrt(
    (v2.x - v1.x) * (v2.x - v1.x) +
    (v2.y - v1.y) * (v2.y - v1.y) +
    (v2.z - v1.z) * (v2.z - v1.z));
}

bool PathControl::reached_setpoint(
  const geometry_msgs::msg::Point v1,
  const geometry_msgs::msg::Point v2,
  double tolerance)
{
  return std::abs(euclidean_distance(v1, v2)) <= tolerance;
}

void PathControl::check_pilot_state_switch()
{
  // Check if drone mode has been switched by pilot then go to limbo state
  if (!vehicle_control_mode_.flag_control_offboard_enabled && !pilot_takeover_) {
    pilot_takeover_ = true;
    current_state_ = State::LIMBO;
    RCLCPP_WARN(
      get_logger(), "Pilot takeover detected. Entering LIMBO and silencing offboard publishers");
  }
}

void PathControl::silence_offboard_publishers()
{
  if (offboard_publisher_silenced_) {return;}

  // Tell PX4 to ignore our setpoints
  px4_msgs::msg::TrajectorySetpoint sp{};
  sp.position = {NAN, NAN, NAN};
  sp.velocity = {NAN, NAN, NAN};
  sp.acceleration = {NAN, NAN, NAN};
  sp.yaw = NAN;
  sp.yawspeed = NAN;
  sp.timestamp = get_clock()->now().nanoseconds() / 1000;
  trajectory_setpoint_publisher_->publish(sp);

  // From now on, do not publish OffboardControlMode / TrajectorySetpoint / VehicleCommand
  stop_offboard_output_ = true;
  offboard_publisher_silenced_ = true;

  RCLCPP_WARN(get_logger(), "Offboard publishers silenced. Pilot has full control.");
}

void PathControl::set_mission_height(){

  if (!enable_grasp_patrol_){
    mission_height_ = take_off_height_;
  } else if (enable_grasp_patrol_ && !path_.poses.empty()) {
    mission_height_ = path_.poses.front().pose.position.z; ;
  } else {
    RCLCPP_ERROR(this->get_logger(), "No Valid mission height value!");
    transitionToState(State::LIMBO);
    return;
  }

  RCLCPP_INFO_ONCE(get_logger(), "Set mission height: %f ", mission_height_); 
}

void PathControl::set_take_off_waypoint()
{
  // Only do this once
  if (!flag_take_off_position) {
    // Set take-off waypoint in ROS coordinates
    take_off_waypoint.x = vehicle_pose_ros_.pose.position.x;
    take_off_waypoint.y = vehicle_pose_ros_.pose.position.y;
    take_off_waypoint.z = vehicle_pose_ros_.pose.position.z + take_off_height_;
    take_off_heading_ = -drone_yaw_ros_;   // Take-off heading is current drone heading

    // Landing pad home position in ROS coordinates
    home_position_ros_.x = vehicle_pose_ros_.pose.position.x;
    home_position_ros_.y = vehicle_pose_ros_.pose.position.y;
    home_position_ros_.z = vehicle_pose_ros_.pose.position.z;

    // Print home position
    RCLCPP_INFO_STREAM(
      get_logger(), "Home position: x: " << home_position_ros_.x <<
        " y: " << home_position_ros_.y << " z: " << home_position_ros_.z);

    // Print take-off waypoint
    RCLCPP_INFO_STREAM(
      get_logger(), "Take-off waypoint: x: " << take_off_waypoint.x <<
        " y: " << take_off_waypoint.y << " z: " << take_off_waypoint.z);
  }
  flag_take_off_position = true;
}

bool PathControl::check_drone_startup_position()
{
  // Check if drone is at startup position
  float tolerance_xy = 5.0;
  float tolerance_z = 1.5;
  if (vehicle_pose_ros_.pose.position.x < tolerance_xy &&
    vehicle_pose_ros_.pose.position.x > -tolerance_xy)
  {
    if (vehicle_pose_ros_.pose.position.y < tolerance_xy &&
      vehicle_pose_ros_.pose.position.y > -tolerance_xy)
    {
      if (vehicle_pose_ros_.pose.position.z < tolerance_z &&
        vehicle_pose_ros_.pose.position.z > -tolerance_z)
      {
        return true;
      }
    }
  }
  return false;
}

void PathControl::capture_xy_hold_position()
{
  if (!hold_xy_position_captured_) {
    hold_position_x_       = static_cast<float>(vehicle_pose_px4_.pose.position.x);
    hold_position_y_       = static_cast<float>(vehicle_pose_px4_.pose.position.y);
    hold_xy_position_captured_ = true;
    RCLCPP_INFO(get_logger(),
      "[FOLLOW] Hold XY position captured – NED (%.2f, %.2f", hold_position_x_, hold_position_y_);
  }
}

void PathControl::quaternion_to_yaw(const Eigen::Quaterniond & q, float & yaw)
{
  // Standard ZYX Euler extraction for yaw
  yaw = static_cast<float>(
    std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()),
               1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z())));
}

inline const char * stateToString(State state)
{
  switch (state) {
    case State::PREFLIGHT:              return "PREFLIGHT";
    case State::IDLE:                   return "IDLE";
    case State::TAKEOFF:                return "TAKEOFF";
    case State::CLIMB_TO_FLIGHT_HEIGHT: return "CLIMB_TO_FLIGHT_HEIGHT";
    case State::MISSION:                return "MISSION";                 // TODO: Rename to GRASP PPC
    case State::FOLLOWING:              return "FOLLOWING";
    case State::FOLLOW_HOVER:           return "FOLLOW_HOVER";
    case State::FOLLOW_SEARCH:          return "FOLLOW_SEARCH";
    case State::FIRE_CENTER:            return "FIRE_CENTER";
    case State::HOVER:                  return "HOVER";
    case State::SendGPS:                return "SendGPS";
    case State::LIMBO:                  return "LIMBO";
    case State::RTL:                    return "RTL";
    default:                            return "LIMBO";
  }
}


void PathControl::publish_following_debug()
{
  path_tracking::msg::FollowingDebug msg;
  msg.header.stamp    = get_clock()->now();
  msg.header.frame_id = "base_link";

  msg.desired_bbox_size_min = static_cast<float>(following_desired_size_min_);
  msg.desired_bbox_size_max = static_cast<float>(following_desired_size_max_);

  msg.has_detection = has_detection_;
  msg.num_people    = static_cast<int32_t>(last_detection_count_);  // see note below

  msg.yaw_err_px  = static_cast<float>(following_center_x_ - det_bbox_x_);
  // msg.dist_err_px = static_cast<float>(
  //   det_bbox_size_ - (following_desired_size_min_ + following_desired_size_max_) / 2.0f);

  float dist_err = 0.0f;
  if (det_bbox_size_ < following_desired_size_min_) {
      dist_err = following_desired_size_min_ - det_bbox_size_;
  } else if (det_bbox_size_ > following_desired_size_max_) {
      dist_err = following_desired_size_max_ - det_bbox_size_;
  }
  msg.dist_err_px = dist_err;

  msg.bbox_size   = static_cast<float>(det_bbox_size_);

  msg.vyaw = following_yaw_rate_;
  msg.vx   = following_velocity_x_;

  msg.follow_mode = stateToString(current_state_);

  following_debug_publisher_->publish(msg);
}


void PathControl::transitionToState(State new_state)
{
  // Transition to the new state
  current_state_ = new_state;
  RCLCPP_INFO_STREAM(get_logger(), "Transitioning to state: " << stateToString(new_state));
  
  // Reset flags
  flag_timer_done_ = false;
  has_executed_ = false;
  hold_xy_position_captured_ = false;
}

void PathControl::timer_callback()
{
  // State machine
  switch (current_state_) {
    case State::PREFLIGHT:              handle_preflight_state();               break; // PREFLIGHT state -> Do preflight checklist
    case State::IDLE:                   handle_idle_state();                    break; // IDLE state -> wait for take-off command and Set OFFBOARD mode
    case State::TAKEOFF:                handle_takeoff_state();                 break; // Take-off state -> Take-off and hover
    case State::CLIMB_TO_FLIGHT_HEIGHT: handle_climb_to_flight_height_state();  break; // Climb to flight height of GRASP Path
    case State::MISSION:                handle_mission_state();                 break; // GRASP patrol
    case State::FOLLOWING:              handle_following_state();               break; // Follow a person
    case State::FOLLOW_HOVER:           handle_follow_hover_state();            break; // Special hover case when following persons
    case State::FOLLOW_SEARCH:          handle_follow_search_state();           break; // Search for a person
    case State::FIRE_CENTER:            handle_fire_center_state();             break; // Yaw towards fire and hover
    case State::HOVER:                  handle_hover_state();                   break; // Hover
    case State::SendGPS:                handle_send_gps_state();                break; // If a fire is detected and approved by an operator, send GPS coordinate for IFFS drone.
    case State::RTL:                    handle_rtl_state();                     break; // Execute RTL
    case State::LIMBO:                  handle_limbo_state();                   break;
    default: handle_limbo_state(); break;
  }

  publish_following_debug(); 
}

void PathControl::handle_preflight_state()
{
  // Wait for vehicle odometry
  if (flag_vehicle_odometry_) {
    // Check if drone is at startup position
    if (check_drone_startup_position()) {
      // Set take-off waypoint
      set_take_off_waypoint();

      // Change state to IDLE
      transitionToState(State::IDLE);
    } else {
      // ROS stream error message with drone x, y, z position
      RCLCPP_ERROR_STREAM(
        get_logger(), "Drone is not at startup position! x: " <<
          vehicle_pose_ros_.pose.position.x << " y: " << vehicle_pose_ros_.pose.position.y <<
          " z: " << vehicle_pose_ros_.pose.position.z);
    }
  }
}

void PathControl::handle_idle_state()
{
  publish_offboard_control_mode();
  publish_trajectory_setpoint(
    {static_cast<float>(take_off_waypoint.x),
      static_cast<float>(take_off_waypoint.y),
      static_cast<float>(take_off_waypoint.z)},
    static_cast<float>(take_off_heading_));

  // Check if we got input path
  if (enable_grasp_patrol_){
    if (path_.poses.empty()) {
      if (!logged_no_path_) {
        RCLCPP_WARN(get_logger(), "No path received yet. Waiting for path...");
        logged_no_path_ = true;
      }
      return;
    } else {
      if (!logged_path_received_) {
        set_mission_height(); // Should be GRASP height
        RCLCPP_INFO(get_logger(), "Path received. Arm drone for take-off.");
        logged_path_received_ = true;
      }
    }
  } else {
    set_mission_height(); // Should be take-off height
    RCLCPP_INFO_ONCE(get_logger(), "Not using grasp. Arm drone for take-off and person only follow mode.");
  }

  if (vehicle_control_mode_.flag_armed == true) {
    publish_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 6);
    if (vehicle_control_mode_.flag_armed == true &&
      vehicle_control_mode_.flag_control_offboard_enabled == true)
    {
      logged_no_path_ = false;
      logged_path_received_ = false;
      flag_mission_ = false;

      // Update take-off waypoint, as odom could have drifted between start of node and arming.
      take_off_waypoint.x = vehicle_pose_ros_.pose.position.x;
      take_off_waypoint.y = vehicle_pose_ros_.pose.position.y;
      take_off_waypoint.z = vehicle_pose_ros_.pose.position.z + take_off_height_;
      transitionToState(State::TAKEOFF);
    }
  }
}

void PathControl::handle_takeoff_state()
{
  check_pilot_state_switch();
  publish_offboard_control_mode();

  std::array<float,
    3UL> take_off_velocity_vector = {0.0, 0.0, static_cast<float>(take_off_velocity_)};

  publish_trajectory_setpoint(
    {static_cast<float>(take_off_waypoint.x),
      static_cast<float>(take_off_waypoint.y),
      static_cast<float>(take_off_waypoint.z)},
    static_cast<float>(take_off_heading_), take_off_velocity_vector);

  // Check if the setpoint has been reached in a specified tolerance
  if (reached_setpoint(take_off_waypoint, vehicle_pose_ros_.pose.position, position_tolerance_)) {
    if (!has_executed_) {
      nonBlockingWait(std::chrono::seconds(5));
      has_executed_ = true;
    }

    if (enable_grasp_patrol_){
      // Climb to flight height of GRASP Path
      transitionToState(State::CLIMB_TO_FLIGHT_HEIGHT); // TODO: rename to something grasp specific
    } else if (enable_person_following_){
      // Hover at current height (take-off height) and scan for detections
      // transitionToState(State::FOLLOW_HOVER);
      transitionToState(State::FOLLOW_SEARCH);
    } else {
      // print that both are false! 
    }
  }
}

void PathControl::handle_climb_to_flight_height_state()
{
  check_pilot_state_switch();
  publish_offboard_control_mode();

  // Fly to same x/y but flight_height z
  geometry_msgs::msg::Point flight_pos = take_off_waypoint;
  flight_pos.z = mission_height_;

  publish_trajectory_setpoint(
    {static_cast<float>(flight_pos.x),
      static_cast<float>(flight_pos.y),
      static_cast<float>(flight_pos.z)},
    static_cast<float>(take_off_heading_)
  );

  if (reached_setpoint(flight_pos, vehicle_pose_ros_.pose.position, position_tolerance_)) {
    if (!has_executed_) {
      nonBlockingWait(std::chrono::seconds(3));
      has_executed_ = true;
    }

    if (flag_timer_done_) {
      transitionToState(State::MISSION);
    }
  }
}

void PathControl::handle_mission_state()
{
  check_pilot_state_switch();
  publish_offboard_control_mode();

  //has priority
  if (has_fire_) {
    RCLCPP_INFO(get_logger(), "[FIRE] Fire detected → FIRE_CENTER");
    transitionToState(State::FIRE_CENTER);
    return;
  }

  if (enable_grasp_patrol_){
    pure_pursuit_.setData(path_.poses, vehicle_pose_ros_.pose.position, vehicle_speed_, 0);
    auto control_output = pure_pursuit_.controlLoop();

    std::array<float, 3UL> position_array = {static_cast<float>(control_output.position.x),
      static_cast<float>(control_output.position.y),
      static_cast<float>(control_output.position.z)};

    std::array<float, 3UL> velocity_array = {static_cast<float>(control_output.velocity.x),
      static_cast<float>(control_output.velocity.y),
      static_cast<float>(control_output.velocity.z)};
    publish_trajectory_setpoint(position_array, control_output.yaw, velocity_array);

    if (pure_pursuit_.isPathFinished(path_.poses)) {
      hover_position_ =
        std::array<float, 3UL>{static_cast<float>(path_.poses.back().pose.position.x),
        static_cast<float>(path_.poses.back().pose.position.y),
        static_cast<float>(control_output.position.z)};
      hover_velocity_ = std::array<float, 3UL>{0.0, 0.0, 0.0};
      transitionToState(State::HOVER);
      pure_pursuit_.reset();
    }
  }

  if (enable_person_following_){
    if (has_detection_) {
      transitionToState(State::FOLLOWING);
      return;
    }
  }
}

void PathControl::handle_hover_state()
{
  check_pilot_state_switch();
  publish_offboard_control_mode();
  publish_trajectory_setpoint(hover_position_, take_off_heading_, hover_velocity_);

  if (enable_grasp_patrol_){
    // Once we have stopped moving, which should be end of the GRASP path, trigger the replan service.
    if (vehicle_speed_.x < 0.1 && vehicle_speed_.y < 0.1 && vehicle_speed_.z < 0.1) {
      if (!has_replanned) {
        call_service();
        has_replanned = true;
      }
    }

  if (flag_mission_ == true) {
    //transition to mission state if new path received
    transitionToState(State::MISSION);
    flag_mission_ = false;
    has_replanned = false;
    }
  }

  if (enable_person_following_){
    if (has_detection_) {
      transitionToState(State::FOLLOWING);
      return;
    }
  }

  if (operator_approved_fire_detection_) {
    transitionToState(State::SendGPS); // Sends current GPS location and will transition to RTL.
  }
}

void PathControl::handle_limbo_state()
{
  // Silence the offboard publisher and then do nothing
  if (!offboard_publisher_silenced_) {silence_offboard_publishers();}
}

void PathControl::handle_rtl_state()
{
  check_pilot_state_switch();
  publish_offboard_control_mode();

  if (!rtl_command_sent_)
    {
        publish_vehicle_command(
            px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_RETURN_TO_LAUNCH);

        rtl_command_sent_ = true;
    }

    if (vehicle_status_.nav_state ==
        px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_RTL)
    {
        transitionToState(State::LIMBO);
    }
}

void PathControl::call_service()
{
  auto request = std::make_shared<std_srvs::srv::Trigger::Request>();

  auto future_result = start_mission_planning_client_->async_send_request(
    request,
    [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture result) {
      auto response = result.get();
      if (response->success) {
        RCLCPP_INFO(this->get_logger(), "Service succeeded: %s", response->message.c_str());
      } else {
        RCLCPP_WARN(this->get_logger(), "Service failed: %s", response->message.c_str());
      }
    });
}

// ── Follow-target states ──────────────────────────────────────────────────────

void PathControl::handle_following_state()
{
  check_pilot_state_switch();
  publish_offboard_control_mode();

  capture_xy_hold_position();

  // Fire has priority over everything
  if (has_fire_) {
      RCLCPP_INFO(get_logger(), "[FIRE] Fire detected → FIRE_CENTER");
      transitionToState(State::FIRE_CENTER);
      return;
    }

  // // should this not use capture_xy_hold_position()?
  // // Lock altitude once on state entry
  // if (!hold_xy_position_captured_) {
  //   // hold_altitude_         = current_ned_z_; //TODO: use mission height if grasp enabled, otherwise take-off height?
  //   hold_xy_position_captured_ = true;
  //   // RCLCPP_INFO(get_logger(),
  //   //   "[FOLLOW] Following – NED altitude locked at %.2f m", hold_altitude_);
  // }

  // Target lost → wait before giving up
  if (!has_detection_) {
    // hold_altitude_         = current_ned_z_;
    transitionToState(State::FOLLOW_HOVER);
    RCLCPP_INFO(get_logger(), "[FOLLOW] Target lost! → FOLLOW_HOVER");
    return;
  }

  // Publish: NED horizontal velocity + explicit altitude hold + yaw-rate
  // position[2] = mission_height keeps the drone at the desired mission altitude.
  // position[0/1] = NAN so PX4 uses the velocity for x/y.
  publish_trajectory_setpoint_with_yawrate(
    {NAN, NAN, -mission_height_},
    {following_velocity_x_, following_velocity_y_, 0.0f},
    following_yaw_rate_);
}

void PathControl::handle_operator_approved_fire_detection(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
  const std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  (void)request;

  // Capture current hover target at the moment fire is detected.
  hover_position_ = std::array<float, 3UL>{
    static_cast<float>(vehicle_pose_ros_.pose.position.x),
    static_cast<float>(vehicle_pose_ros_.pose.position.y),
    static_cast<float>(mission_height_)};
  hover_velocity_ = std::array<float, 3UL>{0.0f, 0.0f, 0.0f};

  transitionToState(State::HOVER);
  operator_approved_fire_detection_ = true;
  response->success = true;
  response->message = "Received fire detection approval by operator. Transitioning to HOVER and then RTL state.";
  RCLCPP_INFO(get_logger(), "Received fire detection approval by operator.");
}

void PathControl::handle_send_gps_state()
{
    check_pilot_state_switch();
    publish_offboard_control_mode();

    // Publish the GPS coordinates of the fire location
    sensor_msgs::msg::NavSatFix gps_msg{};
    gps_msg.header.stamp    = this->get_clock()->now();
    gps_msg.header.frame_id = "map";
    gps_msg.latitude        = vehicle_gps_.latitude_deg;
    gps_msg.longitude       = vehicle_gps_.longitude_deg;
    gps_msg.altitude        = vehicle_gps_.altitude_msl_m;
    fire_gps_publisher_->publish(gps_msg);

    RCLCPP_INFO(get_logger(), "[FIRE] Fire GPS coordinates sent: lat=%.6f, lon=%.6f",
                gps_msg.latitude, gps_msg.longitude);

    operator_approved_fire_detection_ = false;

    // After sending the GPS coordinates, transition to RTL state
    transitionToState(State::RTL);
}

void PathControl::handle_follow_hover_state()
{
  check_pilot_state_switch();
  publish_offboard_control_mode();

  // Snapshot position once on entry
  capture_xy_hold_position();

  // Fire has priority over everything
  if (has_fire_) {
    RCLCPP_INFO(get_logger(), "[FIRE] Fire detected → FIRE_CENTER");
    transitionToState(State::FIRE_CENTER);
    return;
  }

  // Target re-acquired → resume following
  if (has_detection_) {
    no_detection_counter_ = 0;
    transitionToState(State::FOLLOWING);
    RCLCPP_INFO(get_logger(), "[FOLLOW] Target reacquired! → FOLLOWING");
    return;
  }

  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
    "[FOLLOW] Hovering - lost for %d / %d frames",
    no_detection_counter_, following_hover_threshold_);

  // Threshold exceeded → start searching
  if (no_detection_counter_ >= following_hover_threshold_) {
    // transitionToState(State::FOLLOW_SEARCH); // TODO: Use gimbal control instead of yawing
    
    // Todo: fix this mess. Currently will only replan if grasp is enabled but will NOT yaw for searching.
    if (enable_grasp_patrol_){
      // Transition to hover state, which re-plan the GRASP patrolling
      hover_position_ = std::array<float, 3UL>{
        static_cast<float>(vehicle_pose_ros_.pose.position.x),
        static_cast<float>(vehicle_pose_ros_.pose.position.y),
        static_cast<float>(mission_height_)};
      hover_velocity_ = std::array<float, 3UL>{0.0f, 0.0f, 0.0f};
      transitionToState(State::HOVER);
    } else {

      // Currently, we do not want to yaw for a target. So for now, we will just re-enter this state
      // transitionToState(State::FOLLOW_SEARCH);
      //RCLCPP_INFO(get_logger(), "[FOLLOW] Hover timeout → FOLLOW_SEARCH");
      RCLCPP_INFO(get_logger(), "[FOLLOW] Hover timeout → Keep hovering since there is no GRASP patrol and we currently don't use any state to actively search for the target.");
      transitionToState(State::FOLLOW_HOVER);
    }
    return;
  }

  // Hold position, no yaw rotation
  publish_trajectory_setpoint_with_yawrate(
    {hold_position_x_, hold_position_y_, -mission_height_},
    {0.0f, 0.0f, 0.0f},
    0.0f);
}

void PathControl::handle_follow_search_state()
{
  check_pilot_state_switch();
  publish_offboard_control_mode();

  // Snapshot position once on entry
  capture_xy_hold_position();

  // fire has priority
  if (has_fire_) {
    RCLCPP_INFO(get_logger(), "[FIRE] Fire detected → FIRE_CENTER");
    transitionToState(State::FIRE_CENTER);
    return;
  }

  // Target found → switch to following
  if (has_detection_) {
    no_detection_counter_ = 0;
    transitionToState(State::FOLLOWING);
    RCLCPP_INFO(get_logger(), "[FOLLOW] Target found during search! → FOLLOWING");
    return;
  }

  // TODO: Use gimbal control instead of yawing
  // Hold position while rotating to scan
  publish_trajectory_setpoint_with_yawrate(
    {hold_position_x_, hold_position_y_, -mission_height_},
    {0.0f, 0.0f, 0.0f},
    following_search_yaw_rate_);
}

void PathControl::publish_trajectory_setpoint_with_yawrate(
  std::array<float, 3UL> position,
  std::array<float, 3UL> velocity,
  float yaw_rate)
{
  // All values are already in NED – no frame conversion needed.
  if (stop_offboard_output_) { return; }

  px4_msgs::msg::TrajectorySetpoint msg{};
  msg.position  = position;
  msg.velocity  = velocity;
  msg.yaw       = NAN;        // yaw controlled via yawspeed
  msg.yawspeed  = yaw_rate;
  msg.timestamp = get_clock()->now().nanoseconds() / 1000;
  trajectory_setpoint_publisher_->publish(msg);
}

// ------------------

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PathControl>());

  rclcpp::shutdown();
  return 0;
}

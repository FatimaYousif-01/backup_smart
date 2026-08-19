

// GRASP and person following integrated but = different files 


// #include <rclcpp/rclcpp.hpp>

// // PX4 message types
// #include <px4_msgs/msg/offboard_control_mode.hpp>
// #include <px4_msgs/msg/trajectory_setpoint.hpp>
// #include <px4_msgs/msg/vehicle_command.hpp>
// #include <px4_msgs/msg/vehicle_local_position.hpp>
// #include <px4_msgs/msg/vehicle_attitude.hpp>
// #include <px4_msgs/msg/vehicle_status.hpp>

// // YOLO detections
// #include <yolo_msgs/msg/detection_array.hpp>

// // ── CHANGE 1: include Path so we can publish to /navsat_utm_path ──────────
// #include <nav_msgs/msg/path.hpp>
// // ── END CHANGE 1 ─────────────────────────────────────────────────────────

// #include <Eigen/Geometry>
// #include <algorithm>
// #include <cmath>

// using namespace std::chrono_literals;

// // ---------------------------------------------------------------------------
// // Helper: quaternion (w, x, y, z) → yaw (rad, NED convention)
// // ---------------------------------------------------------------------------
// static float quaternionToYaw(float w, float x, float y, float z)
// {
//     return std::atan2(2.0f * (w * z + x * y),
//                       1.0f - 2.0f * (y * y + z * z));
// }

// // ---------------------------------------------------------------------------
// // FollowTargetNode
// // ---------------------------------------------------------------------------
// class FollowTargetNode : public rclcpp::Node
// {
// public:
//     enum class State {
//         Idle,
//         Searching,
//         Following,
//         RTL,
//         Done
//     };
//     // ── CHANGE 2: TakingOff removed — GRASP handles takeoff ──────────────
//     // The original had: Idle, TakingOff, Searching, Following, RTL, Done
//     // TakingOff is gone. Idle now waits silently until a detection arrives.
//     // ── END CHANGE 2 ─────────────────────────────────────────────────────

//     explicit FollowTargetNode()
//         : Node("follow_target",
//                rclcpp::NodeOptions()
//                    .allow_undeclared_parameters(true)
//                    .automatically_declare_parameters_from_overrides(true))
//         , _state(State::Idle)
//         , _has_detection(false)
//         , _no_detection_counter(0)
//         , _hold_altitude(0.0f)
//         , _nav_state(0)
//         , _arming_state(0)
//         // ── CHANGE 3: handoff flag ────────────────────────────────────────
//         , _handoff_triggered(false)
//         // ── END CHANGE 3 ─────────────────────────────────────────────────
//     {
//         loadParameters();

//         // --- Publishers ---
//         _offboard_mode_pub = create_publisher<px4_msgs::msg::OffboardControlMode>(
//             "/fmu/in/offboard_control_mode", rclcpp::QoS(1).best_effort());

//         _trajectory_pub = create_publisher<px4_msgs::msg::TrajectorySetpoint>(
//             "/fmu/in/trajectory_setpoint", rclcpp::QoS(1).best_effort());

//         _vehicle_command_pub = create_publisher<px4_msgs::msg::VehicleCommand>(
//             "/fmu/in/vehicle_command", rclcpp::QoS(1).best_effort());

//         // ── CHANGE 4: publisher to stop GRASP via empty path ─────────────
//         _path_pub = create_publisher<nav_msgs::msg::Path>(
//             "/navsat_utm_path", rclcpp::QoS(10).best_effort());
//         // ── END CHANGE 4 ─────────────────────────────────────────────────

//         // --- Subscribers ---
//         _local_pos_sub = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
//             "/fmu/out/vehicle_local_position",
//             rclcpp::QoS(10).best_effort(),
//             [this](px4_msgs::msg::VehicleLocalPosition::SharedPtr msg) {
//                 _local_pos = *msg;
//             });

//         _attitude_sub = create_subscription<px4_msgs::msg::VehicleAttitude>(
//             "/fmu/out/vehicle_attitude",
//             rclcpp::QoS(10).best_effort(),
//             [this](px4_msgs::msg::VehicleAttitude::SharedPtr msg) {
//                 _attitude = *msg;
//             });

//         _status_sub = create_subscription<px4_msgs::msg::VehicleStatus>(
//             "/fmu/out/vehicle_status",
//             rclcpp::QoS(10).best_effort(),
//             [this](px4_msgs::msg::VehicleStatus::SharedPtr msg) {
//                 _nav_state    = msg->nav_state;
//                 _arming_state = msg->arming_state;
//             });

//         _detection_sub = create_subscription<yolo_msgs::msg::DetectionArray>(
//             _detection_topic,
//             rclcpp::QoS(10).best_effort(),
//             std::bind(&FollowTargetNode::detectionCallback, this, std::placeholders::_1));

//         // --- Main loop timer: 10 Hz ---
//         _timer = create_wall_timer(
//             100ms,
//             std::bind(&FollowTargetNode::timerCallback, this));
//     }

// private:
//     // -----------------------------------------------------------------------
//     // Parameters
//     // -----------------------------------------------------------------------
//     void loadParameters()
//     {
//         _detection_topic        = get_parameter("subscribers.detection_topic").as_string();
//         _takeoff_altitude       = static_cast<float>(get_parameter("flight.takeoff_altitude").as_double());
//         _hover_frames_threshold = get_parameter("detection_loss.hover_frames_threshold").as_int();
//         _yaw_kp                 = static_cast<float>(get_parameter("control.yaw_kp").as_double());
//         _dist_kp                = static_cast<float>(get_parameter("control.distance_kp").as_double());
//         _height_kp              = static_cast<float>(get_parameter("control.height_kp").as_double());
//         _center_x               = static_cast<float>(get_parameter("camera.center_x").as_double());
//         _center_y               = static_cast<float>(get_parameter("camera.center_y").as_double());
//         _desired_size           = static_cast<float>(get_parameter("camera.desired_target_size").as_double());
//         _hover_yaw_rate         = static_cast<float>(get_parameter("setpoint.hover.yaw_rate").as_double());
//         _search_yaw_rate        = static_cast<float>(get_parameter("setpoint.search.yaw_rate").as_double());
//     }

//     // -----------------------------------------------------------------------
//     // Main control loop (100 ms)
//     // -----------------------------------------------------------------------
//     void timerCallback()
//     {
//         // PX4 requires the offboard control mode heartbeat at > 2 Hz always.
//         publishOffboardControlMode();

//         switch (_state) {

//             // ── CHANGE 5: Idle just keeps the heartbeat alive ─────────────
//             // We do NOT arm, do NOT take off, do NOT count setpoints.
//             // GRASP is in control. We wait silently for detectionCallback
//             // to fire and trigger the handoff.
//             case State::Idle:
//                 // No trajectory setpoint published — GRASP owns the vehicle.
//                 break;
//             // ── END CHANGE 5 ─────────────────────────────────────────────

//             case State::Searching:
//                 runSearching();
//                 break;

//             case State::Following:
//                 if (!_has_detection) {
//                     if (_no_detection_counter == 1) {
//                         captureHoldPosition();
//                     }
//                     if (_no_detection_counter < _hover_frames_threshold) {
//                         runHover();
//                         RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
//                             "Target lost – hovering (%d/%d)",
//                             _no_detection_counter, _hover_frames_threshold);
//                     } else {
//                         captureHoldPosition();
//                         _state = State::Searching;
//                         RCLCPP_INFO(get_logger(), "Target lost – switching to Search");
//                     }
//                 }
//                 break;

//             case State::RTL:
//                 runRTL();
//                 break;

//             case State::Done:
//                 break;
//         }
//     }

//     // -----------------------------------------------------------------------
//     // State implementations  (TakingOff removed — unchanged otherwise)
//     // -----------------------------------------------------------------------

//     void captureHoldPosition()
//     {
//         _hold_altitude   = _local_pos.z;
//         _hold_position_x = _local_pos.x;
//         _hold_position_y = _local_pos.y;
//         RCLCPP_INFO(get_logger(),
//             "Hold position captured: x=%.2f y=%.2f z=%.2f (NED)",
//             _hold_position_x, _hold_position_y, _hold_altitude);
//     }

//     void runHover()
//     {
//         px4_msgs::msg::TrajectorySetpoint sp{};
//         sp.timestamp   = getTimestampUs();
//         sp.position[0] = _hold_position_x;
//         sp.position[1] = _hold_position_y;
//         sp.position[2] = _hold_altitude;
//         sp.yawspeed    = static_cast<float>(_hover_yaw_rate);
//         sp.velocity[0] = NAN;
//         sp.velocity[1] = NAN;
//         sp.velocity[2] = NAN;
//         sp.yaw         = NAN;
//         _trajectory_pub->publish(sp);
//     }

//     void runSearching()
//     {
//         if (_has_detection) {
//             captureHoldPosition();
//             _state = State::Following;
//             RCLCPP_INFO(get_logger(), "Target found – switching to Following");
//             return;
//         }

//         px4_msgs::msg::TrajectorySetpoint sp{};
//         sp.timestamp   = getTimestampUs();
//         sp.position[0] = _hold_position_x;
//         sp.position[1] = _hold_position_y;
//         sp.position[2] = _hold_altitude;
//         sp.yawspeed    = static_cast<float>(_search_yaw_rate);
//         sp.velocity[0] = NAN;
//         sp.velocity[1] = NAN;
//         sp.velocity[2] = NAN;
//         sp.yaw         = NAN;
//         _trajectory_pub->publish(sp);
//     }

//     void runRTL()
//     {
//         static bool rtl_sent = false;
//         if (!rtl_sent) {
//             publishVehicleCommand(
//                 px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_RETURN_TO_LAUNCH);
//             rtl_sent = true;
//             RCLCPP_INFO(get_logger(), "RTL command sent");
//         }
//         if (_arming_state == 1) {
//             _state = State::Done;
//             RCLCPP_INFO(get_logger(), "Landed and disarmed – Done");
//         }
//     }

//     // -----------------------------------------------------------------------
//     // Detection callback
//     // -----------------------------------------------------------------------
//     void detectionCallback(const yolo_msgs::msg::DetectionArray::SharedPtr data)
//     {
//         if (data->detections.empty()) {
//             _has_detection = false;
//             _no_detection_counter++;
//             return;
//         }

//         _has_detection        = true;
//         _no_detection_counter = 0;

//         // ── CHANGE 6: on the very first detection, stop GRASP ────────────
//         // Publish an empty path to /navsat_utm_path.
//         // PathControl::path_callback() sees poses.empty() during active
//         // flight and transitions itself to LIMBO (silences all publishers).
//         // We then snapshot the current altitude and jump straight to
//         // Following — no takeoff needed, drone is already airborne.
//         if (!_handoff_triggered) {
//             _handoff_triggered = true;

//             nav_msgs::msg::Path empty_path;
//             empty_path.header.stamp    = get_clock()->now();
//             empty_path.header.frame_id = "map";
//             // poses intentionally left empty
//             _path_pub->publish(empty_path);

//             captureHoldPosition();   // snapshot GRASP's current altitude
//             _state = State::Following;

//             RCLCPP_INFO(get_logger(),
//                 "Target detected — sent empty path to stop GRASP, switching to Following");
//         }
//         // ── END CHANGE 6 ─────────────────────────────────────────────────

//         const auto& target = data->detections[0];

//         float x      = target.bbox.center.position.x;
//         float y      = target.bbox.center.position.y;
//         float size_y = target.bbox.size.y;

//         float qw = _attitude.q[0];
//         float qx = _attitude.q[1];
//         float qy = _attitude.q[2];
//         float qz = _attitude.q[3];
//         float current_yaw = quaternionToYaw(qw, qx, qy, qz);

//         float vbx      = _dist_kp  * (_desired_size - size_y) / _desired_size;
//         float yaw_rate = -_yaw_kp * (_center_x - x) / _center_x;

//         float vx = vbx * std::cos(current_yaw);
//         float vy = vbx * std::sin(current_yaw);

//         RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
//             "Target: %s | vbx: %.2f | x: %.1f y: %.1f | size_y: %.1f",
//             target.id.c_str(), vbx, x, y, size_y);

//         if (_state != State::Following) return;

//         px4_msgs::msg::TrajectorySetpoint sp{};
//         sp.timestamp   = getTimestampUs();
//         sp.velocity[0] = vx;
//         sp.velocity[1] = vy;
//         sp.velocity[2] = 0.0f;
//         sp.position[0] = NAN;
//         sp.position[1] = NAN;
//         sp.position[2] = _hold_altitude;
//         sp.yaw         = NAN;
//         sp.yawspeed    = yaw_rate;
//         _trajectory_pub->publish(sp);
//     }

//     // -----------------------------------------------------------------------
//     // Offboard heartbeat
//     // -----------------------------------------------------------------------
//     void publishOffboardControlMode()
//     {
//         px4_msgs::msg::OffboardControlMode msg{};
//         msg.timestamp    = getTimestampUs();
//         msg.position     = true;
//         msg.velocity     = true;
//         msg.acceleration = false;
//         msg.attitude     = false;
//         msg.body_rate    = false;
//         _offboard_mode_pub->publish(msg);
//     }

//     // -----------------------------------------------------------------------
//     // Vehicle command helper
//     // -----------------------------------------------------------------------
//     void publishVehicleCommand(uint16_t command,
//                                float param1 = NAN,
//                                float param2 = NAN)
//     {
//         px4_msgs::msg::VehicleCommand msg{};
//         msg.timestamp        = getTimestampUs();
//         msg.command          = command;
//         msg.param1           = param1;
//         msg.param2           = param2;
//         msg.target_system    = 1;
//         msg.target_component = 1;
//         msg.source_system    = 1;
//         msg.source_component = 1;
//         msg.from_external    = true;
//         _vehicle_command_pub->publish(msg);
//     }

//     // -----------------------------------------------------------------------
//     // Utility
//     // -----------------------------------------------------------------------
//     uint64_t getTimestampUs()
//     {
//         return static_cast<uint64_t>(
//             get_clock()->now().nanoseconds() / 1000ULL);
//     }

//     // -----------------------------------------------------------------------
//     // Publishers / Subscribers
//     // -----------------------------------------------------------------------
//     rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr  _offboard_mode_pub;
//     rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr   _trajectory_pub;
//     rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr       _vehicle_command_pub;
//     rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr                 _path_pub;  // CHANGE 4

//     rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr _local_pos_sub;
//     rclcpp::Subscription<px4_msgs::msg::VehicleAttitude>::SharedPtr      _attitude_sub;
//     rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr        _status_sub;
//     rclcpp::Subscription<yolo_msgs::msg::DetectionArray>::SharedPtr      _detection_sub;

//     rclcpp::TimerBase::SharedPtr _timer;

//     // -----------------------------------------------------------------------
//     // Cached sensor data
//     // -----------------------------------------------------------------------
//     px4_msgs::msg::VehicleLocalPosition _local_pos{};
//     px4_msgs::msg::VehicleAttitude      _attitude{};

//     // -----------------------------------------------------------------------
//     // State
//     // -----------------------------------------------------------------------
//     State    _state;
//     bool     _has_detection;
//     int      _no_detection_counter;
//     float    _hold_altitude;
//     float    _hold_position_x{0.0f};
//     float    _hold_position_y{0.0f};
//     uint8_t  _nav_state;
//     uint8_t  _arming_state;
//     bool     _handoff_triggered;  // CHANGE 3

//     // ── CHANGE 7: removed _offboard_setpoint_counter and _takeoff_reached ─
//     // They were only used by the TakingOff state which is now gone.
//     // ── END CHANGE 7 ──────────────────────────────────────────────────────

//     // -----------------------------------------------------------------------
//     // Parameters
//     // -----------------------------------------------------------------------
//     std::string _detection_topic;
//     float       _takeoff_altitude;      // kept in case RTL or future use needs it
//     int         _hover_frames_threshold;
//     float       _yaw_kp;
//     float       _dist_kp;
//     float       _height_kp;
//     float       _center_x;
//     float       _center_y;
//     float       _desired_size;
//     float       _hover_yaw_rate;
//     float       _search_yaw_rate;
// };

// // ---------------------------------------------------------------------------
// // main
// // ---------------------------------------------------------------------------
// int main(int argc, char* argv[])
// {
//     rclcpp::init(argc, argv);
//     rclcpp::spin(std::make_shared<FollowTargetNode>());
//     rclcpp::shutdown();
//     return 0;
// }



// // ---------------------------------------------------------------------------



// // #include <rclcpp/rclcpp.hpp>

// // // PX4 message types (from px4_msgs package)
// // #include <px4_msgs/msg/offboard_control_mode.hpp>
// // #include <px4_msgs/msg/trajectory_setpoint.hpp>
// // #include <px4_msgs/msg/vehicle_command.hpp>
// // #include <px4_msgs/msg/vehicle_local_position.hpp>
// // #include <px4_msgs/msg/vehicle_attitude.hpp>
// // #include <px4_msgs/msg/vehicle_status.hpp>

// // // YOLO detections
// // #include <yolo_msgs/msg/detection_array.hpp>

// // #include <Eigen/Geometry>
// // #include <algorithm>
// // #include <cmath>

// // using namespace std::chrono_literals;

// // // ---------------------------------------------------------------------------
// // // Helper: quaternion (w, x, y, z) → yaw (rad, NED convention)
// // // ---------------------------------------------------------------------------
// // static float quaternionToYaw(float w, float x, float y, float z)
// // {
// //     // yaw = atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
// //     return std::atan2(2.0f * (w * z + x * y),
// //                       1.0f - 2.0f * (y * y + z * z));
// // }

// // // ---------------------------------------------------------------------------
// // // FollowTargetNode
// // // ---------------------------------------------------------------------------
// // class FollowTargetNode : public rclcpp::Node
// // {
// // public:
// //     // -----------------------------------------------------------------------
// //     // State machine
// //     // -----------------------------------------------------------------------
// //     enum class State {
// //         Idle,        // waiting to be armed / offboard engaged
// //         TakingOff,
// //         Searching,
// //         Following,
// //         RTL,
// //         Done
// //     };

// //     explicit FollowTargetNode()
// //         : Node("follow_target",
// //                rclcpp::NodeOptions()
// //                    .allow_undeclared_parameters(true)
// //                    .automatically_declare_parameters_from_overrides(true))
// //         , _state(State::Idle)
// //         , _has_detection(false)
// //         , _no_detection_counter(0)
// //         , _hold_altitude(0.0f)
// //         , _offboard_setpoint_counter(0)
// //         , _nav_state(0)
// //         , _arming_state(0)
// //         , _takeoff_reached(false)
// //     {
// //         loadParameters();

// //         // --- Publishers ---
// //         _offboard_mode_pub = create_publisher<px4_msgs::msg::OffboardControlMode>(
// //             "/fmu/in/offboard_control_mode", rclcpp::QoS(1).best_effort());

// //         _trajectory_pub = create_publisher<px4_msgs::msg::TrajectorySetpoint>(
// //             "/fmu/in/trajectory_setpoint", rclcpp::QoS(1).best_effort());

// //         _vehicle_command_pub = create_publisher<px4_msgs::msg::VehicleCommand>(
// //             "/fmu/in/vehicle_command", rclcpp::QoS(1).best_effort());

// //         // --- Subscribers ---
// //         _local_pos_sub = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
// //             "/fmu/out/vehicle_local_position",
// //             rclcpp::QoS(10).best_effort(),
// //             [this](px4_msgs::msg::VehicleLocalPosition::SharedPtr msg) {
// //                 _local_pos = *msg;
// //             });

// //         _attitude_sub = create_subscription<px4_msgs::msg::VehicleAttitude>(
// //             "/fmu/out/vehicle_attitude",
// //             rclcpp::QoS(10).best_effort(),
// //             [this](px4_msgs::msg::VehicleAttitude::SharedPtr msg) {
// //                 _attitude = *msg;
// //             });

// //         _status_sub = create_subscription<px4_msgs::msg::VehicleStatus>(
// //             "/fmu/out/vehicle_status",
// //             rclcpp::QoS(10).best_effort(),
// //             [this](px4_msgs::msg::VehicleStatus::SharedPtr msg) {
// //                 _nav_state    = msg->nav_state;
// //                 _arming_state = msg->arming_state;
// //             });

// //         _detection_sub = create_subscription<yolo_msgs::msg::DetectionArray>(
// //             _detection_topic,
// //             rclcpp::QoS(10).best_effort(),
// //             std::bind(&FollowTargetNode::detectionCallback, this, std::placeholders::_1));

// //         // --- Main loop timer: 10 Hz ---
// //         _timer = create_wall_timer(
// //             100ms,
// //             std::bind(&FollowTargetNode::timerCallback, this));
// //     }

// // private:
// //     // -----------------------------------------------------------------------
// //     // Parameters
// //     // -----------------------------------------------------------------------
// //     void loadParameters()
// //     {
// //         _detection_topic       = get_parameter("subscribers.detection_topic").as_string();
// //         _takeoff_altitude      = static_cast<float>(get_parameter("flight.takeoff_altitude").as_double());
// //         _hover_frames_threshold = get_parameter("detection_loss.hover_frames_threshold").as_int();
// //         _yaw_kp                = static_cast<float>(get_parameter("control.yaw_kp").as_double());
// //         _dist_kp               = static_cast<float>(get_parameter("control.distance_kp").as_double());
// //         _height_kp             = static_cast<float>(get_parameter("control.height_kp").as_double());
// //         _center_x              = static_cast<float>(get_parameter("camera.center_x").as_double());
// //         _center_y              = static_cast<float>(get_parameter("camera.center_y").as_double());
// //         _desired_size          = static_cast<float>(get_parameter("camera.desired_target_size").as_double());
// //         _hover_yaw_rate        = static_cast<float>(get_parameter("setpoint.hover.yaw_rate").as_double());
// //         _search_yaw_rate       = static_cast<float>(get_parameter("setpoint.search.yaw_rate").as_double());
// //     }

// //     // -----------------------------------------------------------------------
// //     // Main control loop (100 ms)
// //     // -----------------------------------------------------------------------
// //     void timerCallback()
// //     {
// //         // PX4 requires the offboard control mode heartbeat at > 2 Hz before
// //         // and throughout offboard flight. Always publish it first.
// //         publishOffboardControlMode();

// //         switch (_state) {

// //             case State::Idle:
// //                 // Stream setpoints for a moment so PX4 accepts OFFBOARD mode.
// //                 publishHoverSetpoint();
// //                 _offboard_setpoint_counter++;
// //                 if (_offboard_setpoint_counter >= 10) {   // ~1 s
// //                     armAndSetOffboard();
// //                     _state = State::TakingOff;
// //                     _takeoff_reached = false;
// //                     RCLCPP_INFO(get_logger(), "Switching to TakingOff");
// //                 }
// //                 break;

// //             case State::TakingOff:
// //                 runTakeoff();
// //                 break;

// //             case State::Searching:
// //                 runSearching();
// //                 break;

// //             case State::Following:
// //                 // Detection callback drives the setpoints.
// //                 // If detection was lost, handle state switch here.
// //                 if (!_has_detection) {
// //                     if (_no_detection_counter == 1) {
// //                         // First tick without detection – snap position immediately
// //                         captureHoldPosition();
// //                     }
// //                     if (_no_detection_counter < _hover_frames_threshold) {
// //                         runHover();
// //                         RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
// //                             "Target lost – hovering (%d/%d)",
// //                             _no_detection_counter, _hover_frames_threshold);
// //                     } else {
// //                         captureHoldPosition();   // snap position before entering search
// //                         _state = State::Searching;
// //                         RCLCPP_INFO(get_logger(), "Target lost – switching to Search");
// //                     }
// //                 }
// //                 break;

// //             case State::RTL:
// //                 runRTL();
// //                 break;

// //             case State::Done:
// //                 // Nothing to do – wait for disarm.
// //                 break;
// //         }
// //     }

// //     // -----------------------------------------------------------------------
// //     // State implementations
// //     // -----------------------------------------------------------------------

// //     // --- Takeoff ---
// //     void runTakeoff()
// //     {
// //         // Command the drone to a fixed NED altitude above home.
// //         // NED z is negative-up, so _takeoff_altitude should be negative (e.g. -5.0).
// //         float target_z = -std::abs(_takeoff_altitude);   // ensure negative

// //         px4_msgs::msg::TrajectorySetpoint sp{};
// //         sp.timestamp    = getTimestampUs();
// //         sp.position[0]  = _local_pos.x;   // hold XY
// //         sp.position[1]  = _local_pos.y;
// //         sp.position[2]  = target_z;
// //         sp.yaw          = _local_pos.heading;
// //         sp.velocity[0]  = NAN;
// //         sp.velocity[1]  = NAN;
// //         sp.velocity[2]  = NAN;
// //         sp.yawspeed     = NAN;
// //         _trajectory_pub->publish(sp);

// //         // Check if close enough to target altitude
// //         float alt_error = std::abs(_local_pos.z - target_z);
// //         if (alt_error < 0.3f && !_takeoff_reached) {
// //             _takeoff_reached = true;
// //             captureHoldPosition();   // snap current position for Search
// //             RCLCPP_INFO(get_logger(), "Takeoff reached – switching to Search");
// //             _state = State::Searching;
// //         }
// //     }

// //     // --- Capture current position as the hold target (called at every transition site) ---
// //     void captureHoldPosition()
// //     {
// //         _hold_altitude   = _local_pos.z;
// //         _hold_position_x = _local_pos.x;
// //         _hold_position_y = _local_pos.y;
// //         RCLCPP_INFO(get_logger(),
// //             "Hold position captured: x=%.2f y=%.2f z=%.2f (NED)",
// //             _hold_position_x, _hold_position_y, _hold_altitude);
// //     }

// //     // --- Hover in place (position already captured at transition site) ---
// //     void runHover()
// //     {
// //         px4_msgs::msg::TrajectorySetpoint sp{};
// //         sp.timestamp   = getTimestampUs();
// //         sp.position[0] = _hold_position_x;
// //         sp.position[1] = _hold_position_y;
// //         sp.position[2] = _hold_altitude;
// //         sp.yawspeed    = static_cast<float>(_hover_yaw_rate);
// //         sp.velocity[0] = NAN;
// //         sp.velocity[1] = NAN;
// //         sp.velocity[2] = NAN;
// //         sp.yaw         = NAN;
// //         _trajectory_pub->publish(sp);
// //     }

// //     // --- Search (yaw rotation in place, position already captured at transition site) ---
// //     void runSearching()
// //     {
// //         // Transition to Following the moment a detection arrives
// //         if (_has_detection) {
// //             captureHoldPosition();   // snapshot altitude for Following
// //             _state = State::Following;
// //             RCLCPP_INFO(get_logger(), "Target found – switching to Following");
// //             return;
// //         }

// //         px4_msgs::msg::TrajectorySetpoint sp{};
// //         sp.timestamp   = getTimestampUs();
// //         sp.position[0] = _hold_position_x;
// //         sp.position[1] = _hold_position_y;
// //         sp.position[2] = _hold_altitude;
// //         sp.yawspeed    = static_cast<float>(_search_yaw_rate);
// //         sp.velocity[0] = NAN;
// //         sp.velocity[1] = NAN;
// //         sp.velocity[2] = NAN;
// //         sp.yaw         = NAN;
// //         _trajectory_pub->publish(sp);
// //     }

// //     // --- RTL ---
// //     void runRTL()
// //     {
// //         // Issue RTL vehicle command once, then wait
// //         static bool rtl_sent = false;
// //         if (!rtl_sent) {
// //             publishVehicleCommand(
// //                 px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_RETURN_TO_LAUNCH);
// //             rtl_sent = true;
// //             RCLCPP_INFO(get_logger(), "RTL command sent");
// //         }
// //         // VehicleStatus::ARMING_STATE_STANDBY == 1
// //         if (_arming_state == 1) {
// //             _state = State::Done;
// //             RCLCPP_INFO(get_logger(), "Landed and disarmed – Done");
// //         }
// //     }

// //     // -----------------------------------------------------------------------
// //     // Detection callback – drives Following setpoints
// //     // -----------------------------------------------------------------------
// //     void detectionCallback(const yolo_msgs::msg::DetectionArray::SharedPtr data)
// //     {
// //         if (data->detections.empty()) {
// //             _has_detection = false;
// //             _no_detection_counter++;
// //             return;
// //         }

// //         _has_detection        = true;
// //         _no_detection_counter = 0;

// //         const auto& target = data->detections[0];

// //         float x      = target.bbox.center.position.x;
// //         float y      = target.bbox.center.position.y;
// //         float size_y = target.bbox.size.y;

// //         // Current yaw from attitude quaternion (w, x, y, z layout in px4_msgs)
// //         float qw = _attitude.q[0];
// //         float qx = _attitude.q[1];
// //         float qy = _attitude.q[2];
// //         float qz = _attitude.q[3];
// //         float current_yaw = quaternionToYaw(qw, qx, qy, qz);

// //         // --- Control law (identical to original) ---
// //         float vbx     = _dist_kp  * (_desired_size - size_y) / _desired_size;
// //         float yaw_rate = -_yaw_kp * (_center_x - x) / _center_x;
// //         // vbz unused – constant-altitude mode
// //         // float vbz  = _height_kp * (_center_y - y) / _center_y;

// //         float vx = vbx * std::cos(current_yaw);
// //         float vy = vbx * std::sin(current_yaw);

// //         RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
// //             "Target: %s | vbx: %.2f | x: %.1f y: %.1f | size_y: %.1f",
// //             target.id.c_str(), vbx, x, y, size_y);

// //         // Only publish if we are actually in Following state
// //         if (_state != State::Following) return;

// //         px4_msgs::msg::TrajectorySetpoint sp{};
// //         sp.timestamp   = getTimestampUs();
// //         sp.velocity[0] = vx;
// //         sp.velocity[1] = vy;
// //         sp.velocity[2] = 0.0f;   // no vertical velocity
// //         sp.position[0] = NAN;
// //         sp.position[1] = NAN;
// //         sp.position[2] = _hold_altitude;   // altitude hold via position Z
// //         sp.yaw         = NAN;
// //         sp.yawspeed    = yaw_rate;
// //         _trajectory_pub->publish(sp);
// //     }

// //     // -----------------------------------------------------------------------
// //     // Offboard heartbeat – must be published before & during offboard mode
// //     // -----------------------------------------------------------------------
// //     void publishOffboardControlMode()
// //     {
// //         px4_msgs::msg::OffboardControlMode msg{};
// //         msg.timestamp          = getTimestampUs();
// //         msg.position           = true;   // we use position Z for altitude
// //         msg.velocity           = true;   // we use velocity XY for tracking
// //         msg.acceleration       = false;
// //         msg.attitude           = false;
// //         msg.body_rate          = false;
// //         _offboard_mode_pub->publish(msg);
// //     }

// //     // A plain hover setpoint used during the pre-arm streaming phase
// //     void publishHoverSetpoint()
// //     {
// //         px4_msgs::msg::TrajectorySetpoint sp{};
// //         sp.timestamp   = getTimestampUs();
// //         sp.position[0] = 0.0f;
// //         sp.position[1] = 0.0f;
// //         sp.position[2] = -std::abs(_takeoff_altitude);
// //         sp.yaw         = 0.0f;
// //         sp.velocity[0] = NAN;
// //         sp.velocity[1] = NAN;
// //         sp.velocity[2] = NAN;
// //         sp.yawspeed    = NAN;
// //         _trajectory_pub->publish(sp);
// //     }

// //     // -----------------------------------------------------------------------
// //     // Vehicle command helpers
// //     // -----------------------------------------------------------------------
// //     void armAndSetOffboard()
// //     {
// //         // 1. Arm
// //         publishVehicleCommand(
// //             px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM,
// //             1.0f);   // param1 = 1.0 → arm
// //         RCLCPP_INFO(get_logger(), "Arm command sent");

// //         // 2. Switch to OFFBOARD flight mode
// //         publishVehicleCommand(
// //             px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE,
// //             1.0f,    // param1: base mode (MAV_MODE_FLAG_CUSTOM_MODE_ENABLED)
// //             6.0f);   // param2: custom mode 6 = OFFBOARD in PX4
// //         RCLCPP_INFO(get_logger(), "OFFBOARD mode command sent");
// //     }

// //     void publishVehicleCommand(uint16_t command,
// //                                float param1 = NAN,
// //                                float param2 = NAN)
// //     {
// //         px4_msgs::msg::VehicleCommand msg{};
// //         msg.timestamp        = getTimestampUs();
// //         msg.command          = command;
// //         msg.param1           = param1;
// //         msg.param2           = param2;
// //         msg.target_system    = 1;
// //         msg.target_component = 1;
// //         msg.source_system    = 1;
// //         msg.source_component = 1;
// //         msg.from_external    = true;
// //         _vehicle_command_pub->publish(msg);
// //     }

// //     // -----------------------------------------------------------------------
// //     // Utility
// //     // -----------------------------------------------------------------------
// //     uint64_t getTimestampUs()
// //     {
// //         return static_cast<uint64_t>(
// //             get_clock()->now().nanoseconds() / 1000ULL);
// //     }

// //     // -----------------------------------------------------------------------
// //     // Publishers / Subscribers
// //     // -----------------------------------------------------------------------
// //     rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr  _offboard_mode_pub;
// //     rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr   _trajectory_pub;
// //     rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr       _vehicle_command_pub;

// //     rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr _local_pos_sub;
// //     rclcpp::Subscription<px4_msgs::msg::VehicleAttitude>::SharedPtr      _attitude_sub;
// //     rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr        _status_sub;
// //     rclcpp::Subscription<yolo_msgs::msg::DetectionArray>::SharedPtr      _detection_sub;

// //     rclcpp::TimerBase::SharedPtr _timer;

// //     // -----------------------------------------------------------------------
// //     // Cached sensor data
// //     // -----------------------------------------------------------------------
// //     px4_msgs::msg::VehicleLocalPosition _local_pos{};
// //     px4_msgs::msg::VehicleAttitude      _attitude{};

// //     // -----------------------------------------------------------------------
// //     // State
// //     // -----------------------------------------------------------------------
// //     State    _state;
// //     bool     _has_detection;
// //     int      _no_detection_counter;
// //     float    _hold_altitude;
// //     float    _hold_position_x{0.0f};
// //     float    _hold_position_y{0.0f};
// //     int      _offboard_setpoint_counter;
// //     uint8_t  _nav_state;
// //     uint8_t  _arming_state;
// //     bool     _takeoff_reached;

// //     // -----------------------------------------------------------------------
// //     // Parameters
// //     // -----------------------------------------------------------------------
// //     std::string _detection_topic;
// //     float       _takeoff_altitude;
// //     int         _hover_frames_threshold;
// //     float       _yaw_kp;
// //     float       _dist_kp;
// //     float       _height_kp;
// //     float       _center_x;
// //     float       _center_y;
// //     float       _desired_size;
// //     float       _hover_yaw_rate;
// //     float       _search_yaw_rate;
// // };

// // // ---------------------------------------------------------------------------
// // // main
// // // ---------------------------------------------------------------------------
// // int main(int argc, char* argv[])
// // {
// //     rclcpp::init(argc, argv);
// //     rclcpp::spin(std::make_shared<FollowTargetNode>());
// //     rclcpp::shutdown();
// //     return 0;
// // }
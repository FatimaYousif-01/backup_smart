



#include <rclcpp/rclcpp.hpp>
#include <px4_ros2/control/setpoint_types/experimental/trajectory.hpp>
#include <px4_ros2/components/mode_executor.hpp>
#include <yolo_msgs/msg/detection_array.hpp>

#include <px4_ros2/odometry/attitude.hpp>
#include <px4_ros2/odometry/local_position.hpp>
#include <Eigen/Geometry>
#include <algorithm>

using namespace std::chrono_literals;

static const std::string kModeName = "follow_target";

// ---------------------------------------------------------------------------
// Lightweight struct that mirrors Python's Detected_Object
// ---------------------------------------------------------------------------
struct DetectedObject
{
    std::string id;
    float center_x{0.f}, center_y{0.f};
    float size_x{0.f}, size_y{0.f};

    void update(const std::string& new_id, float cx, float cy, float sx, float sy)
    {
        id = new_id; center_x = cx; center_y = cy; size_x = sx; size_y = sy;
    }
};

// ---------------------------------------------------------------------------
// IoU helper — each bbox described as (center_x, center_y, size_x, size_y)
// ---------------------------------------------------------------------------
static float calculateIoU(float cx1, float cy1, float sx1, float sy1,
                           float cx2, float cy2, float sx2, float sy2)
{
    float x1_min = cx1 - sx1 / 2.f,  x1_max = cx1 + sx1 / 2.f;
    float y1_min = cy1 - sy1 / 2.f,  y1_max = cy1 + sy1 / 2.f;
    float x2_min = cx2 - sx2 / 2.f,  x2_max = cx2 + sx2 / 2.f;
    float y2_min = cy2 - sy2 / 2.f,  y2_max = cy2 + sy2 / 2.f;

    float inter_w = std::max(0.f, std::min(x1_max, x2_max) - std::max(x1_min, x2_min));
    float inter_h = std::max(0.f, std::min(y1_max, y2_max) - std::max(y1_min, y2_min));
    float inter   = inter_w * inter_h;
    if (inter <= 0.f) return 0.f;

    float union_area = sx1 * sy1 + sx2 * sy2 - inter;
    return (union_area > 0.f) ? inter / union_area : 0.f;
}

// ---------------------------------------------------------------------------

class FollowTarget : public px4_ros2::ModeBase
{
public:
    explicit FollowTarget(rclcpp::Node& node)
        : px4_ros2::ModeBase(node, kModeName)
        , _node(node)
        , _has_detection(false)
        , _no_detection_counter(0)
        , _hold_altitude(0.f)
        , _altitude_locked(false)
        , _target_id("")
    {
        loadParameters();

        _trajectory_setpoint    = std::make_shared<px4_ros2::TrajectorySetpointType>(*this);
        _vehicle_attitude       = std::make_shared<px4_ros2::OdometryAttitude>(*this);
        _vehicle_local_position = std::make_shared<px4_ros2::OdometryLocalPosition>(*this);

        _detection_sub = _node.create_subscription<yolo_msgs::msg::DetectionArray>(
            _detection_topic,
            rclcpp::QoS(10).best_effort(),
            std::bind(&FollowTarget::detectionCallback, this, std::placeholders::_1));
    }

    void onActivate()   override { RCLCPP_INFO(_node.get_logger(), "Mode Activated !!!"); }
    void onDeactivate() override { RCLCPP_INFO(_node.get_logger(), "Mode Deactivated !!!"); }
    void updateSetpoint(float /*dt_s*/) override { }

    // --- accessors used by executor -----------------------------------------
    bool hasDetection()          const { return _has_detection; }
    int  getNoDetectionCounter() const { return _no_detection_counter; }
    int  getHoverFramesThreshold() const { return _hover_frames_threshold; }
    float getTakeoffAltitude()   const { return _takeoff_altitude; }

    void resetNoDetectionCounter() { _no_detection_counter = 0; }
    void resetAltitudeLock()       { _altitude_locked = false; }

    // ---- hover: hold position + altitude -----------------------------------
    void hoverMode()
    {
        lockAltitudeAndPosition("Hover");

        px4_ros2::TrajectorySetpoint setpoint;
        setpoint.withHorizontalPosition(_hold_position_xy)
                .withPositionZ(_hold_altitude)
                .withYawRate(_hover_yaw_rate);

        _trajectory_setpoint->update(setpoint);
    }

    // ---- search: hold position + altitude, rotate to scan -----------------
    void searchMode()
    {
        lockAltitudeAndPosition("Search");

        px4_ros2::TrajectorySetpoint setpoint;
        setpoint.withHorizontalPosition(_hold_position_xy)
                .withPositionZ(_hold_altitude)
                .withYawRate(_search_yaw_rate);

        _trajectory_setpoint->update(setpoint);
    }

private:
    // -----------------------------------------------------------------------
    // Lock altitude + XY position once on mode entry
    // -----------------------------------------------------------------------
    void lockAltitudeAndPosition(const char* mode_name)
    {
        if (_altitude_locked) return;

        _hold_altitude    = _vehicle_local_position->positionNed().z();
        _hold_position_xy = Eigen::Vector2f(
            _vehicle_local_position->positionNed().x(),
            _vehicle_local_position->positionNed().y());
        _altitude_locked  = true;

        RCLCPP_INFO(_node.get_logger(),
            "%s mode - altitude locked at %.2f m (NED)", mode_name, _hold_altitude);
    }

    // -----------------------------------------------------------------------
    // Target tracking + reacquisition
    //
    // Step 1: direct ID match  →  primary target still visible, fast path.
    // Step 2: IoU fallback     →  target changed ID, try to re-match by
    //                             overlap with the last-known bounding box.
    //
    // Returns true when a usable target is found; fills out_* with its data.
    // -----------------------------------------------------------------------
    bool updateObjects(const yolo_msgs::msg::DetectionArray::SharedPtr& data,
                       float& out_x, float& out_y, float& out_size_y, std::string& out_id)
    {
        // --- Step 1: direct ID match ----------------------------------------
        for (const auto& det : data->detections) {
            if (det.id == _target_id) {
                out_x      = det.bbox.center.position.x;
                out_y      = det.bbox.center.position.y;
                out_size_y = det.bbox.size.y;
                out_id     = det.id;

                // Keep last-known position up to date for future IoU fallback
                _last_known_target.update(det.id,
                    det.bbox.center.position.x, det.bbox.center.position.y,
                    det.bbox.size.x, det.bbox.size.y);

                return true;
            }
        }

        // --- Step 2: IoU reacquisition --------------------------------------
        if (_last_known_target.id.empty()) return false;

        // Expand the last-known bbox slightly to tolerate some movement
        const float exp_cx = _last_known_target.center_x;
        const float exp_cy = _last_known_target.center_y;
        const float exp_sx = _last_known_target.size_x + 150.f;
        const float exp_sy = _last_known_target.size_y + 100.f;

        float best_iou = 0.1f;   // minimum acceptable overlap
        const yolo_msgs::msg::Detection* best = nullptr;

        for (const auto& det : data->detections) {
            float iou = calculateIoU(
                det.bbox.center.position.x, det.bbox.center.position.y,
                det.bbox.size.x + 150.f,   det.bbox.size.y + 100.f,
                exp_cx, exp_cy, exp_sx, exp_sy);

            if (iou > best_iou) { best_iou = iou; best = &det; }
        }

        if (!best) return false;

        RCLCPP_INFO(_node.get_logger(),
            "Target reacquired via IoU=%.3f | old_id=%s -> new_id=%s",
            best_iou, _target_id.c_str(), best->id.c_str());

        _target_id = best->id;
        _last_known_target.update(best->id,
            best->bbox.center.position.x, best->bbox.center.position.y,
            best->bbox.size.x, best->bbox.size.y);

        out_x      = best->bbox.center.position.x;
        out_y      = best->bbox.center.position.y;
        out_size_y = best->bbox.size.y;
        out_id     = best->id;
        return true;
    }

    // -----------------------------------------------------------------------

    void detectionCallback(const yolo_msgs::msg::DetectionArray::SharedPtr data)
    {
        if (data->detections.empty()) {
            _has_detection = false;
            _no_detection_counter++;
            return;
        }


        
        // Seed target ID on very first detection
        if (_target_id.empty()) {
            _target_id = data->detections[0].id;
            RCLCPP_INFO(_node.get_logger(), "Initial target ID: %s", _target_id.c_str());
        }

        float x = 0.f, y = 0.f, size_y = 0.f;
        std::string id;

        if (!updateObjects(data, x, y, size_y, id)) {
            _has_detection = false;
            _no_detection_counter++;
            return;
        }



        _has_detection        = true;
        _no_detection_counter = 0;

        float current_yaw = px4_ros2::quaternionToYaw(_vehicle_attitude->attitude());

        float vbx      = _dist_kp   * (_desired_size - size_y) / _desired_size;
        float vbz      = _height_kp * (_center_y - y)          / _center_y;
        float yaw_rate = -_yaw_kp   * (_center_x - x)          / _center_x;

        float vx = vbx * std::cos(current_yaw);
        float vy = vbx * std::sin(current_yaw);

        RCLCPP_INFO_THROTTLE(_node.get_logger(), *_node.get_clock(), 500,
            "Target ID: %s | vbx: %.2f | x: %.1f y: %.1f | size_y: %.1f | desired_size: %.1f",
            id.c_str(), vbx, x, y, size_y, _desired_size);

        _trajectory_setpoint->update(
            Eigen::Vector3f(vx, vy, vbz),
            {}, {}, yaw_rate);
    }

    // -----------------------------------------------------------------------

    void loadParameters()
    {
        _detection_topic       = _node.get_parameter("subscribers.detection_topic").as_string();
        _takeoff_altitude      = _node.get_parameter("flight.takeoff_altitude").as_double();
        _hover_frames_threshold= _node.get_parameter("detection_loss.hover_frames_threshold").as_int();
        _yaw_kp                = _node.get_parameter("control.yaw_kp").as_double();
        _dist_kp               = _node.get_parameter("control.distance_kp").as_double();
        _height_kp             = _node.get_parameter("control.height_kp").as_double();
        _center_x              = _node.get_parameter("camera.center_x").as_double();
        _center_y              = _node.get_parameter("camera.center_y").as_double();
        _desired_size          = _node.get_parameter("camera.desired_target_size").as_double();
        _hover_yaw_rate        = _node.get_parameter("setpoint.hover.yaw_rate").as_double();
        _search_yaw_rate       = _node.get_parameter("setpoint.search.yaw_rate").as_double();
    }

    // ---- members -----------------------------------------------------------
    rclcpp::Node& _node;
    rclcpp::Subscription<yolo_msgs::msg::DetectionArray>::SharedPtr _detection_sub;

    std::shared_ptr<px4_ros2::TrajectorySetpointType>  _trajectory_setpoint;
    std::shared_ptr<px4_ros2::OdometryAttitude>        _vehicle_attitude;
    std::shared_ptr<px4_ros2::OdometryLocalPosition>   _vehicle_local_position;

    bool            _has_detection;
    int             _no_detection_counter;
    float           _hold_altitude;
    bool            _altitude_locked;
    Eigen::Vector2f _hold_position_xy;

    // Reacquisition state — just these two are needed
    std::string    _target_id;
    DetectedObject _last_known_target;

    // Parameters loaded from YAML
    std::string _detection_topic;
    float _takeoff_altitude;
    int   _hover_frames_threshold;
    float _yaw_kp, _dist_kp, _height_kp;
    float _center_x, _center_y, _desired_size;
    float _hover_yaw_rate, _search_yaw_rate;
};

// ===========================================================================

class FollowTargetExecutor : public px4_ros2::ModeExecutorBase
{
public:
    explicit FollowTargetExecutor(px4_ros2::ModeBase& owned_mode)
        : ModeExecutorBase(owned_mode.node(), px4_ros2::ModeExecutorBase::Settings{}, owned_mode, "")
        , _node(owned_mode.node())
        , _mode(dynamic_cast<FollowTarget&>(owned_mode))
    {
        _timer = _node.create_wall_timer(
            100ms,
            std::bind(&FollowTargetExecutor::checkMode, this));
    }

    enum class State { TakingOff, Searching, Following, RTL, Done };

    void onActivate() override
    {
        _state = State::TakingOff;
        runState(State::TakingOff, px4_ros2::Result::Success);
    }

    void onDeactivate(DeactivateReason /*reason*/) override { }

    void runState(State state, px4_ros2::Result result)
    {
        if (result != px4_ros2::Result::Success) {
            RCLCPP_ERROR(_node.get_logger(), "State failed, going to RTL");
            runState(State::RTL, px4_ros2::Result::Success);
            return;
        }

        _state = state;

        switch (state) {
            case State::TakingOff:
                RCLCPP_INFO(_node.get_logger(), "Takeoff");
                takeoff([this](px4_ros2::Result r) {
                    runState(State::Searching, r);
                }, _mode.getTakeoffAltitude());
                break;

            case State::Searching:
                RCLCPP_INFO(_node.get_logger(), "Searching");
                scheduleMode(ownedMode().id(), [](px4_ros2::Result) {});
                break;

            case State::Following:
                RCLCPP_INFO(_node.get_logger(), "Following");
                break;

            case State::RTL:
                RCLCPP_INFO(_node.get_logger(), "RTL");
                rtl([this](px4_ros2::Result r) {
                    runState(State::Done, r);
                });
                break;

            case State::Done:
                waitUntilDisarmed([this](px4_ros2::Result /*r*/) {
                    RCLCPP_INFO(_node.get_logger(), "Complete");
                });
                break;
        }
    }

private:
    void checkMode()
    {
        if (_state != State::Searching && _state != State::Following) return;

        const bool has_target         = _mode.hasDetection();
        const int  no_detect_count    = _mode.getNoDetectionCounter();
        const int  hover_threshold    = _mode.getHoverFramesThreshold();

        if (_state == State::Searching && has_target) {
            _state = State::Following;
            _mode.resetAltitudeLock();
            RCLCPP_INFO(_node.get_logger(), "Target found! Transitioning to Following");
        }
        else if (_state == State::Following && !has_target) {
            if (no_detect_count < hover_threshold) {
                _mode.hoverMode();
                RCLCPP_INFO_THROTTLE(_node.get_logger(), *_node.get_clock(), 2000,
                    "Target lost — hovering (%d/%d)", no_detect_count, hover_threshold);
            } else {
                _state = State::Searching;
                _mode.resetAltitudeLock();
                RCLCPP_INFO(_node.get_logger(), "Switching to search mode");
            }
        }

        if (_state == State::Searching) {
            _mode.searchMode();
        }
    }

    rclcpp::Node&            _node;
    FollowTarget&            _mode;
    State                    _state{State::TakingOff};
    rclcpp::TimerBase::SharedPtr _timer;
};

// ===========================================================================

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);

    rclcpp::NodeOptions options;
    options.allow_undeclared_parameters(true);
    options.automatically_declare_parameters_from_overrides(true);

    auto node     = std::make_shared<rclcpp::Node>(kModeName, options);
    auto mode     = std::make_shared<FollowTarget>(*node);
    auto executor = std::make_shared<FollowTargetExecutor>(*mode);

    executor->doRegister();

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

































// ---------------------------------------------------------------------------

// #include <rclcpp/rclcpp.hpp>
// #include <px4_ros2/control/setpoint_types/experimental/trajectory.hpp>
// #include <px4_ros2/components/mode_executor.hpp>
// #include <yolo_msgs/msg/detection_array.hpp>

// #include <px4_ros2/odometry/attitude.hpp>
// #include <px4_ros2/odometry/local_position.hpp>
// #include <Eigen/Geometry>
// #include <algorithm>
// #include <unordered_map>

// using namespace std::chrono_literals;

// static const std::string kModeName = "follow_target";

// // ---------------------------------------------------------------------------
// // Lightweight struct that mirrors Python's Detected_Object
// // ---------------------------------------------------------------------------
// struct DetectedObject
// {
//     std::string id;
//     float center_x{0.f}, center_y{0.f};
//     float size_x{0.f}, size_y{0.f};

//     void update(const std::string& new_id, float cx, float cy, float sx, float sy)
//     {
//         id = new_id; center_x = cx; center_y = cy; size_x = sx; size_y = sy;
//     }
// };

// // ---------------------------------------------------------------------------
// // IoU helper  (same logic as Python calculate_iou)
// // Each bbox is described as (center_x, center_y, size_x, size_y)
// // ---------------------------------------------------------------------------
// static float calculateIoU(float cx1, float cy1, float sx1, float sy1,
//                            float cx2, float cy2, float sx2, float sy2)
// {
//     float x1_min = cx1 - sx1 / 2.f,  x1_max = cx1 + sx1 / 2.f;
//     float y1_min = cy1 - sy1 / 2.f,  y1_max = cy1 + sy1 / 2.f;
//     float x2_min = cx2 - sx2 / 2.f,  x2_max = cx2 + sx2 / 2.f;
//     float y2_min = cy2 - sy2 / 2.f,  y2_max = cy2 + sy2 / 2.f;

//     float inter_w = std::max(0.f, std::min(x1_max, x2_max) - std::max(x1_min, x2_min));
//     float inter_h = std::max(0.f, std::min(y1_max, y2_max) - std::max(y1_min, y2_min));
//     float inter   = inter_w * inter_h;
//     if (inter <= 0.f) return 0.f;

//     float union_area = sx1 * sy1 + sx2 * sy2 - inter;
//     return (union_area > 0.f) ? inter / union_area : 0.f;
// }

// // ---------------------------------------------------------------------------

// class FollowTarget : public px4_ros2::ModeBase
// {
// public:
//     explicit FollowTarget(rclcpp::Node& node)
//         : px4_ros2::ModeBase(node, kModeName)
//         , _node(node)
//         , _has_detection(false)
//         , _no_detection_counter(0)
//         , _hold_altitude(-0.0f)  // Default altitude (NED frame)
//         , _altitude_locked(false)
//         // --- reacquisition state ---
//         , _target_id("")
//         , _target_lost(false)
//         , _lost_counter(0)
//         , _lost_counter_max(10)   // mirror Python's initial counter = 10
//     {

//         loadParameters();

//         _trajectory_setpoint = std::make_shared<px4_ros2::TrajectorySetpointType>(*this);
//         _vehicle_attitude = std::make_shared<px4_ros2::OdometryAttitude>(*this);
//         _vehicle_local_position = std::make_shared<px4_ros2::OdometryLocalPosition>(*this);
        
//         _detection_sub = _node.create_subscription<yolo_msgs::msg::DetectionArray>(
//             _detection_topic, 
//             rclcpp::QoS(10).best_effort(),
//             std::bind(&FollowTarget::detectionCallback, this, std::placeholders::_1));
//     }

//     void onActivate() override 
//     { 
//         RCLCPP_INFO(_node.get_logger(), "Mode Activated !!!"); 
//     }
    
//     void onDeactivate() override 
//     {   
//         RCLCPP_INFO(_node.get_logger(), "Mode Deactivated !!!"); 
//     }
    
//     void updateSetpoint(float /*dt_s*/) override { }

//     bool hasDetection() const { return _has_detection; }
    
//     int getNoDetectionCounter() const { return _no_detection_counter; }
//     void resetNoDetectionCounter() { _no_detection_counter = 0; }
    
//     void resetAltitudeLock() { _altitude_locked = false; }
    

//     int getHoverFramesThreshold() const { return _hover_frames_threshold; }
//     float getTakeoffAltitude() const { return _takeoff_altitude; }


//     void hoverMode()
//     {
//         // Only capture altitude once when entering hover mode
//         if (!_altitude_locked) {
//             _hold_altitude = _vehicle_local_position->positionNed().z();
//             _hold_position_xy = Eigen::Vector2f(
//                     _vehicle_local_position->positionNed().x(),
//                     _vehicle_local_position->positionNed().y()
//                 );

//             _altitude_locked = true;
//             RCLCPP_INFO(_node.get_logger(), "Hover mode - Altitude locked at: %f m (NED)", _hold_altitude);
//         }

//         // Hover in place - hold position and altitude
//         px4_ros2::TrajectorySetpoint setpoint;
//         setpoint.withHorizontalPosition(_hold_position_xy)
//                 .withPositionZ(_hold_altitude)
//                 .withYawRate(_hover_yaw_rate);
        
//         _trajectory_setpoint->update(setpoint);
//     }

//     void searchMode()
//     {
//         // Only capture altitude once when entering search mode
//         if (!_altitude_locked) {
//             _hold_altitude = _vehicle_local_position->positionNed().z();
//             _hold_position_xy = Eigen::Vector2f(
//                     _vehicle_local_position->positionNed().x(),
//                     _vehicle_local_position->positionNed().y()
//                 );

//             _altitude_locked = true;
//             RCLCPP_INFO(_node.get_logger(), "Search mode - Altitude locked at: %f m (NED)", _hold_altitude);
//         }

//         // Hold position and rotate to search
//         px4_ros2::TrajectorySetpoint setpoint;
//         setpoint.withHorizontalPosition(_hold_position_xy)
//                 .withPositionZ(_hold_altitude)
//                 .withYawRate(_search_yaw_rate);  // Yaw rate for rotation
        
//         _trajectory_setpoint->update(setpoint);
//     }

// private:
//   void loadParameters()
//     {
//         // Load subscriber settings
//         _detection_topic = _node.get_parameter("subscribers.detection_topic").as_string();
       
//         // Load flight parameters
//         _takeoff_altitude = _node.get_parameter("flight.takeoff_altitude").as_double();

//           // Load detection loss handling
//         _hover_frames_threshold = _node.get_parameter("detection_loss.hover_frames_threshold").as_int();

//         // Load control gains
//         _yaw_kp = _node.get_parameter("control.yaw_kp").as_double();
//         _dist_kp = _node.get_parameter("control.distance_kp").as_double();
//         _height_kp = _node.get_parameter("control.height_kp").as_double();

//         // Load camera parameters
//         _center_x = _node.get_parameter("camera.center_x").as_double();
//         _center_y = _node.get_parameter("camera.center_y").as_double();
//         _desired_size = _node.get_parameter("camera.desired_target_size").as_double();

//         // Load setpoint parameters - hover
//         _hover_velocity_x = _node.get_parameter("setpoint.hover.velocity_x").as_double();
//         _hover_velocity_y = _node.get_parameter("setpoint.hover.velocity_y").as_double();
//         _hover_velocity_z = _node.get_parameter("setpoint.hover.velocity_z").as_double();
//         _hover_yaw_rate = _node.get_parameter("setpoint.hover.yaw_rate").as_double();

//         // Load setpoint parameters - search
//         _search_velocity_x = _node.get_parameter("setpoint.search.velocity_x").as_double();
//         _search_velocity_y = _node.get_parameter("setpoint.search.velocity_y").as_double();
//         _search_velocity_z = _node.get_parameter("setpoint.search.velocity_z").as_double();
//         _search_yaw_rate = _node.get_parameter("setpoint.search.yaw_rate").as_double();
//     }

//     // -----------------------------------------------------------------------
//     // Update_Objects — ported from Python without Kalman filter.
//     //
//     // Returns true when a usable target bbox was found (either the primary
//     // target was present, or a good IoU re-match was found).
//     // Fills out_x, out_y, out_size_y, out_id with the bbox to track.
//     // -----------------------------------------------------------------------
//     bool updateObjects(const yolo_msgs::msg::DetectionArray::SharedPtr& data,
//                        bool target_found,
//                        float& out_x, float& out_y, float& out_size_y, std::string& out_id)
//     {
//         // ---- lost-counter bookkeeping (mirrors Python lost_counter) --------
//         if (!target_found) {
//             if (!_target_lost) {
//                 _target_lost    = true;
//                 _lost_counter   = _lost_counter_max;   // start counting down
//                 RCLCPP_INFO(_node.get_logger(),
//                     "START LOST COUNTER (target_id=%s, counter=%d)",
//                     _target_id.c_str(), _lost_counter);
//             } else {
//                 if (_lost_counter > 0) --_lost_counter;   // decrement each call
//             }
//         } else {
//             _target_lost  = false;
//             _lost_counter = _lost_counter_max;
//             RCLCPP_DEBUG(_node.get_logger(), "target found, RESET COUNTER");
//         }

//         // Grab last-known position of our target from _detected_objects
//         DetectedObject* my_target = findObject(_target_id);

//         // Expanded bbox used for IoU matching when target is lost
//         float mt_cx_exp = 0.f, mt_cy_exp = 0.f, mt_sx_exp = 0.f, mt_sy_exp = 0.f;
//         if (!target_found && my_target) {
//             mt_cx_exp = my_target->center_x;
//             mt_cy_exp = my_target->center_y;
//             mt_sx_exp = my_target->size_x + 150.f;
//             mt_sy_exp = my_target->size_y + 100.f;
//         }

//         // ---- best-match tracking (IoU) for ID-switch / reacquisition ------
//         float        best_match_value = 0.f;
//         const yolo_msgs::msg::Detection* best_detection = nullptr;
//         std::string  best_id;

//         bool output_found = false;

//         for (const auto& detection : data->detections)
//         {
//             const std::string id = detection.id;
//             const float cx   = detection.bbox.center.position.x;
//             const float cy   = detection.bbox.center.position.y;
//             const float sx   = detection.bbox.size.x;
//             const float sy   = detection.bbox.size.y;

//             DetectedObject* existing = findObject(id);

//             if (existing) {
//                 // Update existing object
//                 existing->update(id, cx, cy, sx, sy);

//                 if (id == _target_id) {
//                     // Primary target is still being tracked — fill output
//                     out_x      = cx;
//                     out_y      = cy;
//                     out_size_y = sy;
//                     out_id     = id;
//                     _target_lost = false;
//                     output_found = true;
//                 }
//             } else {
//                 if (id == "0" || id.empty()) continue;   // skip invalid IDs

//                 if (target_found) {
//                     // New object, simply register it
//                     _detected_objects.push_back({id, cx, cy, sx, sy});
//                 } else {
//                     // Target is lost — check if this new detection matches via IoU
//                     _detected_objects.push_back({id, cx, cy, sx, sy});

//                     if (my_target) {
//                         float iou = calculateIoU(cx, cy, sx + 150.f, sy + 100.f,
//                                                  mt_cx_exp, mt_cy_exp, mt_sx_exp, mt_sy_exp);
//                         if (iou > best_match_value) {
//                             best_match_value = iou;
//                             best_detection   = &detection;
//                             best_id          = id;
//                         }
//                     }
//                 }
//             }
//         }

//         // ---- post-loop: attempt reacquisition via best IoU match -----------
//         if (!target_found && best_detection != nullptr) {
//             if (best_match_value > 0.1f) {
//                 RCLCPP_INFO(_node.get_logger(),
//                     "TARGET REDETECTED via IoU=%.3f | old_id=%s -> new_id=%s",
//                     best_match_value, _target_id.c_str(), best_id.c_str());

//                 // Mark the old target entry as stale (id=999 mirrors Python)
//                 if (my_target) my_target->update("999", 0.f, 0.f, 0.f, 0.f);

//                 // Update our target to the re-matched detection
//                 _target_id   = best_id;
//                 DetectedObject* new_obj = findObject(_target_id);
//                 if (new_obj) {
//                     new_obj->update(best_id,
//                                     best_detection->bbox.center.position.x,
//                                     best_detection->bbox.center.position.y,
//                                     best_detection->bbox.size.x,
//                                     best_detection->bbox.size.y);
//                 }
//                 _target_lost  = false;
//                 _lost_counter = _lost_counter_max;

//                 out_x      = best_detection->bbox.center.position.x;
//                 out_y      = best_detection->bbox.center.position.y;
//                 out_size_y = best_detection->bbox.size.y;
//                 out_id     = best_id;
//                 output_found = true;
//             } else {
//                 RCLCPP_DEBUG(_node.get_logger(),
//                     "No suitable IoU match (best=%.3f)", best_match_value);
//             }
//         }

//         return output_found;
//     }

//     // -----------------------------------------------------------------------

//     void detectionCallback(const yolo_msgs::msg::DetectionArray::SharedPtr data)
//     {
//         if (data->detections.empty()) {
//             _has_detection = false;
//             _no_detection_counter++;

//             // Still run updateObjects so the lost counter ticks forward
//             float dummy_x, dummy_y, dummy_sy; std::string dummy_id;
//             updateObjects(data, false, dummy_x, dummy_y, dummy_sy, dummy_id);
//             return;
//         }

//         // ---- seed target_id on very first detection ----------------------
//         if (_target_id.empty()) {
//             _target_id = data->detections[0].id;
//             RCLCPP_INFO(_node.get_logger(), "Initial target ID set to: %s", _target_id.c_str());
//         }

//         // Check if primary target is present in this frame
//         bool target_in_frame = false;
//         for (const auto& det : data->detections) {
//             if (det.id == _target_id) { target_in_frame = true; break; }
//         }

//         // Run full object-tracking + reacquisition logic
//         float x = 0.f, y = 0.f, size_y = 0.f;
//         std::string id;
//         bool usable = updateObjects(data, target_in_frame, x, y, size_y, id);

//         if (!usable) {
//             _has_detection = false;
//             _no_detection_counter++;
//             return;
//         }

//         _has_detection = true;
//         _no_detection_counter = 0;

//         float current_yaw = px4_ros2::quaternionToYaw(_vehicle_attitude->attitude());

//         float vbx = _dist_kp * (_desired_size - size_y) / _desired_size;
//         float vbz = _height_kp * (_center_y - y) / _center_y;

//         RCLCPP_INFO_THROTTLE(_node.get_logger(), *_node.get_clock(), 500,
//             "Target ID: %s | vbx: %.2f | x: %.1f y: %.1f | size_y: %.1f | desired_size: %.1f",
//             id.c_str(), vbx, x, y, size_y, _desired_size);

//         float yaw_rate = -_yaw_kp * (_center_x - x) / _center_x;

//         float vx = vbx * std::cos(current_yaw);
//         float vy = vbx * std::sin(current_yaw);

//         // FOR KEEPING THE TARGET CENTERED ------------(BOTH VERTICAL AND HORIZONTAL)
//         _trajectory_setpoint->update(
//             Eigen::Vector3f(vx, vy, vbz),   
//             {},
//             {},
//             yaw_rate
//         );

        
//         // for CONSTANT HEIGHT
//         // px4_ros2::TrajectorySetpoint setpoint;
//         // setpoint.withVelocity(Eigen::Vector3f(vx, vy, 0.0f))  // Horizontal velocities, zero vertical
//         //         .withPositionZ(_hold_altitude)                  // Explicit altitude hold
//         //         .withYawRate(yaw_rate);

//         // _trajectory_setpoint->update(setpoint);
//     }

//     // ---- tiny helper: linear search through _detected_objects --------------
//     DetectedObject* findObject(const std::string& id)
//     {
//         for (auto& obj : _detected_objects) {
//             if (obj.id == id) return &obj;
//         }
//         return nullptr;
//     }

//     rclcpp::Node& _node;
//     rclcpp::Subscription<yolo_msgs::msg::DetectionArray>::SharedPtr _detection_sub;
    
//     std::shared_ptr<px4_ros2::TrajectorySetpointType> _trajectory_setpoint;
//     std::shared_ptr<px4_ros2::OdometryAttitude> _vehicle_attitude;
//     std::shared_ptr<px4_ros2::OdometryLocalPosition> _vehicle_local_position;
//     Eigen::Vector2f _hold_position_xy;
    
//     bool _has_detection;
//     int _no_detection_counter;
//     float _hold_altitude;  // Altitude to maintain (NED frame)
//     bool _altitude_locked;  // Flag to prevent continuous altitude updates

//     // ---- reacquisition state -----------------------------------------------
//     std::string _target_id;                      // ID of the currently tracked target
//     std::vector<DetectedObject> _detected_objects; // registry of all seen objects
//     bool _target_lost;                           // true once we start a lost countdown
//     int  _lost_counter;                          // counts down to 0 (mirrors Python)
//     int  _lost_counter_max;                      // reset value (10 by default)

//     // Parameters loaded from YAML
//     std::string _detection_topic;
//     float _takeoff_altitude;
//     int _hover_frames_threshold;
//     float _yaw_kp;
//     float _dist_kp;
//     float _height_kp;
//     float _center_x;
//     float _center_y;
//     float _desired_size;
    
//     float _hover_velocity_x, _hover_velocity_y, _hover_velocity_z, _hover_yaw_rate;
//     float _search_velocity_x, _search_velocity_y, _search_velocity_z, _search_yaw_rate;
// };

// class FollowTargetExecutor : public px4_ros2::ModeExecutorBase
// {
// public:
//     explicit FollowTargetExecutor(px4_ros2::ModeBase& owned_mode)
//         : ModeExecutorBase(owned_mode.node(), px4_ros2::ModeExecutorBase::Settings{}, owned_mode, "")
//         , _node(owned_mode.node())
//         , _mode(dynamic_cast<FollowTarget&>(owned_mode))
//     {
//         _timer = _node.create_wall_timer(
//             100ms,
//             std::bind(&FollowTargetExecutor::checkMode, this));
//     }

//     enum class State { 
//         TakingOff, 
//         Searching, 
//         Following, 
//         RTL, 
//         Done 
//     };

//     void onActivate() override
//     {
//         _state = State::TakingOff;
//         runState(State::TakingOff, px4_ros2::Result::Success);
//     }

//     void onDeactivate(DeactivateReason /*reason*/) override { }

//     void runState(State state, px4_ros2::Result result)
//     {
//         if (result != px4_ros2::Result::Success) {
//             RCLCPP_ERROR(_node.get_logger(), "State failed, going to RTL");
//             runState(State::RTL, px4_ros2::Result::Success);
//             return;
//         }

//         _state = state;

//         switch (state) {
//             case State::TakingOff:
//                 RCLCPP_INFO(_node.get_logger(), "Takeoff");
//                 takeoff([this](px4_ros2::Result r) {
//                     runState(State::Searching, r);
//                 }, _mode.getTakeoffAltitude());
//                 break;

//             case State::Searching:
//                 RCLCPP_INFO(_node.get_logger(), "Searching");
//                 scheduleMode(ownedMode().id(), [](px4_ros2::Result) {});
//                 break;

//             case State::Following:
//                 RCLCPP_INFO(_node.get_logger(), "Following");
//                 break;

//             case State::RTL:
//                 RCLCPP_INFO(_node.get_logger(), "RTL");
//                 rtl([this](px4_ros2::Result r) {
//                     runState(State::Done, r);
//                 });
//                 break;

//             case State::Done:
//                 waitUntilDisarmed([this](px4_ros2::Result /*r*/) {
//                     RCLCPP_INFO(_node.get_logger(), "Complete");
//                 });
//                 break;
//         }
//     }

// private:
//     void checkMode()
//     {
//         if (_state == State::Searching || _state == State::Following) {
//             bool has_target = _mode.hasDetection();
//             int no_detection_counter = _mode.getNoDetectionCounter();

//              int hover_threshold = _mode.getHoverFramesThreshold();


//             if (_state == State::Searching && has_target) {
//                 _state = State::Following;
//                 _mode.resetAltitudeLock();  // Reset altitude lock when transitioning to following
//                 RCLCPP_INFO(_node.get_logger(), "Target found! Transitioning to Following mode");
//             }
//             else if (_state == State::Following && !has_target) {
//                 if (no_detection_counter < hover_threshold) {
//                     // Hover for first 30 frames
//                     _mode.hoverMode();
//                     RCLCPP_INFO_THROTTLE(_node.get_logger(), *_node.get_clock(), 2000, 
//                         "Target lost! Hovering (counter: %d/30)", no_detection_counter);
//                 } else {
//                     // After 30 frames, switch to search mode
//                     _state = State::Searching;
//                     _mode.resetAltitudeLock();  // Reset altitude lock when transitioning to search
//                     RCLCPP_INFO(_node.get_logger(), "Target lost! Switching to search mode");
//                 }
//             }

//             if (_state == State::Searching) {
//                 _mode.searchMode();
//             }
//         }
//     }

//     rclcpp::Node& _node;
//     FollowTarget& _mode;
//     State _state;
//     rclcpp::TimerBase::SharedPtr _timer;
// };

// int main(int argc, char* argv[])
// {
//     rclcpp::init(argc, argv);
    

//     rclcpp::NodeOptions options;
//     options.allow_undeclared_parameters(true);
//     options.automatically_declare_parameters_from_overrides(true);
    
//     auto node = std::make_shared<rclcpp::Node>(kModeName, options);
//     auto mode = std::make_shared<FollowTarget>(*node);
//     auto executor = std::make_shared<FollowTargetExecutor>(*mode);
    
//     executor->doRegister();
    
//     rclcpp::spin(node);
//     rclcpp::shutdown();


//     return 0;
// }
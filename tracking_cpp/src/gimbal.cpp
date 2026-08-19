#include <rclcpp/rclcpp.hpp>
#include <px4_ros2/control/setpoint_types/experimental/trajectory.hpp>
#include <px4_ros2/components/mode_executor.hpp>
#include <yolo_msgs/msg/detection_array.hpp>

#include <px4_ros2/odometry/attitude.hpp>
#include <px4_ros2/odometry/local_position.hpp>
#include <Eigen/Geometry>
#include <algorithm>

// Gimbal control
#include <std_msgs/msg/float64.hpp>

using namespace std::chrono_literals;

static const std::string kModeName = "follow_target";

class FollowTarget : public px4_ros2::ModeBase
{
public:
    explicit FollowTarget(rclcpp::Node& node)
        : px4_ros2::ModeBase(node, kModeName)
        , _node(node)
        , _has_detection(false)
        , _no_detection_counter(0)
        , _hold_altitude(-0.0f)
        , _altitude_locked(false)
        , _gimbal_pitch(0.0f)   // current gimbal pitch angle (rad)
        , _gimbal_yaw(0.0f)     // current gimbal yaw angle (rad)
    {
        loadParameters();

        _trajectory_setpoint = std::make_shared<px4_ros2::TrajectorySetpointType>(*this);
        _vehicle_attitude = std::make_shared<px4_ros2::OdometryAttitude>(*this);
        _vehicle_local_position = std::make_shared<px4_ros2::OdometryLocalPosition>(*this);

        _detection_sub = _node.create_subscription<yolo_msgs::msg::DetectionArray>(
            _detection_topic,
            rclcpp::QoS(10).best_effort(),
            std::bind(&FollowTarget::detectionCallback, this, std::placeholders::_1));

        // Gimbal publishers (std_msgs/Float64 → gz bridge converts to gz Double)
        _gimbal_pitch_pub = _node.create_publisher<std_msgs::msg::Float64>(
            "/model/x500_gimbal_0/command/gimbal_pitch", rclcpp::QoS(10));
        _gimbal_yaw_pub = _node.create_publisher<std_msgs::msg::Float64>(
            "/model/x500_gimbal_0/command/gimbal_yaw", rclcpp::QoS(10));
        _gimbal_roll_pub = _node.create_publisher<std_msgs::msg::Float64>(
            "/model/x500_gimbal_0/command/gimbal_roll", rclcpp::QoS(10));

        // Zero out gimbal on startup
        // publishGimbal(0.0f, 0.0f, 0.0f);
    }

    void onActivate() override
    {
        _hold_altitude = _vehicle_local_position->positionNed().z();
        // Point gimbal straight down on activation
        // _gimbal_pitch = -1.5708f; // -90 deg (straight down)
        // _gimbal_yaw   = 0.0f;
        // publishGimbal(_gimbal_pitch, 0.0f, _gimbal_yaw);
        RCLCPP_INFO(_node.get_logger(), "Mode Activated !!!");
    }

    void onDeactivate() override
    {
        publishGimbal(0.0f, 0.0f, 0.0f);
        RCLCPP_INFO(_node.get_logger(), "Mode Deactivated !!!");
    }

    void updateSetpoint(float /*dt_s*/) override { }

    bool hasDetection() const { return _has_detection; }
    int getNoDetectionCounter() const { return _no_detection_counter; }
    void resetNoDetectionCounter() { _no_detection_counter = 0; }
    void resetAltitudeLock() { _altitude_locked = false; }
    int getHoverFramesThreshold() const { return _hover_frames_threshold; }
    float getTakeoffAltitude() const { return _takeoff_altitude; }

    void hoverMode()
    {

        // publishGimbal(0.0f, 0.0f, 0.0f);
        if (!_altitude_locked) {
            _hold_altitude = _vehicle_local_position->positionNed().z();
            _hold_position_xy = Eigen::Vector2f(
                _vehicle_local_position->positionNed().x(),
                _vehicle_local_position->positionNed().y());
            _altitude_locked = true;
        }

        px4_ros2::TrajectorySetpoint setpoint;
        setpoint.withHorizontalPosition(_hold_position_xy)
                .withPositionZ(_hold_altitude)
                .withYawRate(_hover_yaw_rate);
        _trajectory_setpoint->update(setpoint);
    }

    void searchMode()
    {

        // publishGimbal(0.0f, 0.0f, 0.0f);
        if (!_altitude_locked) {
            _hold_altitude = _vehicle_local_position->positionNed().z();
            _hold_position_xy = Eigen::Vector2f(
                _vehicle_local_position->positionNed().x(),
                _vehicle_local_position->positionNed().y());
            _altitude_locked = true;
        }


        // -------------------------------
        // Sweep gimbal yaw back and forth while hovering
        // _gimbal_yaw += _gimbal_search_yaw_step;
        // if (_gimbal_yaw > _gimbal_yaw_limit || _gimbal_yaw < -_gimbal_yaw_limit)
        //     _gimbal_search_yaw_step = -_gimbal_search_yaw_step;

        // publishGimbal(_gimbal_pitch, 0.0f, _gimbal_yaw);

        // -------------------------------------
        // Compute target sweep position (triangle wave between limits)
        _gimbal_yaw += _gimbal_search_yaw_step;
        if (_gimbal_yaw > _gimbal_yaw_limit || _gimbal_yaw < -_gimbal_yaw_limit) {
            _gimbal_search_yaw_step = -_gimbal_search_yaw_step;
            _gimbal_yaw = clamp(_gimbal_yaw, -_gimbal_yaw_limit, _gimbal_yaw_limit);
        }

        // Low-pass smooth toward sweep target
        float alpha = 0.2f;  // lower than tracking since search doesn't need fast response
        _gimbal_yaw_smooth = _gimbal_yaw_smooth + alpha * (_gimbal_yaw - _gimbal_yaw_smooth);

        publishGimbal(_gimbal_pitch, 0.0f, _gimbal_yaw_smooth);

        
        RCLCPP_INFO_THROTTLE(_node.get_logger(), *_node.get_clock(), 500,
            "...... gyaw: %.2f gpitch: %.2f", _gimbal_yaw, _gimbal_pitch);


        // --------------------------------------

        px4_ros2::TrajectorySetpoint setpoint;
        setpoint.withHorizontalPosition(_hold_position_xy)
                .withPositionZ(_hold_altitude)
                .withYawRate(0.0f);   // drone stays still; gimbal sweeps
        _trajectory_setpoint->update(setpoint);
    }

    // void resetGimbalYaw() {
    // _gimbal_yaw = 0.0f;
    // publishGimbal(_gimbal_pitch, 0.0f, _gimbal_yaw);
    // }

private:
    // ── Gimbal helpers ──────────────────────────────────────────────────────

    void publishGimbal(float pitch, float roll, float yaw)
    {
        std_msgs::msg::Float64 msg;

        msg.data = static_cast<double>(pitch);
        _gimbal_pitch_pub->publish(msg);

        msg.data = static_cast<double>(roll);
        _gimbal_roll_pub->publish(msg);

        msg.data = static_cast<double>(yaw);
        _gimbal_yaw_pub->publish(msg);
    }

    float clamp(float v, float lo, float hi) { return std::max(lo, std::min(hi, v)); }

    // ── Parameters ──────────────────────────────────────────────────────────

    void loadParameters()
    {
        _detection_topic        = _node.get_parameter("subscribers.detection_topic").as_string();
        _takeoff_altitude       = _node.get_parameter("flight.takeoff_altitude").as_double();
        _hover_frames_threshold = _node.get_parameter("detection_loss.hover_frames_threshold").as_int();
        _yaw_kp                 = _node.get_parameter("control.yaw_kp").as_double();
        _dist_kp                = _node.get_parameter("control.distance_kp").as_double();
        _height_kp              = _node.get_parameter("control.height_kp").as_double();
        _center_x               = _node.get_parameter("camera.center_x").as_double();
        _center_y               = _node.get_parameter("camera.center_y").as_double();
        _desired_size           = _node.get_parameter("camera.desired_target_size").as_double();
        _hover_velocity_x       = _node.get_parameter("setpoint.hover.velocity_x").as_double();
        _hover_velocity_y       = _node.get_parameter("setpoint.hover.velocity_y").as_double();
        _hover_velocity_z       = _node.get_parameter("setpoint.hover.velocity_z").as_double();
        _hover_yaw_rate         = _node.get_parameter("setpoint.hover.yaw_rate").as_double();
        _search_velocity_x      = _node.get_parameter("setpoint.search.velocity_x").as_double();
        _search_velocity_y      = _node.get_parameter("setpoint.search.velocity_y").as_double();
        _search_velocity_z      = _node.get_parameter("setpoint.search.velocity_z").as_double();
        _search_yaw_rate        = _node.get_parameter("setpoint.search.yaw_rate").as_double();

        // Gimbal-specific params (with safe defaults)
        _gimbal_pitch_kp         = _node.get_parameter_or("gimbal.pitch_kp",       rclcpp::Parameter("", 0.1)).as_double();
        _gimbal_yaw_kp           = _node.get_parameter_or("gimbal.yaw_kp",         rclcpp::Parameter("", 0.3)).as_double();
        _gimbal_pitch_limit      = _node.get_parameter_or("gimbal.pitch_limit",    rclcpp::Parameter("", 1.309)).as_double();  // ~75 deg
        _gimbal_yaw_limit        = _node.get_parameter_or("gimbal.yaw_limit",      rclcpp::Parameter("", 1.5708)).as_double(); // 90 deg
        _gimbal_search_yaw_step  = _node.get_parameter_or("gimbal.search_yaw_step",rclcpp::Parameter("", 0.01)).as_double();
    
        _drone_yaw_kp = _node.get_parameter_or("gimbal.drone_yaw_kp", 
                    rclcpp::Parameter("", 0.5)).as_double();
    }

    // ── Detection callback ───────────────────────────────────────────────────

    void detectionCallback(const yolo_msgs::msg::DetectionArray::SharedPtr data)
    {
        if (data->detections.empty()) {
            _has_detection = false;
            _no_detection_counter++;
            return;
        }

        const yolo_msgs::msg::Detection* target = &data->detections[0];
        _has_detection = true;
        _no_detection_counter = 0;

        float x      = target->bbox.center.position.x;
        float y      = target->bbox.center.position.y;
        float size_y = target->bbox.size.y;
        std::string id = target->id;

        float x_err = (x - _center_x) / _center_x;   // [-1, 1] horizontal error
        float y_err = (y - _center_y) / _center_y;   // [-1, 1] vertical error

        // ── Gimbal: purely tracks target position in frame ──────────────────
        // // Gimbal yaw centers target horizontally
        // _gimbal_yaw = clamp(_gimbal_yaw + _gimbal_yaw_kp * x_err,
        //                     -_gimbal_yaw_limit, _gimbal_yaw_limit);
        // // Gimbal pitch centers target vertically (no control purpose, just cosmetic)
        // _gimbal_pitch = clamp(_gimbal_pitch - _gimbal_pitch_kp * y_err,
        //                     -_gimbal_pitch_limit, 0.0f);
        // publishGimbal(_gimbal_pitch, 0.0f, _gimbal_yaw);


        // -------------------------------------
        
        // float gimbal_yaw_decay = 0.95f;
        // _gimbal_yaw *= gimbal_yaw_decay;  // bleed toward zero each frame
        // _gimbal_yaw = clamp(_gimbal_yaw + _gimbal_yaw_kp * x_err,
        //                     -_gimbal_yaw_limit, _gimbal_yaw_limit);

        // // Gimbal pitch stays the same as before
        // _gimbal_pitch = clamp(_gimbal_pitch - _gimbal_pitch_kp * y_err,
        //                     -_gimbal_pitch_limit, 0.0f);
        // publishGimbal(_gimbal_pitch, 0.0f, _gimbal_yaw);

        // -------------------------------------
        // Direct P control — gimbal angle is proportional to error, no accumulation
        float target_yaw = clamp(_gimbal_yaw_kp * x_err * _gimbal_yaw_limit,
                                -_gimbal_yaw_limit, _gimbal_yaw_limit);

        // Low-pass smooth toward target to remove jerking
        float alpha = 0.3f;  // tune: lower = smoother but slower response
        _gimbal_yaw = _gimbal_yaw + alpha * (target_yaw - _gimbal_yaw);

        // Gimbal pitch stays the same
        _gimbal_pitch = clamp(_gimbal_pitch - _gimbal_pitch_kp * y_err,
                            -_gimbal_pitch_limit, 0.0f);
        publishGimbal(_gimbal_pitch, 0.0f, _gimbal_yaw);

        // -------------------------------------

        // ── Drone yaw: rotate to re-center gimbal toward zero ───────────────
        // This IS your horizontal tracking — not the gimbal
        // Use x_err directly, not gimbal saturation
        
        float deadband = 0.05f;
        float effective_x_err = (std::abs(x_err) > deadband) ? x_err : 0.0f;
        float drone_yaw_rate = _drone_yaw_kp * effective_x_err;
        // float drone_yaw_rate = _drone_yaw_kp * x_err;
        

        // ── Drone forward/back: maintain target size ─────────────────────────
        float current_yaw = px4_ros2::quaternionToYaw(_vehicle_attitude->attitude());
        float vbx = _dist_kp * (_desired_size - size_y) / _desired_size;
        float vx  = vbx * std::cos(current_yaw);
        float vy  = vbx * std::sin(current_yaw);

        RCLCPP_INFO_THROTTLE(_node.get_logger(), *_node.get_clock(), 500,
            "ID: %s | vbx: %.2f | size_y: %.1f | x_err: %.2f | gyaw: %.2f gpitch: %.2f",
            id.c_str(), vbx, size_y, x_err, _gimbal_yaw, _gimbal_pitch);

        px4_ros2::TrajectorySetpoint setpoint;
        setpoint.withVelocity(Eigen::Vector3f(vx, vy, 0.0f))
                .withPositionZ(_hold_altitude)
                .withYawRate(drone_yaw_rate);
        _trajectory_setpoint->update(setpoint);
    }


//     void detectionCallback(const yolo_msgs::msg::DetectionArray::SharedPtr data)
//     {
//         if (data->detections.empty()) {
//             _has_detection = false;
//             _no_detection_counter++;
//             return;
//         }

//         const yolo_msgs::msg::Detection* target = &data->detections[0];

//         _has_detection = true;
//         _no_detection_counter = 0;

//         float x      = target->bbox.center.position.x;
//         float y      = target->bbox.center.position.y;
//         float size_y = target->bbox.size.y;
//         std::string id = target->id;

//         // ── Gimbal tracking ─────────────────────────────────────────────────
//         // Normalized error: positive x-error → gimbal yaw right
//         //                   positive y-error → gimbal pitch down
//         float x_err = (x - _center_x) / _center_x;   // [-1, 1]
//         float y_err = (y - _center_y) / _center_y;   // [-1, 1]

//         // _gimbal_yaw   = clamp(_gimbal_yaw   + _gimbal_yaw_kp   * x_err,
//         //                       -_gimbal_yaw_limit,   _gimbal_yaw_limit);
//         // _gimbal_pitch = clamp(_gimbal_pitch - _gimbal_pitch_kp * y_err,   // minus: image-y down = pitch down
//         //                       -_gimbal_pitch_limit,  0.0f);               // 0 = forward, negative = down

//         // publishGimbal(_gimbal_pitch, 0.0f, _gimbal_yaw);

//         // // ── Drone forward/back to maintain distance ──────────────────────────
//         // float current_yaw = px4_ros2::quaternionToYaw(_vehicle_attitude->attitude());
//         // float vbx = _dist_kp * (_desired_size - size_y) / _desired_size;
//         // float vx  = vbx * std::cos(current_yaw);
//         // float vy  = vbx * std::sin(current_yaw);

//         // RCLCPP_INFO_THROTTLE(_node.get_logger(), *_node.get_clock(), 500,
//         //     "ID: %s | vbx: %.2f | gimbal yaw: %.2f pitch: %.2f",
//         //     id.c_str(), vbx, _gimbal_yaw, _gimbal_pitch);

//         // px4_ros2::TrajectorySetpoint setpoint;
//         // setpoint.withVelocity(Eigen::Vector3f(vx, vy, 0.0f))
//         //         .withPositionZ(_hold_altitude)
//         //         .withYawRate(0.0f);   // drone yaw is fixed; gimbal handles centering
//         // _trajectory_setpoint->update(setpoint);

        
//         // Update gimbal
//         float new_gimbal_yaw = _gimbal_yaw + _gimbal_yaw_kp * x_err;
//         _gimbal_yaw   = clamp(new_gimbal_yaw, -_gimbal_yaw_limit, _gimbal_yaw_limit);
//         _gimbal_pitch = clamp(_gimbal_pitch - _gimbal_pitch_kp * y_err,
//                             -_gimbal_pitch_limit, 0.0f);
//         publishGimbal(_gimbal_pitch, 0.0f, _gimbal_yaw);

//         // ── Yaw rate: proportional to how saturated the gimbal is ──────────
//         // When gimbal is near center, drone doesn't rotate.
//         // When gimbal hits limit, drone rotates to re-center it.
//         float yaw_saturation = _gimbal_yaw / _gimbal_yaw_limit;  // [-1, 1]
//         float drone_yaw_rate = _drone_yaw_kp * yaw_saturation;   // new param

//         // ── Forward/back velocity ───────────────────────────────────────────
//         float current_yaw = px4_ros2::quaternionToYaw(_vehicle_attitude->attitude());
//         float vbx = _dist_kp * (_desired_size - size_y) / _desired_size;
//         float vx  = vbx * std::cos(current_yaw);
//         float vy  = vbx * std::sin(current_yaw);


//         RCLCPP_INFO_THROTTLE(_node.get_logger(), *_node.get_clock(), 500,
//             "ID: %s | vbx: %.2f | size_y: %.2f | gimbal yaw: %.2f pitch: %.2f",
//             id.c_str(), vbx, size_y, _gimbal_yaw, _gimbal_pitch);


//         px4_ros2::TrajectorySetpoint setpoint;
//         setpoint.withVelocity(Eigen::Vector3f(vx, vy, 0.0f))
//                 .withPositionZ(_hold_altitude)
//                 .withYawRate(drone_yaw_rate);   // ← now non-zero when gimbal saturates
//         _trajectory_setpoint->update(setpoint);
    
// }

    // ── Members ──────────────────────────────────────────────────────────────

    rclcpp::Node& _node;
    rclcpp::Subscription<yolo_msgs::msg::DetectionArray>::SharedPtr _detection_sub;

    std::shared_ptr<px4_ros2::TrajectorySetpointType>  _trajectory_setpoint;
    std::shared_ptr<px4_ros2::OdometryAttitude>        _vehicle_attitude;
    std::shared_ptr<px4_ros2::OdometryLocalPosition>   _vehicle_local_position;

    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr _gimbal_pitch_pub;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr _gimbal_roll_pub;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr _gimbal_yaw_pub;

    Eigen::Vector2f _hold_position_xy;
    bool  _has_detection;
    int   _no_detection_counter;
    float _hold_altitude;
    bool  _altitude_locked;

    // Gimbal state
    float _gimbal_pitch;
    float _gimbal_yaw;
    float _gimbal_yaw_smooth{0.0f};  // add this line
    float _gimbal_search_yaw_step{0.01f};
    float _drone_yaw_kp{0.5f};

    // Parameters
    std::string _detection_topic;
    float _takeoff_altitude;
    int   _hover_frames_threshold;
    float _yaw_kp, _dist_kp, _height_kp;
    float _center_x, _center_y, _desired_size;
    float _hover_velocity_x, _hover_velocity_y, _hover_velocity_z, _hover_yaw_rate;
    float _search_velocity_x, _search_velocity_y, _search_velocity_z, _search_yaw_rate;
    float _gimbal_pitch_kp, _gimbal_yaw_kp;
    float _gimbal_pitch_limit, _gimbal_yaw_limit;
};

// ═══════════════════════════════════════════════════════════════════════════════
// FollowTargetExecutor  (unchanged from original)
// ═══════════════════════════════════════════════════════════════════════════════

class FollowTargetExecutor : public px4_ros2::ModeExecutorBase
{
public:
    explicit FollowTargetExecutor(px4_ros2::ModeBase& owned_mode)
        : ModeExecutorBase(owned_mode.node(), px4_ros2::ModeExecutorBase::Settings{}, owned_mode, "")
        , _node(owned_mode.node())
        , _mode(dynamic_cast<FollowTarget&>(owned_mode))
    {
        _timer = _node.create_wall_timer(
            100ms, std::bind(&FollowTargetExecutor::checkMode, this));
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
                takeoff([this](px4_ros2::Result r) { runState(State::Searching, r); },
                        _mode.getTakeoffAltitude());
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
                rtl([this](px4_ros2::Result r) { runState(State::Done, r); });
                break;
            case State::Done:
                waitUntilDisarmed([this](px4_ros2::Result) {
                    RCLCPP_INFO(_node.get_logger(), "Complete");
                });
                break;
        }
    }

private:
    void checkMode()
    {
        if (_state != State::Searching && _state != State::Following) return;

        bool has_target        = _mode.hasDetection();
        int  no_det            = _mode.getNoDetectionCounter();
        int  hover_threshold   = _mode.getHoverFramesThreshold();

        if (_state == State::Searching && has_target) {
            _state = State::Following;
            _mode.resetAltitudeLock();
            // _mode.resetGimbalYaw();   // ← add this
            RCLCPP_INFO(_node.get_logger(), "Target found! -> Following");
        } else if (_state == State::Following && !has_target) {
            if (no_det < hover_threshold) {
                _mode.hoverMode();  
                _mode.resetAltitudeLock();
            } else {
                _state = State::Searching;
                _mode.resetAltitudeLock();
                RCLCPP_INFO(_node.get_logger(), "Target lost! -> Searching");
            }
        }

        if (_state == State::Searching)
            _mode.searchMode();
    }

    rclcpp::Node& _node;
    FollowTarget& _mode;
    State _state;
    rclcpp::TimerBase::SharedPtr _timer;
};

// ═══════════════════════════════════════════════════════════════════════════════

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
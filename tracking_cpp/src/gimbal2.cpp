#include <rclcpp/rclcpp.hpp>
#include <px4_ros2/control/setpoint_types/experimental/trajectory.hpp>
#include <px4_ros2/components/mode_executor.hpp>
#include <yolo_msgs/msg/detection_array.hpp>

#include <px4_ros2/odometry/attitude.hpp>
#include <px4_ros2/odometry/local_position.hpp>

#include <std_msgs/msg/float64.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <px4_msgs/msg/vehicle_status.hpp>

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
        , _hold_altitude(0.0f)
        , _altitude_locked(false)
    {

        loadParameters();

        _trajectory_setpoint = std::make_shared<px4_ros2::TrajectorySetpointType>(*this);
        _vehicle_attitude = std::make_shared<px4_ros2::OdometryAttitude>(*this);
        _vehicle_local_position = std::make_shared<px4_ros2::OdometryLocalPosition>(*this);

        // YOLO detection subscriber
        _detection_sub = _node.create_subscription<yolo_msgs::msg::DetectionArray>(
            _detection_topic,
            rclcpp::QoS(10).best_effort(),
            std::bind(&FollowTarget::detectionCallback, this, std::placeholders::_1));

        // Gimbal publishers
        _gimbal_pitch_pub = _node.create_publisher<std_msgs::msg::Float64>(
            "/model/x500_gimbal_0/command/gimbal_pitch", 10);

        _gimbal_yaw_pub = _node.create_publisher<std_msgs::msg::Float64>(
            "/model/x500_gimbal_0/command/gimbal_yaw", 10);

        _gimbal_roll_pub = _node.create_publisher<std_msgs::msg::Float64>(
            "/model/x500_gimbal_0/command/gimbal_roll", 10);

            _vehicle_status_sub = _node.create_subscription<px4_msgs::msg::VehicleStatus>(
    "/fmu/out/vehicle_status_v1",
    rclcpp::QoS(10).best_effort(),
    std::bind(&FollowTarget::vehicleStatusCallback, this, std::placeholders::_1));

    }

    void onActivate() override
    {
        _hold_altitude = _vehicle_local_position->positionNed().z();

        RCLCPP_INFO(_node.get_logger(), "FollowTarget Activated");
    }

    void onDeactivate() override
    {
        RCLCPP_INFO(_node.get_logger(), "FollowTarget Deactivated");
    }

    void updateSetpoint(float /*dt_s*/) override { }

    bool hasDetection() const { return _has_detection; }
    int getNoDetectionCounter() const { return _no_detection_counter; }
    void resetNoDetectionCounter() { _no_detection_counter = 0; }
    void resetAltitudeLock() { _altitude_locked = false; }

    int getHoverFramesThreshold() const { return _hover_frames_threshold; }
    float getTakeoffAltitude() const { return _takeoff_altitude; }

    // Hover in place
    void hoverMode()
    {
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
                .withYawRate(0.0f);

        _trajectory_setpoint->update(setpoint);
    }

    // Search mode = rotate gimbal
    void searchMode()
    {
        searchGimbal();

        hoverMode();
    }

private:

    void vehicleStatusCallback(const px4_msgs::msg::VehicleStatus::SharedPtr msg)
    {
        _arming_state = msg->arming_state;
    }

    float clamp(float v, float low, float high)
    {
        return std::max(low, std::min(high, v));
    }

    void loadParameters()
    {
        _detection_topic = _node.get_parameter("subscribers.detection_topic").as_string();

        _takeoff_altitude = _node.get_parameter("flight.takeoff_altitude").as_double();

        _hover_frames_threshold =
            _node.get_parameter("detection_loss.hover_frames_threshold").as_int();

        _dist_kp = _node.get_parameter("control.distance_kp").as_double();

        _center_x = _node.get_parameter("camera.center_x").as_double();
        _center_y = _node.get_parameter("camera.center_y").as_double();
        _desired_size = _node.get_parameter("camera.desired_target_size").as_double();
    }

    // -------------------------------------------------------
    // OpenMV-style PD gimbal control
    // -------------------------------------------------------

    void gimbalYawControl(float error)
    {
        // float output = yaw_kp * error + yaw_kd * (last_yaw_error - error);

        float output = yaw_kp * error + yaw_kd * (error - last_yaw_error); // fixed sign
    
        last_yaw_error = error;

        gimbal_yaw += output;

        gimbal_yaw = clamp(gimbal_yaw, -1.57, 1.57);

        std_msgs::msg::Float64 msg;
        msg.data = gimbal_yaw;

        _gimbal_yaw_pub->publish(msg);
    }

    void gimbalPitchControl(float error)
    {
        // float output = pitch_kp * error + pitch_kd * (last_pitch_error - error);

        float output = pitch_kp * error + pitch_kd * (error - last_pitch_error); // fixed sign

        last_pitch_error = error;

        gimbal_pitch -= output;

        gimbal_pitch = clamp(gimbal_pitch, -2.2, 0.7);

        std_msgs::msg::Float64 msg;
        msg.data = gimbal_pitch;

        _gimbal_pitch_pub->publish(msg);
    }

    // Gimbal sweep when searching
    void searchGimbal()
    {
        static float dir = 0.02;

        gimbal_yaw += dir;

        if (gimbal_yaw > 1.5 || gimbal_yaw < -1.5)
            dir = -dir;

        std_msgs::msg::Float64 msg;
        msg.data = gimbal_yaw;

        _gimbal_yaw_pub->publish(msg);
    }

    // -------------------------------------------------------

    void detectionCallback(const yolo_msgs::msg::DetectionArray::SharedPtr data)
    {
        // if (_arming_state =1)
        //         return;

        if (data->detections.empty()) {

            _has_detection = false;
            _no_detection_counter++;

            searchGimbal();

            return;
        }

        // RCLCPP_INFO(_node.get_logger(), "here ......");
   

        const auto& target = data->detections[0];

        _has_detection = true;
        _no_detection_counter = 0;

        float x = target.bbox.center.position.x;
        float y = target.bbox.center.position.y;
        float size_y = target.bbox.size.y;

        // Center error (OpenMV logic)
        float err_x = (x - _center_x) / _center_x;
        float err_y = (y - _center_y) / _center_y;

        gimbalYawControl(err_x);
        gimbalPitchControl(err_y);

        // Distance control
        float vbx = _dist_kp * (_desired_size - size_y) / _desired_size;

        float current_yaw =
            px4_ros2::quaternionToYaw(_vehicle_attitude->attitude());

        float vx = vbx * std::cos(current_yaw);
        float vy = vbx * std::sin(current_yaw);

        float yaw_rate = 0.0f;
        if (std::abs(gimbal_yaw) > 1.2f)  // gimbal near limit
            yaw_rate = 0.5f * (gimbal_yaw > 0 ? 1.0f : -1.0f);

        px4_ros2::TrajectorySetpoint setpoint;

        setpoint.withVelocity(Eigen::Vector3f(vx, vy, 0.0f))
                .withPositionZ(_hold_altitude)
                .withYawRate(yaw_rate);

        _trajectory_setpoint->update(setpoint);

        RCLCPP_INFO_THROTTLE(
            _node.get_logger(),
            *_node.get_clock(),
            500,
            "Tracking target | err_x %.2f err_y %.2f | gimbal_yaw %.2f pitch %.2f",
            err_x, err_y, gimbal_yaw, gimbal_pitch);
    }

    // -------------------------------------------------------

    rclcpp::Node& _node;

    rclcpp::Subscription<yolo_msgs::msg::DetectionArray>::SharedPtr _detection_sub;

    std::shared_ptr<px4_ros2::TrajectorySetpointType> _trajectory_setpoint;
    std::shared_ptr<px4_ros2::OdometryAttitude> _vehicle_attitude;
    std::shared_ptr<px4_ros2::OdometryLocalPosition> _vehicle_local_position;

    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr _gimbal_pitch_pub;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr _gimbal_yaw_pub;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr _gimbal_roll_pub;
    rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr _vehicle_status_sub;
    uint8_t _arming_state{0};

    Eigen::Vector2f _hold_position_xy;

    bool _has_detection;
    int _no_detection_counter;

    float _hold_altitude;
    bool _altitude_locked;

    std::string _detection_topic;

    float _takeoff_altitude;
    int _hover_frames_threshold;

    float _dist_kp;

    float _center_x;
    float _center_y;
    float _desired_size;

    // Gimbal state (OpenMV style)
    float gimbal_yaw = 0.0;
    float gimbal_pitch = -1.0;

    float last_yaw_error = 0.0;
    float last_pitch_error = 0.0;

    // float yaw_kp = 1.5;
    // float yaw_kd = 0.4;

    // float pitch_kp = 1.2;
    // float pitch_kd = 0.3;

    
    float yaw_kp = 0.5;   // was 1.5
    float yaw_kd = 0.1;   // was 0.4
    float pitch_kp = 0.4; // was 1.2
    float pitch_kd = 0.08; // was 0.3
};

class FollowTargetExecutor : public px4_ros2::ModeExecutorBase
{
public:

    explicit FollowTargetExecutor(px4_ros2::ModeBase& owned_mode)
        : ModeExecutorBase(owned_mode.node(),
                           px4_ros2::ModeExecutorBase::Settings{},
                           owned_mode,
                           "")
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

        takeoff([this](px4_ros2::Result r) {

            if (r == px4_ros2::Result::Success)
                _state = State::Searching;

        }, _mode.getTakeoffAltitude());
    }

    void onDeactivate(DeactivateReason /*reason*/) override
    {
        RCLCPP_INFO(_node.get_logger(), "FollowTargetExecutor deactivated");
    }

private:

    void checkMode()
    {
        bool has_target = _mode.hasDetection();

        if (_state == State::Searching && has_target)
            _state = State::Following;

        if (_state == State::Following && !has_target)
            _state = State::Searching;

        if (_state == State::Searching)
            _mode.searchMode();
    }

    rclcpp::Node& _node;
    FollowTarget& _mode;

    State _state;

    rclcpp::TimerBase::SharedPtr _timer;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);

    rclcpp::NodeOptions options;

    options.allow_undeclared_parameters(true);
    options.automatically_declare_parameters_from_overrides(true);

    auto node = std::make_shared<rclcpp::Node>(kModeName, options);

    auto mode = std::make_shared<FollowTarget>(*node);
    auto executor = std::make_shared<FollowTargetExecutor>(*mode);

    executor->doRegister();

    rclcpp::spin(node);

    rclcpp::shutdown();

    return 0;
}
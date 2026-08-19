// // WITH ID

// #include <rclcpp/rclcpp.hpp>
// #include <px4_ros2/control/setpoint_types/experimental/trajectory.hpp>
// #include <px4_ros2/components/mode_executor.hpp>
// #include <yolo_msgs/msg/detection_array.hpp>

// #include <px4_ros2/odometry/attitude.hpp>
// #include <px4_ros2/odometry/local_position.hpp>
// #include <Eigen/Geometry>

// using namespace std::chrono_literals;

// static const std::string kModeName = "follow_target";

// class FollowTarget : public px4_ros2::ModeBase
// {
// public:
//     explicit FollowTarget(rclcpp::Node& node)
//         : px4_ros2::ModeBase(node, kModeName)
//         , _node(node)
//         , _has_detection(false)
//         , _no_detection_counter(0)
//         , _hold_altitude(-0.0f)  // Default altitude (NED frame)
//     {
//         _trajectory_setpoint = std::make_shared<px4_ros2::TrajectorySetpointType>(*this);
//         _vehicle_attitude = std::make_shared<px4_ros2::OdometryAttitude>(*this);
//         _vehicle_local_position = std::make_shared<px4_ros2::OdometryLocalPosition>(*this);
        
//         _detection_sub = _node.create_subscription<yolo_msgs::msg::DetectionArray>(
//             "/yolo/tracking", 
//             rclcpp::QoS(10).best_effort(),
//             std::bind(&FollowTarget::detectionCallback, this, std::placeholders::_1));
//     }

//     void onActivate() override 
//     { 
//         // Capture the altitude when mode is activated (NED frame, negative is up)
//         // _hold_altitude = _vehicle_local_position->positionNed().z();
//         // RCLCPP_INFO(_node.get_logger(), "Mode activated. Holding altitude at: %f m (NED)", _hold_altitude);
//     }
    
//     void onDeactivate() override 
//     {   
//         RCLCPP_INFO(_node.get_logger(), "Mode deactivated !!!"); 
//     }
    
//     void updateSetpoint(float /*dt_s*/) override { }

//     bool hasDetection() const { return _has_detection; }
    
//     int getNoDetectionCounter() const { return _no_detection_counter; }
//     void resetNoDetectionCounter() { _no_detection_counter = 0; }

//     void hoverMode()
//     {
//         _hold_altitude = _vehicle_local_position->positionNed().z();

//         // Hover in place - hold position and altitude
//         px4_ros2::TrajectorySetpoint setpoint;
//         setpoint.withHorizontalVelocity(Eigen::Vector2f(0.0f, 0.0f))
//                 .withPositionZ(_hold_altitude)
//                 .withYawRate(0.0f);
        
//         _trajectory_setpoint->update(setpoint);
//     }

//     void searchMode()
//     {
//         _hold_altitude = _vehicle_local_position->positionNed().z();
//         // Hold position and rotate to search
//         px4_ros2::TrajectorySetpoint setpoint;
//         setpoint.withHorizontalVelocity(Eigen::Vector2f(0.0f, 0.0f))
//                 .withPositionZ(_hold_altitude)
//                 .withYawRate(0.3f);  // Yaw rate for rotation
        
//         _trajectory_setpoint->update(setpoint);
//     }

// private:
// void detectionCallback(const yolo_msgs::msg::DetectionArray::SharedPtr data)
// {
//     if (data->detections.empty()) {
//         _has_detection = false;
//         _no_detection_counter++;
//         return;
//     }

    
//     // Try to find current tracked ID
//     const yolo_msgs::msg::Detection* target = nullptr;

//     if (_has_tracked_id) {
//         for (const auto& det : data->detections) {
//             if (_has_tracked_id && det.id == _tracked_id) {
//                 target = &det;
//                 break;
//             }
//         }
//     }

//     // If we don't have a target yet OR lost it, pick the first detection
//     if (!target) {
//         target = &data->detections[0];
//         _tracked_id = target->id;
//         _has_tracked_id = true;

//         RCLCPP_INFO(_node.get_logger(),
//             "Locked onto new target ID: %d", _tracked_id);
//     }

//     _has_detection = true;
//     _no_detection_counter = 0;

//     // === Use selected target only ===
//     float x = target->bbox.center.position.x;
//     float y = target->bbox.center.position.y;
//     float size_y = target->bbox.size.y;

//     float current_yaw =
//         px4_ros2::quaternionToYaw(_vehicle_attitude->attitude());

//     // Gains
//     const float yaw_kp = 0.5f;
//     const float dist_kp = 1.5f;
//     const float height_kp = -1.5f;

//     // Image params
//     const float CENTER_X = 960.0f;
//     const float CENTER_Y = 540.0f;
//     const float DESIRED_SIZE = 220.0f;

//     float vbx = dist_kp * (DESIRED_SIZE - size_y) / DESIRED_SIZE;
//     float vbz = height_kp * (CENTER_Y - y) / CENTER_Y;
//     float yaw_rate = -yaw_kp * (CENTER_X - x) / CENTER_X;

//     float vx = vbx * std::cos(current_yaw);
//     float vy = vbx * std::sin(current_yaw);

//     _trajectory_setpoint->update(
//         Eigen::Vector3f(vx, vy, vbz),
//         {},
//         {},
//         yaw_rate
//     );
// }

//     rclcpp::Node& _node;
//     rclcpp::Subscription<yolo_msgs::msg::DetectionArray>::SharedPtr _detection_sub;
//     std::shared_ptr<px4_ros2::TrajectorySetpointType> _trajectory_setpoint;
//     std::shared_ptr<px4_ros2::OdometryAttitude> _vehicle_attitude;
//     std::shared_ptr<px4_ros2::OdometryLocalPosition> _vehicle_local_position;
//     bool _has_detection;
//     int _no_detection_counter;
//     float _hold_altitude;  // Altitude to maintain (NED frame)
    
//     std::string _tracked_id;
//     bool _has_tracked_id = false;
    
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
//                 }, 4.00f);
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

//             if (_state == State::Searching && has_target) {
//                 _state = State::Following;
//                 RCLCPP_INFO(_node.get_logger(), "Target found!");
//             }
//             else if (_state == State::Following && !has_target) {
//                 if (no_detection_counter < 30) {
//                     // Hover for first 30 frames
//                     _mode.hoverMode();
//                     RCLCPP_INFO_THROTTLE(_node.get_logger(), *_node.get_clock(), 2000, 
//                         "Target lost! Hovering (counter: %d/30)", no_detection_counter);
//                 } else {
//                     // After 30 frames
//                     _state = State::Searching;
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
    
//     auto node = std::make_shared<rclcpp::Node>(kModeName);
//     auto mode = std::make_shared<FollowTarget>(*node);
//     auto executor = std::make_shared<FollowTargetExecutor>(*mode);
    
//     executor->doRegister();
    
//     rclcpp::spin(node);
//     rclcpp::shutdown();
//     return 0;
// }




#include <rclcpp/rclcpp.hpp>
#include <px4_ros2/control/setpoint_types/experimental/trajectory.hpp>
#include <px4_ros2/components/mode_executor.hpp>
#include <yolo_msgs/msg/detection_array.hpp>

#include <px4_ros2/odometry/attitude.hpp>
#include <px4_ros2/odometry/local_position.hpp>
#include <Eigen/Geometry>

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
        , _hold_altitude(-0.0f)  // Default altitude (NED frame)
        , _altitude_locked(false)
    {
        _trajectory_setpoint = std::make_shared<px4_ros2::TrajectorySetpointType>(*this);
        _vehicle_attitude = std::make_shared<px4_ros2::OdometryAttitude>(*this);
        _vehicle_local_position = std::make_shared<px4_ros2::OdometryLocalPosition>(*this);
        
        _detection_sub = _node.create_subscription<yolo_msgs::msg::DetectionArray>(
            "/yolo/tracking", 
            rclcpp::QoS(10).best_effort(),
            std::bind(&FollowTarget::detectionCallback, this, std::placeholders::_1));
    }

    void onActivate() override 
    { 
        // Capture the altitude when mode is activated (NED frame, negative is up)
        // _hold_altitude = _vehicle_local_position->positionNed().z();
        // RCLCPP_INFO(_node.get_logger(), "Mode activated. Holding altitude at: %f m (NED)", _hold_altitude);
    }
    
    void onDeactivate() override 
    {   
        RCLCPP_INFO(_node.get_logger(), "Mode deactivated !!!"); 
    }
    
    void updateSetpoint(float /*dt_s*/) override { }

    bool hasDetection() const { return _has_detection; }
    
    int getNoDetectionCounter() const { return _no_detection_counter; }
    void resetNoDetectionCounter() { _no_detection_counter = 0; }
    
    void resetAltitudeLock() { _altitude_locked = false; }

    void hoverMode()
    {
        // Only capture altitude once when entering hover mode
        if (!_altitude_locked) {
            _hold_altitude = _vehicle_local_position->positionNed().z();
            _altitude_locked = true;
            RCLCPP_INFO(_node.get_logger(), "Hover mode - Altitude locked at: %f m (NED)", _hold_altitude);
        }

        // Hover in place - hold position and altitude
        px4_ros2::TrajectorySetpoint setpoint;
        setpoint.withHorizontalVelocity(Eigen::Vector2f(0.0f, 0.0f))
                .withPositionZ(_hold_altitude)
                .withYawRate(0.0f);
        
        _trajectory_setpoint->update(setpoint);
    }

    void searchMode()
    {
        // Only capture altitude once when entering search mode
        if (!_altitude_locked) {
            _hold_altitude = _vehicle_local_position->positionNed().z();
            _altitude_locked = true;
            RCLCPP_INFO(_node.get_logger(), "Search mode - Altitude locked at: %f m (NED)", _hold_altitude);
        }

        // Hold position and rotate to search
        px4_ros2::TrajectorySetpoint setpoint;
        setpoint.withHorizontalVelocity(Eigen::Vector2f(0.0f, 0.0f))
                .withPositionZ(_hold_altitude)
                .withYawRate(0.3f);  // Yaw rate for rotation
        
        _trajectory_setpoint->update(setpoint);
    }

private:
    void detectionCallback(const yolo_msgs::msg::DetectionArray::SharedPtr data)
    {
        if (data->detections.empty()) {
            _has_detection = false;
            _no_detection_counter++;
            return;
        }

        
        // Try to find current tracked ID
        const yolo_msgs::msg::Detection* target = nullptr;

        if (_has_tracked_id) {
            for (const auto& det : data->detections) {
                // if (det.id == _tracked_id) {
                if (_has_tracked_id && det.id == _tracked_id) {
                    target = &det;
                    break;
                }
            }
        }

        // If we don't have a target yet OR lost it, pick the first detection
        if (!target) {
            target = &data->detections[0];
            _tracked_id = target->id;
            _has_tracked_id = true;

            RCLCPP_INFO(_node.get_logger(),
                "Locked onto new target ID: %d", _tracked_id);
        }

        _has_detection = true;
        _no_detection_counter = 0;

        // === Use selected target only ===
        float x = target->bbox.center.position.x;
        float y = target->bbox.center.position.y;
        float size_y = target->bbox.size.y;

        float current_yaw =
            px4_ros2::quaternionToYaw(_vehicle_attitude->attitude());

        // Gains
        const float yaw_kp = 0.5f;
        const float dist_kp = 1.5f;
        const float height_kp = -1.5f;

        // Image params
        const float CENTER_X = 960.0f;
        const float CENTER_Y = 540.0f;
        const float DESIRED_SIZE = 220.0f;

        float vbx = dist_kp * (DESIRED_SIZE - size_y) / DESIRED_SIZE;
        float vbz = height_kp * (CENTER_Y - y) / CENTER_Y;
        float yaw_rate = -yaw_kp * (CENTER_X - x) / CENTER_X;

        float vx = vbx * std::cos(current_yaw);
        float vy = vbx * std::sin(current_yaw);

        _trajectory_setpoint->update(
            Eigen::Vector3f(vx, vy, vbz),
            {},
            {},
            yaw_rate
        );
    }

    rclcpp::Node& _node;
    rclcpp::Subscription<yolo_msgs::msg::DetectionArray>::SharedPtr _detection_sub;
    std::shared_ptr<px4_ros2::TrajectorySetpointType> _trajectory_setpoint;
    std::shared_ptr<px4_ros2::OdometryAttitude> _vehicle_attitude;
    std::shared_ptr<px4_ros2::OdometryLocalPosition> _vehicle_local_position;
    bool _has_detection;
    int _no_detection_counter;
    float _hold_altitude;  // Altitude to maintain (NED frame)
    bool _altitude_locked;  // Flag to prevent continuous altitude updates
    
    std::string _tracked_id;
    bool _has_tracked_id = false;
    
};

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

    enum class State { 
        TakingOff, 
        Searching, 
        Following, 
        RTL, 
        Done 
    };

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
                }, 4.00f);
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
        if (_state == State::Searching || _state == State::Following) {
            bool has_target = _mode.hasDetection();
            int no_detection_counter = _mode.getNoDetectionCounter();

            if (_state == State::Searching && has_target) {
                _state = State::Following;
                _mode.resetAltitudeLock();  // Reset altitude lock when transitioning to following
                RCLCPP_INFO(_node.get_logger(), "Target found! Transitioning to Following mode");
            }
            else if (_state == State::Following && !has_target) {
                if (no_detection_counter < 30) {
                    // Hover for first 30 frames
                    _mode.hoverMode();
                    RCLCPP_INFO_THROTTLE(_node.get_logger(), *_node.get_clock(), 2000, 
                        "Target lost! Hovering (counter: %d/30)", no_detection_counter);
                } else {
                    // After 30 frames, switch to search mode
                    _state = State::Searching;
                    _mode.resetAltitudeLock();  // Reset altitude lock when transitioning to search
                    RCLCPP_INFO(_node.get_logger(), "Target lost! Switching to search mode");
                }
            }

            if (_state == State::Searching) {
                _mode.searchMode();
            }
        }
    }

    rclcpp::Node& _node;
    FollowTarget& _mode;
    State _state;
    rclcpp::TimerBase::SharedPtr _timer;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    
    auto node = std::make_shared<rclcpp::Node>(kModeName);
    auto mode = std::make_shared<FollowTarget>(*node);
    auto executor = std::make_shared<FollowTargetExecutor>(*mode);
    
    executor->doRegister();
    
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

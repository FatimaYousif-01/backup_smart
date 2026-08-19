// MODES - Take off + search and follow
// MODESEXEC

#include <rclcpp/rclcpp.hpp>
#include <px4_ros2/control/setpoint_types/experimental/trajectory.hpp>
#include <px4_ros2/components/mode_executor.hpp>
// #include <vision_msgs/msg/detection2_d_array.hpp>

#include <yolo_msgs/msg/detection_array.hpp>

#include <px4_ros2/odometry/attitude.hpp>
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
    {
        _trajectory_setpoint = std::make_shared<px4_ros2::TrajectorySetpointType>(*this);
        _vehicle_attitude = std::make_shared<px4_ros2::OdometryAttitude>(*this);
        
    //     _detection_sub = _node.create_subscription<vision_msgs::msg::Detection2DArray>(
    //         "/detection_result", 
    //         rclcpp::QoS(10).best_effort(),
    //         std::bind(&FollowTarget::detectionCallback, this, std::placeholders::_1));
    // }
    _detection_sub = _node.create_subscription<yolo_msgs::msg::DetectionArray>(
            "/yolo/tracking", 
            rclcpp::QoS(10).best_effort(),
            std::bind(&FollowTarget::detectionCallback, this, std::placeholders::_1));
    }

    void onActivate() override { }
    void onDeactivate() override { }
    void updateSetpoint(float /*dt_s*/) override { }

    bool hasDetection() const { return _has_detection; }
    
    int getNoDetectionCounter() const { return _no_detection_counter; }
    void resetNoDetectionCounter() { _no_detection_counter = 0; }

    void hoverMode()
    {
        std::cout << ":::::::::::::::::" << " HOVERINGGGG " << std::endl;
        // Hold position (hover in place)
        _trajectory_setpoint->update(
            // {},  // Zero velocity
            Eigen::Vector3f(0.0f, 0.0f, 0.0f),  // Explicit zero velocity
            {}, // Maintain altitude
            {},
            0.0f  // Zero yaw rate
        );
    }

    void searchMode()
    {
        // Hold position and rotate to search
        _trajectory_setpoint->update(
            // {},  // Zero velocity
             Eigen::Vector3f(0.0f, 0.0f, 0.0f),  // Explicit zero velocity
            {}, // Maintain altitude
            {},
            0.3f  // Yaw rate for rotation
        );
    }

    private:
    void detectionCallback(const yolo_msgs::msg::DetectionArray::SharedPtr data)
    {
        if (data->detections.empty()) {
            _has_detection = false;
            _no_detection_counter++;
            return;
        }

        // IOU tracking variables
        static std::optional<std::string> target_id = std::nullopt;
        static std::optional<std::array<float, 4>> previous_bbox = std::nullopt;
        const float iou_threshold = 0.2f;
        const int max_frames_to_keep_id = 50;

        // Calculate IOU between two bounding boxes
        auto calculate_iou = [](const std::array<float, 4>& bbox1, const std::array<float, 4>& bbox2) -> float {
            float x1_1 = bbox1[0] - bbox1[2] / 2;
            float y1_1 = bbox1[1] - bbox1[3] / 2;
            float x2_1 = bbox1[0] + bbox1[2] / 2;
            float y2_1 = bbox1[1] + bbox1[3] / 2;
            
            float x1_2 = bbox2[0] - bbox2[2] / 2;
            float y1_2 = bbox2[1] - bbox2[3] / 2;
            float x2_2 = bbox2[0] + bbox2[2] / 2;
            float y2_2 = bbox2[1] + bbox2[3] / 2;
            
            float x_left = std::max(x1_1, x1_2);
            float y_top = std::max(y1_1, y1_2);
            float x_right = std::min(x2_1, x2_2);
            float y_bottom = std::min(y2_1, y2_2);
            
            if (x_right < x_left || y_bottom < y_top) {
                return 0.0f;
            }
            
            float intersection_area = (x_right - x_left) * (y_bottom - y_top);
            float bbox1_area = bbox1[2] * bbox1[3];
            float bbox2_area = bbox2[2] * bbox2[3];
            float union_area = bbox1_area + bbox2_area - intersection_area;
            
            return union_area > 0 ? intersection_area / union_area : 0.0f;
        };

        // Find best IOU match
        auto find_best_iou_match = [&](const yolo_msgs::msg::DetectionArray::SharedPtr detections) -> std::pair<float, int> {
            if (!previous_bbox.has_value()) {
                return {0.0f, -1};
            }
            
            float best_iou = 0.0f;
            int best_detection_idx = -1;
            
            for (size_t idx = 0; idx < detections->detections.size(); ++idx) {
                const auto& detection = detections->detections[idx];
                std::array<float, 4> current_bbox = {
                    static_cast<float>(detection.bbox.center.position.x),
                    static_cast<float>(detection.bbox.center.position.y),
                    static_cast<float>(detection.bbox.size.x),
                    static_cast<float>(detection.bbox.size.y)
                };
                
                float iou = calculate_iou(previous_bbox.value(), current_bbox);
                
                if (iou > best_iou && iou >= iou_threshold) {
                    best_iou = iou;
                    best_detection_idx = static_cast<int>(idx);
                }
            }
            
            return {best_iou, best_detection_idx};
        };

        // IOU tracking logic
        auto [best_iou, best_idx] = find_best_iou_match(data);
        
        const yolo_msgs::msg::Detection* selected_detection = nullptr;
        bool using_new_target = false;
        
        if (best_idx != -1) {
            // We found a good IOU match
            selected_detection = &data->detections[best_idx];
            target_id = selected_detection->id;
            using_new_target = false;
            
            RCLCPP_INFO_THROTTLE(_node.get_logger(), *_node.get_clock(), 2000, 
                "Tracking target ID: %s with IOU: %.3f", target_id.value().c_str(), best_iou);
            
        } else {
            // No good IOU match found - use the first detection and update ID
            selected_detection = &data->detections[0];
            target_id = selected_detection->id;  // CRITICAL: Update the ID to match the actual detection
            using_new_target = true;
            previous_bbox = std::nullopt;  // Reset previous bbox since we're tracking a new target
            
            if (_no_detection_counter < max_frames_to_keep_id) {
                RCLCPP_INFO_THROTTLE(_node.get_logger(), *_node.get_clock(), 2000, 
                    "Switched to new target ID: %s (no good IOU match)", target_id.value().c_str());
            } else {
                RCLCPP_INFO_THROTTLE(_node.get_logger(), *_node.get_clock(), 2000, 
                    "New target ID: %s", target_id.value().c_str());
            }
        }

        // Update previous bbox for next IOU calculation (only if we're consistently tracking)
        if (!using_new_target) {
            previous_bbox = {
                static_cast<float>(selected_detection->bbox.center.position.x),
                static_cast<float>(selected_detection->bbox.center.position.y),
                static_cast<float>(selected_detection->bbox.size.x),
                static_cast<float>(selected_detection->bbox.size.y)
            };
        }

        _has_detection = true;
        _no_detection_counter = 0;
        
        const auto& det = *selected_detection;
        float x = static_cast<float>(det.bbox.center.position.x);
        float y = static_cast<float>(det.bbox.center.position.y);
        float size_y = static_cast<float>(det.bbox.size.y);

        float current_yaw = px4_ros2::quaternionToYaw(_vehicle_attitude->attitude());

        // Control calculations
        const float yaw_kp = 0.5f;
        const float dist_kp = 1.5f;
        const float height_kp = -1.5f;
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
    // rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr _detection_sub;
    rclcpp::Subscription<yolo_msgs::msg::DetectionArray>::SharedPtr _detection_sub;
    std::shared_ptr<px4_ros2::TrajectorySetpointType> _trajectory_setpoint;
    std::shared_ptr<px4_ros2::OdometryAttitude> _vehicle_attitude;
    bool _has_detection;
    int _no_detection_counter;  // Counter for no detections
};

// MODES - TAKEOFF (ALR), YAW (DONE), FOLLOW (??)

class FollowTargetExecutor : public px4_ros2::ModeExecutorBase
{
public:
    explicit FollowTargetExecutor(px4_ros2::ModeBase& owned_mode)
        : ModeExecutorBase(px4_ros2::ModeExecutorBase::Settings{}, owned_mode)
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
        Done };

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
                }, 6.00f);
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
                RCLCPP_INFO(_node.get_logger(), "Target found!");
            }
            else if (_state == State::Following && !has_target) {
                // Check counter to decide behavior
                if (no_detection_counter < 100) {
                    // Hover for first 30 cycles (3 seconds at 100ms timer)
                    _mode.hoverMode();
                    RCLCPP_INFO_THROTTLE(_node.get_logger(), *_node.get_clock(), 2000, 
                        "Target lost! Hovering (counter: %d/30)", no_detection_counter);
                } else {
                    // After 30 cycles, switch to search mode with rotation
                    _state = State::Searching;
                    RCLCPP_INFO(_node.get_logger(), "Target lost! Switching to search mode with rotation");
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



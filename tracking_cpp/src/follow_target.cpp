// NO MODES = NO MODEEXEC
// No takeoff

#include <rclcpp/rclcpp.hpp>
#include <px4_ros2/control/setpoint_types/experimental/trajectory.hpp>
// #include <px4_ros2/components/mode.hpp>
#include <px4_ros2/components/node_with_mode.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <px4_ros2/odometry/attitude.hpp>
#include <Eigen/Geometry>

using namespace std::chrono_literals;

static const std::string kModeName = "follow_target";
static const bool kEnableDebugOutput = true;

class FollowTarget : public px4_ros2::ModeBase
{
public:
    explicit FollowTarget(rclcpp::Node& node)
        : px4_ros2::ModeBase(node, kModeName)
        , _node(node)
    {
        // Initialize setpoint and odometry
        _trajectory_setpoint = std::make_shared<px4_ros2::TrajectorySetpointType>(*this);
        _vehicle_attitude = std::make_shared<px4_ros2::OdometryAttitude>(*this);
        
        // Create subscriber for detections
        _detection_sub = _node.create_subscription<vision_msgs::msg::Detection2DArray>(
            "/detection_result", 
            rclcpp::QoS(10).best_effort(),
            std::bind(&FollowTarget::targetCallback, this, std::placeholders::_1));
        
        // Control gains
        _yaw_kp = 0.5f;
        _dist_kp = 1.5f;
        _height_kp = -1.5f;
    }

    void onActivate() override
    {
        RCLCPP_INFO(_node.get_logger(), "FollowTarget mode activated");
    }

    void onDeactivate() override
    {
        RCLCPP_INFO(_node.get_logger(), "FollowTarget mode deactivated");
    }

    void updateSetpoint(float dt_s) override
    {
        // This is called periodically by the framework
    }

private:
    void targetCallback(const vision_msgs::msg::Detection2DArray::SharedPtr data)
    {
        // Get current yaw from attitude
        float current_yaw = px4_ros2::quaternionToYaw(_vehicle_attitude->attitude());
        
        if (!data->detections.empty()) {
            const auto& detection = data->detections[0];
            float x = detection.bbox.center.position.x;
            float y = detection.bbox.center.position.y;
            float size_y = detection.bbox.size_y;
            
            RCLCPP_DEBUG(_node.get_logger(), "Detections - x: %.2f, y: %.2f, size_y: %.2f", x, y, size_y);

            // Calculate control commands
            constexpr float IMAGE_WIDTH = 1920.0f;
            constexpr float IMAGE_HEIGHT = 1080.0f;
            constexpr float CENTER_X = IMAGE_WIDTH / 2.0f;
            constexpr float CENTER_Y = IMAGE_HEIGHT / 2.0f;
            constexpr float DESIRED_BBOX_HEIGHT = 220.0f;

            // Calculate velocities in body frame
            float vbx = _dist_kp * (DESIRED_BBOX_HEIGHT - size_y) / DESIRED_BBOX_HEIGHT;
            float vbz = _height_kp * (CENTER_Y - y) / CENTER_Y;
            float yaw_rate = -_yaw_kp * (CENTER_X - x) / CENTER_X;

            // Convert body frame velocity to NED frame
            float ned_vx = vbx * std::cos(current_yaw);
            float ned_vy = vbx * std::sin(current_yaw);

            // Update trajectory setpoint
            _trajectory_setpoint->update(
                Eigen::Vector3f(ned_vx, ned_vy, vbz),
                {},
                {},
                yaw_rate
            );
            
        } else {
            // No detections - hold position and slow yaw rotation
            RCLCPP_DEBUG(_node.get_logger(), "NO DETECTIONS!");
            _trajectory_setpoint->update({}, Eigen::Vector3f(0.0f, 0.0f, -10.0f), {}, 0.2f);

        }
    }

    rclcpp::Node& _node;
    
    // Subscriptions
    rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr _detection_sub;
    
    // PX4 interfaces
    std::shared_ptr<px4_ros2::TrajectorySetpointType> _trajectory_setpoint;
    std::shared_ptr<px4_ros2::OdometryAttitude> _vehicle_attitude;

    // Control parameters
    float _yaw_kp;
    float _dist_kp;
    float _height_kp;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<px4_ros2::NodeWithMode<FollowTarget>>(kModeName, kEnableDebugOutput));
    rclcpp::shutdown();
    return 0;
}
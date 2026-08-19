// fire_hover_node.cpp
//
// Simple ROS2 C++ node for PX4 SITL / Gazebo / QGC.
//
// Behavior:
// 1. Ignore real fire detection (simulated trigger after startup).
// 2. Send OFFBOARD position setpoints.
// 3. "Hover above fire" = move to a fixed XY position and altitude.
// 4. Publish GNSS location of the fire/X500 on a ROS2 topic.
//
// Assumes px4_ros_com / px4_msgs bridge is running.
//
// Topics used:
// Publish:
//   /fmu/in/offboard_control_mode
//   /fmu/in/trajectory_setpoint
//   /fmu/in/vehicle_command
//   /fire_gnss_location        (sensor_msgs/NavSatFix)
//
// Subscribe:
//   /fmu/out/vehicle_global_position
//
// Build inside your ROS2 workspace.

#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"

#include "px4_msgs/msg/offboard_control_mode.hpp"
#include "px4_msgs/msg/trajectory_setpoint.hpp"
#include "px4_msgs/msg/vehicle_command.hpp"
#include "px4_msgs/msg/vehicle_global_position.hpp"

#include "sensor_msgs/msg/nav_sat_fix.hpp"

using namespace std::chrono_literals;

class FireHoverNode : public rclcpp::Node
{
public:
    FireHoverNode() : Node("fire_hover_node")
    {
        offboard_pub_ =
            create_publisher<px4_msgs::msg::OffboardControlMode>(
                "/fmu/in/offboard_control_mode", 10);

        traj_pub_ =
            create_publisher<px4_msgs::msg::TrajectorySetpoint>(
                "/fmu/in/trajectory_setpoint", 10);

        cmd_pub_ =
            create_publisher<px4_msgs::msg::VehicleCommand>(
                "/fmu/in/vehicle_command", 10);

        gnss_pub_ =
            create_publisher<sensor_msgs::msg::NavSatFix>(
                "/fire_gnss_location", 10);

        // global_sub_ =
        //     create_subscription<px4_msgs::msg::VehicleGlobalPosition>(
        //         "/fmu/out/vehicle_global_position",
        //         10,
        //         std::bind(&FireHoverNode::globalCallback, this, std::placeholders::_1));

        auto qos = rclcpp::QoS(rclcpp::KeepLast(10));
        qos.best_effort();
        qos.durability_volatile();

        global_sub_ =
            create_subscription<px4_msgs::msg::VehicleGlobalPosition>(
                "/fmu/out/vehicle_global_position",
                qos,
                std::bind(&FireHoverNode::globalCallback,
                        this,
                        std::placeholders::_1));



        timer_ = create_wall_timer(
            100ms,
            std::bind(&FireHoverNode::timerCallback, this));

        RCLCPP_INFO(get_logger(), "Fire hover node started");
    }

private:
    // Fixed fire location in local NED setpoint frame
    // x = North, y = East, z = Down
    const float fire_x_ = 10.0f;
    const float fire_y_ = 5.0f;
    const float hover_z_ = -8.0f;   // 8 meters above takeoff

    bool armed_ = false;
    bool offboard_enabled_ = false;
    int counter_ = 0;

    double current_lat_ = 0.0;
    double current_lon_ = 0.0;
    double current_alt_ = 0.0;

    rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_pub_;
    rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr traj_pub_;
    rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr cmd_pub_;
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr gnss_pub_;

    rclcpp::Subscription<px4_msgs::msg::VehicleGlobalPosition>::SharedPtr global_sub_;
    rclcpp::TimerBase::SharedPtr timer_;

    uint64_t now_us()
    {
        return this->get_clock()->now().nanoseconds() / 1000;
    }

    void globalCallback(
        const px4_msgs::msg::VehicleGlobalPosition::SharedPtr msg)
    {
        current_lat_ = msg->lat * 1e-7;
        current_lon_ = msg->lon * 1e-7;
        current_alt_ = msg->alt;

        // RCLCPP_INFO(this->get_logger(),
        //     "Lat: %.7f Lon: %.7f Alt: %.2f",
        //     msg->lat,
        //     msg->lon,
        //     msg->alt);

        

    }

    void publishOffboardControlMode()
    {
        px4_msgs::msg::OffboardControlMode msg{};
        msg.timestamp = now_us();
        msg.position = true;
        msg.velocity = false;
        msg.acceleration = false;
        msg.attitude = false;
        msg.body_rate = false;

        offboard_pub_->publish(msg);
    }

    void publishTrajectorySetpoint()
    {
        px4_msgs::msg::TrajectorySetpoint msg{};
        msg.timestamp = now_us();

        // Hover above fire = fixed setpoint
        msg.position = {fire_x_, fire_y_, hover_z_};
        msg.yaw = 0.0f;

        traj_pub_->publish(msg);
    }

    void publishVehicleCommand(
        uint16_t command,
        float param1 = 0.0,
        float param2 = 0.0)
    {
        px4_msgs::msg::VehicleCommand msg{};
        msg.timestamp = now_us();

        msg.param1 = param1;
        msg.param2 = param2;
        msg.command = command;

        msg.target_system = 1;
        msg.target_component = 1;
        msg.source_system = 1;
        msg.source_component = 1;
        msg.from_external = true;

        cmd_pub_->publish(msg);
    }

    void arm()
    {
        publishVehicleCommand(
            px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM,
            1.0);

        armed_ = true;
        RCLCPP_INFO(get_logger(), "Arm command sent");
    }

    void setOffboardMode()
    {
        publishVehicleCommand(
            px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE,
            1.0, 6.0); // PX4 offboard

        offboard_enabled_ = true;
        RCLCPP_INFO(get_logger(), "Offboard mode command sent");
    }

    void publishGnss()
    {
        sensor_msgs::msg::NavSatFix msg{};
        msg.header.stamp = now();
        msg.header.frame_id = "gps";

        // Publish current drone GNSS as fire/X500 location
        msg.latitude = current_lat_;
        msg.longitude = current_lon_;
        msg.altitude = current_alt_;

        gnss_pub_->publish(msg);
    }

    void timerCallback()
    {
        publishOffboardControlMode();
        publishTrajectorySetpoint();

        // PX4 requires some setpoints before switching to offboard
        if (counter_ == 20 && !offboard_enabled_)
            setOffboardMode();

        if (counter_ == 25 && !armed_)
            arm();

        // Simulated fire detected after startup
        if (counter_ > 30)
        {
            publishGnss();
        }

        counter_++;
    }
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<FireHoverNode>());
    rclcpp::shutdown();
    return 0;
}
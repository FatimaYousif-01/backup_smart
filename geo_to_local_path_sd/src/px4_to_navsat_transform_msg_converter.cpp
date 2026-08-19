/*
Simple node that republishes PX4 ROS2 msgs in msg types compatible for the navsat transform node from robot_localization.

Nils Rublein, Smart Mechatronics And Robotics, Saxion.
2025
*/

#include <rclcpp/rclcpp.hpp>

#include <px4_msgs/msg/sensor_combined.hpp>
#include <px4_msgs/msg/sensor_gps.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <rclcpp/qos.hpp>

#include "nav_msgs/msg/odometry.hpp"
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/quaternion.hpp>

#include "tf2_ros/transform_broadcaster.h"

#include <eigen3/Eigen/Eigen>

class Px4ToNavsatTransformMsgConverter : public rclcpp::Node
{
public:
    Px4ToNavsatTransformMsgConverter()
        : Node("px4_to_navsat_transform_msg_converter")
    {
        using std::placeholders::_1;

        // Use QoS for PX4 ROS2 msgs, see https://docs.px4.io/main/en/ros2/user_guide.html#ros-2-subscriber-qos-settings
        rmw_qos_profile_t qos_profile = rmw_qos_profile_sensor_data;
        auto qos = rclcpp::QoS(rclcpp::QoSInitialization(qos_profile.history, 5), qos_profile);

        imu_sub_ = this->create_subscription<px4_msgs::msg::SensorCombined>(
            "/fmu/out/sensor_combined", qos, std::bind(&Px4ToNavsatTransformMsgConverter::imuCallback, this, _1));

        gps_sub_ = this->create_subscription<px4_msgs::msg::SensorGps>(
            "/fmu/out/vehicle_gps_position", qos, std::bind(&Px4ToNavsatTransformMsgConverter::gpsCallback, this, _1));

        odom_sub_ = this->create_subscription<px4_msgs::msg::VehicleOdometry>(
            "/fmu/out/vehicle_odometry", qos, std::bind(&Px4ToNavsatTransformMsgConverter::odomCallback, this, _1));

        imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("/px4_navsat_bridge/imu", 10);
        gps_pub_ = this->create_publisher<sensor_msgs::msg::NavSatFix>("/px4_navsat_bridge/gps_fix", 10);
        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/px4_navsat_bridge/odometry", 10);

        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this); 
    }

private:
    rclcpp::Subscription<px4_msgs::msg::SensorCombined>::SharedPtr imu_sub_;
    rclcpp::Subscription<px4_msgs::msg::SensorGps>::SharedPtr gps_sub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr odom_sub_;

    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr gps_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;

    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;    

    void imuCallback(const px4_msgs::msg::SensorCombined::SharedPtr msg)
    {
        sensor_msgs::msg::Imu imu_msg;
        imu_msg.header.stamp = this->get_clock()->now();
        imu_msg.header.frame_id = "base_link";

        // Set fixed default Orientation. This is because the SensorCombined msg does not provide any orientation. 
        // For our purposes, we are going to use the orientation of VehicleOdometry from PX4 for the navsat transform node for the yaw estimation, 
        // which is already in a earth referenced, ENU frame (and thus provides absolute orienation).
        imu_msg.orientation.w = 1.0;
        imu_msg.orientation.x = 0.0;
        imu_msg.orientation.y = 0.0;
        imu_msg.orientation.z = 0.0;

        imu_msg.angular_velocity.x = msg->gyro_rad[0];
        imu_msg.angular_velocity.y = msg->gyro_rad[1];
        imu_msg.angular_velocity.z = msg->gyro_rad[2];

        // Typical gyro noise estimate: ~0.001 rad/s
        for (int i = 0; i < 8; ++i)
            imu_msg.angular_velocity_covariance[i] = 0.0;

        imu_msg.angular_velocity_covariance[0] = 1e-6;
        imu_msg.angular_velocity_covariance[4] = 1e-6;
        imu_msg.angular_velocity_covariance[8] = 1e-6;

        imu_msg.linear_acceleration.x = msg->accelerometer_m_s2[0];
        imu_msg.linear_acceleration.y = msg->accelerometer_m_s2[1];
        imu_msg.linear_acceleration.z = msg->accelerometer_m_s2[2];

        // Typical accel noise estimate: ~0.1 m/s²
        for (int i = 0; i < 8; ++i)
            imu_msg.linear_acceleration_covariance[i] = 0.0;

        imu_msg.linear_acceleration_covariance[0] = 1e-2;
        imu_msg.linear_acceleration_covariance[4] = 1e-2;
        imu_msg.linear_acceleration_covariance[8] = 1e-2;

        imu_pub_->publish(imu_msg);
    }

    void gpsCallback(const px4_msgs::msg::SensorGps::SharedPtr msg)
    {
        sensor_msgs::msg::NavSatFix gps_msg;
        gps_msg.header.stamp = this->get_clock()->now();
        gps_msg.header.frame_id = "gps_link";

        gps_msg.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;     // TODO: grab the actual status from PX4 msg and set accordingly!
        gps_msg.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;

        gps_msg.latitude = msg->latitude_deg;
        gps_msg.longitude = msg->longitude_deg;
        gps_msg.altitude = msg->altitude_msl_m;

        gps_msg.position_covariance = {
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0
        };
        gps_msg.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
        
        RCLCPP_DEBUG(this->get_logger(), "Reading GPS coords: LAT=%.7f, LON=%.7f, ALT=%.7f",
                    gps_msg.latitude,
                    gps_msg.longitude,
                    gps_msg.altitude);

        gps_pub_->publish(gps_msg);
    }

    /**
     * @brief Converts attitude from NED to ENU frame.
     * Performs reference frame change and quaternion rotation s.t. the identity quaternion points along the x-axis within its reference frame.
     *
     * @param q_ned Attitude quaternion in NED frame.
     * @return Attitude quaternion in ENU frame.
     */
    template<typename Type>
    Eigen::Quaternion<Type> attitudeNedToEnu(const Eigen::Quaternion<Type> & q_ned)
    {
    static constexpr Type kHalfSqrt2 = static_cast<Type>(0.7071067811865476);
    const Eigen::Quaternion<Type> q_ned_to_enu {0.0, kHalfSqrt2, kHalfSqrt2, 0.0};  // 180 deg along X, -90 deg along Z (intrinsic)
    const Eigen::Quaternion<Type> q_yaw_minus_pi_2{kHalfSqrt2, 0.0, 0.0, -kHalfSqrt2};  // -90 deg along Z

    return q_ned_to_enu * q_ned * q_yaw_minus_pi_2 * q_ned_to_enu.inverse();
    }

    /**
     * @brief Converts coordinates from NED to ENU frame.
     *
     * @param ned Coordinates in NED frame.
     * @return Coordinates in ENU frame.
     */
    template<typename T>
    static inline Eigen::Matrix<T, 3, 1> positionNedToEnu(const Eigen::Matrix<T, 3, 1> & ned)
    {
    return {ned.y(), ned.x(), -ned.z()};
    }

    /**
     * @brief Convert odometry msg from PX4 from END to ENU and publish 1) odometry pose msg and 2) odom->base_link tf.
     * 
     * @param msg 
     */
    void odomCallback(const px4_msgs::msg::VehicleOdometry::SharedPtr msg)
    {

        // Convert from NED to ENU
        const Eigen::Vector3f ned_position {msg->position[0], msg->position[1], msg->position[2]};
        const Eigen::Quaternionf ned_q {msg->q[0], msg->q[1], msg->q[2], msg->q[3]};
        const Eigen::Vector3f enu_position = positionNedToEnu(ned_position);
        const Eigen::Quaternionf enu_q = attitudeNedToEnu(ned_q);

        // Create new pose msg
        nav_msgs::msg::Odometry odom_msg;
        odom_msg.header.stamp = this->get_clock()->now();
        odom_msg.header.frame_id = "odom";
        odom_msg.child_frame_id = "base_link"; 

        // Pose
        odom_msg.pose.pose.position.x = enu_position[0];
        odom_msg.pose.pose.position.y = enu_position[1];                    
        odom_msg.pose.pose.position.z = enu_position[2];

        // Orientation
        odom_msg.pose.pose.orientation.w = enu_q.w();
        odom_msg.pose.pose.orientation.x = enu_q.x();
        odom_msg.pose.pose.orientation.y = enu_q.y();
        odom_msg.pose.pose.orientation.z = enu_q.z();
        
        // Fill covariances
        for (int i = 0; i < 36; ++i)
            odom_msg.pose.covariance[i] = 0.0;

        odom_msg.pose.covariance[0] = msg->position_variance[0];  // x
        odom_msg.pose.covariance[7] = msg->position_variance[7];  // y
        odom_msg.pose.covariance[14] = msg->position_variance[14]; // z
        odom_msg.pose.covariance[21] = msg->position_variance[21]; // roll
        odom_msg.pose.covariance[28] = msg->position_variance[28]; // pitch
        odom_msg.pose.covariance[35] = msg->position_variance[35]; // yaw

        odom_pub_->publish(odom_msg);

        // Publish odom->base_link tf
        geometry_msgs::msg::TransformStamped transform_msg;
        transform_msg.header.stamp = this->get_clock()->now();
        transform_msg.header.frame_id = odom_msg.header.frame_id;
        transform_msg.child_frame_id = odom_msg.child_frame_id;
        transform_msg.transform.translation.x = odom_msg.pose.pose.position.x;
        transform_msg.transform.translation.y = odom_msg.pose.pose.position.y;
        transform_msg.transform.translation.z = odom_msg.pose.pose.position.z;
        transform_msg.transform.rotation.x = odom_msg.pose.pose.orientation.x;
        transform_msg.transform.rotation.y = odom_msg.pose.pose.orientation.y;
        transform_msg.transform.rotation.z = odom_msg.pose.pose.orientation.z;
        transform_msg.transform.rotation.w = odom_msg.pose.pose.orientation.w;
        tf_broadcaster_->sendTransform(transform_msg);
    }
};


int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<Px4ToNavsatTransformMsgConverter>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

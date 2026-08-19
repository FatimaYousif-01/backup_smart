/*
Simple publisher node that 
* calls navsat transform node's /toLL service to get the GPS coordinates of the odometry origin and 
* publishes it as a datum.

Nils Rublein, SMART, 2025.
*/

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <robot_localization/srv/to_ll.hpp>

class DatumPublisher : public rclcpp::Node
{
public:
    DatumPublisher() : Node("datum_publisher")
    {
        // Create a callback group for the service client
        // https://docs.ros.org/en/humble/How-To-Guides/Using-callback-groups.html
        client_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

        // Options to assign the callback group
        rclcpp::SubscriptionOptions sub_opts;
        sub_opts.callback_group = client_cb_group_;

        // Publishers
        datum_pub_ = this->create_publisher<sensor_msgs::msg::NavSatFix>("/px4_navsat_bridge/datum", 10);
        toll_client_ = this->create_client<robot_localization::srv::ToLL>("/toLL", rmw_qos_profile_services_default, client_cb_group_);

        timer_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        timer_ = this->create_wall_timer(
            std::chrono::seconds(1), 
            std::bind(&DatumPublisher::timer_callback, this),
            timer_cb_group_);

        RCLCPP_INFO(this->get_logger(), "DatumPublisher initialized");
    }

private:
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr datum_pub_;
    rclcpp::Client<robot_localization::srv::ToLL>::SharedPtr toll_client_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::CallbackGroup::SharedPtr client_cb_group_;
    rclcpp::CallbackGroup::SharedPtr timer_cb_group_;

    bool datum_calculated = false;
    sensor_msgs::msg::NavSatFix datum_msg;

    void timer_callback()
    {
        // Request GPS coord from odometry origin from navsat transform node
        if (!datum_calculated){
            auto request = std::make_shared<robot_localization::srv::ToLL::Request>();
            request->map_point.x = 0.0;
            request->map_point.y = 0.0;
            request->map_point.z = 0.0; 
            auto future = toll_client_->async_send_request(request);

            if (future.wait_for(std::chrono::seconds(10)) != std::future_status::ready)
            {
                RCLCPP_ERROR(this->get_logger(), "toLL service call timed out.");
                return;
            }

            try 
            {
                auto response = future.get();
                auto ll_point = response->ll_point;
                RCLCPP_INFO(this->get_logger(), "Datum from odometry: Longitude=%.7f, Lattiude=%.7f, Altitude=%.7f",
                            ll_point.longitude,
                            ll_point.latitude,
                            ll_point.altitude);
                
                datum_msg.longitude = ll_point.longitude;
                datum_msg.latitude = ll_point.latitude;
                datum_msg.altitude = ll_point.altitude;
            } catch (const std::exception &e) {
                RCLCPP_ERROR(this->get_logger(), "toLL service call threw: %s", e.what());
                return;
            }
            datum_calculated = true;
        } 
        else 
        {
            datum_msg.header.frame_id = "map";
            datum_msg.header.stamp = this->get_clock()->now();
            datum_pub_->publish(datum_msg);
            RCLCPP_INFO_ONCE(this->get_logger(), "Publishing datum.");
        }
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<DatumPublisher>();
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
    return 0;
}

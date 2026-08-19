#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <robot_localization/srv/from_ll.hpp>

#include <GeographicLib/UTMUPS.hpp>
#include <GeographicLib/LocalCartesian.hpp>
#include <GeographicLib/Constants.hpp>
#include <GeographicLib/Geocentric.hpp>

#include "geographic_msgs/msg/geo_point.hpp"

class GeoToLocalPathNode : public rclcpp::Node
{
public:
    GeoToLocalPathNode() : Node("geo_to_local_path_node")
    {
        // Create a callback group for the service client
        // https://docs.ros.org/en/humble/How-To-Guides/Using-callback-groups.html
        client_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        
        // Options to assign the callback group
        rclcpp::SubscriptionOptions sub_opts;
        sub_opts.callback_group = client_cb_group_;

        datum_sub_ = this->create_subscription<sensor_msgs::msg::NavSatFix>(
            "/datum",
            rclcpp::SystemDefaultsQoS(),
            std::bind(&GeoToLocalPathNode::datum_callback, this, std::placeholders::_1),
            sub_opts);

        path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
            "/grasp_path",
            rclcpp::SystemDefaultsQoS(),
            std::bind(&GeoToLocalPathNode::path_callback, this, std::placeholders::_1),
            sub_opts);

        // Publisher
        adjusted_path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/navsat_utm_path", 10);

        // Service client
        fromll_client_ = this->create_client<robot_localization::srv::FromLL>("/fromLL", rmw_qos_profile_services_default, client_cb_group_);

        timer_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        timer_ = this->create_wall_timer(
            std::chrono::seconds(5), 
            std::bind(&GeoToLocalPathNode::timer_callback, this),
            timer_cb_group_);

        RCLCPP_INFO(this->get_logger(), "GeoToLocalPathNode initialized");
    }

private:
    std::string datum_topic_, input_path_topic_, output_path_topic_, fromLL_service_;
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr datum_sub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr adjusted_path_pub_;
    rclcpp::Client<robot_localization::srv::FromLL>::SharedPtr fromll_client_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::CallbackGroup::SharedPtr client_cb_group_;
    rclcpp::CallbackGroup::SharedPtr timer_cb_group_;

    nav_msgs::msg::Path::SharedPtr latest_path_;
    bool datum_received_ = false;
    std::array<double, 3> datum_;

    bool path_converted = false;
    nav_msgs::msg::Path adjusted_path;
    bool path_published_ = false;

    void datum_callback(const sensor_msgs::msg::NavSatFix::SharedPtr msg)
    {
        datum_ = {msg->latitude, msg->longitude, msg->altitude};
        datum_received_ = true;
        RCLCPP_DEBUG(this->get_logger(), "Datum set to: [%.8f, %.8f, %.8f]", datum_[0], datum_[1], datum_[2]);
    }

    void path_callback(const nav_msgs::msg::Path::SharedPtr msg)
{
    latest_path_ = msg;

    adjusted_path = nav_msgs::msg::Path();
    path_converted = false;
    path_published_ = false;

    RCLCPP_DEBUG(this->get_logger(),
                "Received new path with %zu poses, marking for reconversion",
                msg->poses.size());
}

    /**
     * @brief // Converts a local ENU coordinate to Latitude, Longitude, Altitude
     *
     * @param x
     * @param y
     * @param z
     * @param datum
     * @param lat_out
     * @param lon_out
     * @param alt_out
     */
    void enu_to_lat_lon(
        double x, double y, double z,
        const std::array<double, 3> &datum, // lat, lon, alt
        double &lat_out, double &lon_out, double &alt_out)
    {
        using namespace GeographicLib;

        Geocentric earth(Constants::WGS84_a(), Constants::WGS84_f());
        LocalCartesian projector(datum[0], datum[1], datum[2], earth);

        projector.Reverse(x, y, z, lat_out, lon_out, alt_out);
    }

    /**
     * @brief Project from UTM to Longitude, Latitude values. Uses the zone (integer 1-60) and a hemisphere flag (northp) to decode the lat/lon from the UTM system. Assumes utm_x is the true UTM Easting (already includes the 500,000m offset).
     *
     * @param utm_x
     * @param utm_y
     * @param utm_zone
     * @param northp
     * @param lat_out
     * @param lon_out
     */
    bool utm_to_ll(double utm_x, double utm_y, int utm_zone, bool northp, double &lat_out, double &lon_out)
    {
        try
        {
            GeographicLib::UTMUPS::Reverse(
                utm_zone,
                northp,
                utm_x,
                utm_y,
                lat_out,
                lon_out);
            return true;
        }
        catch (const GeographicLib::GeographicErr &e)
        {
            std::cerr << "UTM to LatLon conversion failed: " << e.what() << std::endl;
            return false;
        }
    }

    void timer_callback()
    {
        if (!datum_received_ || latest_path_ == nullptr || latest_path_->poses.empty())
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Waiting for /datum and/or non-empty /f2c_path.");
            return;
        }
            
        if (!fromll_client_->wait_for_service(std::chrono::milliseconds(100)))
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "/fromLL service not available.");
            return;
        }

        // Convert path to UTM frame only once and then keep publishing it.
        if(!path_converted)
        {
            RCLCPP_INFO(this->get_logger(), "Calculating UTM transformations ...");
            size_t nmbr_points = 0;
            auto start = this->get_clock()->now();

            // Call /fromLL service for every point in the f2c path.
            for (const auto &pose_stamped : latest_path_->poses)
            {
                double x = pose_stamped.pose.position.x;
                double y = pose_stamped.pose.position.y;
                double z = pose_stamped.pose.position.z;

                // First, we transform the f2c path from local cartesian coords to Longitude, Latitude values, so they can be used for the /fromLL service from the navsat transform node.
                double lat, lon, alt;
                enu_to_lat_lon(x, y, z, datum_, lat, lon, alt);

                // Then call the /fromLL service to get the local cartesian coords in the frame of the robot.
                RCLCPP_DEBUG(this->get_logger(), "Sending LLA: [%f, %f, %f]", lat, lon, alt);
                auto request = std::make_shared<robot_localization::srv::FromLL::Request>();
                request->ll_point.latitude = lat;
                request->ll_point.longitude = lon;
                request->ll_point.altitude = alt;
                auto future = fromll_client_->async_send_request(request);

                if (future.wait_for(std::chrono::seconds(10)) != std::future_status::ready)
                {
                    RCLCPP_ERROR(this->get_logger(), "fromLL service call timed out.");
                    return;
                }

                try {
                    auto response = future.get();
                    auto map_point = response->map_point;
                    RCLCPP_DEBUG(this->get_logger(), "Got response: x=%.3f, y=%.3f, z=%.3f",
                                map_point.x,
                                map_point.y,
                                map_point.z);

                    geometry_msgs::msg::PoseStamped new_pose = pose_stamped;
                    new_pose.pose.position = map_point;
                    new_pose.pose.position.z = pose_stamped.pose.position.z;; // Set height to mission_height from f2c_ros2_planner path
                    adjusted_path.poses.push_back(new_pose);
                    nmbr_points++;
                } catch (const std::exception &e) {
                    RCLCPP_ERROR(this->get_logger(), "fromLL service call threw: %s", e.what());
                    return;
                }
            }

            auto stop = this->get_clock()->now();
            auto duration = (stop - start).seconds();
            RCLCPP_INFO(this->get_logger(), "F2C path converted to robot frame.");
            RCLCPP_INFO(this->get_logger(), "Execution took %.1f seconds for %zu points.", duration, nmbr_points);
            path_converted = true;
        }
        
        adjusted_path.header = latest_path_->header;
        if(!path_published_)
        {
            adjusted_path_pub_->publish(adjusted_path);
            RCLCPP_INFO_ONCE(this->get_logger(), "Publishing UTM converted path.");
            path_published_ = true;
        }
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<GeoToLocalPathNode>();
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
    return 0;
}

# Geo to Local Path

This ROS 2 package transforms a path (e.g. generated from a KML polygon) from a UTM or local ENU reference frame into the local map frame used by a robot.

## Motivation

When working with GPS-based data such as KML field boundaries, it's common to use a fixed datum (e.g., first point in the polygon). However, your robot’s localization frame might be based on a different datum (e.g., its initial GPS fix). This package ensures proper alignment by:
- Reprojecting coordinates from UTM to latitude/longitude
- Using `navsat_transform_node`'s `fromLL` service to convert LLA into map-frame coordinates
- Publishing a corrected `nav_msgs::Path`
- Publishing a `datum` of the drone's odometry origin, that can be used in RVIZ for the `aerial display map` from the [rviz_satellite](https://github.com/nobleo/rviz_satellite) pkg.

## Context

In the Bevers project we would like to do GPS based areal coverage. To do so we are using the fields2cover library for coverage planning, however the resulting path needs to be expressed in the local frame of the robot.

Previously, the `/fromLL` service has been used by Kees van Teefelen with SPOT for global localization to this conversion:
* fromLL https://bitbucket.org/mechatronica/spot/src/master/spot_scripts/spot_scripts/geojson_navigation_client.py
* Used RL & navsat params
  * https://bitbucket.org/mechatronica/spot/src/master/spot_localization/config/localization_params.yaml
  * https://bitbucket.org/mechatronica/spot/src/master/spot_localization/launch/localization.launch.py

In this package we are following the same approach, specifically for PX4 based drones.

## Dependencies

- ROS 2 Humble
- `robot_localization`
- `GeographicLib` (installed by default with ROS)
- X500 Gazebo simulation and it's dependecies: https://docs.px4.io/main/en/ros2/user_guide

## Installation

```bash
cd ~/ros2_ws/src
git clone git@bitbucket.org:mechatronica/geo_to_local_path.git
cd ..
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select geo_to_local_path
source install/setup.bash
```

## Usage

### Simulation

Let's start with setting some specific GPS position and yaw at start of the simulation. Based on the PX4 documentation, we can run the following:
```
cd PX4-Autopilot/

# Set Home position. In this case, we are at the Volkspark of Enschede.
export PX4_HOME_LAT=52.217365747117455
export PX4_HOME_LON=6.877429106837368
export PX4_HOME_ALT=0.0

# Set starting pose and start simulation.
PX4_SYS_AUTOSTART=4001 PX4_GZ_MODEL_POSE="0,0,0,0,0,0.7853982" PX4_SIM_MODEL=gz_x500 ./build/px4_sitl_default/bin/px4
```

Here, `PX4_GZ_MODEL_POSE` takes in `x,y,z,r,p,y` as arguments and does sets the drone at the origin with a 45 degree yaw orienation (ENU frame). For more information, see [Set Custom Takeoff Location ](https://docs.px4.io/main/en/sim_gazebo_gz/#set-custom-takeoff-location) and [Usage/Configuration Options ](https://docs.px4.io/main/en/sim_gazebo_gz/#set-custom-takeoff-location).

Next, start the XRCE client :
```bash
MicroXRCEAgent udp4 -p 8888
```

***

Next, start the f2c ROS2 node.
First, start the service server:
```bash
ros2 launch f2c_ros2_planner service.launch.py
```

Then, send a request via the client:
```bash
ros2 launch f2c_ros2_planner sarax_client.launch.py
```

***

Finally, run this node to convert the f2c path from an arbitrary local cartesian frame to the local frame of the robot:
```bash
ros2 launch geo_to_local_path geo_to_local_path_px4.launch.py
```

## ROS Topics

TODO: Make a sys arch diagram

| Topic Name       | Type                          | Node                   | Description                                       |
|------------------|-------------------------------|------------------------|---------------------------------------------------|
| `/datum`         | `sensor_msgs/msg/NavSatFix`   | `kml_ros2_parser`      | GPS datum used as origin for local ENU projection from the kml ros2 parser pkg |
| `/f2c_path`      | `nav_msgs/msg/Path`           | `f2c_ros2_planner`     | Input path in Cartesian coordinates (ENU frame)   |
| `/navsat_utm_path` | `nav_msgs/msg/Path`         | `geo_to_local_node`    | Path transformed into robot's local ENU/map frame |
| `/px4_navsat_bridge/datum` | `sensor_msgs/msg/NavSatFix` | `datum_publisher` | Datum from PX4 odometry, obtained using the `/toLL` service from navsat transformation node. Use this datum in RVIZ to show the utm converted path |
| `/px4_navsat_bridge/imu` | `sensor_msgs::msg::Imu` | `px4_to_navsat_transform_msg_converter` | Converts msg from `px4_msgs` to a ROS msg that is compatible with navsat transformation node |
| `/px4_navsat_bridge/gps_fix` | `sensor_msgs::msg::NavSatFix` | `px4_to_navsat_transform_msg_converter` | Converts msg from `px4_msgs` to a ROS msg that is compatible with navsat transformation node |
| `/px4_navsat_bridge/odometry` | `nav_msgs::msg::Odometry` | `px4_to_navsat_transform_msg_converter` | Converts msg from `px4_msgs` to a ROS msg that is compatible with navsat transformation node. Also converts from NED to ENU frame! |


## ROS Params
navsat_params: for reference, see the [documentation](https://github.com/cra-ros-pkg/robot_localization/blob/rolling-devel/params/navsat_transform.yaml) of robot_localization.

## When using a real drone
Check the following parameters for the navsat transform node:
* Easting/northing, does the drone report 0 degrees yaw when facing east? See ... 
* Magnetic declination of your test location, see https://www.ngdc.noaa.gov/geomag/calculators/magcalc.shtml
* Adjust tf from baselink -> gps_link with actual values (in ENU frame) in `geo_to_local_path_px4.launch.py`
* ...

# TODO
* Add system architecture diagram
* Debug: timer call back breaks, freezes some time.
* Have both options
  * Local ENU -> LLA (small fields)
  * UTM -> LLA (large fields)

# Notes

## How does /fromLL work?
* Converts LLA (lat/lon/alt) → Cartesian (ENU or UTM) → map frame.
  * if use_local_cartesian: true, then uses local ENU projection, otherwise UTM.
  * This gives you a raw 3D Cartesian point in a "world" frame, not yet aligned with your robot’s map or odometry frame.
* `cartesianToMap()`:
  * does the final transformation of a GPS coordinate (lat/lon/alt) into a local Cartesian map frame point, and returns it via the FromLL service response. This is based on `cartesian_world_transform_` which holds the cartesian->odom transform

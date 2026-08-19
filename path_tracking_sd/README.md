# Path_tracking #
ROS 2 package that provides a path tracking and mission-flow framework for PX4 offboard control. It tracks a predefined path with a Pure Pursuit controller (XY) while using a height/altitude position controller (Z), and publishes TrajectorySetpoint messages to PX4.

## What this package does ##
* Subscribes to a path on /navsat_utm_path
* Runs a mission state machine
* Publishes PX4 offboard commands and trajectory setpoints

## ROS 2 Topics
### Subscribed
- `/fmu/out/vehicle_odometry` — odometry feedback (pose/velocity)
- `/fmu/out/vehicle_control_mode` — PX4 control/offboard status
- `/fmu/out/home_position` — home reference used for initialization
- `/navsat_utm_path` — input path (UTM/global frame)

### Published
- `/fmu/in/offboard_control_mode` — PX4 offboard control mode message
- `/fmu/in/trajectory_setpoint` — setpoints for PX4 controllers
- `/fmu/in/vehicle_command` — arming/mode commands
- `/vehicle_pose` — debug/visualization pose (e.g., RViz)

## Features ##
* Subscribes to path on topic `/navsat_utm_path`
* Publishes trajectory setpoints for downstream PX4 controllers on `/fmu/in/trajectory_setpoint`
* Implements pure pursuit controller for x/y tracking and position control for the height
* Configurable parameters for velocity, takeoff height, and acceleration
* Built-in state machine for mission flow management:
  
![](docs/images/mission-state-machine.png)

## Dependencies ##
* px4_msgs: https://github.com/PX4/px4_msgs
* px4_ros_com: https://github.com/PX4/px4_ros_com
* A PX4 SITL or hardware setup capable of offboard control (e.g., https://docs.px4.io/main/en/ros2/user_guide)

## Installation ##
        cd ~/ros2_ws/src
        git clone git@bitbucket.org:mechatronica/path_tracking.git
        cd ..
        colcon build --packages-select path_tracking --symlink-install
        source install/setup.bash

## Configuration (ROS 2 parameters)

The behaviour of the path tracker can be tuned via ROS 2 parameters (typically set in the launch file or a YAML config).

Example parameters:

```yaml
path_control:
  ros__parameters:
    take_off_height: 5.0                # [m] Initial ascent height after takeoff
    take_off_velocity: 0.5              # [m/s] Vertical takeoff speed
    ppc_velocity: 1.5                   # [m/s] Pure Pursuit cruise speed (recommended < 2.0)
    max_acceleration: 2.0               # [m/s^2] Acceleration limit (tune for smoothness)
    state_transition_tolerance: 0.3     # [m] Distance threshold to consider a waypoint reached
```
## Quick start (Navigation Pipeline Example)
This section describes an **example** end-to-end pipeline that includes:
1) a KML file parser
2) a path planner
3) global to local conversion
4) the `path_tracking` controller.

> `path_tracking` itself is planner-agnostic: any planner can be used as long as it publishes a compatible path (global or local frame).

### Navigation pipeline components ###
The following packages are used in the example end-to-end pipeline and should be installed in your ROS 2 workspace. Install them by following the instructions in their respective repositories:
* KML file parser: https://bitbucket.org/mechatronica/kml_ros2_parsing/src/main/?search_id=a04de467-47b7-4a98-9207-00e3fcc8f852
* Path planner: https://bitbucket.org/mechatronica/f2c_ros2_planner/src/master/
* UTM conversion: https://bitbucket.org/mechatronica/geo_to_local_path/src/master/
  
![](docs/images/BEVERS-architecture.jpg)

### Simulation ###
1) Start **QGroundControl**
2) Start PX4 SITL for **gz_x500** (from your PX4-Autopilot folder)
   
        cd ~/PX4-Autopilot
        make px4_sitl gz_x500

3) Open terminals for the ROS 2 pipeline. In each terminal, source your workspace:
   
        cd ~/ros2_ws
        source install/setup.bash
        
4) Launch the pipeline. Use seperate terminals:
   1) Terminal 1: Planner service
   
            ros2 launch f2c_ros2_planner service.launch.py

* In Plotjuggler you can plot the pure pursuit controller metrics
* Load the plot window layout "data_plotting.xml" which can be found in the path_tracking folder


***

# GRASP + Person Tracking Integration

Launch only Grasp, without any person tracking:
```bash
ros2 launch path_tracking grasp_only.launch.py
```

Launch Grasp with RGB or thermal based person following:
```bash
ros2 launch path_tracking grasp_follow_rgb.launch.py
```

```bash
ros2 launch path_tracking grasp_follow_thermal.launch.py
```

Run either RGB or thermal based person tracking without GRASP. Here the drone will first climb to the `take_off_height` and then scan for people:

```bash
ros2 launch path_tracking follow_rgb_only.launch.py
```

```bash
ros2 launch path_tracking follow_thermal_only.launch.py
```

Then send the trigger service request for the grasp path planner:
```bash
ros2 service call plan std_srvs/srv/Trigger {}
```

Finally, arm the drone to take off.

# TODO

- Update Readme
- Add `RVIZ` launch file
- Clean up code
  - Make `.yaml` files for different cameras (intrinsics, detection topics, etc) and load via launch files. Remove the `rgb.` and `thermal.` parameters in `path_control.cpp`.
- Add detection launch files for different scenarios
  - USB cam + YOLO
  - FLir usb + fieldscan + Yolo
- Test RGB & Thermal scenarios in simulation	
- Test with real drone

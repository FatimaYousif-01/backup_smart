# kml_ros2_parsing

This ROS 2 package parses a `.kml` file containing geographic polygon data (e.g., Area of Interest and No-Go Zones), converts the GPS coordinates to a local Cartesian frame, and publishes them as ROS messages.

## Features

- Parses KML files using the `libkml` library.
- Extracts polygons marked as:
  - `aoi*` → Area Of Interest (only the first one is used)
  - `nogo*` → No-Go Zones (can have multiple). To be used for global obstacle avoidance.
- Converts WGS84 (lat/lon/alt) coordinates to a local ENU frame using `GeographicLib`.

## Published Topics

| Topic            | Message Type                           | Description                          |
| ---------------- | -------------------------------------- | ------------------------------------ |
| `/aoi_polygon`   | `geometry_msgs::msg::PolygonStamped`   | Parsed AOI polygon in local frame    |
| `/nogo_polygons` | `kml_ros2_parsing::msg::PolygonArray` | List of No-Go Zone polygons          |
| `/datum`         | `sensor_msgs::msg::NavSatFix`          | WGS84 origin used for ENU conversion |


## Dependencies

Install `rviz_satellite` for the `AerialMap` display:
```bash
sudo apt install ros-humble-rviz-satellite
```

You will need [GeographicLib](https://geographiclib.sourceforge.io/C++/doc/install.html)

If you have already installed it as binaries (standard library on Ubuntu), you need to link it so that `colcon` can see it:
```bash
sudo ln -s /usr/share/cmake/geographiclib/FindGeographicLib.cmake /usr/share/cmake-3.22/Modules/
```

Note `cmake-3.22` may be different depending on your ubuntu version, e.g. on Ubuntu 24.04 this should be cmake-28 ... 

## Installation
Navigate to your `ros2_ws` and run
```bash
colcon build --symlink-install
source install/setup.bash
```

## Usage 

### Run ROS2 node
A sample `KML` file is provided in this package.

You can run the node via:
```bash
ros2 launch kml_ros2_parsing polygon_parser.launch.py
```

### Create your own KML file
* Create a `KML` file in [Google Earth](https://earth.google.com/web/@52.21906626,6.88827146,36.76607656a,241.27384933d,35y,0h,0t,0r/data=CgRCAggBOgMKATBKDQj___________8BEAA).
* Next click at the top on `Add` and then `Path or Polygon`. 
* Go zone: Draw your desired polygon shape and save the polygon under `aoi_<name>`.
* No-go zone: Draw your desired polygon shape and save the polygon under `nogo_<name>`.
* Click on `File` and export the `KML` file.

Fore more details see [KML Basics](https://developers.google.com/kml/documentation/kml_tut).

Finally, add the path to your `KML` file in `config/params.yaml`. This will overwrite the provided sample file.

### RVIZ
You can vizualize the polygons in `RVIZ2` by running
```bash
rviz2
```
and the selecting the `config` file `launch/rviz/rviz_config.rviz`.


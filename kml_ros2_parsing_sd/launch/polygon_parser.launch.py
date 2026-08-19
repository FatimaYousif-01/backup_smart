from launch import LaunchDescription
from launch_ros.actions import Node
import os
import yaml
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_share = get_package_share_directory("kml_ros2_parsing")
    params_yaml = os.path.join(pkg_share, "config", "params.yaml")

    with open(params_yaml, "r") as f:
        data = yaml.safe_load(f) or {}

    node_params = (data.get("polygon_parser", {}) or {}).get("ros__parameters", {}) or {}

    kml_file = node_params.get("kml_file", "zurich.kml")
    kml_dir = node_params.get("kml_dir", "")
    wp_file = node_params.get("waypoint_params_file", "waypoint_params.yaml")

    default_kml_dir = os.path.join(pkg_share, "resources")
    default_wp_dir = os.path.join(pkg_share, "config")

    resolved_kml_dir = kml_dir if kml_dir else default_kml_dir
    resolved_kml_path = os.path.join(resolved_kml_dir, kml_file)
    resolved_wp_path = os.path.join(default_wp_dir, wp_file)

    if not os.path.isfile(resolved_kml_path):
        raise RuntimeError(f"KML file not found: {resolved_kml_path}")

    resolved_overrides = {
        "kml_file_path": resolved_kml_path,
        "wp_config_file_path": resolved_wp_path,
    }

    return LaunchDescription([
        Node(
            package="kml_ros2_parsing",
            executable="polygon_parser",
            name="polygon_parser",
            output="screen",
            parameters=[params_yaml, resolved_overrides],
            arguments=["--ros-args", "--log-level", "INFO"],
        )
    ])

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_share = get_package_share_directory('waypoint_publisher')
    params_file = os.path.join(pkg_share, 'config', 'params.yaml')

    return LaunchDescription([
        Node(
            package='waypoint_publisher',
            executable='waypoint_publisher_node',
            name='waypoint_publisher',
            output='screen',
            parameters=[params_file]
        )
    ])

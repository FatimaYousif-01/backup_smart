from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_share = get_package_share_directory('grasp_path_planner')
    default_params = os.path.join(pkg_share, 'config', 'params.yaml')

    params_file = LaunchConfiguration('params_file', default=default_params)

    declare_params_file = DeclareLaunchArgument(
        'params_file',
        default_value=default_params,
        description='Full path to parameter YAML file'
    )

    planner_node = Node(
        package='grasp_path_planner',
        executable='grasp_path_planner_node',
        name='grasp_path_planner',
        output='screen',
        parameters=[params_file],
    )

    ld = LaunchDescription()
    ld.add_action(declare_params_file)
    ld.add_action(planner_node)
    return ld

from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import IncludeLaunchDescription
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    delay = 2.0  # seconds between each launch

    micro_xrce = ExecuteProcess(
        cmd=["MicroXRCEAgent", "udp4", "-p", "8888"],
        name="micro_xrce_agent",
        output="screen",
    )

    cam_det = TimerAction(
        period=delay * 1,
        actions=[ExecuteProcess(
            cmd=["ros2", "launch", "path_tracking", "detection_thermal.launch.py"],
            name="cam_det",
            output="screen",
        )],
    )

    gimbal = TimerAction(
        period=delay * 2,
        actions=[ExecuteProcess(
            cmd=["ros2", "launch", "ros2_gremsy", "gremsy_node.launch.py"],
            name="gimbal",
            output="screen",
        )],
    )
    
    path_tracking = TimerAction(
        period=delay * 3,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        get_package_share_directory('path_tracking'),
                        'launch',
                        'path_tracking.launch.py'
                    )
                ),
                launch_arguments={
                    'enable_grasp_patrol': 'false',
                    'enable_person_following': 'true',
                    'detection_camera_type': 'THERMAL'
                }.items()
            )
        ],
    )

    return LaunchDescription([
        micro_xrce,
        path_tracking,
        gimbal,
        cam_det,
    ])
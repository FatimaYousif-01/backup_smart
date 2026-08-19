# detection_rgb.launch.py

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    # USB camera node
    usb_cam_node = Node(
        package='usb_cam',
        executable='usb_cam_node_exe',
        name='usb_cam',
        output='screen',
        parameters=[
            '/home/x500/security_ws/src/usb_cam/config/params_1.yaml'
        ]
    )

    # Ultralytics tracker launch
    ultralytics_launch = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ultralytics_ros'),
                'launch',
                'tracker.launch.xml'
            )
        ),
        launch_arguments={
            'debug': 'false'
        }.items()
    )

    return LaunchDescription([
        usb_cam_node,
        ultralytics_launch
    ])
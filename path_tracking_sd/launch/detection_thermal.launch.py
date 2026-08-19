# thermal_detection.launch.py

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    # FLIR Boson camera
    flir_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('flir_boson_usb_ros2'),
                'launch',
                'flir_boson_left.launch.py'
            )
        )
    )

    # Field scale node
    field_scale_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('field_scale_ros2'),
                'launch',
                'field_scale_ros2.launch.py'
            )
        )
    )

    # YOLO detection
    yolo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ros2_yolo_detection'),
                'launch',
                'yolo_detection_bbox_info.launch.py'
            )
        )
    )

    return LaunchDescription([
        flir_launch,
        # field_scale_launch,
        yolo_launch,
    ])

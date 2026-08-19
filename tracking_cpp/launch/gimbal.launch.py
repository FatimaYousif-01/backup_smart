from launch import LaunchDescription
from launch.actions import ExecuteProcess


def generate_launch_description():

    microxrce = ExecuteProcess(
        cmd=['MicroXRCEAgent', 'udp4', '-p', '8888'],
        output='screen'
    )

    px4 = ExecuteProcess(
        cmd=['make', 'px4_sitl', 'gz_x500_gimbal'],
        cwd='/home/fsaxion/PX4-Autopilot',
        output='screen'
    )

    ros_gz_bridge = ExecuteProcess(
        cmd=[
            'ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',

            '/model/x500_gimbal_0/command/gimbal_pitch@std_msgs/msg/Float64@gz.msgs.Double',
            '/model/x500_gimbal_0/command/gimbal_roll@std_msgs/msg/Float64@gz.msgs.Double',
            '/model/x500_gimbal_0/command/gimbal_yaw@std_msgs/msg/Float64@gz.msgs.Double',
            '/world/default/model/x500_gimbal_0/link/camera_link/sensor/camera/image@sensor_msgs/msg/Image@gz.msgs.Image',


             # Joint states
            # '/world/default/state@sensor_msgs/msg/JointState@gz.msgs.WorldStatistics',
        ],
        output='screen'
    )

    # qgc = ExecuteProcess(
    #     cmd=['qgc'],
    #     output='screen'
    # )
    
    qgc = ExecuteProcess(
    cmd=['/home/fsaxion/Downloads/QGroundControl-x86_642.AppImage'],
    output='screen'
    )

    yolo = ExecuteProcess(
        # cmd=['ros2', 'launch', 'yolo_bringup', 'yolo.launch.py'],
        cmd=['ros2', 'launch', 'yolo_bringup', 'yolo.launch.py', 'input_image_topic:=/world/default/model/x500_gimbal_0/link/camera_link/sensor/camera/image'], 
        output='screen'
    )

    gimbal_script = ExecuteProcess(
        cmd=['python3', '/home/fatima/ros2_ws/src/target_tracking/target_tracking/gimbal.py'],
        output='screen'
    )

    return LaunchDescription([
        microxrce,
        px4,
        ros_gz_bridge,
        qgc,
        yolo,
        # gimbal_script
    ])
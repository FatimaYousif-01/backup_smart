from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction


def generate_launch_description():

    return LaunchDescription([

        # 0. Start Micro XRCE Agent
        # ExecuteProcess(
        #     cmd=['MicroXRCEAgent', 'udp4', '-p', '8888'],
        #     output='screen'
        # ),

        # 1. kml_ros2_parsing
        TimerAction(
            period=2.0,
            actions=[
                ExecuteProcess(
                    cmd=['ros2', 'launch', 'kml_ros2_parsing', 'polygon_parser.launch.py'],
                    output='screen'
                )
            ]
        ),

        # 2. waypoint publisher
        TimerAction(
            period=4.0,
            actions=[
                ExecuteProcess(
                    cmd=['ros2', 'launch', 'waypoint_publisher', 'waypoint_publisher.launch.py'],
                    output='screen'
                )
            ]
        ),

        # 3. grasp node
        TimerAction(
            period=6.0,
            actions=[
                ExecuteProcess(
                    cmd=['ros2', 'launch', 'grasp_path_planner', 'grasp_path_planner.launch.py'],
                    output='screen'
                )
            ]
        ),

        # 4. geo to local node
        TimerAction(
            period=8.0,
            actions=[
                ExecuteProcess(
                    cmd=['ros2', 'launch', 'geo_to_local_path', 'geo_to_local_path_px4.launch.py'],
                    output='screen'
                )
            ]
        ),

        # 5. call grasp service
        TimerAction(
            period=12.0,
            actions=[
                ExecuteProcess(
                    cmd=[
                        'ros2', 'service', 'call',
                        'plan',
                        'std_srvs/srv/Trigger',
                        '{}'
                    ],
                    output='screen'
                )
            ]
        ),

        # 6. path tracker
        # TimerAction(
        #     period=14.0,
        #     actions=[
        #         ExecuteProcess(
        #             cmd=['ros2', 'launch', 'path_tracking', 'path_tracking.launch.py'],
        #             output='screen'
        #         )
        #     ]
        # ),

    ])
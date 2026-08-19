from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():

    # Arguments
    # This sim argument seems to break robot_localization and also does not seem to be needed since we can run the full pipeline with Gazebo with this argument set to false ... remove?
    sim_arg = DeclareLaunchArgument(name='sim', default_value='false', choices=['true', 'false'],
                                    description='Set to true to switch from hardware to simulation in the loop')
    
    # Params 
    params = os.path.join(
        get_package_share_directory('geo_to_local_path'),
        'config',
        'params.yaml'
    )    
    localization_params = os.path.join(
        get_package_share_directory('geo_to_local_path'),
        'config',
        'localization_params.yaml'
    )

    # Nodes
    navsat_node = Node(
        package="robot_localization",
        executable="navsat_transform_node",
        name="navsat_transform_node",
        output="screen",
        parameters=[{'use_sim_time': LaunchConfiguration('sim')},
                    localization_params], 
        remappings=[('gps/fix', '/px4_navsat_bridge/gps_fix'), # /fmu/out/vehicle_gps_position
                    ('/imu', '/px4_navsat_bridge/imu'),     #  /fmu/out/sensor_combined
                    ('odometry/filtered', '/px4_navsat_bridge/odometry'), # /fmu/out/vehicle_odometry
                    ('odometry/gps', '/navsat_transform/navsat_odometry'),
                    ('gps/filtered', '/navsat_transform/filtered_gps_fix')
                    ]
    )
    geo_to_local_path_node = Node(
        package="geo_to_local_path",
        executable="geo_to_local_path_node",
        name="geo_to_local_path_node",
        parameters=[{'use_sim_time': LaunchConfiguration('sim')}, 
                    params],
        output="screen"
    )
    px4_to_navsat_transform_msg_converter = Node(
        package="geo_to_local_path",
        executable="px4_to_navsat_transform_msg_converter",
        name="px4_to_standard_converter",
        parameters=[{'use_sim_time': LaunchConfiguration('sim')}],
        output="screen"
    )
    gps_tf_publisher = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='gps_static_tf_pub',
        parameters=[{'use_sim_time': LaunchConfiguration('sim')}],
        arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'gps_link'], # This has to be in the ENU frame for navsat transform node.
        output='screen'
    )
    datum_publisher_node = Node(
        package="geo_to_local_path",
        executable="datum_publisher",
        name="datum_publisher",
        parameters=[{'use_sim_time': LaunchConfiguration('sim')}],
        output="screen"
    )

    return LaunchDescription([
        sim_arg,
        navsat_node,
        gps_tf_publisher,
        geo_to_local_path_node,
        datum_publisher_node,
        px4_to_navsat_transform_msg_converter # Convert px4_msgs to msg types compatible for navsat_node.
    ])

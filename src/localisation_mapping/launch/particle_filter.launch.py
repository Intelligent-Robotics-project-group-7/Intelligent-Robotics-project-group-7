import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('localisation_mapping')
    default_params = os.path.join(pkg_share, 'config', 'pf_params.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    use_synthetic_map = LaunchConfiguration('use_synthetic_map')
    publish_map_to_odom = LaunchConfiguration('publish_map_to_odom')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation time from /clock',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Particle filter parameter YAML',
        ),
        DeclareLaunchArgument(
            'use_synthetic_map',
            default_value='false',
            description='If true, use a built-in box map instead of /map',
        ),
        DeclareLaunchArgument(
            'publish_map_to_odom',
            default_value='false',
            description='If true, publish map -> odom from the PF pose (SLAM must be off)',
        ),
        Node(
            package='localisation_mapping',
            executable='particle_filter_node',
            name='particle_filter_node',
            output='screen',
            parameters=[
                params_file,
                {
                    'use_sim_time': use_sim_time,
                    'use_synthetic_map': use_synthetic_map,
                    'publish_map_to_odom': publish_map_to_odom,
                },
            ],
        ),
    ])

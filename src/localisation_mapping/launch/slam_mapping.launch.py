import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('rviz')

    # SLAM Toolbox launch file
    slam_launch = os.path.join(
        get_package_share_directory('slam_toolbox'),
        'launch',
        'online_async_launch.py'
    )

    # Custom SLAM configuration
    slam_params = os.path.join(
        get_package_share_directory('localisation_mapping'),
        'config',
        'slam_params.yaml'
    )

    # Start SLAM Toolbox in mapping mode
    slam_toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(slam_launch),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam_params_file': slam_params
        }.items()
    )

    # Visualise live mapping
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='mapping_rviz',
        output='screen',
        parameters=[{
            'use_sim_time': ParameterValue(
                use_sim_time,
                value_type=bool
            )
        }],
        condition=IfCondition(use_rviz)
    )

    return LaunchDescription([

        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation time from Gazebo'
        ),

        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Launch RViz for mapping visualisation'
        ),

        slam_toolbox,

        rviz_node
    ])
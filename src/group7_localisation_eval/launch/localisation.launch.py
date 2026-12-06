"""ZH: 公共栅格地图加一个且仅一个 map→odom 来源。
EN: One common occupancy map and exactly one map-to-odom authority.
"""
import os
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch.events import matches_action
from launch_ros.actions import Node, LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition
import yaml


def setup(context):
    root=Path(LaunchConfiguration('root').perform(context));mode=LaunchConfiguration('mode').perform(context)
    config=yaml.safe_load((root/'config/experiment.yaml').read_text())
    if mode not in ('A','B','C'):raise ValueError('Mode must be A, B or C')
    if not config.get('map_ready') or not config.get('alignment_ready'):raise ValueError('Common graph/grid and fixed coordinate calibration are required before localisation')
    for ext in ('yaml','pgm','posegraph','data'):
        if not (root/'assets'/('common_map.'+ext)).is_file():raise ValueError('Missing common_map.'+ext)
    actions=[Node(package='nav2_map_server',executable='map_server',name='map_server',output='screen',parameters=[str(root/'config/map_server.yaml')]),
             Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='lifecycle_manager_eval_map',output='screen',parameters=[{'use_sim_time':True,'autostart':True,'node_names':['map_server'],'bond_timeout':15.}])]
    if mode=='A':
        node=LifecycleNode(package='slam_toolbox',executable='localization_slam_toolbox_node',name='slam_toolbox',namespace='',output='screen',
                           parameters=[str(root/'config/slam_localisation.yaml'),{'use_sim_time':True,'use_lifecycle_manager':False}],
                           remappings=[('map','/slam_reference_map'),('map_metadata','/slam_reference_map_metadata')])
        activation=RegisterEventHandler(OnStateTransition(target_lifecycle_node=node,start_state='configuring',goal_state='inactive',entities=[EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(node),transition_id=Transition.TRANSITION_ACTIVATE))]))
        actions.extend([node,activation,EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(node),transition_id=Transition.TRANSITION_CONFIGURE))])
    elif mode=='B':
        seed=int(LaunchConfiguration('pf_seed').perform(context))
        actions.append(Node(package='group7_localisation_eval',executable='pf_authority',name='particle_filter_node',output='screen',parameters=[str(root/'config/pf.yaml'),{'rng_seed':seed,'use_sim_time':True,'publish_map_to_odom':True}]))
    else:
        actions.append(Node(package='localisation_mapping',executable='pose_odom_node',name='pose_odom_node',output='screen',parameters=[str(root/'config/odom.yaml')]))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('root',default_value=os.environ.get('EVAL_ROOT','')),
                              DeclareLaunchArgument('mode'),DeclareLaunchArgument('pf_seed',default_value='2026120600'),OpaqueFunction(function=setup)])

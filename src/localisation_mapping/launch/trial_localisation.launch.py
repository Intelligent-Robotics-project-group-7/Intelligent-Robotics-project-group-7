# Saved-map trial stack for one localisation arm: pf, odom or slam_localisation
# Exactly one component publishes map -> odom in each arm, so Nav2 trusts one source

import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition

ARMS = ('pf', 'odom', 'slam_localisation')


def _floats(options, names):
    values = [float(options[name]) for name in names]
    if not all(math.isfinite(value) for value in values):
        raise ValueError('Start pose values must be finite numbers')
    return values


def arm_specs(arm, options):
    # Describe what runs in one arm as plain data so it can be tested without ROS
    if arm not in ARMS:
        raise ValueError(f'arm must be one of {ARMS}, got {arm!r}')

    x, y, yaw = _floats(options, ('initial_pose_x', 'initial_pose_y', 'initial_pose_yaw'))
    sim_time = bool(options['use_sim_time'])
    observers = bool(options['observers'])
    specs = []

    if arm != 'slam_localisation':
        # SLAM Toolbox publishes /map itself in localisation mode, so only the
        # PF and odometry arms need a map server
        specs.append({
            'kind': 'node', 'package': 'nav2_map_server', 'executable': 'map_server',
            'name': 'trial_map_server', 'publishes_map_to_odom': False,
            'parameters': [{'yaml_filename': options['map'], 'use_sim_time': sim_time}],
        })
        specs.append({
            'kind': 'node', 'package': 'nav2_lifecycle_manager',
            'executable': 'lifecycle_manager', 'name': 'lifecycle_manager_trial_map',
            'publishes_map_to_odom': False,
            'parameters': [{'use_sim_time': sim_time, 'autostart': True,
                            'node_names': ['trial_map_server']}],
        })

    start = {'initial_pose_x': x, 'initial_pose_y': y, 'initial_pose_yaw': yaw}

    if arm == 'pf' or observers:
        specs.append({
            'kind': 'node', 'package': 'localisation_mapping',
            'executable': 'particle_filter_node', 'name': 'particle_filter_node',
            'publishes_map_to_odom': arm == 'pf',
            'parameters': [options['params_file'], {
                'use_sim_time': sim_time, 'use_synthetic_map': False,
                'init_mode': 'pose', 'publish_map_to_odom': arm == 'pf', **start}],
        })

    if arm == 'odom' or observers:
        specs.append({
            'kind': 'node', 'package': 'localisation_mapping',
            'executable': 'pose_odom_node', 'name': 'pose_odom_node',
            'publishes_map_to_odom': arm == 'odom',
            'parameters': [{
                'use_sim_time': sim_time, 'publish_map_to_odom': arm == 'odom', **start}],
        })

    if arm == 'slam_localisation':
        if not options['pose_graph']:
            raise ValueError(
                'slam_localisation needs pose_graph:=<path without extension> '
                'from a serialised mapping run')
        specs.append({
            'kind': 'lifecycle', 'package': 'slam_toolbox',
            'executable': 'localization_slam_toolbox_node', 'name': 'slam_toolbox',
            'publishes_map_to_odom': True,
            'parameters': [options['slam_params_file'], {
                'use_sim_time': sim_time, 'use_lifecycle_manager': False,
                'map_file_name': options['pose_graph'], 'map_start_pose': [x, y, yaw]}],
        })

    publishers = [spec['name'] for spec in specs if spec['publishes_map_to_odom']]
    if len(publishers) != 1:
        raise RuntimeError(f'Arm {arm} must have exactly one map->odom publisher: {publishers}')
    return specs


def _lifecycle_startup(node):
    # Configure then activate the node, the same way slam_toolbox's own launch does
    activate = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=node, start_state='configuring', goal_state='inactive',
        entities=[
            LogInfo(msg='Trial launch: activating slam_toolbox in localisation mode'),
            EmitEvent(event=ChangeState(
                lifecycle_node_matcher=matches_action(node),
                transition_id=Transition.TRANSITION_ACTIVATE)),
        ]))
    configure = EmitEvent(event=ChangeState(
        lifecycle_node_matcher=matches_action(node),
        transition_id=Transition.TRANSITION_CONFIGURE))
    return [node, activate, configure]


def _to_actions(spec):
    if spec['kind'] == 'lifecycle':
        node = LifecycleNode(
            package=spec['package'], executable=spec['executable'], name=spec['name'],
            namespace='', output='screen', parameters=spec['parameters'])
        return _lifecycle_startup(node)
    return [Node(
        package=spec['package'], executable=spec['executable'], name=spec['name'],
        output='screen', parameters=spec['parameters'])]


def _setup(context):
    def perform(name):
        return LaunchConfiguration(name).perform(context)

    options = {
        'map': perform('map'),
        'params_file': perform('params_file'),
        'slam_params_file': perform('slam_params_file'),
        'pose_graph': perform('pose_graph'),
        'initial_pose_x': perform('initial_pose_x'),
        'initial_pose_y': perform('initial_pose_y'),
        'initial_pose_yaw': perform('initial_pose_yaw'),
        'use_sim_time': perform('use_sim_time').lower() == 'true',
        'observers': perform('observers').lower() == 'true',
    }
    arm = perform('arm')
    specs = arm_specs(arm, options)

    actions = [LogInfo(msg=(
        f'Trial arm {arm}: map->odom is published by '
        + next(s['name'] for s in specs if s['publishes_map_to_odom'])))]
    for spec in specs:
        actions.extend(_to_actions(spec))
    return actions


def generate_launch_description():
    share = get_package_share_directory('localisation_mapping')

    def declare(name, default, description):
        return DeclareLaunchArgument(name, default_value=default, description=description)

    return LaunchDescription([
        declare('arm', 'pf', 'Localisation arm: pf, odom or slam_localisation'),
        declare('use_sim_time', 'true', 'Use simulation time from /clock'),
        declare('map', os.path.join(share, 'maps', 'group7_final.yaml'),
                'Saved map YAML served on /map (pf and odom arms)'),
        declare('params_file', os.path.join(share, 'config', 'pf_params.yaml'),
                'Particle filter parameter YAML'),
        declare('slam_params_file', os.path.join(share, 'config', 'slam_localisation.yaml'),
                'SLAM Toolbox localisation parameter YAML'),
        declare('pose_graph', '',
                'Serialised pose graph path without extension (slam_localisation arm)'),
        declare('initial_pose_x', '0.0', 'Start x in the map frame'),
        declare('initial_pose_y', '0.0', 'Start y in the map frame'),
        declare('initial_pose_yaw', '0.0', 'Start yaw in the map frame'),
        declare('observers', 'true',
                'Also run the other estimators without publishing map->odom, for logging'),
        OpaqueFunction(function=_setup),
    ])

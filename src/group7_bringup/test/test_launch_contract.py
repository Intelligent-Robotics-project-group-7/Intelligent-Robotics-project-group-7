"""ZH: 用启动 API 测试替身验证组合与门控；不声称已运行 ROS/Gazebo。
EN: Validate launch composition/gates with API doubles, not a live ROS/Gazebo run.
"""
import importlib.util
import json
import os
from pathlib import Path
import sys
import tempfile
from types import ModuleType, SimpleNamespace as NS
import unittest
from unittest.mock import patch

from group7_bringup.policy import Readiness


class Action:
    def __init__(self, *args, **kwargs):
        self.args, self.kwargs = args, kwargs


class Configuration:
    def __init__(self, name):
        self.name = name

    def perform(self, context):
        return context.values[self.name]


class ROSNodeDouble:
    def __init__(self, name):
        self.test_subscriptions = []

    @property
    def clients(self):
        return iter(())

    def create_subscription(self, *args):
        self.test_subscriptions.append(args)

    def create_client(self, *args):
        return NS(service_is_ready=lambda: False)


def module(name, **attributes):
    result = ModuleType(name)
    result.__dict__.update(attributes)
    return result


action_names = ('DeclareLaunchArgument', 'EmitEvent', 'ExecuteProcess', 'GroupAction',
                'IncludeLaunchDescription', 'LogError', 'LogInfo', 'OpaqueFunction',
                'RegisterEventHandler', 'SetEnvironmentVariable', 'SetLaunchConfiguration')
action_types = {name: type(name, (Action,), {}) for name in action_names}
stubs = {
    'ament_index_python': module('ament_index_python'),
    'ament_index_python.packages': module('ament_index_python.packages', get_package_share_directory=lambda p: p),
    'launch': module('launch', LaunchDescription=type('LaunchDescription', (Action,), {})),
    'launch.actions': module('launch.actions', **action_types),
    'launch.event_handlers': module('launch.event_handlers', OnProcessExit=type('OnProcessExit', (Action,), {})),
    'launch.events': module('launch.events', Shutdown=type('Shutdown', (Action,), {})),
    'launch.launch_description_sources': module('launch.launch_description_sources',
        PythonLaunchDescriptionSource=type('PythonLaunchDescriptionSource', (Action,), {})),
    'launch.substitutions': module('launch.substitutions', LaunchConfiguration=Configuration),
    'launch_ros': module('launch_ros'),
    'launch_ros.actions': module('launch_ros.actions', Node=type('Node', (Action,), {})),
    'lifecycle_msgs': module('lifecycle_msgs'),
    'lifecycle_msgs.srv': module('lifecycle_msgs.srv', GetState=NS(Request=NS)),
    'nav2_msgs': module('nav2_msgs'),
    'nav2_msgs.action': module('nav2_msgs.action', NavigateToPose=NS),
    'nav_msgs': module('nav_msgs'),
    'nav_msgs.msg': module('nav_msgs.msg', OccupancyGrid=NS, Odometry=NS),
    'rclpy': module('rclpy'),
    'rclpy.action': module('rclpy.action', ActionClient=lambda *args: NS(server_is_ready=lambda: False)),
    'rclpy.executors': module('rclpy.executors', ExternalShutdownException=type('ExternalShutdownException', (Exception,), {})),
    'rclpy.node': module('rclpy.node', Node=ROSNodeDouble),
    'rclpy.qos': module('rclpy.qos', QoSProfile=NS, DurabilityPolicy=NS(TRANSIENT_LOCAL=1),
                        ReliabilityPolicy=NS(RELIABLE=1), qos_profile_sensor_data=NS()),
    'rclpy.time': module('rclpy.time', Time=NS),
    'rosgraph_msgs': module('rosgraph_msgs'),
    'rosgraph_msgs.msg': module('rosgraph_msgs.msg', Clock=NS),
    'sensor_msgs': module('sensor_msgs'),
    'sensor_msgs.msg': module('sensor_msgs.msg', CameraInfo=NS, Image=NS, LaserScan=NS),
    'std_msgs': module('std_msgs'),
    'std_msgs.msg': module('std_msgs.msg', String=NS),
    'tf2_ros': module('tf2_ros', Buffer=NS, TransformListener=lambda *args: None, TransformException=RuntimeError),
}
package_root = Path(__file__).resolve().parents[1]


def load(filename, name):
    spec = importlib.util.spec_from_file_location(name, filename)
    result = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, stubs):
        spec.loader.exec_module(result)
    return result


support = load(package_root / 'group7_bringup/launch_support.py', '_group7_launch_support_test')
ready = load(package_root / 'group7_bringup/wait_ready.py', '_group7_ready_test')
inside = load(package_root / 'launch/vision_inside.launch.py', '_group7_inside_test')


class ContractTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        (self.root / 'src/turtlebot4_scene').mkdir(parents=True)
        (self.root / 'src/turtlebot4_scene/group7_test.sdf').write_text(
            '<sdf version="1.8"><world name="group7_test"/></sdf>')
        (self.root / 'cyclonedds_group7.xml').write_text('<CycloneDDS/>')
        self.context = NS(values={**support.DEFAULTS, 'workspace': str(self.root)}, is_shutdown=False)
        env = {'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp',
               'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST',
               'CYCLONEDDS_URI': 'file://' + str(self.root / 'cyclonedds_group7.xml')}
        self.environment = patch.dict(os.environ, env)
        self.environment.start()
        self.addCleanup(self.environment.stop)

    def test_master_preserves_scope_for_delayed_controller_startup(self):
        with patch.object(support, 'share', lambda package: self.root / package):
            actions = support.start_rescue(self.context)
        self.assertEqual(len(actions), 3)
        filenames = [group.kwargs['actions'][0].args[0].args[0] for group in actions]
        self.assertEqual(sum(str(path).endswith('mission.launch.py') for path in filenames), 1)
        self.assertTrue(all(not group.kwargs['scoped'] for group in actions))

    def test_split_mode_does_not_start_second_platform(self):
        self.context.values['start_platform'] = 'false'
        with patch.object(support, 'share', lambda package: self.root / package):
            actions = support.start_rescue(self.context)
        filenames = [group.kwargs['actions'][0].args[0].args[0] for group in actions]
        self.assertEqual(len(filenames), 2)
        self.assertFalse(any(str(path).endswith('platform.launch.py') for path in filenames))

    def test_gate_cannot_start_mission_on_error_or_fallback_code(self):
        launched = []
        actions = support.gate('mission', 600, lambda: launched.append('mission') or ['ready'])
        callback = actions[0].args[0].kwargs['on_exit']
        for returncode in (1, 10, -2):
            result = callback(NS(returncode=returncode), self.context)
            self.assertTrue(any(type(item).__name__ == 'EmitEvent' for item in result))
        self.assertEqual(launched, [])
        self.assertEqual(callback(NS(returncode=0), self.context), ['ready'])
        self.assertEqual(launched, ['mission'])

    def test_shutdown_does_not_start_queued_mission(self):
        actions = support.gate('mission', 600, lambda: self.fail('must not start'))
        self.context.is_shutdown = True
        self.assertEqual(actions[0].args[0].kwargs['on_exit'](NS(returncode=0), self.context), [])

    def test_platform_sets_world_name_and_defers_slam_nav2_until_scan_ready(self):
        with patch.object(support, 'share', lambda package: self.root / package), \
                patch.object(support, 'check_navigation_configuration', lambda: action_types['LogInfo'](msg='checked')):
            actions = support.start_platform(self.context)
            setters = [action.args for action in actions if type(action).__name__ == 'SetLaunchConfiguration']
            self.assertIn(('world', 'group7_test'), setters)
            direct_includes = [action for action in actions if type(action).__name__ == 'IncludeLaunchDescription']
            self.assertEqual(len(direct_includes), 2)
            handler = next(action for action in actions if type(action).__name__ == 'RegisterEventHandler'
                           and action.args[0].kwargs['target_action'].kwargs.get('executable') == 'wait_ready')
            following = handler.args[0].kwargs['on_exit'](NS(returncode=0), self.context)
        nav = next(action for action in following if type(action).__name__ == 'IncludeLaunchDescription'
                   and str(action.args[0].args[0]).endswith('navigation.launch.py'))
        self.assertEqual(dict(nav.kwargs['launch_arguments'])['start_mission'], 'false')

    def platform_following_actions(self, **overrides):
        # Actions started once the scan is ready, for the given launch values
        self.context.values.update(overrides)
        with patch.object(support, 'share', lambda package: self.root / package), \
                patch.object(support, 'check_navigation_configuration', lambda: action_types['LogInfo'](msg='checked')):
            actions = support.start_platform(self.context)
            handler = next(action for action in actions if type(action).__name__ == 'RegisterEventHandler'
                           and action.args[0].kwargs['target_action'].kwargs.get('executable') == 'wait_ready')
            return handler.args[0].kwargs['on_exit'](NS(returncode=0), self.context)

    @staticmethod
    def includes(actions):
        return {Path(str(action.args[0].args[0])).name: dict(action.kwargs['launch_arguments'])
                for action in actions if type(action).__name__ == 'IncludeLaunchDescription'}

    def test_default_localisation_keeps_slam_mapping(self):
        included = self.includes(self.platform_following_actions())
        self.assertIn('slam_mapping.launch.py', included)
        self.assertNotIn('trial_localisation.launch.py', included)
        self.assertEqual(included['navigation.launch.py']['start_mission'], 'false')

    def test_trial_localisation_replaces_slam_with_a_single_arm(self):
        included = self.includes(self.platform_following_actions(
            localisation='pf', x='1.5', y='2.0', yaw='0.5', trial_map='/maps/saved.yaml'))
        self.assertNotIn('slam_mapping.launch.py', included)
        trial = included['trial_localisation.launch.py']
        self.assertEqual(trial['arm'], 'pf')
        self.assertEqual((trial['initial_pose_x'], trial['initial_pose_y'], trial['initial_pose_yaw']),
                         ('1.5', '2.0', '0.5'))
        self.assertEqual(trial['map'], '/maps/saved.yaml')
        self.assertNotIn('pose_graph', trial)
        self.assertEqual(included['navigation.launch.py']['start_mission'], 'false')

    def test_trial_localisation_passes_pose_graph_for_slam_localisation(self):
        included = self.includes(self.platform_following_actions(
            localisation='slam_localisation', pose_graph='/maps/group7_graph'))
        trial = included['trial_localisation.launch.py']
        self.assertEqual(trial['arm'], 'slam_localisation')
        self.assertEqual(trial['pose_graph'], '/maps/group7_graph')

    def test_unknown_localisation_is_rejected_before_anything_starts(self):
        self.context.values['localisation'] = 'amcl'
        with patch.object(support, 'share', lambda package: self.root / package), \
                patch.object(support, 'check_navigation_configuration', lambda: action_types['LogInfo'](msg='checked')):
            with self.assertRaises(ValueError):
                support.start_platform(self.context)

    def test_docker_supervisor_uses_execute_process_without_ros_cli_arguments(self):
        with patch.object(support, 'share', lambda package: self.root / package):
            actions = support.start_vision(self.context)
        process = actions[-1]
        self.assertEqual(type(process).__name__, 'ExecuteProcess')
        self.assertIn('group7_bringup.docker_vision', process.kwargs['cmd'])
        self.assertNotIn('--ros-args', process.kwargs['cmd'])

    def test_container_starts_tracking_and_map_handoff_without_manual_selection(self):
        actions = inside.start(self.context)
        include = next(action for action in actions if type(action).__name__ == 'IncludeLaunchDescription')
        self.assertEqual(dict(include.kwargs['launch_arguments'])['tracking'], 'true')
        automatic = next(action for action in actions if type(action).__name__ == 'ExecuteProcess')
        self.assertIn('publish_to_mission:=true', automatic.kwargs['cmd'])

    def test_empty_person_detection_is_enough_to_validate_vision_pipeline(self):
        node = ready.ReadyNode.__new__(ready.ReadyNode)
        node.state = Readiness()
        node.on_tracks(NS(data=json.dumps({
            'event': 'frame', 'stamp_ns': 10_000_000_000,
            'image_frame_id': 'oakd_rgb_camera_optical_frame', 'use_depth': True,
            'depth_paired': False, 'tracks': [],
        })))
        self.assertIn('tracks', node.state.samples)
        node.state.samples.clear()
        node.on_tracks(NS(data=json.dumps({'event': 'watchdog'})))
        self.assertNotIn('tracks', node.state.samples)

    def test_readiness_node_constructor_preserves_ros_node_clients_property(self):
        node = ready.ReadyNode('mission', True)
        self.assertEqual(len(node.lifecycle_clients), 3)
        self.assertEqual(list(node.clients), [])
        self.assertTrue(any(args[1] == '/perception/people/tracks' for args in node.test_subscriptions))


if __name__ == '__main__':
    unittest.main()

"""ZH: 离线验证目标抢占、停车确认和人工指令；ROS 消息和 Action 使用测试替身。
EN: Offline tests of target preemption, stop confirmation and commands with ROS/action doubles.
"""

from concurrent.futures import Future
import copy
import importlib.util
import json
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace as NS
import unittest
from unittest.mock import patch


def module(name, **attributes):
    result = ModuleType(name)
    result.__dict__.update(attributes)
    return result


class Pose:
    def __init__(self):
        self.header = NS(frame_id='', stamp=NS(sec=0, nanosec=0))
        self.pose = NS(position=NS(x=0., y=0., z=0.),
                       orientation=NS(x=0., y=0., z=0., w=1.))


class Point(Pose):
    def __init__(self):
        super().__init__()
        self.point = NS(x=0., y=0., z=0.)


class Publisher:
    def __init__(self, qos):
        self.messages = []
        self.qos = qos

    def publish(self, message):
        self.messages.append(copy.deepcopy(message))


class Clock:
    ns = 10_000_000_000

    def now(self):
        return NS(nanoseconds=self.ns,
                  to_msg=lambda: NS(sec=self.ns // 1_000_000_000,
                                    nanosec=self.ns % 1_000_000_000))


class FakeNode:
    overrides = {}

    def __init__(self, name):
        self.name = name
        self.params = dict(self.overrides)
        self.clock = Clock()
        self.logs = []
        self.publishers = {}
        self.subscriptions = {}
        self.services = {}

    def declare_parameter(self, name, default):
        self.params.setdefault(name, default)
        return NS(value=self.params[name])

    def get_parameter(self, name):
        return NS(value=self.params[name])

    def get_clock(self):
        return self.clock

    def get_logger(self):
        return NS(info=self.logs.append, warn=self.logs.append)

    def create_publisher(self, kind, name, qos):
        publisher = Publisher(qos)
        self.publishers[name] = publisher
        return publisher

    def create_subscription(self, kind, name, callback, qos):
        self.subscriptions[name] = callback
        return callback

    def create_service(self, kind, name, callback):
        self.services[name] = callback
        return callback

    def create_client(self, *args):
        return NS(service_is_ready=lambda: False)

    def create_timer(self, period, callback):
        return callback


class Client:
    def __init__(self, *args):
        self.sent = []

    def server_is_ready(self):
        return True

    def send_goal_async(self, goal):
        future = Future()
        self.sent.append((goal, future))
        return future


class Handle:
    accepted = True

    def __init__(self):
        self.cancel_count = 0
        self.cancel = Future()
        self.result = Future()

    def cancel_goal_async(self):
        self.cancel_count += 1
        return self.cancel

    def get_result_async(self):
        return self.result


STUBS = {
    'action_msgs': module('action_msgs'),
    'action_msgs.msg': module('action_msgs.msg', GoalStatus=NS(
        STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6)),
    'action_msgs.srv': module('action_msgs.srv', CancelGoal=NS(
        Response=NS(ERROR_GOAL_TERMINATED=3))),
    'geometry_msgs': module('geometry_msgs'),
    'geometry_msgs.msg': module('geometry_msgs.msg', PointStamped=Point, PoseStamped=Pose),
    'irobot_create_msgs': module('irobot_create_msgs'),
    'irobot_create_msgs.action': module('irobot_create_msgs.action', Undock=NS(Goal=NS)),
    'irobot_create_msgs.msg': module('irobot_create_msgs.msg', DockStatus=NS),
    'lifecycle_msgs': module('lifecycle_msgs'),
    'lifecycle_msgs.msg': module('lifecycle_msgs.msg', State=NS(PRIMARY_STATE_ACTIVE=3)),
    'lifecycle_msgs.srv': module('lifecycle_msgs.srv', GetState=NS(Request=NS)),
    'nav2_msgs': module('nav2_msgs'),
    'nav2_msgs.action': module('nav2_msgs.action', NavigateToPose=NS(Goal=NS)),
    'nav_msgs': module('nav_msgs'),
    'nav_msgs.msg': module('nav_msgs.msg', OccupancyGrid=NS, Odometry=NS),
    'rclpy': module('rclpy'),
    'rclpy.action': module('rclpy.action', ActionClient=Client),
    'rclpy.node': module('rclpy.node', Node=FakeNode),
    'rclpy.qos': module('rclpy.qos', QoSProfile=NS,
                       DurabilityPolicy=NS(TRANSIENT_LOCAL=1),
                       ReliabilityPolicy=NS(RELIABLE=1, BEST_EFFORT=2),
                       qos_profile_sensor_data='sensor'),
    'rclpy.time': module('rclpy.time', Time=NS),
    'std_msgs': module('std_msgs'),
    'std_msgs.msg': module('std_msgs.msg', Bool=NS, String=NS),
    'std_srvs': module('std_srvs'),
    'std_srvs.srv': module('std_srvs.srv', Trigger=NS),
    'tf2_ros': module('tf2_ros', Buffer=lambda: NS(),
                      TransformListener=lambda *args: None, TransformException=RuntimeError),
}

# ZH: 只在导入被测文件时替换 ROS，退出后恢复，不影响同目录其他测试。
# EN: Stub ROS only while importing this module, then restore other tests' environment.
package_root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(package_root))
spec = importlib.util.spec_from_file_location(
    '_group7_mission_hold_test', package_root / 'meg_navigation' / 'mission.py')
mission = importlib.util.module_from_spec(spec)
with patch.dict(sys.modules, STUBS):
    spec.loader.exec_module(mission)


class MissionHoldTests(unittest.TestCase):
    def setUp(self):
        self.wall = 100.0
        self.time_patch = patch.object(mission.time, 'monotonic', lambda: self.wall)
        self.time_patch.start()
        self.addCleanup(self.time_patch.stop)
        FakeNode.overrides = {}
        self.node = mission.RescueMission()
        self.node.state = 'EXPLORING'
        self.node.base_pose = mission.make_pose(self.node.clock, 0., 0., 0.)

    def target(self, x=8., frame='map'):
        result = Point()
        result.header.frame_id = frame
        result.header.stamp = self.node.clock.now().to_msg()
        result.point = NS(x=x, y=6., z=0.9)
        return result

    def active_goal(self):
        node = self.node
        node.send_nav_goal('explore', mission.make_pose(node.clock, 2., 0., 0.))
        handle = Handle()
        node.nav_client.sent[-1][1].set_result(handle)
        return handle

    def odom(self, dt=0.2, v=0., w=0., age=0.):
        node = self.node
        node.clock.ns += round(dt * 1e9)
        stamp = node.clock.ns - round(age * 1e9)
        node.on_odom(NS(
            header=NS(stamp=NS(sec=stamp // 1_000_000_000, nanosec=stamp % 1_000_000_000)),
            twist=NS(twist=NS(linear=NS(x=v, y=0.), angular=NS(z=w)))))

    def settle(self):
        for _ in range(3):
            self.odom()
        self.node.tick()

    def hold(self):
        self.node.on_target(self.target())
        self.settle()
        self.assertEqual(self.node.state, 'TARGET_HOLD')

    def test_detection_requests_cancel_immediately(self):
        handle = self.active_goal()
        self.node.on_target(self.target())
        self.assertEqual(handle.cancel_count, 1)
        self.assertEqual(self.node.state, 'TARGET_STOPPING')
        self.assertEqual(len(self.node.alert_pub.messages), 1)

    def test_cancel_acceptance_alone_cannot_enter_hold(self):
        handle = self.active_goal()
        self.node.on_target(self.target())
        handle.cancel.set_result(NS(goals_canceling=[object()], return_code=0))
        self.settle()
        self.assertEqual(self.node.state, 'TARGET_STOPPING')
        self.assertFalse(self.node.stop_is_confirmed())

    def test_terminal_cancel_then_fresh_odom_enters_hold_without_retry(self):
        handle = self.active_goal()
        self.node.on_target(self.target())
        handle.result.set_result(NS(status=5))
        self.settle()
        self.assertEqual(self.node.state, 'TARGET_HOLD')
        self.assertEqual(len(self.node.nav_client.sent), 1)
        self.assertEqual(self.node.exclusions, [])

    def test_target_received_before_nav_acceptance_cancels_late_acceptance(self):
        node = self.node
        node.send_nav_goal('explore', mission.make_pose(node.clock, 2., 0., 0.))
        node.on_target(self.target())
        self.settle()
        self.assertEqual(node.state, 'TARGET_STOPPING')
        handle = Handle()
        node.nav_client.sent[-1][1].set_result(handle)
        self.assertEqual(handle.cancel_count, 1)
        handle.result.set_result(NS(status=5))
        self.settle()
        self.assertEqual(node.state, 'TARGET_HOLD')

    def test_motion_resets_stop_confirmation(self):
        self.node.on_target(self.target())
        self.odom()
        self.odom(v=0.1)
        self.odom()
        self.node.tick()
        self.assertEqual(self.node.state, 'TARGET_STOPPING')
        self.settle()
        self.assertEqual(self.node.state, 'TARGET_HOLD')

    def test_stale_duplicate_future_and_invalid_odom_do_not_confirm(self):
        node = self.node
        node.on_target(self.target())
        for kwargs in ({'age': 10.}, {'age': -1.}, {'v': float('nan')}):
            self.odom(**kwargs)
            self.assertFalse(node.stop_is_confirmed())
        self.odom()
        for _ in range(5):
            self.odom(dt=0.)
        node.tick()
        self.assertEqual(node.state, 'TARGET_STOPPING')

    def test_cancel_rejection_reports_failure_not_stopped(self):
        handle = self.active_goal()
        self.node.on_target(self.target())
        handle.cancel.set_result(NS(goals_canceling=[], return_code=1))
        self.assertEqual(self.node.state, 'FAILED')
        self.assertFalse(json.loads(self.node.alert_pub.messages[-1].data)['stop_confirmed'])

    def test_cancel_race_with_already_terminal_goal_waits_for_result(self):
        handle = self.active_goal()
        self.node.on_target(self.target())
        handle.cancel.set_result(NS(goals_canceling=[], return_code=3))
        self.assertEqual(self.node.state, 'TARGET_STOPPING')
        handle.result.set_result(NS(status=4))
        self.settle()
        self.assertEqual(self.node.state, 'TARGET_HOLD')

    def test_cancel_timeout_cannot_enter_hold(self):
        self.active_goal()
        self.node.on_target(self.target())
        self.wall += 31.
        self.node.tick()
        self.assertEqual(self.node.state, 'FAILED')

    def test_missing_odom_times_out_as_failure(self):
        self.node.on_target(self.target())
        self.node.tick()
        self.wall += 61.
        self.node.tick()
        self.assertEqual(self.node.state, 'FAILED')

    def test_result_transport_error_does_not_claim_stop_or_retry(self):
        handle = self.active_goal()
        self.node.on_target(self.target())
        handle.result.set_exception(RuntimeError('DDS unavailable'))
        self.settle()
        self.assertEqual(self.node.state, 'FAILED')
        self.assertIs(self.node.goal_handle, handle)
        self.assertEqual(len(self.node.nav_client.sent), 1)

    def test_hold_does_not_send_goals_or_consume_operator_wait_timeout(self):
        self.hold()
        for _ in range(3):
            self.wall += 3600.
            self.node.tick()
        self.assertEqual(self.node.state, 'TARGET_HOLD')
        self.assertEqual(self.node.nav_client.sent, [])
        self.assertLess(self.node.mission_elapsed(), 1.)

    def test_approach_service_requires_fresh_confirmed_hold(self):
        response = self.node.on_approach_request(None, NS())
        self.assertFalse(response.success)
        self.hold()
        self.node.clock.ns += 3_000_000_000
        response = self.node.on_approach_request(None, NS())
        self.assertFalse(response.success)
        self.settle()
        response = self.node.on_approach_request(None, NS())
        self.assertTrue(response.success)
        self.assertEqual(self.node.state, 'APPROACH_PENDING')

    def test_return_service_uses_original_captured_base_without_approach(self):
        self.hold()
        original = self.node.base_pose
        response = self.node.on_return_request(None, NS())
        self.assertTrue(response.success)
        self.node.tick()
        self.assertEqual(self.node.state, 'RETURNING')
        goal, future = self.node.nav_client.sent[-1]
        self.assertIs(goal.pose, original)
        handle = Handle()
        future.set_result(handle)
        handle.result.set_result(NS(status=4))
        report = json.loads(self.node.alert_pub.messages[-1].data)
        self.assertTrue(report['return_complete'])
        self.assertFalse(report['recording_acknowledged'])
        self.assertFalse(report['approach_complete'])

    def test_return_rejected_without_base(self):
        self.hold()
        self.node.base_pose = None
        self.assertFalse(self.node.on_return_request(None, NS()).success)

    def test_target_during_initialization_prevents_first_exploration_goal(self):
        node = self.node
        node.state = 'CAPTURE_BASE'
        node.base_pose = None
        node.robot_xy = lambda: (1., 2.)
        node.on_target(self.target())
        node.tick()
        self.assertEqual(node.state, 'TARGET_STOPPING')
        self.assertEqual(node.base_pose.pose.position.x, 1.)
        self.assertEqual(node.nav_client.sent, [])

    def test_duplicate_target_preserves_first_position_stamp_and_hold(self):
        self.hold()
        self.node.on_target(self.target(x=99.))
        self.assertEqual(self.node.target, (8., 6.))
        self.assertEqual(self.node.state, 'TARGET_HOLD')
        report = json.loads(self.node.alert_pub.messages[-1].data)
        self.assertEqual(report['target']['stamp_ns'], 10_000_000_000)
        self.assertEqual(report['target']['z'], .9)
        self.assertTrue(report['stop_confirmed'])
        self.assertEqual(self.node.alert_pub.qos.durability, 1)

    def test_bad_frame_and_nonfinite_target_are_ignored(self):
        for message in (self.target(frame='odom'), self.target(x=float('nan'))):
            self.node.on_target(message)
        self.assertIsNone(self.node.target)
        self.assertEqual(self.node.state, 'EXPLORING')

    def test_automatic_mode_still_stops_before_approach(self):
        self.node.target_response = 'approach'
        self.node.on_target(self.target())
        self.assertEqual(self.node.state, 'TARGET_STOPPING')
        self.settle()
        self.assertEqual(self.node.state, 'APPROACH_PENDING')

    def test_manual_approach_with_no_route_returns_to_hold_without_exploring(self):
        self.hold()
        self.node.grid = NS(world_to_cell=lambda *args: (0, 0))
        self.node.robot_xy = lambda: (0., 0.)
        self.assertTrue(self.node.on_approach_request(None, NS()).success)
        with patch.object(mission, 'choose_approach_goal', return_value=None):
            self.node.tick()
        self.assertEqual(self.node.state, 'TARGET_HOLD')
        self.assertEqual(self.node.nav_client.sent, [])

    def test_recording_confirmation_does_not_automatically_leave_alert_hold(self):
        self.hold()
        self.node.on_recorded(NS(data=True))
        self.node.tick()
        self.assertTrue(self.node.recorded)
        self.assertEqual(self.node.state, 'TARGET_HOLD')

    def test_original_record_then_return_sequence_remains_available(self):
        self.hold()
        self.node.params['require_recording_ack'] = True
        self.node.state = 'APPROACHING'
        self.node.goal_kind = 'approach'
        self.node.finish_nav(True, 'Nav2 status 4')
        self.assertEqual(self.node.state, 'WAIT_RECORDING')
        self.assertTrue(self.node.approach_completed)
        self.node.on_recorded(NS(data=True))
        self.node.tick()
        self.assertEqual(self.node.state, 'RETURN_PENDING')

    def test_manager_never_creates_a_velocity_publisher(self):
        self.assertFalse(any('cmd_vel' in name for name in self.node.publishers))
        self.assertIn('/rescue_target', self.node.subscriptions)
        self.assertIn('/odom', self.node.subscriptions)
        self.assertEqual(len(self.node.services), 2)


if __name__ == '__main__':
    unittest.main()

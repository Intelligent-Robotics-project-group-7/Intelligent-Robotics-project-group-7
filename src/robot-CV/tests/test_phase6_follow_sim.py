import json
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('nav2_msgs.action')
from geometry_msgs.msg import PoseStamped, TwistStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import person_follow_sim as follow


@pytest.fixture
def controller(monkeypatch):
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
    node = follow.PersonFollowSimulation()
    now = SimpleNamespace(value=100.)
    monkeypatch.setattr(follow, 'time', SimpleNamespace(monotonic=lambda: now.value))
    commands, cancellations = [], []
    node.output = SimpleNamespace(publish=commands.append)
    node.goal_handle = SimpleNamespace(cancel_goal_async=lambda: cancellations.append(True))
    node.identity = 'session', 7
    node.target = PoseStamped()
    node.target_usable = True
    node.target_at = node.scan_at = now.value
    node.clearance = 2.
    node.armed = True
    yield node, now, commands, cancellations
    node.destroy_node()
    rclpy.try_shutdown()


def test_target_silence_cancels_navigation_and_outputs_zero(controller):
    node, clock, output, cancels = controller
    clock.value += follow.TARGET_TIMEOUT + .001
    node.scan_at = clock.value
    command = TwistStamped()
    command.twist.linear.x = .05
    node.receive_command(command)
    node.update()
    assert node.armed and not cancels
    assert output[-1].linear.x == output[-1].angular.z == 0.
    clock.value += follow.TARGET_CANCEL_GRACE
    node.scan_at = clock.value
    node.update()
    assert not node.armed
    assert cancels == [True]
    assert output[-1].linear.x == output[-1].angular.z == 0.


def test_one_missing_depth_frame_outputs_zero_without_switching_target(controller):
    node, clock, output, cancels = controller
    frame = {'state': 'LOCKED', 'session_id': 'session', 'stamp_ns': 1,
             'target': {'track_id': 7, 'base_frame_id': 'base_link', 'base_xyz_m': None}}
    node.receive_tracks(String(data=json.dumps(frame)))
    node.update()
    assert node.armed and not node.target_usable and not cancels
    assert node.identity == ('session', 7)
    assert output[-1].linear.x == output[-1].angular.z == 0.
    assert node.target_at == clock.value


@pytest.mark.parametrize('state', ['OCCLUDED', 'LOST'])
def test_lost_lock_cancels_immediately(controller, state):
    node, _, output, cancels = controller
    node.receive_tracks(String(data=json.dumps({'state': state, 'target': None})))
    assert not node.armed and node.target is None
    assert cancels == [True]
    assert output[-1].linear.x == output[-1].angular.z == 0.


def test_lidar_clearance_cancels_immediately(controller):
    node, _, output, cancels = controller
    scan = LaserScan(range_min=.1, range_max=3.5, ranges=[float('inf'), .3, 5.0])
    node.receive_scan(scan)
    assert not node.armed and cancels == [True]
    assert output[-1].linear.x == output[-1].angular.z == 0.


def test_navigation_velocity_is_bounded_and_expires(controller):
    node, clock, output, _ = controller
    command = TwistStamped()
    command.twist.linear.x = .4
    command.twist.angular.z = -2.
    node.receive_command(command)
    node.update()
    assert output[-1].linear.x == follow.LINEAR_LIMIT
    assert output[-1].angular.z == -follow.ANGULAR_LIMIT
    clock.value += follow.COMMAND_TIMEOUT + .001
    node.update()
    assert node.armed and output[-1].linear.x == output[-1].angular.z == 0.

"""Read-only Phase 5 interface probe for a stationary simulation."""
import argparse
import json
import math
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped, TransformStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.task import Future
from rclpy.time import Time
from std_msgs.msg import String
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException

TRACKS = '/perception/people/tracks'
RESCUE = '/rescue_target'
ACTION = '/phase5_probe/navigate_to_pose'
MAX_AGE_S = .5


class HandoffProbe(Node):
    def __init__(self, live):
        super().__init__('phase5_handoff_probe')
        self.tf = Buffer()
        self.output = self.create_publisher(PointStamped, RESCUE, 10)
        self.subscription = self.create_subscription(String, TRACKS, self.transfer, 10)
        self.state = 'waiting'
        self.last_key = None
        self.last_valid_wall = None
        self.expired_at = None
        self.latest_point = None
        self.source_by_stamp = {}
        if live:
            self.tf.set_transform_static(map_transform(1), 'probe_fixture')
        else:
            self.tf.set_transform(map_transform(1_000_000_000), 'probe_fixture')
            self.tf.set_transform(map_transform(5_000_000_000, shift_x=13.), 'probe_fixture')
        self.create_timer(.02, self.watchdog)

    def transfer(self, message):
        frame = json.loads(message.data)
        target = frame.get('target')
        if frame.get('state') != 'LOCKED' or target is None:
            self.invalidate('no_locked_target')
            return
        track_key = (frame['session_id'], target['track_id'])
        key = (*track_key, frame['stamp_ns'])
        stamp_ns = key[-1]
        if self.last_key and track_key == self.last_key[:2] and stamp_ns <= self.last_key[-1]:
            return
        self.last_key = key

        xyz = target.get('base_xyz_m')
        if (target.get('base_frame_id') != 'base_link' or xyz is None
                or len(xyz) != 3 or not all(math.isfinite(v) for v in xyz) or stamp_ns <= 0):
            self.invalidate('invalid_geometry')
            return
        point = PointStamped()
        stamp = Time(nanoseconds=stamp_ns)
        point.header.stamp = stamp.to_msg()
        point.header.frame_id = 'base_link'
        point.point.x, point.point.y, point.point.z = map(float, xyz)
        try:
            tf = self.tf.lookup_transform('map', 'base_link', stamp)
        except TransformException:
            self.invalidate('tf_unavailable')
            return
        mapped = do_transform_point(point, tf)
        mapped.header.stamp = point.header.stamp
        self.latest_point = mapped
        self.source_by_stamp[stamp_ns] = xyz
        self.last_valid_wall = time.monotonic()
        self.state = 'valid'
        self.output.publish(mapped)

    def invalidate(self, state):
        self.latest_point = None
        self.state = state
        if state == 'stale_observation':
            self.expired_at = time.monotonic()

    def watchdog(self):
        if self.state == 'valid' and time.monotonic() - self.last_valid_wall > MAX_AGE_S:
            self.invalidate('stale_observation')


class MockNavigation(Node):
    def __init__(self):
        super().__init__('phase5_mock_navigation')
        self.points = []
        self.subscription = self.create_subscription(PointStamped, RESCUE, self.points.append, 10)
        self.finished = {}
        self.action_server = ActionServer(
            self, NavigateToPose, ACTION, execute_callback=self.execute, cancel_callback=self.cancel)

    async def execute(self, goal):
        cancellation = Future(executor=self.executor)
        self.finished[bytes(goal.goal_id.uuid)] = cancellation
        await cancellation
        goal.canceled()
        return NavigateToPose.Result()

    def cancel(self, goal):
        self.finished[bytes(goal.goal_id.uuid)].set_result(None)
        return CancelResponse.ACCEPT


def map_transform(stamp_ns, shift_x=10.):
    transform = TransformStamped()
    transform.header.frame_id = 'map'
    transform.header.stamp = Time(nanoseconds=stamp_ns).to_msg()
    transform.child_frame_id = 'base_link'
    transform.transform.translation.x = shift_x
    transform.transform.translation.y = -3.
    transform.transform.rotation.z = math.sqrt(.5)
    transform.transform.rotation.w = math.sqrt(.5)
    return transform


def run(live):
    executor = SingleThreadedExecutor()
    probe = HandoffProbe(live)
    receiver = MockNavigation()
    driver = Node('phase5_probe_driver')
    for node in (probe, receiver, driver):
        executor.add_node(node)
    publisher = driver.create_publisher(String, TRACKS, 10) if not live else None
    action = ActionClient(driver, NavigateToPose, ACTION)

    def until(predicate, timeout=3.):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() > deadline:
                raise RuntimeError(f'Timed out, state={probe.state}, received_points={len(receiver.points)}')
            executor.spin_once(timeout_sec=.01)

    def send(stamp_ns, xyz, state='LOCKED', session_id='fixture'):
        target = {'track_id': 7, 'base_frame_id': 'base_link', 'base_xyz_m': xyz}
        publisher.publish(String(data=json.dumps({
            'session_id': session_id, 'state': state, 'stamp_ns': stamp_ns,
            'target': target if state == 'LOCKED' else None})))

    def assert_point(received, stamp_ns, expected):
        assert received.header.frame_id == 'map', received
        assert Time.from_msg(received.header.stamp).nanoseconds == stamp_ns, received
        actual = (received.point.x, received.point.y, received.point.z)
        assert all(math.isclose(a, b, abs_tol=1e-8) for a, b in zip(actual, expected)), actual

    try:
        if live:
            until(lambda: len(receiver.points) >= 10, timeout=120.)
            for point in receiver.points:
                stamp = Time.from_msg(point.header.stamp).nanoseconds
                x, y, z = probe.source_by_stamp[stamp]
                assert_point(point, stamp, [10. - y, -3. + x, z])
            print(f'PASS: received {len(receiver.points)} timestamped /rescue_target map points from live Gazebo.',
                  flush=True)
            return

        until(lambda: publisher.get_subscription_count() and probe.output.get_subscription_count()
              and action.server_is_ready())
        send(1_000_000_000, [2., .5, .2])
        until(lambda: len(receiver.points) == 1)
        assert_point(receiver.points[-1], 1_000_000_000, [9.5, -1., .2])
        print('PASS: stamped map point uses the earlier TF, not the latest transform.')

        request = NavigateToPose.Goal()
        request.pose.header = receiver.points[-1].header
        request.pose.pose.position.x = 9.5
        request.pose.pose.position.y = -2.5
        request.pose.pose.orientation.w = 1.
        pending = action.send_goal_async(request)
        until(pending.done)
        handle = pending.result()
        assert handle.accepted
        until(lambda: bool(receiver.finished))

        send(1_000_000_000, [2., .5, .2])
        send(900_000_000, [2., .5, .2])
        until(lambda: probe.state == 'stale_observation', timeout=1.5)
        assert len(receiver.points) == 1 and probe.latest_point is None
        cancel = handle.cancel_goal_async()
        until(cancel.done)
        assert len(cancel.result().goals_canceling) == 1
        result = handle.get_result_async()
        until(result.done)
        assert result.result().status == GoalStatus.STATUS_CANCELED, result.result()
        expiry_s = probe.expired_at - probe.last_valid_wall
        after_expiry_s = time.monotonic() - probe.expired_at
        assert .5 <= expiry_s <= .7 and after_expiry_s < .2
        print(f'PASS: repeated and out-of-order stamps did not refresh the target. '
              f'Expired after {expiry_s:.3f} s; mock goal canceled in {after_expiry_s:.3f} s.')

        send(5_000_000_000, [2., .5, .2])
        until(lambda: len(receiver.points) == 2)
        assert_point(receiver.points[-1], 5_000_000_000, [12.5, -1., .2])
        send(5_100_000_000, [2., .5, .2])
        until(lambda: probe.state == 'tf_unavailable')
        assert len(receiver.points) == 2 and probe.latest_point is None
        send(5_200_000_000, None)
        until(lambda: probe.state == 'invalid_geometry')
        assert len(receiver.points) == 2
        send(5_300_000_000, None, state='OCCLUDED')
        until(lambda: probe.state == 'no_locked_target')
        assert len(receiver.points) == 2
        send(1_000_000_000, None, state='IDLE', session_id='restarted')
        executor.spin_once(timeout_sec=.05)
        assert len(receiver.points) == 2 and probe.latest_point is None
        assert not any('cmd_vel' in name for name, _ in driver.get_topic_names_and_types())
        print('PASS: missing timestamped TF, missing depth, and occlusion published no map point. No cmd_vel topics.')
    finally:
        action.destroy()
        receiver.action_server.destroy()
        executor.shutdown()
        for node in (driver, receiver, probe):
            node.destroy_node()


if __name__ == '__main__':
    cli = argparse.ArgumentParser()
    cli.add_argument('--live', action='store_true')
    options = cli.parse_args()
    rclpy.init()
    try:
        run(options.live)
    finally:
        rclpy.shutdown()

"""Convert the vision team's locked-person observations to map coordinates."""

import json
import math
import time

from geometry_msgs.msg import PointStamped
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_geometry_msgs import do_transform_point
from tf2_ros import TransformException


WATCHDOG_S = 1.25
WATCHDOG_NS = round(WATCHDOG_S * 1_000_000_000)


def _locked_observation(data):
    try:
        observation = json.loads(data)
    except (ValueError, RecursionError):
        return None

    if (isinstance(observation, dict) and observation.get('state') == 'LOCKED'
            and isinstance(observation.get('target'), dict)):
        return observation
    return None


def _finite_number(value):
    if type(value) not in (int, float):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


def _target_key(observation):
    return observation.get('session_id'), observation['target'].get('track_id')


def _fresh_stamp(stamp_ns, now):
    return (type(stamp_ns) is int and stamp_ns > 0
            and 0 <= now.nanoseconds - stamp_ns <= WATCHDOG_NS)


def _base_target_point(observation, now):
    target = observation['target']
    if target.get('base_frame_id') != 'base_link':
        return None
    xyz = target.get('base_xyz_m')
    if not isinstance(xyz, list) or len(xyz) != 3 or not all(map(_finite_number, xyz)):
        return None

    stamp_ns = observation.get('stamp_ns', target.get('stamp_ns'))
    if not _fresh_stamp(stamp_ns, now):
        return None
    age = observation.get('observation_age_s', target.get('observation_age_s', 0.0))
    if not _finite_number(age) or not 0 <= age <= WATCHDOG_S:
        return None

    point = PointStamped()
    point.header.frame_id = target['base_frame_id']
    point.header.stamp = Time(nanoseconds=stamp_ns, clock_type=now.clock_type).to_msg()
    point.point.x, point.point.y, point.point.z = map(float, xyz)
    return point


def base_target_from_tracks(data, now, selected_key=None):
    observation = _locked_observation(data)
    if observation is None or (selected_key is not None and _target_key(observation) != selected_key):
        return None
    return _base_target_point(observation, now)


def target_in_map(target, tf_buffer):
    measurement_time = Time.from_msg(target.header.stamp)
    transform = tf_buffer.lookup_transform('map', target.header.frame_id, measurement_time)
    mapped = do_transform_point(target, transform)
    mapped.header.stamp = target.header.stamp
    return mapped


class VisionTargetReader:
    """Resolve observations using the mission node's clock and TF buffer."""

    def __init__(self, node, tf_buffer, on_map_target):
        self.node = node
        self.tf_buffer = tf_buffer
        self.on_map_target = on_map_target
        self.snapshot_client = node.create_client(Trigger, '/perception/people/get_target')
        self.snapshot_future = None
        self.snapshot_requested_at = float('-inf')
        self.selected_key = None
        self.pending_point = None
        self.pending_received_at = 0.0
        self.retry_timer = node.create_timer(0.05, self.retry_transform)

    def on_tracks(self, message):
        observation = _locked_observation(message.data)
        key = _target_key(observation) if observation is not None else None
        if key != self.selected_key:
            self.clear_snapshot()
            self.pending_point = None
            self.selected_key = key
        if observation is None:
            return

        if 'stamp_ns' not in observation and 'stamp_ns' not in observation['target']:
            # The tracker documents the source timestamp in its snapshot response.
            session_id, track_id = key
            if isinstance(session_id, str) and session_id and type(track_id) is int:
                self.request_snapshot()
            return
        self.clear_snapshot()
        self.accept_point(_base_target_point(observation, self.node.get_clock().now()))

    def clear_snapshot(self):
        if self.snapshot_future is not None:
            self.snapshot_client.remove_pending_request(self.snapshot_future)
            self.snapshot_future = None

    def request_snapshot(self):
        elapsed = time.monotonic() - self.snapshot_requested_at
        if self.snapshot_future is not None:
            if elapsed < WATCHDOG_S:
                return
            self.clear_snapshot()
        if elapsed < 0.25 or not self.snapshot_client.service_is_ready():
            return
        self.snapshot_requested_at = time.monotonic()
        self.snapshot_future = self.snapshot_client.call_async(Trigger.Request())
        self.snapshot_future.add_done_callback(self.on_snapshot)

    def on_snapshot(self, future):
        if future is not self.snapshot_future:
            return
        self.snapshot_future = None
        if time.monotonic() - self.snapshot_requested_at > WATCHDOG_S:
            return
        try:
            response = future.result()
        except Exception as error:
            self.node.get_logger().warn(f'Could not read person target: {error}',
                                        throttle_duration_sec=5.0)
            return
        if response.success:
            point = base_target_from_tracks(response.message, self.node.get_clock().now(),
                                            self.selected_key)
            if point is not None:
                self.accept_point(point)

    def accept_point(self, point):
        if point is None or self.try_apply_target(point):
            self.pending_point = None
        elif self.pending_point is None:
            # Keep one observation while TF catches up to its image timestamp.
            self.pending_point = point
            self.pending_received_at = time.monotonic()

    def retry_transform(self):
        if self.pending_point is None:
            return
        stamp_ns = Time.from_msg(self.pending_point.header.stamp).nanoseconds
        if (time.monotonic() - self.pending_received_at > WATCHDOG_S
                or not _fresh_stamp(stamp_ns, self.node.get_clock().now())
                or self.try_apply_target(self.pending_point)):
            self.pending_point = None

    def try_apply_target(self, base_point):
        try:
            mapped = target_in_map(base_point, self.tf_buffer)
        except TransformException as error:
            self.node.get_logger().warn(
                f'No map transform at the person observation time: {error}',
                throttle_duration_sec=5.0,
            )
            return False
        if all(math.isfinite(value) for value in (mapped.point.x, mapped.point.y)):
            self.on_map_target(mapped.point.x, mapped.point.y)
            self.retry_timer.cancel()
        return True

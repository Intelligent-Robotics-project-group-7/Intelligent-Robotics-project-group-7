"""Exercise Phase 4 bearing through the ROS topics and the tf2 listener."""
import json
import math
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path.cwd() / 'scripts'))

from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from person_tracking_node import (BASE_FRAME, DETECTION_TOPIC, OUTPUT_TOPIC, SELECT_TOPIC, TRACK_TOPIC,
                                  GET_TARGET_SERVICE, INPUT_TIMEOUT_S, PersonTracking)


rclpy.init()
node = rclpy.create_node('bearing_check')
tracker = PersonTracking()
executor = SingleThreadedExecutor()
executor.add_node(node)
executor.add_node(tracker)
frames = []
subscription = node.create_subscription(String, TRACK_TOPIC, lambda event: frames.append(json.loads(event.data)), 20)
boxes = node.create_publisher(Detection2DArray, DETECTION_TOPIC, 20)
depth = node.create_publisher(String, OUTPUT_TOPIC, 20)
selector = node.create_publisher(String, SELECT_TOPIC, 10)
client = node.create_client(Trigger, GET_TARGET_SERVICE)
static_tf = StaticTransformBroadcaster(node)
dynamic_tf = TransformBroadcaster(node)
optical = 'bearing_probe_optical'
late_optical = 'bearing_probe_late_optical'


def wait(predicate):
    deadline = time.monotonic() + 6
    while not predicate():
        if time.monotonic() >= deadline:
            raise RuntimeError(f'ROS probe timeout. Last output: {frames[-1:]!r}')
        executor.spin_once(timeout_sec=0.02)


def query(status):
    future = client.call_async(Trigger.Request())
    wait(future.done)
    response = future.result()
    result = json.loads(response.message)
    assert response.success == (status == 'ok'), result
    assert result['schema_version'] == 1 and result['status'] == status, result
    return result


def transform(child, stamp):
    message = TransformStamped()
    message.header.frame_id = BASE_FRAME
    message.header.stamp = Time(nanoseconds=stamp).to_msg()
    message.child_frame_id = child
    message.transform.translation.x = -0.0596
    message.transform.translation.z = 0.24353
    q = message.transform.rotation
    q.x, q.y, q.z, q.w = -0.5, 0.5, -0.5, 0.5
    return message


def detection(stamp, frame_id=optical, point=None, seen=True, expect_frame=True):
    estimates = [] if point is None else [{
        'status': 'valid', 'support_fraction': .9, 'detection_index': 0, 'xyz_m': point,
    }]
    depth.publish(String(data=json.dumps({
        'stamp_ns': stamp, 'image_frame_id': frame_id, 'status': 'paired', 'estimates': estimates,
    })))
    message = Detection2DArray()
    message.header.stamp = Time(nanoseconds=stamp).to_msg()
    message.header.frame_id = frame_id
    if seen:
        box = Detection2D()
        box.bbox.center.position.x, box.bbox.center.position.y = 100., 100.
        box.bbox.size_x, box.bbox.size_y = 40., 70.
        hypothesis = ObjectHypothesisWithPose()
        hypothesis.hypothesis.class_id, hypothesis.hypothesis.score = 'person', .9
        box.results = [hypothesis]
        message.detections = [box]
    boxes.publish(message)
    if not expect_frame:
        return None
    wait(lambda: bool(frames) and frames[-1]['stamp_ns'] == stamp)
    return frames[-1]


def verify_bearing(frame, optical_x):
    assert frame['state'] == 'LOCKED' and frame['depth_paired'], frame
    target = frame['target']
    assert target['base_frame_id'] == 'base_link', target
    expected_xyz = [2 - .0596, -optical_x, .24353]
    for value, expected in zip(target['base_xyz_m'], expected_xyz, strict=True):
        assert math.isclose(value, expected, abs_tol=1e-9), target
    yaw = math.atan2(expected_xyz[1], expected_xyz[0])
    assert math.isclose(target['turn_yaw_rad'], yaw, abs_tol=1e-9), target
    assert math.isclose(target['turn_yaw_deg'], math.degrees(yaw), abs_tol=1e-9), target
    return target['turn_yaw_deg']


def verify_null(frame):
    assert frame['state'] == 'LOCKED', frame
    target = frame['target']
    for key in ('base_xyz_m', 'turn_yaw_rad', 'turn_yaw_deg'):
        assert target[key] is None, target


try:
    wait(lambda: boxes.get_subscription_count() and depth.get_subscription_count()
         and selector.get_subscription_count() and subscription.get_publisher_count())
    wait(client.service_is_ready)
    initial = query('no_observation')
    assert initial['target'] is None and initial['stamp_ns'] is None, initial
    static_tf.sendTransform(transform(optical, 1_000_000_000))
    wait(lambda: tracker.tf_buffer.can_transform(BASE_FRAME, optical, Time()))
    dynamic_tf.sendTransform(transform(late_optical, 9_000_000_000))
    wait(lambda: tracker.tf_buffer.can_transform(BASE_FRAME, late_optical, Time()))

    detection(1_000_000_000, point=[-.15, 0., 2.])
    confirmed = detection(1_200_000_000, point=[-.15, 0., 2.])
    assert query('no_locked_target')['target'] is None
    selector.publish(String(data=json.dumps({
        'session_id': confirmed['session_id'], 'track_id': confirmed['tracks'][0]['track_id'],
    })))
    wait(lambda: frames[-1]['event'] == 'selection')
    verify_bearing(frames[-1], -.15)
    requested = len(frames)
    for stamp in (200_000_000, 400_000_000, 600_000_000, 800_000_000):
        detection(stamp, point=[-.15, 0., 2.], expect_frame=False)
    wait(lambda: frames[-1]['event'] == 'watchdog')
    assert frames[-1]['state'] == 'LOST' and frames[-1]['target'] is None, frames[-1]
    assert len(frames) == requested + 1
    assert frames[-1]['stamp_ns'] == 1_200_000_000
    assert query('stale_observation')['target'] is None
    print('OBSERVED: after source stamp rollback, the tracker discarded all four lower timestamps.')
    print('OBSERVED: watchdog cleared the lock; the tracker stayed at the last pre-reset stamp.')

finally:
    executor.shutdown()
    tracker.destroy_node()
    node.destroy_node()
    rclpy.shutdown()

"""ROS interface for tracking, optional depth association and operator selection."""
from collections import OrderedDict
import json
import math
import time

from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2DArray

from person_depth_node import DETECTION_TOPIC, OUTPUT_TOPIC, box_xyxy, stamp_ns
from person_tracking import ByteTracker, TargetLock, observations_from_frame


TRACK_TOPIC = '/perception/people/tracks'
SELECT_TOPIC = '/perception/people/select_target'
GET_TARGET_SERVICE = '/perception/people/get_target'
BASE_FRAME = 'base_link'
DEPTH_WAIT_S = .15
INPUT_TIMEOUT_S = 1.25


class PersonTracking(Node):
    def __init__(self):
        super().__init__('person_tracking')
        self.use_depth = self.declare_parameter('use_depth', True).value
        self.depth_wait_s = self.declare_parameter('depth_wait_s', DEPTH_WAIT_S).value
        self.input_timeout_s = self.declare_parameter('input_timeout_s', INPUT_TIMEOUT_S).value
        self.tracker = ByteTracker(self.use_depth)
        self.lock = TargetLock(self.use_depth)
        self.pending, self.depth = OrderedDict(), OrderedDict()
        self.visible, self.observations = {}, []
        self.last_stamp = -1
        self.last_frame_wall = None
        self.frame_id = ''
        self.depth_paired = False
        self.publisher = self.create_publisher(String, TRACK_TOPIC, 10)
        self.create_subscription(Detection2DArray, DETECTION_TOPIC, self.receive_boxes, 20)
        if self.use_depth:
            self.create_subscription(String, OUTPUT_TOPIC, self.receive_depth, 20)
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(String, SELECT_TOPIC, self.receive_selection, 10)
        self.create_service(Trigger, GET_TARGET_SERVICE, self.get_target)
        self.create_timer(.025, self.tick)

    def receive_boxes(self, msg):
        stamp = stamp_ns(msg.header)
        if stamp <= self.last_stamp or stamp in self.pending:
            return
        boxes = [{'bbox': box_xyxy(det.bbox), 'score': det.results[0].hypothesis.score}
                 for det in msg.detections]
        self.pending[stamp] = (time.monotonic(), msg.header.frame_id, boxes)
        self.drain()

    def receive_depth(self, msg):
        frame = json.loads(msg.data)
        stamp = frame['stamp_ns']
        if stamp <= self.last_stamp:
            return
        self.depth[stamp] = frame
        while len(self.depth) > 32:
            self.depth.popitem(last=False)
        self.drain()

    def drain(self):
        while self.pending:
            stamp = min(self.pending)
            if stamp <= self.last_stamp:
                self.pending.pop(stamp)
                continue
            received, frame_id, boxes = self.pending[stamp]
            if (self.use_depth and stamp not in self.depth and boxes
                    and time.monotonic() - received < self.depth_wait_s):
                break
            self.pending.pop(stamp)
            depth = self.depth.pop(stamp, None)
            if depth and depth['image_frame_id'] != frame_id:
                depth = None
            self.depth_paired = depth is not None
            self.observations = observations_from_frame(boxes, depth)
            self.last_stamp, self.frame_id, self.last_frame_wall = stamp, frame_id, time.monotonic()
            self.visible = self.tracker.update(self.observations, stamp)
            self.lock.update(stamp, self.visible, self.tracker.tracks, self.observations)
            self.publish('frame')

    def tick(self):
        self.drain()
        if self.last_frame_wall is not None and time.monotonic() - self.last_frame_wall > self.input_timeout_s:
            prior = self.lock.state
            self.lock.expire()
            self.visible, self.observations = {}, []
            if self.lock.state != prior:
                self.publish('watchdog')

    def receive_selection(self, msg):
        try:
            request = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(request, dict) or request.get('session_id') != self.lock.session:
            return
        if request.get('track_id') is None and 'track_id' in request:
            self.lock.clear()
            self.publish('selection')
        elif (self.last_frame_wall is not None and time.monotonic() - self.last_frame_wall <= self.input_timeout_s
              and self.lock.select(request['session_id'], request.get('track_id'), self.visible,
                                   self.last_stamp, self.observations)):
            self.publish('selection')
        else:
            self.get_logger().warning('Selection rejected. Choose a current, confirmed, unambiguous track.')

    def add_target_geometry(self, target):
        target.update(camera_depth_m=None, camera_range_m=None, base_frame_id=BASE_FRAME,
                      base_xyz_m=None, base_ground_range_m=None, turn_yaw_rad=None, turn_yaw_deg=None)
        optical_xyz = target['optical_xyz_m']
        if optical_xyz is None:
            return
        target.update(camera_depth_m=optical_xyz[2], camera_range_m=math.hypot(*optical_xyz))
        if not self.frame_id or self.last_stamp <= 0:
            return

        stamp = Time(nanoseconds=self.last_stamp)
        try:
            transform = self.tf_buffer.lookup_transform(BASE_FRAME, self.frame_id, stamp)
        except TransformException:
            return

        point = PointStamped()
        point.header.stamp = stamp.to_msg()
        point.header.frame_id = self.frame_id
        point.point.x, point.point.y, point.point.z = optical_xyz
        base_point = do_transform_point(point, transform).point
        x, y, z = float(base_point.x), float(base_point.y), float(base_point.z)
        if not all(math.isfinite(value) for value in (x, y, z)):
            return
        ground_range = math.hypot(x, y)
        target.update(base_xyz_m=[x, y, z], base_ground_range_m=ground_range)
        if ground_range > 1e-9:
            yaw = math.atan2(y, x)
            target.update(turn_yaw_rad=yaw, turn_yaw_deg=math.degrees(yaw))

    def target_report(self, visible):
        report = self.lock.report(visible)
        if report['target'] is not None:
            self.add_target_geometry(report['target'])
        return report

    def get_target(self, _request, response):
        age_s = None if self.last_frame_wall is None else time.monotonic() - self.last_frame_wall
        fresh = age_s is not None and age_s <= self.input_timeout_s
        report = self.target_report(self.visible if fresh else {})
        target = report['target']
        if age_s is None:
            status = 'no_observation'
        elif not fresh:
            status = 'stale_observation'
        elif target is None:
            status = 'no_locked_target'
        elif target['optical_xyz_m'] is None:
            status = 'depth_unavailable'
        elif target['base_xyz_m'] is None:
            status = 'tf_unavailable'
        elif target['turn_yaw_rad'] is None:
            status = 'bearing_undefined'
        else:
            status = 'ok'

        result = {'schema_version': 1, 'status': status, 'stamp_ns': self.last_stamp if age_s is not None else None,
                  'observation_age_s': age_s, 'image_frame_id': self.frame_id or None, **report}
        response.success = status == 'ok'
        response.message = json.dumps(result, allow_nan=False)
        return response

    def publish(self, event):
        tracks = [{'track_id': track.id, 'bbox': list(track.observation.box), 'score': track.observation.score,
                   'detection_index': track.observation.index, 'confirmed': track.hits >= 2,
                   'optical_xyz_m': track.observation.optical_xyz} for track in self.visible.values()]
        for track in tracks:
            self.add_target_geometry(track)
        frame = {'stamp_ns': self.last_stamp, 'image_frame_id': self.frame_id, 'event': event,
                 'use_depth': self.use_depth, 'depth_paired': self.depth_paired, 'tracks': tracks,
                 **self.target_report(self.visible)}
        self.publisher.publish(String(data=json.dumps(frame, allow_nan=False)))


if __name__ == '__main__':
    rclpy.init()
    node = PersonTracking()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

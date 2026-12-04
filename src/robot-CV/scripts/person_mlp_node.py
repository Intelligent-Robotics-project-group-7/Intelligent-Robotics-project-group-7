"""Localize people from matched YOLO pose and registered OAK-D depth."""
import json
from pathlib import Path

from cv_bridge import CvBridge, CvBridgeError
from message_filters import Subscriber, TimeSynchronizer
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from yolo_msgs.msg import DetectionArray

from oakd_mlp import JOINT_COUNT, OakdMlp
from person_depth_node import DEPTH_TOPIC, INFO_TOPIC, OUTPUT_TOPIC, RGBD_QOS, camera_intrinsics, stamp_ns
from person_detection_adapter import person_detections


class PersonMlp(Node):
    def __init__(self):
        super().__init__('person_depth_estimator')
        weights = Path(__file__).resolve().parents[1] / 'model_weights/oakd_mlp_119.npz'
        self.model = OakdMlp(weights)
        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.publisher = self.create_publisher(String, OUTPUT_TOPIC, 10)
        self.inputs = [
            Subscriber(self, DetectionArray, '/yolo/oakd/detections', qos_profile=10),
            Subscriber(self, Image, DEPTH_TOPIC, qos_profile=RGBD_QOS),
            Subscriber(self, CameraInfo, INFO_TOPIC, qos_profile=RGBD_QOS),
        ]
        self.sync = TimeSynchronizer(self.inputs, 20)
        self.sync.registerCallback(self.receive)

    def positions(self, frame, detections, depth, info):
        if (not info.header.frame_id or detections.header.frame_id != info.header.frame_id
                or depth.header.frame_id != info.header.frame_id
                or (depth.width, depth.height) != (info.width, info.height)):
            return 'incompatible_image_geometry'
        if depth.encoding != '32FC1':
            return 'unsupported_depth_encoding'
        try:
            intrinsics = camera_intrinsics(info)
        except ValueError:
            return 'invalid_intrinsics'
        people = list(person_detections(detections))
        if not people:
            return 'paired'
        try:
            transform = self.tf_buffer.lookup_transform(
                'base_link', info.header.frame_id, Time.from_msg(detections.header.stamp)).transform
        except TransformException:
            return 'camera_transform_unavailable'
        try:
            image = self.bridge.imgmsg_to_cv2(depth, desired_encoding='passthrough')
        except CvBridgeError:
            return 'invalid_depth_image'
        q, t = transform.rotation, transform.translation
        offset = np.array([t.x, t.y, t.z])
        try:
            rotation = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        except ValueError:
            return 'invalid_camera_transform'
        if not np.isfinite(rotation).all() or not np.isfinite(offset).all():
            return 'invalid_camera_transform'
        for index, person in enumerate(people):
            box = person.bbox
            x, y = box.center.position.x, box.center.position.y
            w, h = box.size.x / 2, box.size.y / 2
            estimate = {'detection_index': index, 'bbox': [x - w, y - h, x + w, y + h]}
            points = [(p.id, p.point.x, p.point.y, p.score) for p in person.keypoints.data]
            try:
                xy, count = self.model.predict(points, image, intrinsics, rotation, offset)
                if count == 0:
                    raise ValueError('no_valid_joint_depth')
                # The network predicts a planar target. Express it in the camera frame
                # so tracking and the image-time transform to map use their existing API.
                xyz = rotation.T @ (np.array([xy[0], xy[1], 0.]) - offset)
                if not np.isfinite(xyz).all() or xyz[2] <= 0:
                    raise ValueError('invalid_projected_target')
                estimate.update(status='valid', xyz_m=xyz.tolist(), support_fraction=count / JOINT_COUNT)
            except ValueError as error:
                estimate.update(status='mlp_unavailable', reason=str(error))
            frame['estimates'].append(estimate)
        return 'paired'

    def receive(self, detections, depth, info):
        frame = {'schema_version': 1, 'stamp_ns': stamp_ns(detections.header),
                 'image_frame_id': info.header.frame_id, 'coordinate_axes': 'optical',
                 'method': 'mlp', 'estimates': []}
        frame['status'] = self.positions(frame, detections, depth, info)
        self.publisher.publish(String(data=json.dumps(frame, allow_nan=False)))


if __name__ == '__main__':
    rclpy.init()
    node = None
    try:
        node = PersonMlp()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

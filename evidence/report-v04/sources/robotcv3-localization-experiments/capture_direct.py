"""Receive synchronized static-scenes imagery directly from Gazebo Transport."""

from collections import OrderedDict
import multiprocessing as mp
import sys
from threading import Condition
import time
from types import SimpleNamespace

import cv2
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.camera_info_pb2 import CameraInfo
from gz.msgs10.image_pb2 import Image
from gz.msgs10.odometry_pb2 import Odometry
from gz.msgs10.pose_pb2 import Pose
from gz.transport13 import Node
import numpy as np
from yolo_msgs.msg import DetectionArray

sys.path.insert(0, '/integration')
from stereo_depth import depth_scale, disparity_to_depth

PREFIX = '/model/rescue_robot/'
TOPICS = (
    ('rgb', Image, PREFIX + 'stereo/left/image'),
    ('right', Image, PREFIX + 'stereo/right/image'),
    ('info', CameraInfo, PREFIX + 'stereo/left/camera_info'),
    ('right_info', CameraInfo, PREFIX + 'stereo/right/camera_info'),
    ('mask', Image, '/cv3/semantic/labels_map'),
    ('odom', Odometry, PREFIX + 'ground_truth/odometry'),
)


def camera_info(message):
    return SimpleNamespace(width=message.width, height=message.height, d=message.distortion.k,
                           k=message.intrinsics.k, p=message.projection.p, r=message.rectification_matrix)


def rgb(message):
    if message.pixel_format_type != 3 or message.step != 3 * message.width:
        raise ValueError('Expected packed Gazebo RGB8')
    return np.frombuffer(message.data, dtype=np.uint8).reshape(message.height, message.width, 3)


def move_requests(pipe):
    """Keep blocking pose service calls out of the image subscriber process."""
    node = Node()
    while True:
        position = pipe.recv()
        if position is None:
            return
        request = Pose(name='stand')
        request.position.x, request.position.y, request.position.z = position[:3]
        request.orientation.z, request.orientation.w = np.sin(position[3] / 2), np.cos(position[3] / 2)
        for _ in range(3):
            ok, result = node.request('/world/car_world/set_pose', request, Pose, Boolean, 5000)
            if ok and result.data:
                pipe.send(True)
                break
        else:
            pipe.send(False)


class DirectCollector:
    def __init__(self):
        cv2.setNumThreads(2)
        self.matcher = cv2.StereoSGBM_create(
            minDisparity=0, numDisparities=96, blockSize=5, P1=8 * 25, P2=32 * 25,
            disp12MaxDiff=1, uniquenessRatio=10, speckleWindowSize=50, speckleRange=2,
            mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY,
        )
        self.cv = Condition()
        spawn = mp.get_context('spawn')
        self.pose_pipe, child = spawn.Pipe()
        self.pose_process = spawn.Process(target=move_requests, args=(child,), daemon=True)
        self.pose_process.start()
        child.close()
        self.data = {key: OrderedDict() for key, _, _ in TOPICS}
        self.node = Node()
        for key, kind, topic in TOPICS:
            self.node.subscribe(kind, topic, lambda msg, key=key: self.keep(key, msg))

    def keep(self, key, msg):
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nsec
        with self.cv:
            stream = self.data[key]
            stream[stamp] = msg
            while len(stream) > (128 if key == 'odom' else 8):
                stream.popitem(last=False)
            self.cv.notify()

    def wait(self, predicate, timeout):
        deadline = time.monotonic() + timeout
        with self.cv:
            while True:
                result = predicate()
                if result is not None:
                    return result
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError(f'Stream sizes: { {key: len(data) for key, data in self.data.items()} }')
                self.cv.wait(remaining)

    def place(self, entities):
        self.pose_pipe.send(entities['stand'])
        if not self.pose_pipe.poll(25) or not self.pose_pipe.recv():
            raise RuntimeError('Gazebo did not acknowledge the stand pose')
        with self.cv:
            return max(self.data['odom'])

    def synchronized(self, minimum, maximum, settled):
        streams = [values for label, values in self.data.items() if label != 'odom']
        if not self.data['odom']:
            return None
        eligible = sorted(set.intersection(*(set(s) for s in streams)))
        for key in eligible:
            if max(minimum, settled) <= key < maximum:
                odom_stamp = min(self.data['odom'], key=lambda stamp: abs(stamp-key))
                if abs(odom_stamp - key) <= 20_000_000:
                    self.selected = {field: stream[odom_stamp if field == 'odom' else key]
                                     for field, stream in self.data.items()}
                    return key, odom_stamp, key
        return None

    def decode(self, key, odom_key, mask_key, sensors_only):
        selected = self.selected
        left, right, labels = (rgb(selected[field]) for field in ('rgb', 'right', 'mask'))
        if not np.all(labels == labels[:, :, :1]):
            raise ValueError('Semantic label image is not grayscale')
        left_info, right_info = (camera_info(selected[field]) for field in ('info', 'right_info'))
        scale = depth_scale(left_info, right_info)
        left_gray = cv2.cvtColor(left, cv2.COLOR_RGB2GRAY)
        right_gray = cv2.cvtColor(right, cv2.COLOR_RGB2GRAY)
        depth = disparity_to_depth(self.matcher.compute(left_gray, right_gray), scale)
        return (cv2.cvtColor(left, cv2.COLOR_RGB2BGR), depth, labels[:, :, 0], tuple(left_info.k),
                DetectionArray(), selected['odom'].pose)

    def destroy_node(self):
        for _, _, topic in TOPICS:
            self.node.unsubscribe(topic)
        if self.pose_process.is_alive():
            self.pose_pipe.send(None)
            self.pose_process.join(2)
            if self.pose_process.is_alive():
                self.pose_process.terminate()
                self.pose_process.join()
        self.pose_pipe.close()

"""Capture same-stamp stereo, semantic and Pose results in Lucas Gazebo."""

from collections import OrderedDict
import json
import math
import time

import cv2
import numpy as np
from cv_bridge import CvBridge
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_pb2 import Pose
from gz.transport13 import Node as GzNode
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from yolo_msgs.msg import DetectionArray

from features import FEATURE_SIZE, feature_vector
from scenes import ASSETS, BLOCKS, LABELS, LEG_TARGETS, PARK, blocked_by_fixture, camera_project, rotation
from scenes import scene_entities, transform


def stamp(msg):
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


def bbox(mask):
    y, x = np.where(mask)
    return np.array([x.min(), y.min(), x.max() + 1, y.max() + 1]) if x.size else None


def box_iou(first, second):
    origin = np.maximum(first[:2], second[:2])
    end = np.minimum(first[2:], second[2:])
    intersection = np.maximum(end - origin, 0).prod()
    return float(intersection / ((first[2:] - first[:2]).prod()
                                 + (second[2:] - second[:2]).prod() - intersection))


def detected_people(message, threshold):
    for person in message.detections:
        if person.class_id != 0 or person.class_name != 'person' or not threshold <= person.score <= 1:
            continue
        b = person.bbox
        u, v = b.center.position.x, b.center.position.y
        w, h = b.size.x, b.size.y
        if not np.isfinite([u, v, w, h]).all() or w <= 0 or h <= 0:
            continue
        yield np.array([u - w / 2, v - h / 2, u + w / 2, v + h / 2]), float(person.score), person


class Collector(Node):
    def __init__(self, mask_tolerance_ns=250_000_000, odom_tolerance_ns=20_000_000, triggered=False):
        super().__init__('cv3_localization_experiment')
        self.bridge = CvBridge()
        self.gz = GzNode()
        self.current = dict.fromkeys((*ASSETS, *BLOCKS))
        self.mask_tolerance_ns = mask_tolerance_ns
        self.odom_tolerance_ns = odom_tolerance_ns
        self.pose_input = self.create_publisher(Image, '/cv3/selected_rgb', 2) if triggered else None
        self.data = {key: OrderedDict() for key in ('rgb', 'depth', 'info', 'mask', 'pose', 'odom')}
        topics = (
            ('rgb', Image, '/stereo/left/image_raw'), ('depth', Image, '/robotcv3/lucas/depth'),
            ('info', CameraInfo, '/stereo/left/camera_info'), ('mask', Image, '/cv3/semantic/labels_map'),
            ('pose', DetectionArray, '/perception/people/poses2d'), ('odom', Odometry, '/ground_truth/odom'),
        )
        self.subs = [self.create_subscription(ty, topic, lambda msg, key=key: self.keep(key, msg),
                                             qos_profile_sensor_data) for key, ty, topic in topics]

    def keep(self, key, msg):
        stream = self.data[key]
        stream[stamp(msg)] = msg
        while len(stream) > 32:
            stream.popitem(last=False)

    def wait(self, condition, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=.03)
            result = condition()
            if result is not None:
                return result
        raise TimeoutError(f'Stream buffer lengths: { {key: len(value) for key, value in self.data.items()} }')

    def place(self, entities):
        for name in self.current.keys() | entities.keys():
            setting = entities.get(name, PARK)
            if self.current.get(name, PARK) == setting:
                continue
            x, y, z, yaw = setting
            request = Pose(name=name)
            request.position.x, request.position.y, request.position.z = x, y, z
            request.orientation.z, request.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            ok, response = self.gz.request('/world/car_world/set_pose', request, Pose, Boolean, 2000)
            if not ok or not response.data:
                raise RuntimeError(f'Gazebo did not acknowledge pose for {name}')
        self.current = entities
        # Flush queued frames before using the next RGB stamp to establish the settling boundary.
        mark = max(self.data['rgb'], default=0)
        return self.wait(lambda: max(self.data['rgb']) if max(self.data['rgb'], default=0) > mark else None, 15)

    def synchronized(self, minimum, maximum, settled):
        required = ('rgb', 'depth', 'info') if self.pose_input else ('rgb', 'depth', 'info', 'pose')
        common = set.intersection(*(set(self.data[key]) for key in required))
        odoms = self.data['odom']
        masks = [key for key in self.data['mask'] if key >= settled]
        if not odoms or not masks:
            return None
        for key in sorted(key for key in common if minimum <= key < maximum):
            odom = min(odoms, key=lambda timestamp: abs(timestamp - key))
            mask = min(masks, key=lambda timestamp: abs(timestamp - key))
            if abs(odom - key) <= self.odom_tolerance_ns and abs(mask - key) <= self.mask_tolerance_ns:
                return key, odom, mask
        return None

    def collect_window(self, minimum, maximum, settled):
        sample = self.synchronized(minimum, maximum, settled)
        if sample is not None:
            return sample
        if max(self.data['rgb'], default=0) > maximum + 1_000_000_000:
            return 'window', 0, 0
        return None

    def decode(self, key, odom_key, mask_key, sensors_only=False):
        rgb, depth, info = (self.data[name][key] for name in ('rgb', 'depth', 'info'))
        mask = self.data['mask'][mask_key]
        robot = self.data['odom'][odom_key].pose.pose
        if sensors_only:
            pose = DetectionArray()
            pose.header = rgb.header
        elif self.pose_input:
            for attempt in range(3):
                self.pose_input.publish(rgb)
                try:
                    pose = self.wait(lambda: self.data['pose'].get(key), 8)
                    break
                except TimeoutError:
                    if attempt == 2:
                        raise
        else:
            pose = self.data['pose'][key]
        if len({rgb.header.frame_id, depth.header.frame_id, info.header.frame_id, pose.header.frame_id}) != 1:
            raise ValueError('Camera and detection frame IDs disagree')
        image = self.bridge.imgmsg_to_cv2(rgb, 'bgr8')
        depth_m = self.bridge.imgmsg_to_cv2(depth, 'passthrough')
        labels = self.bridge.imgmsg_to_cv2(mask, 'passthrough')
        if labels.ndim == 3:
            if not np.array_equal(labels, np.broadcast_to(labels[:, :, :1], labels.shape)):
                raise ValueError('Expected grayscale semantic encoding')
            labels = labels[:, :, 0]
        if not (labels.shape == depth_m.shape == image.shape[:2] == (info.height, info.width)):
            raise ValueError('Sensor dimensions disagree')
        return image, depth_m, labels, info.k, pose, robot


def plain(values):
    return np.where(np.isfinite(values), values, None).tolist()


def score(episode, key, odom_key, mask_key, values, world_vertices, world_joints, entities, config):
    image, depth, labels, k, detections, robot = values
    q = robot.orientation
    p = robot.position
    if abs(q.x) > .002 or abs(q.y) > .002:
        raise ValueError('Robot is outside the planar pose tolerance')
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    base_origin = np.array([p.x, p.y, p.z])
    planned_base = config['robot_spawn_world_xyz_yaw']
    yaw_error = math.remainder(yaw - planned_base[3], 2 * math.pi)
    if np.linalg.norm(base_origin - planned_base[:3]) > .01 or abs(yaw_error) > .01:
        raise ValueError(f'Gazebo base pose is outside the fixed start tolerance: {base_origin}, {yaw}')
    vertices, joints = ((points - base_origin) @ rotation(yaw) for points in (world_vertices, world_joints))
    offset = np.array(config['camera']['origin_base_m'])
    camera_world = offset @ rotation(yaw).T + base_origin
    cam = joints - offset
    uv = camera_project(cam, k)
    height, width = labels.shape
    known = np.isfinite(joints).all(1)
    near, far = config['camera']['near_m'], config['camera']['far_m']
    in_frame = (known & (cam[:, 0] >= near) & (cam[:, 0] <= far)
                & (uv[:, 0] >= 0) & (uv[:, 0] < width) & (uv[:, 1] >= 0) & (uv[:, 1] < height))
    label = LABELS[episode['asset']]
    mask = labels == label
    target_box = bbox(mask)
    blocked = blocked_by_fixture(world_joints, camera_world, entities)
    visible = np.zeros(17, dtype=bool)
    for index in np.flatnonzero(in_frame & ~blocked):
        u, v = np.floor(uv[index]).astype(int)
        value = mask[max(0, v - 1):v + 2, max(0, u - 1):u + 2]
        visible[index] = np.any(value)
    targets = LEG_TARGETS.get(episode['mode'])
    planned_visible = (set(np.flatnonzero(visible)) == set(targets)) if targets else None
    camera_vertices = vertices - offset
    face_projection = camera_project(camera_vertices, k)
    unclipped = (np.all((camera_vertices[:, 0] >= near) & (camera_vertices[:, 0] <= far))
                 and np.all(face_projection.min(0) >= 0)
                 and np.all(face_projection.max(0) < [width, height]))
    truth = joints[[11, 12], :2].mean(axis=0)
    pose = np.full((17, 3), np.nan)
    boxes = list(detected_people(detections, config['camera']['yolo_confidence']))
    other_box = bbox((labels == 11) if label == 12 else (labels == 12))
    matches = [(box_iou(target_box, box), confidence, box, person) for box, confidence, person in boxes
               if target_box is not None and (
                   other_box is None or box_iou(target_box, box) > box_iou(other_box, box))]
    matches = [match for match in matches if match[0] >= .25]
    vector = np.full(FEATURE_SIZE, np.nan, dtype=np.float32)
    raw_xy, raw_valid, mean_xy, box, overlap, box_score = None, False, None, None, None, None
    detected_mask = depth_valid = np.zeros(17, dtype=bool)
    if matches:
        overlap, box_score, box, person = max(matches, key=lambda match: match[:2])
        for point in person.keypoints.data:
            if 1 <= point.id <= 17:
                pose[point.id - 1] = [point.point.x, point.point.y, point.score]
        vector, raw_xy, raw_valid, mean_xy, detected_mask, depth_valid = feature_vector(
            depth, k, pose, np.clip(box, [0, 0, 0, 0], [width, height, width, height]), offset,
            config['camera']['keypoint_threshold'])
    delta = truth - raw_xy if raw_xy is not None else np.full(2, np.nan)
    raw_error = float(np.linalg.norm(delta)) if raw_valid else None
    audit = {
        'episode_id': episode['episode_id'], 'timestamp_ns': key, 'odom_offset_ns': odom_key - key,
        'semantic_offset_ns': mask_key - key,
        'group': episode['group'], 'mode': episode['mode'], 'split': episode['split'],
        'distance_m': episode['distance_m'], 'bearing_deg': episode['bearing_deg'],
        'body_yaw_deg': episode['body_yaw_deg'], 'asset': episode['asset'],
        'base_pose_world': [p.x, p.y, p.z, yaw], 'camera_intrinsics': list(k), 'fully_in_frame': bool(unclipped),
        'ground_truth_xy': truth.tolist(), 'ground_truth_joints': plain(joints),
        'ground_truth_in_frame': np.where(known, in_frame, None).tolist(),
        'ground_truth_visibility': np.where(known, visible, None).tolist(),
        'detected_visibility': detected_mask.tolist(), 'depth_valid': depth_valid.tolist(),
        'ankle_midpoint_xy': joints[[15, 16], :2].mean(axis=0).tolist(),
        'ankle_midpoint_visible': bool(visible[[15, 16]].all()),
        'fixture_blocked': np.where(known, blocked, None).tolist(), 'planned_pattern_matched': planned_visible,
        'target_pixels': int(mask.sum()),
        'target_box_xyxy': target_box.tolist() if target_box is not None else None,
        'person_detections': len(boxes), 'matched': bool(matches), 'match_iou': overlap, 'box_score': box_score,
        'box_xyxy': box.tolist() if box is not None else None, 'keypoints_uvc': plain(pose),
        'raw_xy': raw_xy, 'raw_valid': raw_valid, 'raw_error_m': raw_error,
        'keypoint_mean_xy': mean_xy, 'keypoint_mean_error_m': float(np.linalg.norm(truth - mean_xy))
        if mean_xy is not None else None,
    }
    return audit, vector, delta


def collect(args, config, plan):
    options = config['collection']
    period = round(1e9 / options['frequency_hz'])
    frames = args.frames_per_episode or round(options['capture_sim_s'] * options['frequency_hz'])
    # A longer observation window tolerates dropped inference frames and records the deficit separately.
    window = max(3_000_000_000, frames * 3 * period)
    warmup = round(options['warmup_sim_s'] * 1e9)
    assets = {name: dict(np.load(args.assets / (name + '.npz'))) for name in {episode['asset'] for episode in plan}}
    experiment_arrays = []
    examples = args.output / 'examples'
    examples.mkdir()
    stored_examples = set()
    rclpy.init()
    continuous = plan[0]['group'] == 'continuous'
    node = Collector(round(options['static_semantic_tolerance_ms'] * 1e6),
                     round(options['odom_tolerance_ms'] * 1e6), triggered=continuous)
    try:
        required = [value for name, value in node.data.items() if not continuous or name != 'pose']
        node.wait(lambda: True if all(required) else None, 90)
        if continuous:
            node.wait(lambda: True if node.pose_input.get_subscription_count() else None, 60)
        with (args.output / 'observations.jsonl').open('x', encoding='utf-8', buffering=1) as observations, (
                args.output / 'episodes.jsonl').open('x', encoding='utf-8', buffering=1) as episodes:
            for number, episode in enumerate(plan, 1):
                asset = assets[episode['asset']]
                vertices, joints = (transform(asset[name], episode['person_pose_world'])
                                    for name in ('vertices', 'joints'))
                entities = scene_entities(episode, joints, config['robot_spawn_world_xyz_yaw'],
                                          config['camera']['origin_base_m'])
                first = node.place(entities) + warmup
                minimum, maximum = first, first + (max(window, 12_000_000_000) if continuous else window)
                count, timeout = 0, None
                while count < frames:
                    try:
                        pair = node.wait(lambda: node.collect_window(minimum, maximum, first),
                                         options['timeout_wall_s'])
                    except TimeoutError as error:
                        timeout = str(error)
                        break
                    key, odom, mask = pair
                    if key == 'window':
                        break
                    minimum = key + period - 1_000_000
                    values = node.decode(key, odom, mask)
                    audit, vector, delta = score(episode, key, odom, mask, values, vertices, joints, entities, config)
                    audit['frame_in_episode'] = count
                    observations.write(json.dumps(audit, allow_nan=False) + '\n')
                    experiment_arrays.append((vector, delta, audit['ground_truth_xy'], audit['raw_xy'] or [0., 0.],
                                              audit['ground_truth_joints'], audit['ground_truth_visibility'],
                                              audit['detected_visibility'], audit['depth_valid'], audit['matched'],
                                              audit['raw_valid'], episode['episode_id'], episode['split'], key))
                    example = (episode['mode'], episode['body_yaw_deg'] // 90, audit['matched'])
                    if episode['group'] == 'continuous' or example not in stored_examples:
                        stored_examples.add(example)
                        name = f'{number:05d}_{episode["mode"]}_{key}'
                        suffix = '.png' if episode['group'] == 'continuous' else '.jpg'
                        if not cv2.imwrite(str(examples / (name + suffix)), values[0]):
                            raise OSError(f'Unable to write RGB image {name}')
                        np.savez_compressed(examples / (name + '.npz'), depth_m=values[1], labels=values[2], k=values[3])
                    count += 1
                episodes.write(json.dumps({**episode, 'fixtures_world': entities, 'captured_frames': count,
                                            'requested_frames': frames, 'sync_timeout': timeout}) + '\n')
                if number % 12 == 0 or number == len(plan):
                    print(f'{number}/{len(plan)} episodes, {len(experiment_arrays)} matched-timestamp frames', flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        if experiment_arrays:
            fields = dict(zip(('features', 'target_delta_xy', 'ground_truth_xy', 'raw_xy',
                               'ground_truth_joints', 'ground_truth_visibility', 'detected_visibility',
                               'depth_valid', 'matched', 'raw_valid', 'episode_id', 'split', 'timestamp_ns'),
                              zip(*experiment_arrays), strict=True))
            for field in ('ground_truth_joints', 'ground_truth_visibility'):
                fields[field] = np.asarray(fields[field], dtype=np.float32)
            np.savez_compressed(args.output / 'dataset.npz', **fields)

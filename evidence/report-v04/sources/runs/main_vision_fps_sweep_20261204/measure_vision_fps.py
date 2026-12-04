"""Measure stock-camera production detection, localization, and tracking rates."""

import argparse
from collections import Counter
import json
import math
from pathlib import Path
import statistics
import time

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster
from vision_msgs.msg import Detection2DArray


CAMERA = '/oakd/rgb/preview/'
PEOPLE = '/perception/people/'
FRAME = 'oakd_rgb_camera_optical_frame'


def valid_xyz(value):
    return isinstance(value, list) and len(value) == 3 and all(map(math.isfinite, value))


class VisionProbe(Node):
    def __init__(self, samples, clock_scale):
        super().__init__('group7_vision_rate_replay')
        self.start = time.monotonic()
        self.clock_scale = clock_scale
        bridge = CvBridge()
        self.samples = []
        for source_id, rgb, depth, k in samples:
            rgbd = (bridge.cv2_to_imgmsg(rgb, 'bgr8'), bridge.cv2_to_imgmsg(depth, '32FC1'),
                    CameraInfo(width=rgb.shape[1], height=rgb.shape[0], distortion_model='plumb_bob', d=[0.] * 5, k=k))
            for message in rgbd:
                message.header.frame_id = FRAME
            self.samples.append((source_id, rgbd))
        self.pub_rgb = self.create_publisher(Image, CAMERA + 'image_raw', 20)
        self.pub_depth = self.create_publisher(Image, CAMERA + 'depth', 20)
        self.pub_info = self.create_publisher(CameraInfo, CAMERA + 'camera_info', 20)
        self.pub_clock = self.create_publisher(Clock, '/clock', qos_profile_sensor_data)
        self.tf = StaticTransformBroadcaster(self)
        self.tf.sendTransform([self.transform('base_link', FRAME, (-.0596, 0., .24353), (-.5, .5, -.5, .5)),
                               self.transform('map', 'base_link', (2., -1.5, 0.), (0., 0., 0., 1.))])
        self.detections = {}
        self.estimates = {}
        self.tracks = {}
        self.create_subscription(Detection2DArray, PEOPLE + 'detections2d', self.receive_detections, 20)
        self.create_subscription(String, PEOPLE + 'depth_estimates', self.receive_estimates, 20)
        self.create_subscription(String, PEOPLE + 'tracks', self.receive_tracks, 20)

    @staticmethod
    def transform(parent, child, offset, q):
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = parent, child
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = offset
        tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w = q
        return tf

    def clock(self, wall):
        message = Clock()
        tick = 10_000_000_000 + round((wall - self.start) * self.clock_scale * 1e9)
        message.clock.sec, message.clock.nanosec = divmod(tick, 1_000_000_000)
        self.pub_clock.publish(message)
        return message.clock, tick

    def frame(self, wall, index):
        stamp, tick = self.clock(wall)
        source_id, rgbd = self.samples[index % len(self.samples)]
        rgb, depth, info = rgbd
        for message in rgbd:
            message.header.stamp = stamp
        self.pub_depth.publish(depth)
        self.pub_info.publish(info)
        self.pub_rgb.publish(rgb)
        return tick, source_id

    def receive_detections(self, message):
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        self.detections.setdefault(stamp, (time.monotonic(), len(message.detections)))

    def receive_estimates(self, message):
        data = json.loads(message.data)
        self.estimates.setdefault(data['stamp_ns'], (time.monotonic(), data))

    def receive_tracks(self, message):
        data = json.loads(message.data)
        if data['event'] == 'frame':
            self.tracks.setdefault(data['stamp_ns'], (time.monotonic(), data))

    def sweep_window(self, offered_rate, seconds):
        start = time.monotonic()
        stop = start + seconds
        slot, next_clock = 0, start
        sent = {}
        slots = round(offered_rate * seconds)
        while (now := time.monotonic()) < stop:
            scheduled = int((now - start) * offered_rate)
            if slot <= scheduled < slots:
                tick, source_id = self.frame(now, scheduled)
                sent[tick] = now, source_id
                slot = scheduled + 1
            if now >= next_clock:
                self.clock(now)
                next_clock = now + .025
            due = min(stop, next_clock, start + slot / offered_rate)
            rclpy.spin_once(self, timeout_sec=max(0., due - time.monotonic()))
        return start, stop, sent, slots

    def idle(self, seconds):
        deadline = time.monotonic() + seconds
        while (now := time.monotonic()) < deadline:
            self.clock(now)
            rclpy.spin_once(self, timeout_sec=.025)


def summarizes(probe, mode, cap, start, stop, sent, slots):
    duration = stop - start
    frames = []
    errors = Counter()
    for stamp, (submitted, source_id) in sent.items():
        detected, count = probe.detections.get(stamp, (None, 0))
        estimated, frame = probe.estimates.get(stamp, (None, None))
        tracked, track = probe.tracks.get(stamp, (None, None))
        valid = False
        if frame:
            assert frame.get('method', 'depth') == mode
            errors[frame['status']] += 1
            valid = any(item['status'] == 'valid' and valid_xyz(item.get('xyz_m')) for item in frame['estimates'])
            if not valid:
                errors.update('estimate:' + item['status'] for item in frame['estimates'])
        xy = bool(track and any(valid_xyz(item.get('base_xyz_m')) for item in track['tracks']))
        frames.append({'stamp_ns': stamp, 'source_id': source_id, 'published_s': submitted - start,
                       'detection_s': detected - start if detected is not None else None,
                       'detected_people': count, 'estimate_s': estimated - start if estimated is not None else None,
                       'valid_estimate': valid, 'tracking_s': tracked - start if tracked is not None else None,
                       'base_xy_track': xy})

    def received(value):
        return value is not None and 0 <= value < duration

    detection = sum(received(row['detection_s']) for row in frames)
    people = sum(received(row['detection_s']) and row['detected_people'] > 0 for row in frames)
    output = sum(row['valid_estimate'] and received(row['estimate_s']) for row in frames)
    tracks = sum(row['base_xy_track'] and received(row['tracking_s']) for row in frames)
    completed = sum(row['detection_s'] is not None for row in frames)
    estimates = sum(row['valid_estimate'] for row in frames)
    lags = [row['estimate_s'] - row['published_s'] for row in frames if row['valid_estimate']]
    return {
        'mode': mode, 'detector_cap_fps': cap, 'scoring_wall_seconds': duration,
        'simulation_clock_seconds_per_wall_second': probe.clock_scale,
        'requested_input_slots': slots, 'actual_published_frames': len(frames),
        'unique_source_frames': len({row['source_id'] for row in frames}),
        'detector_unique_in_window': detection, 'person_detected_in_window': people,
        'valid_estimate_in_window': output, 'base_xy_tracks_in_window': tracks,
        'detector_fps_wall': detection / duration, 'valid_estimate_fps_wall': output / duration,
        'base_xy_track_fps_wall': tracks / duration,
        'detector_frames_including_drain': completed, 'valid_estimates_including_drain': estimates,
        'no_detector_output_including_drain': len(frames) - completed,
        'no_valid_estimate_among_detections_including_drain': completed - estimates,
        'median_estimate_latency_wall_ms': 1000 * statistics.median(lags) if lags else None,
        'pair_status_including_drain': dict(errors), 'frames': frames,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('manifest', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--mode', choices=('depth', 'mlp'), required=True)
    parser.add_argument('--max-fps', type=int, required=True)
    parser.add_argument('--input-fps', type=int, default=12)
    parser.add_argument('--duration', type=float, default=12.)
    args = parser.parse_args()

    samples = []
    for line in args.manifest.read_text(encoding='utf-8').splitlines():
        record = json.loads(line)
        rgb = cv2.imread(str(args.manifest.parent / record['stock_image_path']), cv2.IMREAD_COLOR)
        with np.load(args.manifest.parent / record['stock_depth_packet'], allow_pickle=False) as data:
            depth, k = data['depth_m'], data['k'].reshape(9).tolist()
        assert rgb is not None and rgb.shape[:2] == depth.shape == (240, 320)
        samples.append((record['episode_id'], rgb, depth, k))
    assert len(samples) == 12 and len({sample[0] for sample in samples}) == 12
    rclpy.init()
    probe = VisionProbe(samples, clock_scale=.4)
    try:
        probe.idle(2.)
        for _ in range(8):
            probe.sweep_window(4, 1.)
            if any(any(item['status'] == 'valid' for item in frame['estimates'])
                   for _, frame in probe.estimates.values()):
                break
        else:
            raise RuntimeError(f'No valid warmup estimate (detections={len(probe.detections)}, estimates={len(probe.estimates)})')
        probe.sweep_window(args.input_fps, 2.)
        start, stop, sent, slots = probe.sweep_window(args.input_fps, args.duration)
        probe.idle(1.5)
        output = summarizes(probe, args.mode, args.max_fps, start, stop, sent, slots)
        args.output.write_text(json.dumps(output, indent=2) + '\n', encoding='utf-8')
        print(json.dumps({k: v for k, v in output.items() if k != 'frames'}, indent=2), flush=True)
        assert output['detector_unique_in_window'] > 0, 'No detection throughput'
        assert output['valid_estimate_in_window'] > 0, 'No localization throughput'
    finally:
        probe.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

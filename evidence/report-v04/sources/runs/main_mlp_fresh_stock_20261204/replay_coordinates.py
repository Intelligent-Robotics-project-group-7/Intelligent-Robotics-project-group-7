"""Record the production detector, model, tracking, and target handoff for replayed camera data."""

import json
import os
from pathlib import Path

from yolo_msgs.msg import DetectionArray

import replay_vision as replay


class CoordinateReplay(replay.Replay):
    def __init__(self, *args):
        super().__init__(*args)
        self.raw = {}
        self.create_subscription(DetectionArray, '/yolo/oakd/detections', self.raw_pose, 30)

    def raw_pose(self, message):
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        self.raw[stamp] = [
            {'score': item.score, 'keypoints': [[p.id, p.point.x, p.point.y, p.score] for p in item.keypoints.data]}
            for item in message.detections if item.class_id == 0 and item.class_name == 'person'
        ]


inspect_production = replay.inspect


def inspect(run, blanks, incompatible, stamps, mode):
    inspect_production(run, blanks, incompatible, stamps, mode)
    frames = []
    for stamp in stamps:
        if not run.raw.get(stamp) or stamp not in run.estimates or stamp not in run.tracks:
            continue
        estimate = run.estimates[stamp]
        track = run.tracks[stamp]
        if estimate.get('method') != 'mlp' or not track['depth_paired']:
            continue
        if any(item['status'] == 'valid' for item in estimate['estimates']):
            frames.append({'stamp_ns': stamp, 'ros_poses': run.raw[stamp], 'estimate_packet': estimate,
                           'tracking_packet': track})
    assert len(frames) >= 5, 'Expected at least five production stamps with raw YOLO, MLP and tracks'
    handoff = run.targets[0]
    output = {
        'frames': frames,
        'rescue_target': {
            'frame': handoff.header.frame_id, 'xyz_m': [handoff.point.x, handoff.point.y, handoff.point.z],
            'stamp_ns': handoff.header.stamp.sec * 1_000_000_000 + handoff.header.stamp.nanosec,
        },
        'replay_map_from_base_translation_m': replay.MAP_OFFSET.tolist(),
        'replay_base_from_optical_translation_m': replay.BASE_OFFSET.tolist(),
        'replay_base_from_optical_rotation_xyzw': [-.5, .5, -.5, .5],
    }
    Path(os.environ['MLP_COORDINATE_REPORT']).write_text(json.dumps(output, indent=2) + '\n')


if __name__ == '__main__':
    replay.Replay = CoordinateReplay
    replay.inspect = inspect
    replay.main()

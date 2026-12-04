"""Score one archived Gazebo RGB-D pair with the team's current OAK-D MLP."""

import argparse
import json
from pathlib import Path
import sys

import numpy as np


HERE = Path(__file__).resolve().parent
CV_ROOT = HERE.parents[3] / 'treerobot-main-2026-12-03/src/robot-CV'
OPTICAL_TO_FLU = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
POSE_JOINT_THRESHOLD = 0.0001


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cv-root', type=Path, default=CV_ROOT)
    parser.add_argument('--sample', type=Path, default=HERE / 'paired_native_320_640.npz')
    args = parser.parse_args()
    sys.path.insert(0, str(args.cv_root / 'scripts'))
    from oakd_mlp import OakdMlp

    model = OakdMlp(args.cv_root / 'model_weights/oakd_mlp_119.npz')
    with np.load(args.sample, allow_pickle=False) as pair:
        truth = pair['ground_truth_xy']
        output = {'episode_id': pair['episode_id'].item(), 'timestamp_ns': pair['timestamp_ns'].item(),
                  'truth_reference': pair['ground_truth_reference'].item(), 'truth_xy_m': truth.tolist(),
                  'results': []}
        for width in (320, 640):
            points = [(index, u, v, score) for index, (u, v, score) in
                      enumerate(pair[f'keypoints_uvc_{width}'], start=1) if score >= POSE_JOINT_THRESHOLD]
            intrinsics = pair[f'k_{width}'].ravel()[[0, 4, 2, 5]]
            rotation = pair[f'camera_rotation_{width}'] @ OPTICAL_TO_FLU
            depth = pair[f'depth_m_{width}']
            xy, count = model.predict(points, depth, intrinsics, rotation, pair[f'camera_offset_m_{width}'])
            output['results'].append({'size_px': [depth.shape[1], depth.shape[0]],
                                      'xy_m': xy.tolist(), 'valid_joint_depths': count,
                                      'xy_error_cm': float(100 * np.linalg.norm(xy - truth))})
    print(json.dumps(output, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()

"""Estimate base_link XY from one matched YOLO pose and a registered depth map."""

import argparse
import json
from pathlib import Path

import numpy as np
import torch
from torch import nn


HERE = Path(__file__).resolve().parent
REPOSITORY = HERE.parent
DEFAULT_WEIGHTS = REPOSITORY / 'model_weights/v4/learned_42.pt'
COCO = (
    'nose', 'left_eye', 'right_eye', 'left_ear', 'right_ear',
    'left_shoulder', 'right_shoulder', 'left_elbow', 'right_elbow',
    'left_wrist', 'right_wrist', 'left_hip', 'right_hip', 'left_knee',
    'right_knee', 'left_ankle', 'right_ankle',
)
CHANNELS = ('u', 'v', 'confidence', 'depth_m', 'robot_x_m', 'robot_y_m', 'depth_valid')
WIDTHS = (256, 128, 64, 32)


def pose_from_keypoints(keypoints):
    """Arrange one-based (id, u, v, score) observations into fixed COCO slots."""
    pose = np.zeros((len(COCO), 3), dtype=np.float64)
    pose[:, :2] = np.nan
    seen = set()
    for node_id, u, v, score in keypoints:
        index = node_id - 1
        if not 0 <= index < len(COCO) or index in seen:
            raise ValueError('Expected unique one-based COCO joint IDs from 1 to 17')
        pose[index] = (u, v, score)
        seen.add(index)
    return pose


def pose_features(pose, depth, intrinsics, rotation, offset, limits):
    """Preserve observed joints and add each usable measured depth."""
    if pose.shape != (17, 3) or depth.ndim != 2 or not depth.size:
        raise ValueError('Expected COCO-17 (u, v, confidence) and a nonempty registered depth image')
    if rotation.shape != (3, 3) or offset.shape != (3,) or not np.isfinite(rotation).all() or not np.isfinite(offset).all():
        raise ValueError('Invalid camera-to-base extrinsics')
    if intrinsics.size != 9:
        raise ValueError('Expected nine camera intrinsic values')
    k = intrinsics.reshape(3, 3)
    fx, fy, cx, cy = k[0, 0], k[1, 1], k[0, 2], k[1, 2]
    low, high = limits
    if not np.isfinite([fx, fy, cx, cy, low, high]).all() or min(fx, fy, low) <= 0 or high < low:
        raise ValueError('Invalid camera intrinsics or depth limits')

    height, width = depth.shape
    uv, confidence = pose[:, :2], pose[:, 2]
    visible = (np.isfinite(pose).all(axis=1) & (confidence > 0) & (confidence <= 1)
               & (uv >= 0).all(axis=1) & (uv < (width, height)).all(axis=1))
    if not visible.any():
        raise ValueError('No usable coordinates in the matched YOLO observation')

    nodes = np.zeros((len(COCO), len(CHANNELS)), dtype=np.float32)
    nodes[visible, :3] = pose[visible] / (width, height, 1)
    indices = np.flatnonzero(visible)
    sampled_uv = nodes[indices, :2].astype(np.float64) * (width, height)
    pixels = np.minimum(np.floor(sampled_uv + .5).astype(np.intp), (width - 1, height - 1))
    z = depth[pixels[:, 1], pixels[:, 0]].astype(np.float64)
    valid = np.isfinite(z) & (z >= low) & (z <= high)
    u, v = sampled_uv[valid].T
    z = z[valid]
    camera_points = np.column_stack((z, (cx - u) * z / fx, (cy - v) * z / fy))
    base_points = camera_points @ rotation.T + offset
    nodes[indices[valid], 3:6] = np.column_stack((z, base_points[:, :2]))
    nodes[indices[valid], 6] = 1.
    return nodes, visible


def standardize(nodes, visible, normalization):
    coordinates = np.concatenate((nodes[:, :2], nodes[:, 3:6]), axis=1).ravel()
    valid = np.column_stack((np.repeat(visible[:, None], 2, axis=1),
                             np.repeat(nodes[:, 6:7] == 1, 3, axis=1))).ravel()
    mean, scale, available = (normalization[key].numpy() for key in ('mean', 'scale', 'available'))
    model_input = nodes.copy()
    scaled = np.where(valid & available, (coordinates - mean) / scale, 0)
    model_input[:, [0, 1, 3, 4, 5]] = scaled.reshape(len(COCO), 5)
    return model_input.reshape(1, -1)


def load_estimator(checkpoint):
    saved = torch.load(checkpoint, map_location='cpu', weights_only=True)
    if (tuple(saved['widths']) != WIDTHS or tuple(saved['coco_order']) != COCO
            or tuple(saved['channels']) != CHANNELS):
        raise ValueError('The checkpoint must use the selected MLP-B, COCO order and seven joint channels')
    model = nn.Sequential(
        nn.Linear(119, 256), nn.LayerNorm(256), nn.ReLU(), nn.Dropout(.10),
        nn.Linear(256, 128), nn.LayerNorm(128), nn.ReLU(), nn.Dropout(.10),
        nn.Linear(128, 64), nn.LayerNorm(64), nn.ReLU(), nn.Dropout(.05),
        nn.Linear(64, 32), nn.ReLU(), nn.Linear(32, 2),
    )
    model.load_state_dict(saved['state_dict'])
    return model.eval(), saved['scaler']


def predict_pose(estimator, pose, depth_m, intrinsics, camera_rotation, camera_offset_m, depth_limits_m):
    """Run one matched pose through the loaded v4 estimator."""
    model, normalization = estimator
    nodes, visible = pose_features(np.asarray(pose), np.asarray(depth_m), np.asarray(intrinsics),
                                  np.asarray(camera_rotation), np.asarray(camera_offset_m), depth_limits_m)
    x = standardize(nodes, visible, normalization)
    with torch.inference_mode():
        xy = model(torch.from_numpy(x))[0].numpy()
    if not np.isfinite(xy).all():
        raise ValueError('MLP-B returned a non-finite position')
    return dict(frame='base_link', xy_m=xy.tolist(), ground_range_m=float(np.linalg.norm(xy)),
                valid_depth_count=int(nodes[:, 6].sum()))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True, help='Matched pose and registered depth NPZ')
    parser.add_argument('--weights', type=Path, default=DEFAULT_WEIGHTS)
    parser.add_argument('--check', type=Path, help='Verify against a reference prediction JSON')
    args = parser.parse_args()
    estimator = load_estimator(args.weights)
    with np.load(args.input, allow_pickle=False) as packet:
        result = predict_pose(estimator, *(packet[name] for name in
            ('keypoints_uvc', 'depth_m', 'k', 'camera_rotation', 'camera_offset_m', 'depth_limits_m')))
    if args.check is not None:
        expected = json.loads(args.check.read_text(encoding='utf-8-sig'))
        np.testing.assert_allclose(result['xy_m'], expected['predicted_xy_m'], rtol=0., atol=2e-5)
        if result['valid_depth_count'] != expected['valid_depth_count']:
            raise ValueError('Depth-valid joint count differs from the archived reference')
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()


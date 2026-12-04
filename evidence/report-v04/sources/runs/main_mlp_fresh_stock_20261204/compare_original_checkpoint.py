"""Compare mode-2 ROS coordinates with the original PyTorch checkpoint on the same data."""

import argparse
import json
from pathlib import Path
import sys

import numpy as np
import torch


HERE = Path(__file__).resolve().parent
CAMERA_FROM_OPTICAL = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
NATIVE_RUN = HERE.parent / 'main_oakd_102_seed44_20261203'
CHECKPOINT = HERE.parent / 'main_oakd_119_balanced360_640_20261203/training_seed44/balanced119_near_weighted.pt'
sys.path.insert(0, str(NATIVE_RUN))
from fit_native_oakd import build_model, layout, pose_features


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('coordinates', type=Path)
    parser.add_argument('packet', type=Path)
    parser.add_argument('--manifest', type=Path, required=True)
    parser.add_argument('--episode', required=True)
    args = parser.parse_args()

    coordinates = json.loads(args.coordinates.read_text(encoding='utf-8'))
    acquisition, = [row for line in args.manifest.read_text(encoding='utf-8').splitlines()
                    if (row := json.loads(line))['episode_id'] == args.episode]
    weights = torch.load(CHECKPOINT, weights_only=True, map_location='cpu')
    network = build_model(119).eval()
    network.load_state_dict(weights['weights'])
    normalizer = tuple(weights['normalization'][field].numpy() for field in ('mean', 'scale', 'available'))

    offset = np.asarray(coordinates['replay_base_from_optical_translation_m'])
    map_offset = np.asarray(coordinates['replay_map_from_base_translation_m'])
    with np.load(args.packet, allow_pickle=False) as packet:
        depth, k = packet['depth_m'], packet['k']
        np.testing.assert_allclose(packet['camera_offset_m'], offset, atol=1e-9)
        np.testing.assert_allclose(packet['camera_rotation'], np.eye(3), atol=1e-9)
    models, trackers, optical, depths = [], [], [], []
    for frame in coordinates['frames']:
        (estimate,) = frame['estimate_packet']['estimates']
        (track,) = frame['tracking_packet']['tracks']
        (pose,) = [candidate for candidate in frame['ros_poses'] if candidate['score'] == track['score']]
        raw = np.zeros((17, 3), dtype=np.float64)
        for joint, u, v, score in pose['keypoints']:
            raw[joint - 1] = (u, v, score)
        nodes, visible = pose_features(raw, depth, k, np.eye(3), offset, (.05, 15.))
        encoded = layout(nodes.reshape(1, 119), visible.reshape(1, 17), normalizer, 119)
        with torch.inference_mode():
            expected_xy = network(torch.from_numpy(encoded))[0].numpy()
        registered_depths = int(nodes[:, 6].sum())
        point_optical = np.asarray(estimate['xyz_m'])
        point_base = CAMERA_FROM_OPTICAL @ point_optical + offset
        np.testing.assert_allclose(point_base[:2], expected_xy, rtol=0., atol=5e-6)
        np.testing.assert_allclose(point_base, track['base_xyz_m'], rtol=0., atol=1e-8)
        np.testing.assert_allclose(point_optical, track['optical_xyz_m'], rtol=0., atol=1e-8)
        np.testing.assert_allclose(registered_depths / 17, estimate['support_fraction'], rtol=0., atol=1e-9)
        models.append(expected_xy)
        trackers.append(point_base)
        optical.append(point_optical)
        depths.append(registered_depths)

    target = coordinates['rescue_target']
    assert target['frame'] == 'map'
    expected_base = np.median(trackers, axis=0)
    np.testing.assert_allclose(expected_base + map_offset, target['xyz_m'], rtol=0., atol=5e-6)
    truth = np.asarray(acquisition['ground_truth_xy'])
    difference = expected_base[:2] - truth
    print(json.dumps({
        'acquisition_episode': args.episode, 'original_camera_stamp_ns': acquisition['timestamp_ns'],
        'unique_captured_frames': 1, 'matched_online_poses_and_tracks': len(trackers),
        'valid_joint_depths': sorted(set(depths)), 'optical_xyz_m': optical[0].tolist(),
        'offline_checkpoint_base_xy_m': np.median(models, axis=0).tolist(),
        'online_track_base_xyz_m': expected_base.tolist(), 'online_rescue_target': target,
        'maximum_online_vs_pytorch_offset_m': float(np.max(np.abs(np.asarray(trackers)[:, :2] - models))),
        'synthetic_map_from_base_offset_m': map_offset.tolist(),
        'declared_actor_origin_truth_base_xy_m': truth.tolist(),
        'actor_truth_reference': acquisition['ground_truth_reference'],
        'signed_base_xy_error_cm': (difference * 100).tolist(),
        'base_xy_error_cm': float(np.linalg.norm(difference) * 100),
    }, indent=2))


if __name__ == '__main__':
    main()

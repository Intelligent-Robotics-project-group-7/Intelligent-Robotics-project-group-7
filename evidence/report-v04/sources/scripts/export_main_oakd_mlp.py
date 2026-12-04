"""Export the selected native OAK-D state and verify against Torch and raw frames."""

import csv
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
import torch
from torch import nn


RUNS = Path(__file__).resolve().parents[1] / 'runs'
BALANCED = RUNS / 'main_oakd_119_balanced360_640_20261203'
COARSE = RUNS / 'main_oakd_119_uniform_exact640_20261203'
WALL = RUNS / 'main_oakd_119_rear_wall_1to40m_20261203'
ARTIFACT_ROOT = RUNS.parents[1] / 'treerobot-main-2026-12-03' / 'src/robot-CV'
EXPECTED_HASH = 'b0022a8d695259b4de1cc1bdb8e920405cf1d062880641972099d4b1a1d28927'
EXPECTED_POSE_HASH = '29d044a63d4d6dd4742e67b4467168fad3a5ad66a36dad3ab14b6d512ea88a1d'
FLU_TO_OPTICAL = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]])
sys.path.insert(0, str(ARTIFACT_ROOT / 'scripts'))
from oakd_mlp import OakdMlp


def digest(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def reference_model(checkpoint):
    model = nn.Sequential(
        nn.Linear(119, 256), nn.LayerNorm(256), nn.ReLU(), nn.Dropout(.10),
        nn.Linear(256, 128), nn.LayerNorm(128), nn.ReLU(), nn.Dropout(.10),
        nn.Linear(128, 64), nn.LayerNorm(64), nn.ReLU(), nn.Dropout(.05),
        nn.Linear(64, 32), nn.ReLU(), nn.Linear(32, 2),
    )
    model.load_state_dict(checkpoint['weights'])
    return model.eval()


def verify_forward(estimator, checkpoint, model):
    with np.load(BALANCED / 'balanced360_features_640.npz', allow_pickle=False) as archive:
        assert archive['pose_model_sha256'].item() == EXPECTED_POSE_HASH
        mask = (archive['split'] == 'test') & archive['usable']
        nodes = archive['features'][mask].reshape(-1, 17, 7)
        uv_valid = archive['uv_valid'][mask]
    observed = nodes[:, :, 6] == 1
    valid = np.stack((uv_valid, uv_valid, observed, observed, observed), axis=2).reshape(len(nodes), -1)
    mean, scale, available = (checkpoint['normalization'][key].numpy() for key in ('mean', 'scale', 'available'))
    columns = nodes[:, :, [0, 1, 3, 4, 5]].reshape(len(nodes), -1)
    standardized = np.where(valid & available, (columns - mean) / scale, 0)
    inputs = nodes.copy()
    inputs[:, :, [0, 1, 3, 4, 5]] = standardized.reshape(-1, 17, 5)
    inputs[:, :, 3] = nodes[:, :, 3]
    flattened = inputs.reshape(-1, 119)
    with torch.inference_mode():
        expected = model(torch.from_numpy(flattened)).numpy()
    actual = np.array([estimator._forward(row) for row in flattened])
    np.testing.assert_allclose(actual, expected, atol=2e-5, rtol=0)
    return len(flattened), float(np.max(np.abs(actual - expected)))


def raw_observations(path):
    with path.open(encoding='utf-8-sig') as stream:
        return {row['episode_id']: row for row in map(json.loads, stream)}


def verify_raw_frames(estimator):
    with (BALANCED / 'training_seed44/balanced119_test_predictions.csv').open(newline='', encoding='utf-8') as stream:
        rows = [row for row in csv.DictReader(stream) if row['usable'] == '1']
    lookups = {
        'original_clean_replay': raw_observations(WALL / 'pose_observations.jsonl'),
        'fresh_capture': raw_observations(BALANCED / 'balanced360_new_pose_observations.jsonl'),
        'existing_exact': raw_observations(COARSE / 'uniform_exact_640_pose_observations.jsonl'),
    }
    maximum = 0.0
    for row in rows:
        observation_id = row['episode_id'] if row['source_capture'] == 'original_clean_replay' else row['source_episode_id']
        obs = lookups[row['source_capture']][observation_id]
        depths = Path(row['depth_640_path'])
        with np.load(depths, allow_pickle=False) as frame:
            depth = frame['depth_m']
            intrinsics = frame['k'].ravel()[[0, 4, 2, 5]]
            rotation = frame['camera_rotation'] @ FLU_TO_OPTICAL.T
            offset = frame['camera_offset_m']
        pose = [(i, *point) for i, point in enumerate(obs['detections'][0]['keypoints_uvc'], start=1)]
        predicted, valid = estimator.predict(pose, depth, intrinsics, rotation, offset)
        expected = [float(row[f'balanced_near_weighted_{axis}_m']) for axis in ('x', 'y')]
        np.testing.assert_allclose(predicted, expected, atol=2e-5, rtol=0, err_msg=row['episode_id'])
        assert valid == int(row['valid_depth_joints']), row['episode_id']
        maximum = max(maximum, float(np.max(np.abs(predicted - expected))))
    return len(rows), maximum


def main():
    torch.set_num_threads(2)
    path = BALANCED / 'training_seed44/balanced119_near_weighted.pt'
    if digest(path) != EXPECTED_HASH:
        raise ValueError('Native MLP checkpoint has changed')
    checkpoint = torch.load(path, map_location='cpu', weights_only=True)
    assert checkpoint['native_oakd_version'] == 1
    assert checkpoint['input_features'] == 119 and checkpoint['widths'] == (256, 128, 64, 32)
    assert checkpoint['depth_encoding'] == 'positive_metres_zero_missing'
    assert checkpoint['channels'] == ('u', 'v', 'confidence', 'depth_m', 'robot_x_m', 'robot_y_m', 'depth_valid')

    destination = ARTIFACT_ROOT / 'model_weights/oakd_mlp_119.npz'
    destination.parent.mkdir(exist_ok=True)
    output = {key: value.numpy() for key, value in checkpoint['weights'].items()}
    output.update({key: value.numpy().reshape(17, 5)[:, [0, 1, 3, 4]]
                   for key, value in checkpoint['normalization'].items()})
    output.update(source_sha256=np.array(EXPECTED_HASH), pose_sha256=np.array(EXPECTED_POSE_HASH),
                  native_training_resolution=np.array([640, 480]),
                  coco_order=np.array(checkpoint['coco_order']), channels=np.array(checkpoint['channels']))
    temporary = destination.with_suffix('.pending.npz')
    np.savez_compressed(temporary, **output)
    estimator = OakdMlp(temporary)
    model_results = verify_forward(estimator, checkpoint, reference_model(checkpoint))
    temporary.replace(destination)
    print(f'{destination} SHA256 {digest(destination)}', flush=True)
    print(f'PyTorch parity on {model_results[0]} held-out inputs, max error {model_results[1]:.9g} m', flush=True)
    raw_results = verify_raw_frames(estimator)
    print(f'Raw replay on {raw_results[0]} held-out frames, max error {raw_results[1]:.9g} m', flush=True)


if __name__ == '__main__':
    main()

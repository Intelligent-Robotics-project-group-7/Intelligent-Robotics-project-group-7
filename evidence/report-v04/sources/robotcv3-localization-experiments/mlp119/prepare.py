"""Rebuild COCO-17 input features from the preserved YOLO and stereo observations."""

import argparse
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'cv3/scripts'))
from keypoint_distance import CameraMount, pixel_to_camera_point

COCO = (
    'nose', 'left_eye', 'right_eye', 'left_ear', 'right_ear',
    'left_shoulder', 'right_shoulder', 'left_elbow', 'right_elbow',
    'left_wrist', 'right_wrist', 'left_hip', 'right_hip',
    'left_knee', 'right_knee', 'left_ankle', 'right_ankle',
)
CHANNELS = ('u', 'v', 'confidence', 'depth_m', 'robot_x_m', 'robot_y_m', 'depth_valid')
SOURCES = (
    ROOT / 'runs/lucas_20261130T220709Z_ELOTwb/continuous',
    ROOT / 'runs/lucas_20261130T224216Z_8oT8NH/leg_benchmark',
)


def extract(pose, depth, intrinsics, mount, pose_threshold=.70, depth_limits=(.05, 15.)):
    """Return joint-major values and masks based on YOLO and the depth image."""
    height, width = depth.shape
    if not np.isfinite(intrinsics).all() or min(intrinsics[0], intrinsics[4]) <= 0:
        raise ValueError('Invalid camera intrinsics')
    values = np.zeros((len(COCO), len(CHANNELS)), dtype=np.float32)
    uv_valid = np.zeros(len(COCO), dtype=bool)
    if pose is None:
        return values, uv_valid, uv_valid.copy()

    points = np.asarray(pose, dtype=float)
    if points.shape != (len(COCO), 3):
        raise ValueError('Expected COCO-17 x (u, v, confidence)')
    uv_valid = (np.isfinite(points).all(axis=1) & (points[:, 2] > 0) & (points[:, 2] <= 1)
                & (points[:, :2] >= 0).all(axis=1) & (points[:, :2] < (width, height)).all(axis=1))
    values[uv_valid, :3] = points[uv_valid] / (width, height, 1)
    pose_valid = uv_valid & (points[:, 2] >= pose_threshold)
    minimum, maximum = depth_limits
    for index in np.flatnonzero(pose_valid):
        u, v, _ = points[index]
        px, py = min(width - 1, int(u + .5)), min(height - 1, int(v + .5))
        center = depth[py, px]
        if not minimum <= center <= maximum:
            continue
        patch = depth[max(0, py-2):py+3, max(0, px-2):px+3]
        valid = patch[np.isfinite(patch) & (patch >= minimum) & (patch <= maximum)]
        tolerance = max(.05, .04 * float(center))
        neighbors = valid[abs(valid - center) <= tolerance]
        if len(neighbors) < max(3, (len(valid) + 1) // 2):
            continue
        z = float(np.median(neighbors))
        x, y, _ = mount.to_base(pixel_to_camera_point(u, v, z, intrinsics))
        values[index, 3:] = z, x, y, 1
    return values, uv_valid, pose_valid


def read_jsonl(path):
    with path.open(encoding='utf-8') as stream:
        return [json.loads(line) for line in stream]


def prepare(sources, output, add_train=()):
    records = []
    model_hashes = set()
    group_splits = {}
    batches = [(source, False) for source in sources] + [(source, True) for source in add_train]
    for source, train_only in batches:
        source = source.resolve()
        config = json.loads((source.parent / 'experiment.json').read_text())['camera']
        model_hashes.add(json.loads((source.parent / 'inference.json').read_text())['sha256'])
        mount = CameraMount(config['origin_base_m'])
        plans = {row['episode_id']: row for row in read_jsonl(source / 'plan.jsonl')}
        pngs = {int(path.stem.rsplit('_', 1)[1]): path for path in (source / 'examples').glob('*.png')}
        verified = None
        if source.name == 'continuous' and (source / 'mlp_dataset.npz').is_file():
            with np.load(source / 'mlp_dataset.npz', allow_pickle=False) as quality_checked:
                verified = set(quality_checked['episode_id'])
        for row in read_jsonl(source / 'observations.jsonl'):
            plan = plans[row['episode_id']]
            group = (row['group'], plan['split_group'])
            split = row['split']
            if train_only and split != 'train':
                continue
            geometrically_valid = ((verified is None or row['episode_id'] in verified)
                                   and row['planned_pattern_matched'] is not False)
            if split != plan['split'] or group_splits.setdefault(group, split) != split:
                raise ValueError(f'Inconsistent split in {group}')
            path = pngs[row['timestamp_ns']]
            with np.load(path.with_suffix('.npz'), allow_pickle=False) as packet:
                if not np.allclose(packet['k'], row['camera_intrinsics']):
                    raise ValueError(f'Intrinsics mismatch in {path}')
                features, uv_valid, pose_valid = extract(
                    row['yolo_keypoints_all'], packet['depth_m'], packet['k'], mount,
                    config['keypoint_threshold'], (config['near_m'], config['far_m']),
                )
            records.append(dict(
                episode_id=row['episode_id'], split_group='/'.join(group), split=split, mode=row['mode'],
                image_path=path.relative_to(ROOT).as_posix(), features=features.ravel(),
                uv_valid=uv_valid, usable=bool(pose_valid.any() and geometrically_valid), matched=row['matched'],
                ground_truth_xy=row['ground_truth_xy'], raw_valid=row['raw_valid'],
                raw_xy=row['raw_xy'] if row['raw_xy'] is not None else [0., 0.],
                keypoint_mean_xy=row['keypoint_mean_xy'] if row['keypoint_mean_xy'] is not None else [np.nan, np.nan],
            ))
    if len(model_hashes) != 1 or len({r['episode_id'] for r in records}) != len(records):
        raise ValueError('Expected unique episodes from one pose checkpoint')
    data = {key: np.asarray([r[key] for r in records]) for key in records[0]}
    if not np.isfinite(data['ground_truth_xy']).all() or not np.isfinite(data['features']).all():
        raise ValueError('Nonfinite position label or feature')
    np.savez_compressed(output, **data, coco_order=COCO, channels=CHANNELS,
                        pose_model_sha256=next(iter(model_hashes)))
    print(f"Saved {len(records)} observations. {data['usable'].sum()} have usable pose input.")
    for split in np.unique(data['split']):
        select = data['split'] == split
        print(f"{split}: {select.sum()} collected, {(select & data['usable']).sum()} usable")


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--sources', nargs='+', type=Path, default=SOURCES)
    parser.add_argument('--add-train', nargs='+', type=Path, default=(),
                        help='Additional capture folders. Only their preassigned train rows are included.')
    args = parser.parse_args()
    prepare(args.sources, args.output, args.add_train)

"""Build pose/depth training features from time-matched native Gazebo OAK-D packets."""

import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np


HERE = Path(__file__).resolve().parent
WORKSPACE = HERE.parents[1]
EXPERIMENTS = WORKSPACE / 'robotcv3-localization-experiments'
sys.path[:0] = [str(EXPERIMENTS), str(WORKSPACE / 'robotcv4-release-worktree')]

from infer_training_frames import model_session, predict
from localization_v4.predict_rgbd import CHANNELS, COCO, pose_features

MODEL = WORKSPACE.parent / 'treerobot-CV/downloads/phase2/models/yolo26x-pose.onnx'
MODEL_SHA256 = '29d044a63d4d6dd4742e67b4467168fad3a5ad66a36dad3ab14b6d512ea88a1d'
CONFIDENCE = .25
DEPTH_LIMITS_M = (.05, 15.)
POSITION_REFERENCE = 'full_mesh_base_link_xy_bounds_center'
DEPTH_SOURCE = 'gazebo_native_oakd_32fc1_m'
EXPECTED_SPLITS = {'train', 'validation', 'test'}


def read_manifest(path, *, has_truth=True):
    with path.open(encoding='utf-8-sig') as source:
        rows = [json.loads(line) for line in source if line.strip()]
    if not rows:
        raise ValueError('Capture manifest is empty')
    episode_ids = set()
    group_splits = {}
    neighborhood_splits = {}
    for row in rows:
        episode = row['episode_id']
        group = row['split_group']
        neighborhood = row.get('split_neighborhood', group)
        split = row['split']
        if episode in episode_ids:
            raise ValueError(f'Duplicate episode {episode}')
        if row['mode'] != 'clear':
            raise ValueError(f'The clear-only dataset cannot include episode {episode} from {row["mode"]}')
        if (split not in EXPECTED_SPLITS or group_splits.setdefault(group, split) != split
                or neighborhood_splits.setdefault(neighborhood, split) != split):
            raise ValueError(f'Unexpected split or a scene group crossing partitions at {episode}')
        if has_truth:
            truth = np.asarray(row['ground_truth_xy'], dtype=float)
            if truth.shape != (2,) or not np.isfinite(truth).all():
                raise ValueError(f'Expected a finite ground-truth XY in {episode}')
        episode_ids.add(episode)
    if set(group_splits.values()) != EXPECTED_SPLITS:
        raise ValueError('Capture must include train, validation and test groups')
    return rows


def follow_manifest(path, plan):
    completed = 0
    deadline = time.monotonic() + 240.
    while completed < len(plan):
        try:
            with path.open(encoding='utf-8-sig') as source:
                rows = [json.loads(line) for line in source if line.strip()]
        except (FileNotFoundError, json.JSONDecodeError):
            rows = []
        for index in range(completed, len(rows)):
            row = rows[index]
            expected = plan[index]
            keys = 'episode_id', 'split', 'split_group', 'split_neighborhood', 'mode'
            if any(row.get(key) != expected.get(key) for key in keys):
                raise ValueError(f'Captured row differs from the scene schedule at frame {index + 1}')
            yield row
            completed += 1
            deadline = time.monotonic() + 240.
        if completed == len(plan):
            break
        if time.monotonic() >= deadline:
            raise TimeoutError(f'Capture manifest stalled at {completed}/{len(plan)}: {path}')
        time.sleep(2.)


def read_packet(row, capture):
    rgb_path = capture / row['image_path']
    depth_path = capture / row['depth_packet']
    bgr = cv2.imread(str(rgb_path))
    with np.load(depth_path, allow_pickle=False) as packet:
        depth, k, offset, rotation, stamp = (packet[key] for key in
            ('depth_m', 'k', 'camera_offset_m', 'camera_rotation', 'timestamp_ns'))
    if bgr is None or bgr.shape != (240, 320, 3) or depth.shape != bgr.shape[:2] or depth.dtype != np.float32:
        raise ValueError(f'Expected matched native 320x240 RGB and float32 metre depth: {rgb_path}')
    if int(stamp.item()) != row['timestamp_ns']:
        raise ValueError(f'Native RGB/depth packet has the wrong stamp: {depth_path}')
    if k.size != 9 or not np.isfinite(k).all() or min(k.ravel()[[0, 4]]) <= 0:
        raise ValueError(f'Invalid native camera intrinsics: {depth_path}')
    if (offset.shape != (3,) or not np.isfinite(offset).all() or rotation.shape != (3, 3)
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6, rtol=0)
            or not np.isclose(np.linalg.det(rotation), 1., rtol=0., atol=1e-6)):
        raise ValueError(f'Invalid forward-left-up camera-to-base transform: {depth_path}')
    return bgr, depth, k, offset, rotation


def native_detections(session, bgr):
    # Preserve the historical 640x640 letterbox and restore coordinates before reading native depth.
    inference_rgb = cv2.resize(bgr, (640, 480), interpolation=cv2.INTER_LINEAR)
    result = []
    for box, score, pose in predict(session, inference_rgb, CONFIDENCE):
        pose[:, :2] /= 2.
        result.append((box / 2., score, pose))
    return result


def extract(detections, depth, k, rotation, offset):
    if len(detections) == 1:
        pose = detections[0][2]
        height, width = depth.shape
        # pose_features raises for an all-missing 2D pose. Keep that frame in the audit/denominator.
        image_valid = (np.isfinite(pose).all(axis=1) & (pose[:, 2] > 0.) & (pose[:, 2] <= 1.)
                       & (pose[:, :2] >= 0.).all(axis=1) & (pose[:, :2] < (width, height)).all(axis=1))
        if image_valid.any():
            nodes, observed = pose_features(pose, depth, k, rotation, offset, DEPTH_LIMITS_M)
            return nodes, observed, 'matched'
        status = 'no_usable_pose_pixels'
    else:
        status = 'no_person_box' if not detections else 'ambiguous_person_boxes'
    return np.zeros((len(COCO), len(CHANNELS)), np.float32), np.zeros(len(COCO), bool), status


def summarize(arrays, indices):
    usable = indices & arrays['usable']
    counts = arrays['valid_depth_count'][usable]
    uv_present = arrays['uv_valid'][usable].sum()
    return {
        'frames': int(indices.sum()), 'usable': int(usable.sum()),
        'status_counts': dict(Counter(arrays['status'][indices].tolist())),
        'detected_joint_pixels': int(uv_present), 'valid_depth_joints': int(counts.sum()),
        'invalid_depth_at_detected_joint_pixels': int(uv_present - counts.sum()),
        'valid_depth_count_histogram': np.bincount(counts, minlength=len(COCO) + 1).tolist(),
        'no_valid_depth_frames_with_usable_2d': int((counts == 0).sum()),
        'all_17_depths_valid_frames': int((counts == len(COCO)).sum()),
        'scene_groups': int(np.unique(arrays['split_group'][indices]).size),
    }


def run(manifest, dml_device, follow_plan):
    plan_path = manifest.with_name('plan.jsonl')
    if follow_plan:
        plan = read_manifest(plan_path, has_truth=False)
        frame_count = len(plan)
        records = follow_manifest(manifest, plan)
    else:
        records = read_manifest(manifest)
        frame_count = len(records)
        if plan_path.is_file():
            plan = read_manifest(plan_path, has_truth=False)
            if [r['episode_id'] for r in plan] != [r['episode_id'] for r in records]:
                raise ValueError('Capture manifest is incomplete or its order differs from the schedule')
    capture = manifest.parent
    cv2.setNumThreads(1)
    with MODEL.open('rb') as source:
        digest = hashlib.file_digest(source, 'sha256').hexdigest()
    if digest != MODEL_SHA256:
        raise ValueError(f'YOLO26x-Pose checkpoint differs from the original experiment: {digest}')
    session = model_session(MODEL, dml_device)
    print(f'YOLO26x-Pose {session.get_providers()} | {frame_count:,} native RGB-D frames', flush=True)

    shape = (frame_count, len(COCO), len(CHANNELS))
    features, uv_valid = np.zeros(shape, np.float32), np.zeros(shape[:2], bool)
    status, people_count, rows = [], [], []
    audit_file = HERE / 'pose_observations.jsonl'
    audit_pending = audit_file.with_suffix('.pending.jsonl')
    with audit_pending.open('w', encoding='utf-8', buffering=1) as output:
        for i, row in enumerate(records):
            bgr, depth, k, offset, rotation = read_packet(row, capture)
            detections = native_detections(session, bgr)
            features[i], uv_valid[i], result = extract(detections, depth, k, rotation, offset)
            status.append(result)
            people_count.append(len(detections))
            audit = {key: row[key] for key in ('episode_id', 'split', 'split_group', 'mode', 'timestamp_ns',
                                              'image_path', 'depth_packet')}
            audit.update(status=result, selected_index=0 if len(detections) == 1 else None,
                         detections=[dict(box_xyxy=box.tolist(), score=score, keypoints_uvc=pose.tolist())
                                     for box, score, pose in detections],
                         valid_depth_count=int(features[i, :, 6].sum()))
            output.write(json.dumps(audit, allow_nan=False) + '\n')
            rows.append(row)
            if (i + 1) % 100 == 0 or i + 1 == frame_count:
                print(f'{i + 1:,}/{frame_count:,} native RGB-D frames inferred', flush=True)

    assert len(rows) == frame_count and np.isfinite([row['ground_truth_xy'] for row in rows]).all()

    arrays = {key: np.asarray([row[key] for row in rows], dtype=dtype)
              for key, dtype in (('episode_id', str), ('split_group', str), ('split', str),
                                 ('mode', str), ('ground_truth_xy', np.float64), ('timestamp_ns', np.int64))}
    for key, dtype in (('split_neighborhood', str), ('camera_forward_m', np.float64),
                       ('bearing_deg', np.float64), ('body_yaw_deg', np.float64)):
        if all(key in row for row in rows):
            arrays[key] = np.asarray([row[key] for row in rows], dtype=dtype)
    arrays.update(
        features=features.reshape(len(rows), -1), uv_valid=uv_valid, usable=uv_valid.any(axis=1),
        matched=np.asarray(people_count) == 1, people_count=np.asarray(people_count), status=np.asarray(status),
        valid_depth_count=features[:, :, 6].sum(axis=1).astype(np.int32),
        image_path=np.asarray([(capture / row['image_path']).relative_to(HERE).as_posix() for row in rows]),
        depth_packet=np.asarray([(capture / row['depth_packet']).relative_to(HERE).as_posix() for row in rows]),
        position_reference=np.asarray(POSITION_REFERENCE), depth_source=np.asarray(DEPTH_SOURCE),
        pose_model_sha256=np.asarray(digest), coco_order=np.asarray(COCO), channels=np.asarray(CHANNELS),
    )
    arrays['has_valid_depth'] = arrays['valid_depth_count'] > 0
    assert np.isfinite(arrays['features']).all()
    assert not np.any((features[:, :, 6] == 1.) & ~uv_valid)
    assert not np.any(features[:, :, 3:6][features[:, :, 6] == 0.])

    report = {
        'capture_manifest': str(manifest), 'pose_model': MODEL.name, 'pose_model_sha256': digest,
        'providers': session.get_providers(),
        'pose_preprocessing': '320x240 native RGB resized linearly to 640x480 before the original YOLO letterbox',
        'pose_association': 'Exactly one person detection; zero and multiple detections are recorded and excluded.',
        'depth_source': DEPTH_SOURCE, 'depth_limits_m': DEPTH_LIMITS_M, 'position_reference': POSITION_REFERENCE,
        'all': summarize(arrays, np.ones(len(rows), bool)),
        'by_split': {split: summarize(arrays, arrays['split'] == split) for split in sorted(EXPECTED_SPLITS)},
        'by_mode': {mode: summarize(arrays, arrays['mode'] == mode) for mode in np.unique(arrays['mode'])},
    }
    dataset = HERE / 'training_data.npz'
    pending = dataset.with_suffix('.pending.npz')
    np.savez_compressed(pending, **arrays)
    (HERE / 'validity_stats.json').write_text(json.dumps(report, indent=2, allow_nan=False), encoding='utf-8')
    audit_pending.replace(audit_file)
    pending.replace(dataset)
    print(json.dumps(report['all']), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', type=Path, default=HERE / 'capture/frames.jsonl')
    parser.add_argument('--follow-plan', action='store_true', help='Process delivered frames until plan.jsonl is complete')
    acceleration = parser.add_mutually_exclusive_group()
    acceleration.add_argument('--dml-device', type=int, default=0)
    acceleration.add_argument('--cpu', action='store_true')
    arguments = parser.parse_args()
    run(arguments.manifest.resolve(), None if arguments.cpu else arguments.dml_device, arguments.follow_plan)

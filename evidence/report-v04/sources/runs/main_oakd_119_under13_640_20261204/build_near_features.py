"""Build the original 119-D CV4 input from new optical-forward <1.3 m OAK-D poses."""

import argparse
from collections import Counter
import json
from pathlib import Path
import sys

import cv2
import numpy as np


HERE = Path(__file__).resolve().parent
BALANCED = HERE.parent / 'main_oakd_119_balanced360_640_20261203'
sys.path.insert(0, str(BALANCED))
from build_balanced360_new_640 import HIGH_PATHS, check_final_manifest, dense, high_calibration, infer_high

sys.path.insert(0, str(dense.HERE))
from fit_dense_oakd import spatial_neighborhoods


EXPECTED = 2160
STATE = HERE / 'inference_batches'
OUTPUT = HERE / 'near_features_640.npz'


def verify_plan(path):
    plan = dense.json_rows(path)
    ids = {row['episode_id'] for row in plan}
    if len(plan) != EXPECTED or len(ids) != EXPECTED or any((row['split'], row['mode']) != ('train', 'clear') for row in plan):
        raise ValueError('Expected 2,160 distinct clear training episodes in the capture plan')
    yaw = [row['body_yaw_deg'] for row in plan]
    if Counter(yaw) != dict.fromkeys(range(360), 6):
        raise ValueError('Expected six new independent placements for each integer yaw degree')
    xy = np.asarray([row['requested_center_xy'] for row in plan], dtype=float)
    if xy.shape != (EXPECTED, 2) or not np.isfinite(xy).all() or len(set(zip(map(tuple, xy), yaw))) != EXPECTED:
        raise ValueError('Expected one unique XY–heading combination per planned capture')
    forward = np.asarray([row['camera_forward_m'] for row in plan])
    bearing = np.asarray([row['bearing_deg'] for row in plan])
    if not np.isfinite(bearing).all() or not ((.65 <= forward) & (forward < 1.3)).all():
        raise ValueError('Expected optical forward distance in [.65, 1.3) metres')
    requested_neighborhoods = np.asarray([row['split_neighborhood'] for row in plan])
    np.testing.assert_array_equal(spatial_neighborhoods(forward, bearing), requested_neighborhoods)
    with np.load(dense.PREVIOUS / 'training_data.npz', allow_pickle=False) as prior:
        is_train = prior['split'] == 'train'
        old_train = set(prior['split_neighborhood'][is_train])
        old_holdout = set(prior['split_neighborhood'][~is_train])
        if not set(requested_neighborhoods) <= old_train or set(requested_neighborhoods) & old_holdout or ids & set(prior['episode_id']):
            raise ValueError('The new plan crosses the frozen holdout split or reuses an old episode ID')
    with np.load(BALANCED / 'balanced360_features_640.npz', allow_pickle=False) as balanced:
        heldout = balanced['split'] != 'train'
        if ids & (set(balanced['episode_id']) | set(balanced['source_episode_id'])):
            raise ValueError('New episode IDs must be disjoint from the entire balanced archive')
        if set(map(tuple, xy)) & set(map(tuple, balanced['requested_center_xy'][heldout])):
            raise ValueError('A new XY position coincides with a frozen balanced holdout position')
    return plan, ids


def journal_config(capture, device, calibration):
    config_path = capture / 'capture_config.json'
    current = json.loads(config_path.read_text(encoding='utf-8-sig'))
    if not current.get('exact_rgbd_stamp', current.get('exact_dual_stamp', False)):
        raise ValueError('Expected native RGB and depth acquired at the exact same stamp')
    model_hash = dense.digest(dense.MODEL)
    if model_hash != dense.MODEL_SHA256:
        raise ValueError('Historical YOLO26x-Pose checkpoint hash differs')
    width, height, k, offset, rotation = calibration
    config = dict(pose_model_sha256=model_hash, dml_device=device, native_camera_width=width, native_camera_height=height,
                  depth_limits_m=list(dense.DEPTH_LIMITS_M), camera_intrinsics=k.ravel().tolist(),
                  camera_offset_m=offset.tolist(), camera_rotation=rotation.tolist(),
                  capture_plan_sha256=dense.digest(capture / 'plan.jsonl'),
                  capture_calibration_sha256=dense.digest(config_path),
                  feature_extractor_sha256=dense.digest(dense.WORKSPACE / 'robotcv4-release-worktree/localization_v4/predict_rgbd.py'))
    path = STATE / 'config.json'
    if path.exists():
        if config != json.loads(path.read_text(encoding='utf-8')):
            raise ValueError('Inference journal belongs to a different source, detector or calibration')
    else:
        dense.save_json(path, config)
    return config


def capped_plan(capture, plan, cap, prefix_count):
    manifest = capture / 'frames_capped.jsonl'
    rows = dense.json_rows(manifest)
    if not 0 < prefix_count <= cap < EXPECTED or len(rows) != cap:
        raise ValueError('The sealed reduced capture does not have the requested size')
    selected = plan[:prefix_count]
    if prefix_count < cap:
        retained_yaw = {row['body_yaw_deg'] for row in selected}
        missing = sorted(set(range(360)) - retained_yaw)
        # Keep the earliest plan row at each angle that the accepted capture prefix missed.
        first_planned = {}
        for row in plan[prefix_count:]:
            first_planned.setdefault(row['body_yaw_deg'], row)
        selected = [*selected, *(first_planned[yaw] for yaw in missing)]
    if len(selected) != cap or [row['episode_id'] for row in selected] != [row['episode_id'] for row in rows]:
        raise ValueError('The reduced capture differs from the authorized prefix and missing-angle completion')
    path = capture / 'plan_capped.jsonl'
    pending = path.with_suffix('.pending.jsonl')
    with pending.open('w', encoding='utf-8') as output:
        for row in selected:
            output.write(json.dumps(row, allow_nan=False) + '\n')
    pending.replace(path)
    return selected, path, manifest


def consume_capped(detector, capture, plan, calibration):
    """Reuse exact journal entries on the accepted sealed captures."""
    schedule = {row['episode_id']: row for row in plan}
    remaining, observations, batches = set(schedule), {}, 0
    for path in sorted((capture / 'batches').glob('batch_*.jsonl')):
        if not remaining:
            break
        count, resumed = dense.consume_batch(detector, path, capture, remaining, schedule, observations, calibration)
        batches += 1
        print(f'{len(observations):,}/{len(plan):,} capped frames | {path.name} | '
              f'{count - resumed:,} inferred and {resumed:,} resumed', flush=True)
    if remaining:
        raise ValueError(f'{len(remaining):,} accepted capped manifest rows do not have sealed raw batches')
    return observations, batches


def write_outputs(capture, plan, observations, config, providers, batches, deviations, selected_plan, manifest):
    arrays, pairs = dense.training_dataset(capture, plan, observations)
    arrays.update(requested_center_xy=np.asarray([row['requested_center_xy'] for row in plan]))
    measured_ground_range = np.linalg.norm(arrays['ground_truth_xy'], axis=1)
    if not (measured_ground_range < 1.3).all():
        raise ValueError('Measured ground range exceeds the authorized <1.3 m supplement')
    arrays['ground_truth_distance_m'] = measured_ground_range
    scene_fields = tuple(key for key in ('sample_stratum', 'variant', 'wall_gap_m', 'wall_front_world_x_m',
                                         'wall_width_m', 'wall_height_m', 'measured_wall_world_xyz') if key in pairs[0][0])
    for key in scene_fields:
        arrays[key] = np.asarray([row[key] for row, _ in pairs])
    if 'measured_wall_world_xyz' in arrays:
        front = arrays['measured_wall_world_xyz'][:, 0] - .06  # 0.12 m wall thickness.
        arrays['measured_wall_front_world_x_m'] = front
        np.testing.assert_allclose(front, arrays['wall_front_world_x_m'], atol=.004, rtol=0)
    for key in ('native_camera_width', 'native_camera_height', 'camera_intrinsics', 'camera_offset_m',
                'camera_rotation', 'depth_limits_m'):
        arrays[key] = np.asarray(config[key])
    for key in HIGH_PATHS:
        arrays[key] = np.asarray([(capture / row[key]).relative_to(HERE).as_posix() for row, _ in pairs])

    pose_path = HERE / 'near_pose_observations.jsonl'
    pending_pose = pose_path.with_suffix('.pending.jsonl')
    with pending_pose.open('w', encoding='utf-8') as stream:
        for i, (row, observation) in enumerate(pairs):
            fields = (*dense.PLAN_KEYS, 'camera_forward_m', 'bearing_deg', 'body_yaw_deg', 'timestamp_ns',
                      *HIGH_PATHS, *scene_fields)
            record = {key: row[key] for key in fields}
            record.update(status=observation['status'], detections=observation['detections'],
                          valid_depth_count=int(arrays['valid_depth_count'][i]))
            stream.write(json.dumps(record, separators=(',', ':'), allow_nan=False) + '\n')
    pending_features = OUTPUT.with_suffix('.pending.npz')
    np.savez_compressed(pending_features, **arrays)
    forward = arrays['camera_forward_m']
    camera_bands = ((.65, .8), (.8, .95), (.95, 1.1), (1.1, 1.3))
    yaw = arrays['body_yaw_deg'].astype(int)
    audit = dict(config, providers=providers, batches=batches, capture_manifest=str(manifest),
                 selected_plan=str(selected_plan), selected_plan_sha256=dense.digest(selected_plan),
                 selected_raw_frames=len(plan), original_planned_frames=EXPECTED, selected_capped=len(plan) < EXPECTED,
                 manifest_sha256=dense.digest(manifest), dataset_sha256=dense.digest(pending_features),
                 maximum_measured_to_requested_xy_m=max(deviations),
                 distinct_body_yaw=int(np.unique(yaw).size), distinct_usable_body_yaw=int(np.unique(yaw[arrays['usable']]).size),
                 raw_counts_by_degree=np.bincount(yaw, minlength=360).tolist(),
                 usable_counts_by_degree=np.bincount(yaw[arrays['usable']], minlength=360).tolist(),
                 measured_ground_range_min_max_m=[float(measured_ground_range.min()), float(measured_ground_range.max())],
                 optical_forward_min_max_m=[float(forward.min()), float(forward.max())],
                 scene_variants=dict(Counter(arrays['variant'].tolist())) if 'variant' in arrays else {},
                 all=dense.summarize(arrays, np.ones(len(plan), dtype=bool)),
                 by_camera_forward_m={f'{lo:g}–{hi:g}': dense.summarize(arrays, (forward >= lo) & (forward < hi))
                                      for lo, hi in camera_bands},
                 by_neighborhood={label: dense.summarize(arrays, arrays['split_neighborhood'] == label)
                                  for label in sorted(set(arrays['split_neighborhood']))},
                 unavailable_episode_ids=arrays['episode_id'][~arrays['usable']].tolist())
    dense.save_json(HERE / 'near_feature_audit.json', audit)
    pending_pose.replace(pose_path)
    pending_features.replace(OUTPUT)
    print(json.dumps(audit['all']), flush=True)


def run(capture, device, plan_only, cap, prefix_count):
    plan, ids = verify_plan(capture / 'plan.jsonl')
    print(f'{len(plan):,} verified new training episodes in the <1.3 m collection', flush=True)
    manifest, selected_plan = capture / 'frames.jsonl', capture / 'plan.jsonl'
    if cap is not None:
        plan, selected_plan, manifest = capped_plan(capture, plan, cap, cap if prefix_count is None else prefix_count)
        print(f'Accepted reduced plan: {len(plan):,} sealed captures', flush=True)
    if plan_only:
        return
    calibration = high_calibration(capture)
    cv2.setNumThreads(1)
    STATE.mkdir(exist_ok=True)
    config = journal_config(capture, device, calibration)
    dense.STATE, dense.RAW_KEYS, dense.infer_frame = STATE, HIGH_PATHS, infer_high
    detector = dense.model_session(dense.MODEL, device)
    providers = detector.get_providers()
    print(f'Native 640×480 RGB-D | YOLO26x-Pose {providers}', flush=True)
    if cap is None:
        observations, batches = dense.follow_batches(detector, capture, plan, ids, 1800., calibration)
    else:
        observations, batches = consume_capped(detector, capture, plan, calibration)
    deviations = check_final_manifest(manifest, plan, observations)
    write_outputs(capture, plan, observations, config, providers, batches, deviations, selected_plan, manifest)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture', type=Path, default=HERE / 'capture')
    parser.add_argument('--dml-device', type=int)
    parser.add_argument('--plan-only', action='store_true')
    parser.add_argument('--capped-frames', type=int, help='Select this many frames from the sealed capped manifest.')
    parser.add_argument('--capped-prefix-frames', type=int, help='Number before completing only missing yaw angles.')
    args = parser.parse_args()
    run(args.capture.resolve(), args.dml_device, args.plan_only, args.capped_frames, args.capped_prefix_frames)

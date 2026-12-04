"""Extract the original CV4 inputs from the newly captured degree-balanced poses."""

import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
import sys

import cv2
import numpy as np


HERE = Path(__file__).resolve().parent
COARSE = HERE.parent / 'main_oakd_119_uniform_exact640_20261203'
sys.path.insert(0, str(COARSE))
from build_uniform_exact_640 import check_final_manifest, dense


AUTHORITY = HERE / 'balanced360_targets.jsonl'
NEW_TARGETS = HERE / 'balanced360_new_targets.jsonl'
OUTPUT = HERE / 'balanced360_new_features_640.npz'
STATE = HERE / 'inference_batches'
HIGH_PATHS = ('image_path', 'depth_packet')
FULL_COUNTS = {'train': 17664, 'validation': 2496, 'test': 2880}
SITE_COUNT = 960
NEW_COUNT = 22784
ALIASES = ('reuse_coarse_episode_id', 'source_coarse_episode_id', 'reuse_exact_episode_id', 'source_episode_id')


def alias_column(rows):
    matches = [key for key in ALIASES if sum(row.get(key) is not None for row in rows) == 256]
    if not matches:
        matches = [key for key in rows[0] if key.endswith('episode_id') and key != 'episode_id'
                   and sum(row.get(key) is not None for row in rows) == 256]
    if len(matches) != 1:
        raise ValueError(f'Expected an explicit column of 256 exact coarse source IDs, got {matches}')
    return matches[0]


def schedule(path):
    full = dense.json_rows(AUTHORITY)
    selected = dense.json_rows(NEW_TARGETS)
    fresh = {row['episode_id']: row for row in selected}
    plan = dense.json_rows(path)
    ids = [row['episode_id'] for row in plan]
    full_ids = {row['episode_id'] for row in full}
    if len(full) != 23040 or len(full_ids) != 23040 or Counter(row['split'] for row in full) != FULL_COUNTS:
        raise ValueError('Expected 23,040 distinct full targets in the three preserved splits')
    if len(ids) != NEW_COUNT or len(set(ids)) != NEW_COUNT or len(selected) != NEW_COUNT or set(ids) != set(fresh):
        raise ValueError(f'Expected exactly {NEW_COUNT:,} distinct genuinely new targets in the capture plan')

    coarse_path = COARSE / 'uniform_exact_640_features.npz'
    coarse_stats = json.loads((COARSE / 'uniform_exact_640_feature_audit.json').read_text(encoding='utf-8'))
    if dense.digest(coarse_path) != coarse_stats['dataset_sha256']:
        raise ValueError('The earlier raw exact-grid feature archive changed')
    with np.load(coarse_path, allow_pickle=False) as source:
        coarse = {key: source[key] for key in ('episode_id', 'split', 'split_neighborhood', 'requested_center_xy',
                                              'body_yaw_deg', 'usable')}
        assert (source['native_camera_width'].item(), source['native_camera_height'].item()) == (640, 480)
    coarse_index = {key: i for i, key in enumerate(coarse['episode_id'])}
    original = {row['split_neighborhood']: row['split'] for row in
                dense.json_rows(dense.PREVIOUS / 'capture/plan.jsonl')}
    sites, assigned_headings, reused = defaultdict(list), Counter(), []
    source_key = alias_column(full)
    for row in full:
        if row['mode'] != 'clear' or original[row['split_neighborhood']] != row['split']:
            raise ValueError(f'Condition or spatial split changed at {row["episode_id"]}')
        sites[row['split_group']].append(row)
        assigned_headings[row['body_yaw_deg']] += 1
        alias = row.get(source_key)
        if alias is None:
            observed = fresh[row['episode_id']]
            if any(observed[key] != value for key, value in row.items() if key != source_key):
                raise ValueError(f'New target differs from its fixed authority row: {row["episode_id"]}')
        else:
            i = coarse_index[alias]
            if (row['episode_id'] in fresh or not np.array_equal(coarse['requested_center_xy'][i], row['requested_center_xy'])
                    or any(row[key] != coarse[key][i] for key in ('body_yaw_deg', 'split_neighborhood', 'split'))):
                raise ValueError(f'Existing source is not the same exact site, yaw and split: {alias}')
            reused.append(alias)
    if assigned_headings != {angle: 64 for angle in range(360)} or len(set(reused)) != 256 or len(reused) != 256:
        raise ValueError('Expected 64 rows per degree and exactly 256 distinct coarse source aliases')
    positions = set()
    for name, rows in sites.items():
        coords = {tuple(row['requested_center_xy']) for row in rows}
        if (len(rows) != 24 or len({row['body_yaw_deg'] for row in rows}) != 24 or len(coords) != 1
                or len({row['split'] for row in rows}) != 1):
            raise ValueError(f'Expected 24 different headings at one single-split Cartesian site: {name}')
        xy, = coords
        if len(xy) != 2 or any(value * 8 != round(value * 8) for value in xy):
            raise ValueError(f'Expected exact 0.125 m Cartesian coordinates for {name}')
        positions.add(xy)
    if len(sites) != SITE_COUNT or len(positions) != SITE_COUNT:
        raise ValueError('Expected 960 distinct exact Cartesian locations')
    numeric = ('camera_forward_m', 'bearing_deg')
    for row in plan:
        target = fresh[row['episode_id']]
        if (any(row[key] != value for key, value in target.items() if key not in (*numeric, source_key))
                or not np.allclose([row[key] for key in numeric], [target[key] for key in numeric], atol=1e-10, rtol=0)):
            raise ValueError(f'Canonical fresh capture plan differs from the approved target: {row["episode_id"]}')
    audit = dict(total_grid_sites=SITE_COUNT, total_planned_frames=len(full), alias_column=source_key,
                 coarse_alias_frames=len(reused), coarse_alias_usable_frames=int(sum(coarse['usable'][coarse_index[k]] for k in reused)),
                 total_frames_per_degree=64, coarse_archive_sha256=coarse_stats['dataset_sha256'])
    return plan, set(ids), audit


def high_calibration(capture):
    old = json.loads((dense.PREVIOUS / 'capture/capture_config.json').read_text(encoding='utf-8'))
    current = json.loads((capture / 'capture_config.json').read_text(encoding='utf-8-sig'))
    high = dense.checked_camera(current, old)
    if high[:2] != (640, 480) or current['mesh_source_sha256'] != old['mesh_source_sha256']:
        raise ValueError('Expected native 640×480 OAK-D with the original actor and optical geometry')
    return high


def infer_high(session, row, capture, identity, calibration):
    _, _, k, offset, rotation = calibration
    rgb, depth = dense.read_native_packet(row, capture, calibration, 'image_path', 'depth_packet')
    detections = dense.native_detections(session, rgb)
    nodes, observed, status = dense.extract(detections, depth, k, rotation, offset)
    return dict(identity=identity, features=nodes.ravel().tolist(), uv_valid=observed.tolist(), status=status,
                detections=[dict(box_xyxy=box.tolist(), score=score, keypoints_uvc=pose.tolist())
                            for box, score, pose in detections])


def state_config(capture, device, calibration):
    checkpoint = dense.digest(dense.MODEL)
    if checkpoint != dense.MODEL_SHA256:
        raise ValueError('Original YOLO26x-Pose weights changed')
    width, height, k, offset, rotation = calibration
    config = dict(schema_version=1, pose_model_sha256=checkpoint, dml_device=device,
                  capture_plan_sha256=dense.digest(capture / 'plan.jsonl'), native_rgbd_resolution=[width, height],
                  capture_calibration_sha256=dense.digest(capture / 'capture_config.json'),
                  target_authority_sha256=dense.digest(AUTHORITY), fresh_authority_sha256=dense.digest(NEW_TARGETS),
                  depth_limits_m=list(dense.DEPTH_LIMITS_M), camera_intrinsics=k.ravel().tolist(),
                  camera_offset_m=offset.tolist(), camera_rotation=rotation.tolist(),
                  feature_extractor_sha256=dense.digest(dense.WORKSPACE / 'robotcv4-release-worktree/localization_v4/predict_rgbd.py'))
    state = STATE / 'config.json'
    if state.exists():
        if json.loads(state.read_text(encoding='utf-8')) != config:
            raise ValueError('Saved inference journals belong to a different plan, camera, model or environment')
    else:
        dense.save_json(state, config)
    return config


def write_outputs(capture, plan, observations, config, providers, batches, deviations, audit):
    arrays, pairs = dense.training_dataset(capture, plan, observations)
    arrays.update(requested_center_xy=np.asarray([row['requested_center_xy'] for row in plan]),
                  grid_slot_id=arrays['episode_id'].copy(), native_camera_width=np.asarray(640),
                  native_camera_height=np.asarray(480), depth_limits_m=np.asarray(config['depth_limits_m']),
                  camera_intrinsics=np.asarray(config['camera_intrinsics']), camera_offset_m=np.asarray(config['camera_offset_m']),
                  camera_rotation=np.asarray(config['camera_rotation']))
    for key in HIGH_PATHS:
        arrays[key] = np.asarray([(capture / row[key]).relative_to(HERE).as_posix() for row, _ in pairs])
    pose_path = HERE / 'balanced360_new_pose_observations.jsonl'
    pose_pending = pose_path.with_suffix('.pending.jsonl')
    with pose_pending.open('w', encoding='utf-8') as stream:
        for i, (row, item) in enumerate(pairs):
            entry = {key: row[key] for key in (*dense.PLAN_KEYS, 'body_yaw_deg', 'timestamp_ns', *HIGH_PATHS)}
            entry.update(status=item['status'], detections=item['detections'],
                         valid_depth_count=int(arrays['valid_depth_count'][i]))
            stream.write(json.dumps(entry, separators=(',', ':'), allow_nan=False) + '\n')
    pending = OUTPUT.with_suffix('.pending.npz')
    np.savez_compressed(pending, **arrays)
    unavailable = [dict(episode_id=row['episode_id'], split=row['split'], split_group=row['split_group'],
                        body_yaw_deg=row['body_yaw_deg'], requested_center_xy=row['requested_center_xy'],
                        status=item['status']) for row, item in pairs if item['status'] != 'matched']
    report = dict(config, **audit, providers=providers, batches=batches,
                  native_capture_manifest=str(capture / 'frames.jsonl'),
                  manifest_sha256=dense.digest(capture / 'frames.jsonl'), dataset_sha256=dense.digest(pending),
                  maximum_measured_grid_deviation_m=max(deviations), grid_step_m=.125,
                  all=dense.summarize(arrays, np.ones(len(plan), bool)),
                  by_split={split: dense.summarize(arrays, arrays['split'] == split) for split in FULL_COUNTS},
                  new_by_degree={str(yaw): dict(raw=int((arrays['body_yaw_deg'] == yaw).sum()),
                                              usable=int(((arrays['body_yaw_deg'] == yaw) & arrays['usable']).sum()))
                                 for yaw in range(360)}, unavailable_poses=unavailable)
    dense.save_json(HERE / 'balanced360_new_feature_audit.json', report)
    pose_pending.replace(pose_path)
    pending.replace(OUTPUT)
    print(json.dumps(report['all']), flush=True)


def run(capture, device, plan_only):
    plan, ids, audit = schedule(capture / 'plan.jsonl')
    print(f'{len(plan):,} new raw frames | {audit["coarse_alias_frames"]} exact aliases held outside inference', flush=True)
    if plan_only:
        return
    calibration = high_calibration(capture)
    cv2.setNumThreads(1)
    STATE.mkdir(exist_ok=True)
    config = state_config(capture, device, calibration)
    # Reuse the tested streaming/journal code with just the single high sensor's raw paths.
    dense.STATE, dense.RAW_KEYS, dense.infer_frame = STATE, HIGH_PATHS, infer_high
    session = dense.model_session(dense.MODEL, device)
    providers = session.get_providers()
    print(f'Native high-only 640×480 | original YOLO26x-Pose {providers}', flush=True)
    observations, batches = dense.follow_batches(session, capture, plan, ids, 1800., calibration)
    deviations = check_final_manifest(capture / 'frames.jsonl', plan, observations)
    write_outputs(capture, plan, observations, config, providers, batches, deviations, audit)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture', type=Path, default=HERE / 'capture')
    parser.add_argument('--plan-only', action='store_true')
    parser.add_argument('--dml-device', type=int, help='Use the chosen local DirectML device; default CPU')
    args = parser.parse_args()
    run(args.capture.resolve(), args.dml_device, args.plan_only)

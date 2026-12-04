"""Resume YOLO feature extraction as complete native OAK-D capture batches arrive."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import time

import cv2
import numpy as np


HERE = Path(__file__).resolve().parent
PREVIOUS = HERE.parent / 'main_oakd_102_seed44_20261203'
sys.path.insert(0, str(PREVIOUS))
from build_dataset import (CHANNELS, COCO, CONFIDENCE, DEPTH_LIMITS_M, DEPTH_SOURCE, EXPERIMENTS, MODEL,
                           MODEL_SHA256, POSITION_REFERENCE, WORKSPACE, extract, model_session,
                           predict, summarize)


PLAN_ROWS = 20160
PLAN_KEYS = ('episode_id', 'split', 'split_group', 'split_neighborhood', 'mode')
RAW_KEYS = ('image_path', 'depth_packet', 'stock_image_path', 'stock_depth_packet')
OUTPUT = HERE / 'training_data.npz'
STATE = HERE / 'inference_batches'


def json_rows(path):
    with path.open(encoding='utf-8-sig') as source:
        return [json.loads(line) for line in source if line.strip()]


def digest(path):
    with path.open('rb') as source:
        return hashlib.file_digest(source, 'sha256').hexdigest()


def load_plan(path):
    plan = json_rows(path)
    ids = [row['episode_id'] for row in plan]
    if len(plan) != PLAN_ROWS or len(set(ids)) != PLAN_ROWS:
        raise ValueError(f'Expected {PLAN_ROWS:,} unique scheduled frames in {path}')
    if any(row['mode'] != 'clear' or row['split'] != 'train' for row in plan):
        raise ValueError('This dense expansion must contain clear training scenes only')
    with np.load(PREVIOUS / 'training_data.npz', allow_pickle=False) as previous:
        old_train = previous['split'] == 'train'
        train_neighborhoods = set(previous['split_neighborhood'][old_train])
        holdout_neighborhoods = set(previous['split_neighborhood'][~old_train])
        overlap_ids = set(ids) & set(previous['episode_id'])
    neighborhoods = {row['split_neighborhood'] for row in plan}
    if overlap_ids or not neighborhoods <= train_neighborhoods or neighborhoods & holdout_neighborhoods:
        raise ValueError('Dense expansion overlaps a fixed holdout neighborhood or an earlier episode ID')
    return plan, set(ids)


def save_json(path, data):
    temporary = path.with_suffix('.pending.json')
    temporary.write_text(json.dumps(data, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    temporary.replace(path)


def load_calibration(capture):
    previous_path = PREVIOUS / 'capture/capture_config.json'
    previous = json.loads(previous_path.read_text(encoding='utf-8-sig'))
    current = json.loads((capture / 'capture_config.json').read_text(encoding='utf-8-sig'))
    if current['mesh_source_sha256'] != previous['mesh_source_sha256']:
        raise ValueError('Native training actor differs from the earlier capture')
    high, stock = (checked_camera(data, previous) for data in (current, current['stock']))
    if stock[:2] != (320, 240) or high[0] <= stock[0]:
        raise ValueError('Expected a high-resolution camera and the original 320x240 camera')
    return high, stock


def checked_camera(calibration, previous):
    width, height = calibration['width'], calibration['height']
    if not isinstance(width, int) or not isinstance(height, int) or width <= 0 or 3 * width != 4 * height:
        raise ValueError(f'Expected positive native camera dimensions in 4:3, got {width} by {height}')
    if calibration['depth_encoding'] != '32FC1' or calibration['camera_frame'] != previous['camera_frame']:
        raise ValueError('Expected registered native 32FC1 metre depth in the original optical frame')
    old_k = np.asarray(previous['k'], dtype=float).reshape(3, 3)
    k = np.asarray(calibration['k'], dtype=float).reshape(3, 3)
    old_size = previous.get('width', 320), previous.get('height', 240)
    np.testing.assert_allclose(k / np.asarray([width, height, 1])[:, None],
                               old_k / np.asarray([*old_size, 1])[:, None], atol=1e-7, rtol=0,
                               err_msg='Native camera view changed when resolution changed')
    offset = np.asarray(calibration['camera_offset_m'], dtype=float)
    rotation = np.asarray(calibration['camera_rotation'], dtype=float)
    np.testing.assert_allclose(offset, previous['camera_offset_m'], atol=1e-7, rtol=0,
                               err_msg='Native camera mount translation changed')
    np.testing.assert_allclose(rotation, previous['camera_rotation'], atol=1e-7, rtol=0,
                               err_msg='Native camera mount rotation changed')
    return width, height, k, offset, rotation


def run_config(plan_file, dml_device, calibration):
    model_digest = digest(MODEL)
    if model_digest != MODEL_SHA256:
        raise ValueError(f'Historical YOLO26x-Pose checksum differs: {model_digest}')
    (width, height, k, offset, rotation), (stock_width, stock_height, stock_k, _, _) = calibration
    config = dict(schema_version=3, plan_sha256=digest(plan_file), pose_model_sha256=model_digest,
                  dml_device=dml_device, depth_limits_m=list(DEPTH_LIMITS_M), feature_size=len(COCO) * len(CHANNELS),
                  native_camera_width=width, native_camera_height=height,
                  stock_camera_width=stock_width, stock_camera_height=stock_height,
                  camera_intrinsics=k.ravel().tolist(), camera_offset_m=offset.tolist(),
                  camera_rotation=rotation.tolist(), stock_camera_intrinsics=stock_k.ravel().tolist(),
                  rgbd_pipeline_sha256=digest(PREVIOUS / 'build_dataset.py'),
                  pose_decoder_sha256=digest(EXPERIMENTS / 'infer_training_frames.py'),
                  feature_extractor_sha256=digest(WORKSPACE / 'robotcv4-release-worktree/localization_v4/predict_rgbd.py'))
    config_file = STATE / 'config.json'
    if config_file.is_file():
        old = json.loads(config_file.read_text(encoding='utf-8'))
        if config != old:
            raise ValueError('Resume configuration differs from stored inference batches')
    else:
        save_json(config_file, config)
    return config


def repaired_prefix(journal):
    """Keep committed rows from previous attempts and trim only their incomplete last write."""
    if not journal.is_file():
        return []
    saved = []
    with journal.open('r+b') as stream:
        while (line := stream.readline()):
            if not line.endswith(b'\n'):
                stream.truncate(stream.tell() - len(line))
                break
            saved.append(json.loads(line))
    return saved


def check_captured(row, planned):
    if any(row[key] != planned[key] for key in PLAN_KEYS):
        raise ValueError(f'Captured episode does not match its schedule: {row["episode_id"]}')
    gt = np.asarray(row['ground_truth_xy'], dtype=float)
    if gt.shape != (2,) or not np.isfinite(gt).all():
        raise ValueError(f'Invalid supervised XY label in {row["episode_id"]}')
    for key in RAW_KEYS:
        path = Path(row[key])
        if path.is_absolute() or '..' in path.parts:
            raise ValueError(f'Expected a path within the raw capture: {path}')
    if len({row[key] for key in RAW_KEYS}) != len(RAW_KEYS):
        raise ValueError(f'Expected separate raw files for both streams: {row["episode_id"]}')


def frame_identity(row, capture):
    """Make a saved inference reusable only with the same raw files and manifest stamp."""
    signatures = [[row[key], digest(capture / row[key])] for key in RAW_KEYS]
    return [row['episode_id'], row['timestamp_ns'], signatures]


def read_native_packet(row, capture, calibration, image_key, depth_key):
    width, height, k, offset, rotation = calibration
    rgb_path = capture / row[image_key]
    depth_path = capture / row[depth_key]
    bgr = cv2.imread(str(rgb_path))
    with np.load(depth_path, allow_pickle=False) as packet:
        depth = packet['depth_m']
        if int(packet['timestamp_ns'].item()) != row['timestamp_ns']:
            raise ValueError(f'Native RGB/depth packet has the wrong stamp: {depth_path}')
        if bgr is None or bgr.shape != (height, width, 3) or depth.shape != (height, width) or depth.dtype != np.float32:
            raise ValueError(f'Expected matched {width}x{height} RGB and float32 metre depth: {rgb_path}')
        for key, expected in (('k', k.ravel()), ('camera_offset_m', offset), ('camera_rotation', rotation)):
            np.testing.assert_allclose(packet[key], expected, atol=1e-7, rtol=0, err_msg=f'{key}: {depth_path}')
    return bgr, depth


def native_detections(session, bgr):
    height, width = bgr.shape[:2]
    network_input = bgr if (height, width) == (480, 640) else cv2.resize(bgr, (640, 480), interpolation=cv2.INTER_LINEAR)
    scale = np.asarray([width / 640., height / 480.], dtype=np.float32)
    detections = []
    for box, score, pose in predict(session, network_input, CONFIDENCE):
        pose[:, :2] *= scale
        detections.append((box * np.tile(scale, 2), score, pose))
    return detections


def infer_frame(session, row, capture, identity, calibration):
    high, stock = calibration
    _, _, k, offset, rotation = high
    bgr, depth = read_native_packet(row, capture, high, 'image_path', 'depth_packet')
    read_native_packet(row, capture, stock, 'stock_image_path', 'stock_depth_packet')
    detections = native_detections(session, bgr)
    nodes, observed, status = extract(detections, depth, k, rotation, offset)
    return dict(identity=identity, features=nodes.ravel().tolist(), uv_valid=observed.tolist(), status=status,
                detections=[dict(box_xyxy=box.tolist(), score=score, keypoints_uvc=pose.tolist())
                            for box, score, pose in detections])


def consume_batch(session, path, capture, remaining, scheduled, observations, calibration):
    rows = json_rows(path)
    if not rows:
        raise ValueError(f'Empty published capture batch: {path}')
    journal = STATE / path.name
    saved = repaired_prefix(journal)
    if len(saved) > len(rows):
        raise ValueError(f'Inference journal is longer than its capture batch: {path}')
    with journal.open('ab', buffering=0) as stream:
        for index, row in enumerate(rows):
            episode = row['episode_id']
            if episode not in remaining:
                raise ValueError(f'Duplicate or unscheduled captured episode: {episode}')
            check_captured(row, scheduled[episode])
            identity = frame_identity(row, capture)
            if index < len(saved):
                inferred = saved[index]
                if inferred['identity'] != identity:
                    raise ValueError(f'Raw capture changed after inference: {episode}')
            else:
                inferred = infer_frame(session, row, capture, identity, calibration)
                # One JSON record per actual inference, with a complete newline as commit marker.
                payload = (json.dumps(inferred, separators=(',', ':'), allow_nan=False) + '\n').encode('utf-8')
                if stream.write(payload) != len(payload):
                    raise OSError(f'Incomplete inference journal write: {journal}')
            remaining.remove(episode)
            observations[episode] = (row, inferred)
        os.fsync(stream.fileno())
    return len(rows), len(saved)


def follow_batches(session, capture, plan, ids, timeout, calibration):
    scheduled = {row['episode_id']: row for row in plan}
    remaining = ids.copy()
    completed = set()
    observations = {}
    deadline = time.monotonic() + timeout
    while remaining:
        paths = sorted((capture / 'batches').glob('batch_*.jsonl'))
        for path in paths:
            if path.name in completed:
                continue
            count, reused = consume_batch(session, path, capture, remaining, scheduled, observations, calibration)
            completed.add(path.name)
            deadline = time.monotonic() + timeout
            print(f'{len(observations):,}/{len(plan):,} processed | {path.name} | '
                  f'{count - reused:,} inferred and {reused:,} resumed', flush=True)
        if remaining:
            if time.monotonic() >= deadline:
                raise TimeoutError(f'Capture stalled at {len(observations):,}/{len(plan):,}; resume with the same command')
            time.sleep(2.)
    return observations, len(completed)


def training_dataset(capture, plan, observations):
    pairs = [observations[row['episode_id']] for row in plan]
    arrays = {key: np.asarray([row[key] for row, _ in pairs], dtype=dtype) for key, dtype in
              (('episode_id', str), ('split_group', str), ('split_neighborhood', str), ('split', str), ('mode', str),
               ('ground_truth_xy', np.float64), ('camera_forward_m', np.float64), ('bearing_deg', np.float64),
               ('body_yaw_deg', np.float64), ('timestamp_ns', np.int64))}
    features = np.asarray([inferred['features'] for _, inferred in pairs], dtype=np.float32)
    observed = np.asarray([inferred['uv_valid'] for _, inferred in pairs], dtype=bool)
    valid_depth = features[:, 6::7].sum(axis=1).astype(np.int16)
    detections = np.asarray([len(record['detections']) for _, record in pairs])
    for key in RAW_KEYS:
        arrays[key] = np.asarray([Path(os.path.relpath(capture / row[key], HERE)).as_posix() for row, _ in pairs])
    if (features.shape != (len(plan), len(COCO) * len(CHANNELS)) or observed.shape != (len(plan), len(COCO))
            or not np.isfinite(features).all() or not np.array_equal(features[:, 3::7] > 0, features[:, 6::7] == 1.)
            or np.any((features[:, 6::7] == 1.) & ~observed)):
        raise ValueError('Invalid inferred feature rows')
    arrays.update(
        features=features, uv_valid=observed, usable=observed.any(axis=1),
        matched=detections == 1, people_count=detections,
        status=np.asarray([record['status'] for _, record in pairs]),
        valid_depth_count=valid_depth, has_valid_depth=valid_depth > 0, coco_order=np.asarray(COCO),
        channels=np.asarray(CHANNELS), depth_source=np.asarray(DEPTH_SOURCE),
        position_reference=np.asarray(POSITION_REFERENCE), pose_model_sha256=np.asarray(MODEL_SHA256),
    )
    return arrays, pairs


def save_outputs(capture, plan, observations, config, providers, num_batches):
    arrays, pairs = training_dataset(capture, plan, observations)
    arrays.update({key: np.asarray(config[key]) for key in ('native_camera_width', 'native_camera_height',
                                                           'stock_camera_width', 'stock_camera_height')})
    audit_path = HERE / 'pose_observations.jsonl'
    audit_pending = audit_path.with_suffix('.pending.jsonl')
    with audit_pending.open('w', encoding='utf-8') as stream:
        for i, (row, result) in enumerate(pairs):
            audit = {key: row[key] for key in (*PLAN_KEYS, 'timestamp_ns', *RAW_KEYS)}
            detections = result['detections']
            audit.update(status=result['status'], detections=detections,
                         selected_index=0 if len(detections) == 1 else None,
                         valid_depth_count=int(arrays['valid_depth_count'][i]))
            stream.write(json.dumps(audit, separators=(',', ':'), allow_nan=False) + '\n')
    pending = OUTPUT.with_suffix('.pending.npz')
    np.savez_compressed(pending, **arrays)
    report = dict(config, depth_source=DEPTH_SOURCE, position_reference=POSITION_REFERENCE,
                  capture=str(capture), providers=providers, processed_batches=num_batches,
                  pairing='Both native RGB-D packets verified at the same pose and exact timestamp; features use high resolution.',
                  dataset_sha256=digest(pending),
                  all=summarize(arrays, np.ones(len(plan), bool)),
                  near_camera_forward_lt_2p15=summarize(arrays, arrays['camera_forward_m'] < 2.15),
                  other_camera_forward=summarize(arrays, arrays['camera_forward_m'] >= 2.15))
    save_json(HERE / 'validity_stats.json', report)
    audit_pending.replace(audit_path)
    pending.replace(OUTPUT)
    print(json.dumps(report['all']), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture', type=Path, default=HERE / 'capture')
    parser.add_argument('--check-plan', action='store_true', help='Validate schedule only; no GPU or output changes')
    parser.add_argument('--timeout-s', type=float, default=900., help='Maximum seconds without a new batch')
    acceleration = parser.add_mutually_exclusive_group()
    acceleration.add_argument('--dml-device', type=int, default=0)
    acceleration.add_argument('--cpu', action='store_true')
    args = parser.parse_args()
    capture = args.capture.resolve()
    plan_file = capture / 'plan.jsonl'
    plan, ids = load_plan(plan_file)
    print(f'{len(plan):,} unique clear training poses in {len({p["split_neighborhood"] for p in plan})} prior training neighborhoods',
          flush=True)
    if args.check_plan:
        return
    if OUTPUT.exists():
        print(f'Dataset already complete: {OUTPUT}', flush=True)
        return
    if args.timeout_s <= 0:
        parser.error('--timeout-s must be positive')
    STATE.mkdir(exist_ok=True)
    dml_device = None if args.cpu else args.dml_device
    calibration = load_calibration(capture)
    config = run_config(plan_file, dml_device, calibration)
    cv2.setNumThreads(1)
    session = model_session(MODEL, dml_device)
    providers = session.get_providers()
    high, stock = calibration
    print(f'Native RGB-D {high[0]}x{high[1]} plus {stock[0]}x{stock[1]} | YOLO26x-Pose providers: {providers}', flush=True)
    data, batches = follow_batches(session, capture, plan, ids, args.timeout_s, calibration)
    save_outputs(capture, plan, data, config, providers, batches)


if __name__ == '__main__':
    main()

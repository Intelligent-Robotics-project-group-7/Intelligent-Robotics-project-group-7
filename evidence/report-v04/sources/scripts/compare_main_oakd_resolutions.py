"""Compare same-stamp OAK-D 320 and 640 observations with fixed checkpoints."""

import argparse
import hashlib
import json
from pathlib import Path
import sys

import cv2
import numpy as np
import onnxruntime as ort

from export_main_oakd_mlp import ARTIFACT_ROOT, EXPECTED_POSE_HASH, FLU_TO_OPTICAL, RUNS, WALL


sys.path.insert(0, str(ARTIFACT_ROOT / 'scripts'))
sys.path.insert(0, str(RUNS.parent / 'robotcv3-localization-experiments'))
from depth_estimation import estimate_depth
from infer_training_frames import predict as infer_pose
from oakd_mlp import OakdMlp


CAPTURE = WALL / 'capture'
OUTPUT = RUNS / 'main_balanced119_native320_vs_640_20261204'
POSE_MODEL = RUNS.parents[1] / 'treerobot-CV/downloads/phase2/models/yolo26x-pose.onnx'
POSE_JOINT_THRESHOLD = 0.0001


def records(path):
    with path.open(encoding='utf-8-sig') as stream:
        return {row['episode_id']: row for row in map(json.loads, stream)}


def packet(frame, name, resolution):
    with np.load(CAPTURE / frame[name], allow_pickle=False) as f:
        assert f['timestamp_ns'].item() == frame['timestamp_ns']
        image = f['depth_m']
        assert image.shape == (resolution * 3 // 4, resolution)
        intrinsics = f['k'].ravel()[[0, 4, 2, 5]]
        rotation = f['camera_rotation'] @ FLU_TO_OPTICAL.T
        return image, intrinsics, rotation, f['camera_offset_m']


def as_prediction(scene, detection, model):
    image, intrinsics, rotation, offset = scene
    if detection is None:
        return dict(mlp_status='no_unique_person_detection', depth_status='no_unique_person_detection')
    box, pose = detection
    ratio = image.shape[1] / 640
    points = [(i, u * ratio, v * ratio, float(score))
              for i, (u, v, score) in enumerate(pose, start=1) if score >= POSE_JOINT_THRESHOLD]
    result = {}
    try:
        xy, count = model.predict(points, image, intrinsics, rotation, offset)
        result = dict(mlp_xy_m=xy.tolist(), mlp_valid_depth=count, mlp_status='valid')
    except ValueError:
        result['mlp_status'] = 'unusable_pose'
    current = estimate_depth(image, np.asarray(box) * ratio, intrinsics)
    result['depth_status'] = current['status']
    if current['status'] == 'valid':
        result['depth_xy_m'] = (rotation @ current['xyz_m'] + offset)[:2].tolist()
    return result


def archive_detection(obs):
    detections = obs['detections']
    if len(detections) == 1:
        return detections[0]['box_xyxy'], detections[0]['keypoints_uvc']
    return None


def infer(session, image_path):
    source = cv2.imread(str(image_path))
    assert source.shape in ((240, 320, 3), (480, 640, 3))
    inference_image = cv2.resize(source, (640, 480), interpolation=cv2.INTER_LINEAR) if source.shape[1] == 320 else source
    pose = infer_pose(session, inference_image, .25)
    if len(pose) == 1:
        return pose[0][0], pose[0][2]
    return None


def stats(group, key):
    values = np.asarray([row[key] for row in group])
    targets = np.asarray([row['truth_xy_m'] for row in group])
    errors = 100 * (values - targets)
    radii = np.linalg.norm(errors, axis=1)
    return dict(n=len(radii), xy_mean_cm=float(radii.mean()), xy_p95_cm=float(np.quantile(radii, .95)),
                x_mae_cm=float(np.abs(errors[:, 0]).mean()), y_mae_cm=float(np.abs(errors[:, 1]).mean()),
                x_bias_cm=float(errors[:, 0].mean()), y_bias_cm=float(errors[:, 1].mean()))


def summary(rows, modes, first, second):
    counts = {}
    for mode in modes:
        counts[mode] = {key: sum(f'{mode}_{key}_xy_m' in row for row in rows) for key in ('depth', 'mlp')}
        counts[mode]['mlp_tracker_support'] = sum(row.get(f'{mode}_mlp_valid_depth', 0) >= 8 for row in rows)
    groups = {'all': rows,
              'near_lt_1_3': [row for row in rows if row['camera_forward_m'] < 1.3],
              'far_ge_4_8': [row for row in rows if row['camera_forward_m'] >= 4.8]}
    metrics = {}
    for label, subset in groups.items():
        metrics[label] = {'cohort': len(subset)}
        for method in ('mlp', 'depth'):
            keys = [f'{mode}_{method}_xy_m' for mode in (first, second)]
            paired = [row for row in subset if all(key in row for key in keys)]
            if paired:
                metrics[label][method] = {first: stats(paired, keys[0]), second: stats(paired, keys[1])}
    return dict(counts=counts, paired_statistics=metrics)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--rerun', action='store_true', help='Rerun both RGB resolutions with the same provider')
    parser.add_argument('--threads', type=int, default=2)
    args = parser.parse_args()
    archive = records(WALL / 'pose_observations.jsonl')
    frames = [frame for frame in records(CAPTURE / 'frames.jsonl').values() if frame['variant'] == 'clean']
    assert len(frames) == 144
    model = OakdMlp(ARTIFACT_ROOT / 'model_weights/oakd_mlp_119.npz')
    modes = ('rgb640_depth320', 'rgb640_depth640')
    if args.rerun:
        with POSE_MODEL.open('rb') as stream:
            assert hashlib.file_digest(stream, 'sha256').hexdigest() == EXPECTED_POSE_HASH
        options = ort.SessionOptions()
        options.intra_op_num_threads = args.threads
        options.inter_op_num_threads = 1
        session = ort.InferenceSession(str(POSE_MODEL), sess_options=options, providers=['CPUExecutionProvider'])
        modes = ('rgb320_depth320', 'rgb320_depth640', *modes)
    rows = []
    for i, frame in enumerate(frames, start=1):
        stock = packet(frame, 'stock_depth_packet', 320)
        high = packet(frame, 'depth_packet', 640)
        np.testing.assert_allclose(stock[1] * 2, high[1], rtol=1e-10, atol=1e-10)
        for left, right in zip(stock[2:], high[2:], strict=True):
            np.testing.assert_allclose(left, right, rtol=0, atol=1e-10)
        original_id = frame['episode_id']
        detections = {640: infer(session, CAPTURE / frame['image_path']) if args.rerun
                      else archive_detection(archive[original_id])}
        if args.rerun:
            detections[320] = infer(session, CAPTURE / frame['stock_image_path'])
        result = dict(episode_id=original_id, camera_forward_m=frame['camera_forward_m'],
                      truth_xy_m=frame['ground_truth_xy'])
        for rgb_width, detection in detections.items():
            for depth_width, scene in ((320, stock), (640, high)):
                mode = f'rgb{rgb_width}_depth{depth_width}'
                result.update({f'{mode}_{key}': value for key, value in as_prediction(scene, detection, model).items()})
        rows.append(result)
        if args.rerun and i % 24 == 0:
            print(f'{i}/{len(frames)} pairs', flush=True)
    report = {'scope': 'Same-stamp native Gazebo OAK-D; 144 clean holdout scenes; one standing person mesh',
              'pose': 'CPU ONNX rerun at both RGB resolutions' if args.rerun else 'Archived 640x480 pose fixed for both depth resolutions',
              'depth_estimator': 'Original main torso-depth implementation given the same YOLO Pose boxes',
              'native_depth_only': summary(rows, modes, 'rgb640_depth320', 'rgb640_depth640')}
    if args.rerun:
        report['full_native'] = summary(rows, modes, 'rgb320_depth320', 'rgb640_depth640')
        report['rgb_only_at_640_depth'] = summary(rows, modes, 'rgb320_depth640', 'rgb640_depth640')
    OUTPUT.mkdir(exist_ok=True)
    stem = 'native_both_resolutions' if args.rerun else 'native_depth_only'
    (OUTPUT / f'{stem}.json').write_text(json.dumps(report, indent=2, allow_nan=False), encoding='utf-8')
    (OUTPUT / f'{stem}_frames.jsonl').write_text(''.join(json.dumps(row) + '\n' for row in rows), encoding='utf-8')
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()

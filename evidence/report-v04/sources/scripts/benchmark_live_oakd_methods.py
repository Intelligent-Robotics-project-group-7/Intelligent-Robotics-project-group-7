"""Replay the three current localisation paths on same-stamp Gazebo RGB-D cases."""

import argparse
import ast
from collections import Counter
import json
from pathlib import Path
import sys
from time import monotonic, perf_counter_ns, sleep
from unittest.mock import patch

import cv2
import numpy as np
import onnxruntime as ort

from score_live_oakd_person import (ActorMesh, CV, JOINT_MIN_SCORE, MODEL, MODEL_SHA256, OPTICAL_TO_FLU,
                                   POSE_MIN_SCORE, TOOLS, WEIGHTS, WEIGHTS_SHA256, WORLD,
                                   actor_source, actor_truth, box_overlap, digest, infer_pose)
import depth_estimation
from oakd_mlp import OakdMlp, _pose_features


RUNS = TOOLS / 'runs'
BENCH = RUNS / 'main_dual_oakd_benchmark_20261204'
BASELINE_REPLAY = RUNS / 'main_method_vs_balanced119_20261203'
sys.path.insert(0, str(BASELINE_REPLAY))
from replay_main_detector import MODEL as BASELINE_MODEL, decode as decode_baseline, session as baseline_session


BASELINE_SHA256 = '4f44c33cea12d4b5785e5e7c0a20c13d0c62a77de607ce96a40d6036c7d7bbcf'
BASELINE_CONFIG = dict(threshold=.25, iou=.45, max_det=100)
METHODS = ('main_depth_320', 'mlp_320', 'mlp_640')
TRACKING_SOURCE = ast.parse((CV / 'scripts/person_tracking.py').read_text(encoding='utf-8'))
MIN_DEPTH_SUPPORT, = [node.value.value for node in TRACKING_SOURCE.body if isinstance(node, ast.Assign)
                      and any(isinstance(target, ast.Name) and target.id == 'MIN_DEPTH_SUPPORT' for target in node.targets)]


def elapsed_ms(start):
    return (perf_counter_ns() - start) / 1_000_000


def packet(root, row, width):
    prefix = 'stock_' if width == 320 else ''
    image_path = root / row[prefix + 'image_path']
    image = cv2.imread(str(image_path))
    if image is None or image.shape != (width * 3 // 4, width, 3):
        raise ValueError(f'Expected native RGB raster at {image_path}')
    with np.load(root / row[prefix + 'depth_packet'], allow_pickle=False) as data:
        if data['timestamp_ns'].item() != row['timestamp_ns']:
            raise ValueError('RGB, depth, pose and truth timestamps must match')
        depth, calibration = data['depth_m'], data['k'].ravel()[[0, 4, 2, 5]]
        rotation, offset = data['camera_rotation'] @ OPTICAL_TO_FLU, data['camera_offset_m']
    if depth.shape != image.shape[:2] or depth.dtype != np.float32:
        raise ValueError('Expected aligned 32FC1 native depth in metres')
    return image_path, image, depth, calibration, rotation, offset


def truth_box(observation, vertices):
    _, image, _, intrinsics, rotation, offset = observation
    xyz = (vertices - offset) @ rotation
    front = xyz[xyz[:, 2] > 0]
    if not len(front):
        return None
    fx, fy, cx, cy = intrinsics
    uv = front[:, :2] / front[:, 2:3] * (fx, fy) + (cx, cy)
    limit = np.array([image.shape[1], image.shape[0]])
    low, high = np.clip(uv.min(axis=0), 0, limit), np.clip(uv.max(axis=0), 0, limit)
    if np.any(high <= low):
        return None
    return np.r_[low, high]


def predict_baseline(engine, image):
    # Production's yolo26n uses a 640x480 tensor. Restore native camera pixels after NMS.
    tensor = cv2.dnn.blobFromImage(image, scalefactor=1 / 255., size=(640, 480), swapRB=True)
    detections = decode_baseline(engine.run(['output0'], {'images': tensor})[0], BASELINE_CONFIG)
    for item in detections:
        item['bbox_xyxy'] = (np.asarray(item.pop('box_xyxy')) * (image.shape[1] / 640.)).tolist()
    return detections


def predict_pose(engine, image):
    width = image.shape[1]
    inference_image = cv2.resize(image, (640, 480), interpolation=cv2.INTER_LINEAR) if width == 320 else image
    detections = []
    for box, score, points in infer_pose(engine, inference_image, POSE_MIN_SCORE):
        ratio = width / 640.
        points[:, :2] *= ratio
        detections.append(dict(bbox_xyxy=(box * ratio).tolist(), score=score, keypoints_uvc=points.tolist()))
    return detections


def finite_value(value):
    return float(value) if np.isfinite(value) else None


def guarded_depth(detection, depth, intrinsics, rotation, offset):
    component = None
    production_result = depth_estimation._estimate_result

    def observe_component(pixels, samples, bounds, calibration, diagnostics):
        nonlocal component
        component = pixels[:, ::-1] + bounds[:2]
        return production_result(pixels, samples, bounds, calibration, diagnostics)

    # Capture exactly the winning connected component passed to the production estimator.
    with patch.object(depth_estimation, '_estimate_result', observe_component):
        start = perf_counter_ns()
        result = depth_estimation.estimate_depth(depth, detection['bbox_xyxy'], intrinsics)
        timer = elapsed_ms(start)
    result['_estimator_ms'] = timer
    if result['status'] != 'valid':
        return result
    u, v = result.pop('pixel')
    xyz = rotation @ result['xyz_m'] + offset
    result.update(xy_m=xyz[:2].tolist(), selected_pixel_uv=[u, v],
                  selected_pixel_raw_z_m=finite_value(depth[v, u]), support_pixels_uv=component.tolist(),
                  tracker_depth_support=result['support_fraction'] >= MIN_DEPTH_SUPPORT and result['xyz_m'][2] > 0)
    assert len(component) == result['support_pixels']
    return result


def pose_and_depth(model, detection, depth, intrinsics, rotation, offset):
    keypoints = detection['keypoints_uvc']
    observed = [(i, u, v, score) for i, (u, v, score) in enumerate(keypoints, start=1) if score >= JOINT_MIN_SCORE]
    start = perf_counter_ns()
    try:
        xy, count = model.predict(observed, depth, intrinsics, rotation, offset)
    except ValueError:
        return dict(status='unusable_pose', _estimator_ms=elapsed_ms(start))
    timer = elapsed_ms(start)

    # Use the deployed feature builder and reproduce its rounded raster coordinates.
    nodes, visible = _pose_features(observed, depth, intrinsics, rotation, offset)
    height, width = depth.shape
    pixels = np.minimum(np.floor(nodes[:, :2].astype(np.float64) * (width, height) + .5).astype(int),
                        (width - 1, height - 1))
    joints = []
    for index, (u, v, score) in enumerate(keypoints):
        pixel = pixels[index].tolist() if visible[index] else None
        valid = nodes[index, 6] == 1
        raw = finite_value(depth[pixel[1], pixel[0]]) if pixel is not None else None
        joints.append(dict(id=index + 1, u=finite_value(u), v=finite_value(v),
                           confidence=finite_value(score), sample_pixel_uv=pixel,
                           depth_valid=bool(valid), depth_m=float(nodes[index, 3]) if valid else None,
                           raw_depth_m=raw))
    assert count == sum(joint['depth_valid'] for joint in joints)
    projection = rotation.T @ (np.array([*xy, 0.]) - offset)
    valid_output = count and np.isfinite(projection).all() and projection[2] > 0
    status = 'valid' if valid_output else ('no_joint_depth' if not count else 'invalid_projected_target')
    result = dict(status=status, valid_joint_depths=count, joints=joints, _estimator_ms=timer,
                  tracker_depth_support=bool(valid_output and count / 17 >= MIN_DEPTH_SUPPORT))
    if valid_output:
        result['xy_m'] = xy.tolist()
    return result


def observe(method, engine, model, observation, target_box, truth):
    image_path, image, depth, intrinsics, rotation, offset = observation
    start = perf_counter_ns()
    if method == 'main_depth_320':
        detections = predict_baseline(engine, image)
    else:
        detections = predict_pose(engine, image)
    detector_ms = elapsed_ms(start)

    estimator_times = []
    for detection in detections:
        if method == 'main_depth_320':
            estimate = guarded_depth(detection, depth, intrinsics, rotation, offset)
        else:
            estimate = pose_and_depth(model, detection, depth, intrinsics, rotation, offset)
        estimator_times.append(estimate.pop('_estimator_ms'))
        detection.update(estimate)
        detection['mesh_box_iou'] = box_overlap(target_box, np.array(detection['bbox_xyxy'])) if target_box is not None else 0.
    target_index = max(range(len(detections)), key=lambda i: detections[i]['mesh_box_iou'], default=None)
    result = dict(image_path=str(image_path), size_px=[image.shape[1], image.shape[0]],
                  detector_ms=detector_ms, estimator_ms=sum(estimator_times), detections=detections,
                  detection_count=len(detections),
                  asset_projected_bbox_px=target_box.tolist() if target_box is not None else None)
    if target_index is None:
        result['status'] = 'no_person_detection'
    elif detections[target_index]['mesh_box_iou'] < .25:
        result['status'] = 'no_detection_matched_to_actor'
    else:
        result.update(detections[target_index], selected_detection_index=target_index)
        if result['status'] == 'valid':
            predicted = np.array(result['xy_m'])
            errors = 100 * (predicted - truth[:2])
            result.update(xy_error_cm=float(np.linalg.norm(errors)), x_error_cm=float(errors[0]), y_error_cm=float(errors[1]),
                          ground_range_m=float(np.linalg.norm(predicted)),
                          range_error_cm=float(abs(np.linalg.norm(predicted) - np.linalg.norm(truth[:2])) * 100))
    return result


def timing(values):
    return dict(median=float(np.median(values)), p95=float(np.quantile(values, .95))) if values else None


def errors(methods):
    if not methods:
        return None
    return dict(frames=len(methods), mean_xy_error_cm=float(np.mean([x['xy_error_cm'] for x in methods])),
                p95_xy_error_cm=float(np.quantile([x['xy_error_cm'] for x in methods], .95)),
                max_xy_error_cm=float(np.max([x['xy_error_cm'] for x in methods])),
                x_mae_cm=float(np.mean([abs(x['x_error_cm']) for x in methods])),
                y_mae_cm=float(np.mean([abs(x['y_error_cm']) for x in methods])),
                ground_range_mae_cm=float(np.mean([x['range_error_cm'] for x in methods])))


def summaries(frames):
    paired = [frame for frame in frames if all(frame['methods'][key]['status'] == 'valid' for key in METHODS)]
    methods = {}
    for key in METHODS:
        observations = [frame['methods'][key] for frame in frames]
        valid = [row for row in observations if row['status'] == 'valid']
        methods[key] = dict(valid_count=len(valid), statuses=dict(Counter(row['status'] for row in observations)),
                            all_valid=errors(valid), common_three=errors([frame['methods'][key] for frame in paired]),
                            detector_latency_ms=timing([row['detector_ms'] for row in observations]),
                            estimator_latency_ms=timing([row['estimator_ms'] for row in observations if row['detection_count']]),
                            tracker_depth_support_count=sum(row.get('tracker_depth_support', False) for row in valid))
    return dict(pairs_captured=len(frames), pairs_common_three=len(paired), methods=methods)


def write_json(path, data):
    temporary = path.with_suffix('.pending.json')
    temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    temporary.replace(path)


def run(manifest, case, benchmark, mesh_asset):
    for path, expected in ((BASELINE_MODEL, BASELINE_SHA256), (MODEL, MODEL_SHA256), (WEIGHTS, WEIGHTS_SHA256)):
        if digest(path) != expected:
            raise ValueError(f'Unexpected model checksum: {path}')
    original_mesh, scale, original_pose = actor_source(WORLD)
    mesh_path = mesh_asset.resolve() if mesh_asset else original_mesh
    mesh_sha = digest(mesh_path)
    actor = ActorMesh(mesh_path, scale)
    root = manifest.resolve().parent
    capture_summary_path = root / 'capture_summary.json'
    capture_summary = json.loads(capture_summary_path.read_text(encoding='utf-8-sig')) if capture_summary_path.exists() else {}
    declared_sha = capture_summary.get('actor_asset_sha256', capture_summary.get('asset_sha256'))
    if mesh_asset or declared_sha is not None:
        if declared_sha != mesh_sha:
            raise ValueError(f'Scoring asset SHA256 must match the captured actor asset: {declared_sha} vs {mesh_sha}')
    with manifest.open(encoding='utf-8-sig') as stream:
        rows = list(map(json.loads, stream))
    if not rows or len({row['timestamp_ns'] for row in rows}) != len(rows):
        raise ValueError('Expected a nonempty list of distinct native capture stamps')

    classic = baseline_session('CPUExecutionProvider')
    cfg = ort.SessionOptions()
    cfg.intra_op_num_threads = 2
    cfg.inter_op_num_threads = 1
    pose = ort.InferenceSession(str(MODEL), sess_options=cfg, providers=['CPUExecutionProvider'])
    model = OakdMlp(WEIGHTS)
    predict_baseline(classic, packet(root, rows[0], 320)[1])
    for width in (320, 640):
        predict_pose(pose, packet(root, rows[0], width)[1])

    frames = []
    analysis = benchmark / 'analysis'
    analysis.mkdir(parents=True, exist_ok=True)
    partial = analysis / f'{case}.stream.jsonl'
    partial.write_text('', encoding='utf-8')
    for row in rows:
        if row['gazebo_pose_timestamp_ns'] != row['timestamp_ns']:
            raise ValueError('The Gazebo base_link pose must share the image timestamp')
        expected_pose = original_pose[[0, 1, 2, 5]] if len(row['person_pose_world']) == 4 else original_pose
        np.testing.assert_allclose(row['person_pose_world'], expected_pose, atol=1e-8, rtol=0)
        phase, world_center, truth, vertices = actor_truth(actor, row)
        stock, high = packet(root, row, 320), packet(root, row, 640)
        np.testing.assert_allclose(stock[3] * 2, high[3], atol=1e-9, rtol=0)
        for a, b in zip(stock[4:], high[4:], strict=True):
            np.testing.assert_allclose(a, b, atol=1e-10, rtol=0)
        stock_box, high_box = truth_box(stock, vertices), truth_box(high, vertices)
        frame = dict(timestamp_ns=row['timestamp_ns'], episode_id=row['episode_id'],
                           animation_phase_seconds=phase, world_mesh_center_m=world_center.tolist(),
                           base_link_mesh_center_m=truth.tolist(), truth_range_m=float(np.linalg.norm(truth[:2])),
                           methods={
                               'main_depth_320': observe('main_depth_320', classic, model, stock, stock_box, truth),
                               'mlp_320': observe('mlp_320', pose, model, stock, stock_box, truth),
                               'mlp_640': observe('mlp_640', pose, model, high, high_box, truth),
                           })
        frames.append(frame)
        with partial.open('a', encoding='utf-8') as stream:
            stream.write(json.dumps(frame, allow_nan=False, separators=(',', ':')) + '\n')
    result = dict(case=case, manifest=str(manifest.resolve()), manifest_sha256=digest(manifest),
                  frame_basis='Native co-located Gazebo RGB-D, exact stamps and stock pose',
                  truth_basis='Captured DAE animated mesh AABB centre in base_link, independent of detections and depth',
                  timing_basis='Offline CPU ONNX Runtime, two inference threads, warmed up; load and ROS transport excluded',
                  actor_asset=str(mesh_path), actor_sha256=mesh_sha, detector_sha256=BASELINE_SHA256,
                  pose_sha256=MODEL_SHA256, mlp_sha256=WEIGHTS_SHA256,
                  summary=summaries(frames), frames=frames)
    output = analysis / f'{case}.json'
    write_json(output, result)
    print(f'{case}: {len(frames)} frames, {result["summary"]["pairs_common_three"]} three-way common, {output}', flush=True)


def run_once(manifest, case, benchmark, mesh_asset):
    analysis = benchmark / 'analysis'
    analysis.mkdir(parents=True, exist_ok=True)
    output = analysis / f'{case}.json'
    lock = analysis / f'{case}.scoring.lock'
    deadline = monotonic() + 55
    while True:
        try:
            with lock.open('x', encoding='utf-8'):
                pass
        except FileExistsError:
            if monotonic() >= deadline:
                raise RuntimeError(f'Timed out waiting for another scorer on {case}')
            sleep(.2)
            continue
        break
    try:
        if output.exists():
            previous = json.loads(output.read_text(encoding='utf-8'))
            mesh = mesh_asset if mesh_asset else actor_source(WORLD)[0]
            if previous.get('manifest_sha256') == digest(manifest) and previous['actor_sha256'] == digest(mesh):
                print(f'{case}: verified its completed result', flush=True)
                return
        run(manifest, case, benchmark, mesh_asset)
    finally:
        lock.unlink()


def aggregate(benchmark):
    cases = {}
    case_frames = {}
    all_frames = []
    analysis = benchmark / 'analysis'
    for manifest in sorted((benchmark / 'captures').glob('*/frames.jsonl')):
        case = manifest.parent.name
        result_path = analysis / f'{case}.json'
        if result_path.is_file():
            data = json.loads(result_path.read_text(encoding='utf-8'))
            cases[case] = data['summary']
            case_frames[case] = data['frames']
            all_frames.extend(data['frames'])
    if not cases:
        raise ValueError('No scored benchmark cases')
    summary = dict(cases=cases, aggregate=summaries(all_frames),
                   scope='Temporal samples from fixed test scenes, not independent poses for inference about general performance')
    paired_poses = {}
    for case, variant in case_frames.items():
        if not case.startswith('arm_bent_'):
            continue
        station = case.removeprefix('arm_bent_')
        standing = case_frames.get('standing_' + station)
        if standing is None:
            continue
        control_by_stamp = {frame['timestamp_ns']: frame for frame in standing}
        matches = [(control_by_stamp[frame['timestamp_ns']], frame) for frame in variant
                   if frame['timestamp_ns'] in control_by_stamp]
        common = [(control, changed) for control, changed in matches
                  if all(frame['methods'][method]['status'] == 'valid'
                         for frame in (control, changed) for method in METHODS)]
        paired_poses[station] = dict(exact_stamps=len(matches), valid_all_six=len(common),
                                     standing=summaries([control for control, _ in common]),
                                     arm_bent=summaries([changed for _, changed in common]))
    if paired_poses:
        summary['matched_pose_comparisons'] = paired_poses
    write_json(analysis / 'summary.json', summary)
    print(f'Aggregated {len(cases)} cases, {len(all_frames)} native RGB-D pairs')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('manifest', type=Path, nargs='?')
    parser.add_argument('--case')
    parser.add_argument('--aggregate', action='store_true')
    parser.add_argument('--benchmark-root', type=Path, default=BENCH)
    parser.add_argument('--mesh-asset', type=Path)
    args = parser.parse_args()
    if args.aggregate:
        aggregate(args.benchmark_root)
    elif args.manifest is not None:
        run_once(args.manifest, args.case or args.manifest.parent.name, args.benchmark_root, args.mesh_asset)
    else:
        parser.error('Provide a capture manifest or use --aggregate')

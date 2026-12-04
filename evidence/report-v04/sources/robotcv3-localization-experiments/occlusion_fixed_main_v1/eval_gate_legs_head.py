"""Replay frozen MLP-B and geometry on real Gazebo legs-only and box captures."""

import json

import numpy as np
import torch

from render_laser import CAMERA, CONFIG, HERE, ROOT, predict, read_jsonl
from compare_body_center_distance import evaluate
from compare_box_crossing_versions import checkpoints
from keypoint_distance import measure_head, measure_keypoints, measure_leg_center
from prepare import extract
from replay_box_crossing_rgbd import CLIP, DEST as BOX_REPLAY, EXPECTED
from replay_mlp_occlusion_gate import DEST as BOX_GATE, gate_features
from scenes import rotation, transform
from spatial_ratio_experiment import SEEDS
from train_near import OUT as TRAIN, load

LEG_BENCHMARK = ROOT / 'runs/lucas_20261130T224216Z_8oT8NH/leg_benchmark'
OUT = HERE / 'evaluation' / 'leg_and_head_replay'
DISTANCE_SUCCESS_M = .25


def estimate(inputs):
    """Apply the same detector-derived observations and calibration to all methods."""
    features, uv, usable, sources, geometry = [], [], [], [], []
    for observation, packet_file in inputs:
        with np.load(packet_file, allow_pickle=False) as packet:
            depth, k = packet['depth_m'], packet['k']
        pose = None if observation is None else observation['keypoints_uvc']
        threshold = CONFIG['keypoint_threshold']
        nodes, uv_valid, pose_valid = extract(
            pose, depth, k, CAMERA, threshold, (CONFIG['near_m'], CONFIG['far_m']),
        )
        features.append(nodes.ravel())
        uv.append(uv_valid)
        usable.append(pose_valid.any())
        unknown = [np.nan, np.nan]
        if observation is None:
            sources.append('no_person_box')
            geometry.append((unknown, unknown, unknown))
            continue

        keypoints = [(j + 1, *values) for j, values in enumerate(pose)]
        x0, y0, x1, y1 = observation['box_xyxy']
        leg = measure_leg_center(depth, keypoints, k, (x0 + x1) / 2, (y0 + y1) / 2,
                                 threshold=threshold, camera=CAMERA)
        head = measure_head(depth, keypoints, k, threshold=threshold, camera=CAMERA)
        mean = measure_keypoints(depth, keypoints, k, threshold=threshold)
        if mean['valid']:
            camera_xy = [mean['position_m'][axis] for axis in 'xyz']
            mean_xy = CAMERA.to_base(camera_xy)[:2]
        else:
            mean_xy = unknown
        sources.append(leg.get('range_source', 'insufficient_depth'))
        geometry.append(tuple([result['position_m'][axis] for axis in 'xy'] if result['valid'] else unknown
                              for result in (head, leg)) + (mean_xy,))

    baseline, baseline_uv = np.asarray(features), np.asarray(uv)
    use = np.asarray(usable)
    selected, selected_uv, gate, masked = gate_features(baseline, baseline_uv, np.asarray(sources))
    models = checkpoints()['original']
    predictions = {'MLP_B': np.stack([predict(model, selected, selected_uv, use) for model in models]),
                   'MLP_B_original_input': np.stack([predict(model, baseline, baseline_uv, use) for model in models])}
    for i, name in enumerate(('head_point', 'leg_center', 'keypoint_mean')):
        predictions[name] = np.asarray(geometry)[None, :, i]
    np.testing.assert_allclose(predictions['MLP_B'][:, ~gate],
                               predictions['MLP_B_original_input'][:, ~gate], atol=1e-6, rtol=0, equal_nan=True)
    return predictions, dict(gate=gate, masked=masked, sources=np.asarray(sources), usable=use,
                             depth_count=(selected.reshape(-1, 17, 7)[:, :, 6] == 1).sum(axis=1))


def errors(pose, truth, subset):
    row = evaluate(pose, truth, subset)
    valid = subset & np.isfinite(pose).all(axis=1)
    row['xy_within_25cm'] = int((np.linalg.norm(pose[valid] - truth[valid], axis=1) <= DISTANCE_SUCCESS_M).sum())
    if valid.any():
        row['xy_p95_m'] = float(np.quantile(np.linalg.norm(pose[valid] - truth[valid], axis=1), .95))
    return row


def summary(runs):
    return {'mean': {key: float(np.mean([stat[key] for stat in runs])) for key in runs[0]}, 'runs': runs}


def summarize(predictions, truth, groups, diagnostics):
    report = {}
    mlp = predictions['MLP_B']
    for name, subset in groups.items():
        record = dict(frames=int(subset.sum()),
                      gate_on=int((subset & diagnostics['gate']).sum()),
                      depth_supported_frames=int((subset & (diagnostics['depth_count'] > 0)).sum()))
        record['all'] = {key: summary([errors(pose, truth, subset) for pose in arr])
                         for key, arr in predictions.items()}
        record['paired_with_MLP_B'] = {}
        for baseline in ('head_point', 'leg_center', 'keypoint_mean'):
            baseline_pred = predictions[baseline][0]
            common = subset & np.isfinite(mlp).all(axis=(0, 2)) & np.isfinite(baseline_pred).all(axis=1)
            record['paired_with_MLP_B'][baseline] = dict(
                frames=int(common.sum()),
                MLP_B=summary([errors(x, truth, common) for x in mlp]),
                baseline=errors(baseline_pred, truth, common),
            )
        report[name] = record
    return report


def leg_inputs():
    folder = LEG_BENCHMARK
    manifest = json.loads((folder.parent / 'inference.json').read_text(encoding='utf-8'))
    assert manifest['sha256'] == EXPECTED and manifest['frames'] == 144
    rows = read_jsonl(folder / 'observations.jsonl')
    plans = {r['episode_id']: r for r in read_jsonl(folder / 'plan.jsonl')}
    ids = [r['episode_id'] for r in rows]
    assert len(ids) == len(set(ids)) == len(plans) == 144
    assert all(row['planned_pattern_matched'] for row in rows)
    modes = np.asarray([row['mode'] for row in rows])
    groups = {mode: modes == mode for mode in ('both_legs', 'knees_and_ankles', 'both_ankles_only')}
    assert [int(x.sum()) for x in groups.values()] == [48] * 3
    assert len(set(r['split_group'] for r in plans.values())) == 48
    assert all(r['asset'] == 'stand' for r in plans.values())

    # Single-person scenes: select the sole archived detection, without semantic association.
    assert all(len(row['predictions']) <= 1 for row in rows)
    inputs = [(row['predictions'][0] if row['predictions'] else None,
               (folder / row['rgb_path']).with_suffix('.npz')) for row in rows]
    assert all(bool(record) == row['matched'] for row, (record, _) in zip(rows, inputs, strict=True))
    with np.load(ROOT / 'assets/stand.npz', allow_pickle=False) as mesh:
        vertices = mesh['vertices']
    truth = []
    for row in rows:
        body = plans[row['episode_id']]['person_pose_world']
        base = row['base_pose_world']
        world = (transform(vertices, body) - base[:3]) @ rotation(base[3])
        truth.append((world[:, :2].min(axis=0) + world[:, :2].max(axis=0)) / 2)
    truth = np.asarray(truth)
    with np.load(HERE / 'occlusion_refinement/mean_depth_geometry/legs_predictions.npz',
                 allow_pickle=False) as reference:
        np.testing.assert_array_equal(ids, reference['episode_id'])
        np.testing.assert_allclose(truth, reference['true_xy'], atol=1e-8, rtol=0)
    for training_file in ('wide_reference.npz', 'dataset119.npz'):
        with np.load(TRAIN / training_file, allow_pickle=False) as training:
            mask = training['split'] == 'train'
            assert not np.isin(ids, training['episode_id'][mask]).any()
            assert not np.isin([r['split_group'] for r in plans.values()],
                               training['split_group'][mask]).any()
    return rows, inputs, truth, groups


def box_inputs():
    audit = json.loads((BOX_REPLAY / 'replay_audit.json').read_text(encoding='utf-8'))
    assert audit['yolo_sha256'] == EXPECTED
    data = load(BOX_REPLAY / 'replay.npz')
    rows = [r for r in read_jsonl(HERE / 'dynamic_results/frames.jsonl') if r['clip_id'] == CLIP]
    ids = [r['episode_id'] for r in rows]
    observed = audit['detections']
    assert len(ids) == 44
    np.testing.assert_array_equal(ids, data['episode_id'])
    np.testing.assert_array_equal(ids, [obs['episode_id'] for obs in observed])
    inputs = [(obs, HERE / row['depth_packet']) for row, obs in zip(rows, observed, strict=True)]
    occluded = data['visible_area_ratio'] < .98
    assert int(occluded.sum()) == 19
    groups = dict(all=np.ones(44, dtype=bool), occluded=occluded, near_clear=~occluded)
    return rows, inputs, data['ground_truth_xy'], groups


def run(bundle):
    rows, inputs, truth, groups = bundle
    predictions, diagnostics = estimate(inputs)
    ids = np.asarray([r['episode_id'] for r in rows])
    xy = np.linalg.norm(truth, axis=1)
    report = summarize(predictions, truth, groups, diagnostics)
    for name, subset in groups.items():
        report[name]['ground_range_m'] = [float(xy[subset].min()), float(xy[subset].max())]
        report[name]['detected'] = sum(obs is not None for flag, (obs, _) in zip(subset, inputs, strict=True) if flag)
    return ids, report, predictions, diagnostics


def main():
    torch.set_num_threads(2)
    OUT.mkdir(parents=True, exist_ok=True)
    results = {}
    for name, data in [('legs', leg_inputs()), ('box', box_inputs())]:
        ids, report, predictions, diagnostics = run(data)
        if name == 'box':
            archived = load(BOX_GATE / 'predictions.npz')
            np.testing.assert_array_equal(ids, archived['episode_id'])
            np.testing.assert_array_equal(diagnostics['gate'], archived['gate'])
            np.testing.assert_allclose(predictions['MLP_B'], archived['adaptive'], atol=1e-6, rtol=0)
        results[name] = report
        np.savez_compressed(OUT / (name + '_predictions.npz'), episode_id=ids, truth=data[2],
                            **predictions, **diagnostics)
        for group, record in report.items():
            print(name, group, 'frames', record['frames'], 'detected', record['detected'],
                  'gate', record['gate_on'], 'predicted / distance MAE cm / mean XY cm / within 25cm',
                  {method: [round(row['mean'][key] * (100 if key.endswith('_m') else 1), 2)
                            if key in row['mean'] else None
                            for key in ('predicted', 'distance_mae_m', 'mean_planar_error_m', 'xy_within_25cm')]
                   for method, row in record['all'].items()})
    report = dict(yolo_sha256=EXPECTED, seeds=list(SEEDS),
                  truth='Horizontal full mesh bounds center in base_link',
                  head_comparison='XY projection of CV3 head_point scored as a proxy for the mesh center',
                  single_person_selection='Sole detection or missing, no ground-truth association for inference',
                  leg_training_audit='No exact episode or split-group overlaps with MLP-B fit archives',
                  results=results)
    (OUT / 'metrics.json').write_text(json.dumps(report, indent=2, allow_nan=False), encoding='utf-8')


if __name__ == '__main__':
    main()


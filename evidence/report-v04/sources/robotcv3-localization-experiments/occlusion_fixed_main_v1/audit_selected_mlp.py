"""Audit the selected MLP-B on archived crossings and measure its CPU cost."""

import json
import platform
from time import perf_counter_ns

import numpy as np
import torch

from compare_box_crossing_versions import checkpoints
from keypoint_distance import measure_head, measure_leg_center
from prepare import extract
from render_laser import CAMERA, CONFIG, HERE, predict, read_jsonl
from replay_box_crossing_rgbd import CLIP
from replay_mlp_occlusion_gate import DEST as GATE_REPLAY, HEAD_FALLBACK, gate_features
from spatial_ratio_experiment import SEEDS
from train import LocalizationMLP, standardize
from train_near import load

DEST = GATE_REPLAY / 'extended_audit'
METHODS = ('plain_mlp', 'conditional_mlp', 'head_point', 'leg_center', 'keypoint_mean')
CPU_THREADS = 2


def raw_geometry(rows, table):
    """Replay the same person selection for every method."""
    source = np.full(len(rows), 'no_matched_pose', dtype='<U48')
    head = np.full((len(rows), 2), np.nan)
    leg = np.full_like(head, np.nan)
    benchmark_frames = []
    for i, row in enumerate(rows):
        index = row['selected_index']
        if index is None:
            continue
        obs = row['detections'][index]
        pose = np.asarray(obs['keypoints_uvc'], dtype=np.float64)
        box = np.asarray(obs['box_xyxy'], dtype=np.float64)
        with np.load(HERE / row['depth_packet'], allow_pickle=False) as packet:
            depth, intrinsics = packet['depth_m'], packet['k']
        x0, y0, x1, y1 = box
        keys = [(j + 1, *value) for j, value in enumerate(pose)]
        kwargs = dict(threshold=CONFIG['keypoint_threshold'], camera=CAMERA)
        result = measure_leg_center(depth, keys, intrinsics, (x0 + x1) / 2, (y0 + y1) / 2, **kwargs)
        source[i] = result.get('range_source', 'insufficient_depth')
        if result['valid']:
            leg[i] = [result['position_m'][axis] for axis in 'xy']
        result = measure_head(depth, keys, intrinsics, **kwargs)
        if result['valid']:
            head[i] = [result['position_m'][axis] for axis in 'xy']
        if row['clip_id'] == CLIP:
            benchmark_frames.append((pose, box, keys, depth, intrinsics, source[i], i))
    np.testing.assert_allclose(leg, table['leg_center_xy'], atol=1e-7, rtol=0, equal_nan=True)
    return source, head, leg, benchmark_frames


def metrics(estimated_xy, truth, selection):
    observed = np.isfinite(estimated_xy).all(axis=2)
    measured = observed & selection
    difference = estimated_xy - truth
    planar = np.linalg.norm(difference, axis=-1)
    radial = np.abs(np.linalg.norm(estimated_xy, axis=-1) - np.linalg.norm(truth, axis=-1))
    predicted_counts = measured.sum(axis=1)
    result = dict(frames=int(selection.sum()), predicted_counts=predicted_counts.tolist(),
                  within_25cm_counts=(measured & (planar <= .25)).sum(axis=1).tolist())
    if predicted_counts.min() > 0:
        selected_xy = [planar[i, mask] for i, mask in enumerate(measured)]
        selected_range = [radial[i, mask] for i, mask in enumerate(measured)]
        result.update(
            range_mae_cm=float(100 * np.mean([np.mean(e) for e in selected_range])),
            xy_mean_cm=float(100 * np.mean([np.mean(e) for e in selected_xy])),
            xy_p95_cm=float(100 * np.mean([np.quantile(e, .95) for e in selected_xy])),
        )
    return result


def summarise(xy, truth, groups, gate):
    available = {name: np.isfinite(p).all(axis=(0, 2)) for name, p in xy.items()}
    scores = {}
    for group, selected in groups.items():
        report = dict(gate_on=int((gate & selected).sum()), frames=int(selected.sum()),
                      all={name: metrics(xy[name], truth, selected) for name in METHODS})
        for baseline in ('head_point', 'leg_center', 'keypoint_mean'):
            paired = selected & available['conditional_mlp'] & available[baseline]
            report[baseline + '_paired'] = {
                method: metrics(xy[method], truth, paired)
                for method in ('conditional_mlp', baseline)
            }
        scores[group] = report
    return scores


def benchmark(benchmark_frames, checkpoint, table, original_predictions, gated_predictions):
    """Batch-one process timing after the YOLO pose and registered depth are available."""
    saved = torch.load(checkpoint, map_location='cpu', weights_only=True)
    model = LocalizationMLP(saved['widths']).eval()
    model.load_state_dict(saved['state_dict'])
    scaler = {name: value.numpy() for name, value in saved['scaler'].items()}
    weights_n = sum(parameter.numel() for parameter in model.parameters())
    weights_bytes = sum(parameter.numel() * parameter.element_size() for parameter in model.parameters())
    reference = torch.from_numpy(np.zeros((1, 119), np.float32))
    kwargs = dict(threshold=CONFIG['keypoint_threshold'], camera=CAMERA)

    def infer(features, uv):
        x = standardize(features, uv, **scaler)
        return model(torch.from_numpy(x))

    samples = {label: [] for label in ('torch_forward', 'original_post_yolo', 'conditional_post_yolo', 'head_point',
                                       'leg_center')}
    errors = []
    with torch.inference_mode():
        for repeat in range(23):
            for pose, box, keys, depth, intrinsics, source, index in benchmark_frames:
                x0, y0, x1, y1 = box
                center = (x0 + x1) / 2, (y0 + y1) / 2
                start = perf_counter_ns()
                model(reference)
                forward_ns = perf_counter_ns() - start
                start = perf_counter_ns()
                features, uv, _ = extract(pose, depth, intrinsics, CAMERA, CONFIG['keypoint_threshold'],
                                          (CONFIG['near_m'], CONFIG['far_m']))
                original = infer(features.reshape(1, -1), uv[None]).numpy()
                original_ns = perf_counter_ns() - start
                start = perf_counter_ns()
                features, uv, _ = extract(pose, depth, intrinsics, CAMERA, CONFIG['keypoint_threshold'],
                                          (CONFIG['near_m'], CONFIG['far_m']))
                geometry = measure_leg_center(depth, keys, intrinsics, *center, **kwargs)
                actual_source = geometry.get('range_source', 'insufficient_depth')
                gated, gated_uv, _, _ = gate_features(features.reshape(1, -1), uv[None],
                                                      np.asarray([actual_source]))
                conditional = infer(gated, gated_uv).numpy()
                conditional_ns = perf_counter_ns() - start
                start = perf_counter_ns()
                measure_head(depth, keys, intrinsics, **kwargs)
                head_ns = perf_counter_ns() - start
                start = perf_counter_ns()
                measure_leg_center(depth, keys, intrinsics, *center, **kwargs)
                leg_ns = perf_counter_ns() - start
                if repeat == 0:
                    assert source == actual_source
                    np.testing.assert_allclose(features.reshape(-1), table['features'][index], atol=1e-6, rtol=0)
                    errors.append(max(float(np.max(np.abs(original[0] - original_predictions[index]))),
                                      float(np.max(np.abs(conditional[0] - gated_predictions[index])))))
                if repeat >= 3:
                    for key, value in zip(samples, (forward_ns, original_ns, conditional_ns, head_ns, leg_ns),
                                          strict=True):
                        samples[key].append(value / 1e6)
    assert max(errors) <= 3e-6
    return dict(processor=platform.processor(), platform=platform.platform(), torch=str(torch.__version__),
                threads=CPU_THREADS, frames=len(benchmark_frames), warmup_repeats=3, timed_repeats=20,
                trainable_parameters=weights_n, parameter_bytes_fp32=weights_bytes,
                checkpoint_bytes=checkpoint.stat().st_size,
                timing_ms={key: dict(samples=len(value), median=float(np.median(value)),
                                     p95=float(np.quantile(value, .95))) for key, value in samples.items()})


def main():
    torch.set_num_threads(CPU_THREADS)
    DEST.mkdir(exist_ok=True)
    rows = read_jsonl(HERE / 'dynamic_results/frames.jsonl')
    table = load(HERE / 'dynamic_results/dataset119.npz')
    np.testing.assert_array_equal(table['episode_id'], [row['episode_id'] for row in rows])
    assert table['position_reference'].item() == 'full_mesh_base_link_xy_bounds_center'
    assert len(rows) == 352
    sources, head, leg, timings = raw_geometry(rows, table)
    features, uv, gate, _ = gate_features(table['features'], table['uv_valid'], sources)
    checkpoints_list = checkpoints()['original']
    plain = np.array([predict(p, table['features'], table['uv_valid'], table['usable']) for p in checkpoints_list])
    conditional = np.array([predict(p, features, uv, table['usable']) for p in checkpoints_list])
    assert np.array_equal(np.isfinite(plain), np.isfinite(conditional))
    np.testing.assert_allclose(plain[:, ~gate], conditional[:, ~gate], atol=1e-6, rtol=0, equal_nan=True)
    report_clip = load(GATE_REPLAY / 'predictions.npz')
    same_clip = np.asarray([row['clip_id'] == CLIP for row in rows])
    np.testing.assert_array_equal(table['episode_id'][same_clip], report_clip['episode_id'])
    np.testing.assert_array_equal(gate[same_clip], report_clip['gate'])
    np.testing.assert_allclose(plain[:, same_clip], report_clip['original'], atol=1e-5, rtol=1e-5)
    np.testing.assert_allclose(conditional[:, same_clip], report_clip['adaptive'], atol=1e-5, rtol=1e-5)
    box = np.array(['-box-' in row['clip_id'] for row in rows])
    occluded = table['visible_area_ratio'] < .98
    groups = dict(clip44=same_clip, clip19=same_clip & occluded, clip25=same_clip & ~occluded,
                  physical_dynamic_all=np.ones(len(rows), bool), box_occluded=occluded & box,
                  person_occluded=occluded & ~box, near_clear=~occluded)
    xy = dict(plain_mlp=plain, conditional_mlp=conditional, head_point=head[None, :],
              leg_center=leg[None, :], keypoint_mean=table['keypoint_mean_xy'][None, :])
    scores = summarise(xy, table['ground_truth_xy'], groups, gate)
    elapsed = benchmark(timings, checkpoints_list[0], table, plain[0], conditional[0])
    (DEST/'metrics.json').write_text(json.dumps(dict(datasets=scores, cpu=elapsed, seeds=SEEDS,
        provenance='Real Gazebo stereo captures, archived offline matching to one target per frame; '
                   'only pose and stereo used in gate'), indent=2, allow_nan=False), encoding='utf-8')
    for group, report in scores.items():
        print(group, 'frames=', report['frames'], 'gate=', report['gate_on'], report['all'], flush=True)
        print('paired head', report['head_point_paired'], flush=True)
    print('CPU', elapsed, flush=True)


if __name__ == '__main__':
    main()


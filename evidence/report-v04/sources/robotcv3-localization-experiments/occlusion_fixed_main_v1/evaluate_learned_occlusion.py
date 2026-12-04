"""Replay three frozen CV3 release models from their exact held-out observations."""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np
from PIL import Image
import torch

from audit_selected_mlp import raw_geometry
from compare_box_crossing_versions import box_mask, checkpoints, mark_truth
from render_depth_input_nodes import BACKGROUND, NO_DEPTH, REMOVED, USED, draw_pose, draw_text
from render_laser import HERE, ROOT, predict, project, read_jsonl, render
from replay_box_crossing_rgbd import CLIP, DEST as BOX_REPLAY
from replay_extended_physical_occlusion import ARCHIVE as PHYSICAL_BASELINE, static_subsets
from replay_mlp_occlusion_gate import DEST as BOX_BASELINE, gate_features
from selected_gate_range_replay import DEST as RANGE_BASELINE
from spatial_ratio_experiment import SEEDS
from train_near import load

RELEASE = ROOT / 'mlp119/learned_occlusion_v1'
WIDTH = 119
MEASURES = ('range_mae_cm', 'xy_mean_cm', 'xy_p95_cm')
MODELS = ('original_no_gate', 'original_conditional', 'raw_clear', 'learned_raw')


def score(xy, truth, selected):
    planar = np.linalg.norm(xy - truth, axis=-1)
    distance = np.abs(np.linalg.norm(xy, axis=-1) - np.linalg.norm(truth, axis=-1))
    runs = []
    for beta, alpha in zip(planar, distance, strict=True):
        use = selected & np.isfinite(beta)
        n = int(use.sum())
        row = dict(outputs=n, within_25cm=int((beta[use] <= .25).sum()))
        if n:
            row.update(range_mae_cm=100 * float(alpha[use].mean()),
                       xy_mean_cm=100 * float(beta[use].mean()),
                       xy_p95_cm=100 * float(np.quantile(beta[use], .95)))
        runs.append(row)
    averaged = {key: float(np.mean([row[key] for row in runs]))
                for key in runs[0] if all(key in row for row in runs)}
    return dict(average=averaged, per_seed=runs)


def summarize(predictions, truth, groups):
    """Count outputs and score both coverage and same-frame paired localization errors."""
    available = np.logical_and.reduce([np.isfinite(xy).all(axis=(0, 2)) for xy in predictions.values()])
    report = {}
    for name, mask in groups.items():
        paired = mask & available
        report[name] = dict(frames=int(mask.sum()), common_frames=int(paired.sum()),
                            all={m: score(xy, truth, mask) for m, xy in predictions.items()},
                            paired={m: score(xy, truth, paired) for m, xy in predictions.items()})
        print(name, 'n=', int(mask.sum()), 'common=', int(paired.sum()), flush=True)
        for estimator, entry in report[name]['all'].items():
            stats = entry['average']
            print(' ', estimator, 'outputs', stats['outputs'], 'within25', stats['within_25cm'],
                  'range, XY, P95 cm:', [round(stats[k], 2) if k in stats else None for k in MEASURES], flush=True)
    return report


def infer_release(raw, ids, truth, models):
    # The learned branch is evaluated directly from the feature producer output.
    np.testing.assert_array_equal(raw['episode_id'], ids)
    np.testing.assert_allclose(raw['ground_truth_xy'], truth, atol=1e-7, rtol=0)
    assert raw['features'].shape == (len(ids), WIDTH)
    assert raw['uv_valid'].shape == (len(ids), 17)
    assert raw['usable'].shape == (len(ids),)
    args = (raw['features'], raw['uv_valid'], raw['usable'])
    xy = np.stack([predict(model, *args) for model in models])
    assert np.array_equal(np.isfinite(xy).all(2), np.broadcast_to(raw['usable'], xy.shape[:2]))
    return xy


def align(raw, ids):
    """Preserve reference cohort order even if the raw archive also includes train rows."""
    lookup = {episode: i for i, episode in enumerate(raw['episode_id'])}
    assert len(lookup) == len(raw['episode_id'])
    selection = np.array([lookup[key] for key in ids])
    return {key: raw[key][selection] for key in ('episode_id', 'ground_truth_xy', 'features', 'uv_valid', 'usable')}


def report_range(name, raw, models, output):
    old = load(RANGE_BASELINE / f'{name}_predictions.npz')
    truth = old['ground_xy']
    selected = align(raw, old['episode_id'])
    clear, learned = (infer_release(selected, old['episode_id'], truth, paths) for paths in models)
    d = old['ground_radius_m']
    x = old['camera_forward_m']
    groups = {f'{name}_all': np.ones(len(d), bool)}
    if name == 'near':
        assert len(d) == 324
        groups.update(near_085_120=(x >= .85) & (x < 1.20), near_natural_crop=old['natural_crop'])
    else:
        assert len(d) == 2898
        groups.update(wide_400_550=(d >= 4) & (d < 5.5), wide_550_plus=(d >= 5.5))
    result = dict(zip(MODELS, (old['original'], old['adaptive'], clear, learned), strict=True))
    metrics = summarize(result, truth, groups)
    np.savez_compressed(output / f'{name}_predictions.npz', episode_id=old['episode_id'], truth=truth,
                        camera_forward_m=x, ground_radius_m=d, prior_gate=old['gate'], **result)
    return metrics


def baseline_for_dynamic(rows, data, reference_mask):
    # Recompute the legacy branch on the stored YOLO/RGB-D observations, plus
    # validate the historical reference clip before comparing against it.
    sources, _, _, _ = raw_geometry(rows, data)
    selected, uv, gate, masked = gate_features(data['features'], data['uv_valid'], sources)
    usable = data['usable']
    original = checkpoints()['original']
    plain = np.stack([predict(p, data['features'], data['uv_valid'], usable) for p in original])
    conditional = np.stack([predict(p, selected, uv, usable) for p in original])
    archive = load(BOX_BASELINE / 'predictions.npz')
    np.testing.assert_array_equal(archive['episode_id'], data['episode_id'][reference_mask])
    np.testing.assert_array_equal(archive['gate'], gate[reference_mask])
    np.testing.assert_array_equal(archive['masked'], masked[reference_mask])
    np.testing.assert_allclose(archive['original'], plain[:, reference_mask], atol=1e-5, rtol=0)
    np.testing.assert_allclose(archive['adaptive'], conditional[:, reference_mask], atol=1e-5, rtol=0)
    plain[:, reference_mask] = archive['original']
    conditional[:, reference_mask] = archive['adaptive']
    return plain, conditional, selected, gate, masked


def render_box(output, rows, box_truth, old_xy, new_xy, old_depth, new_depth, masked, gate):
    audit = json.loads((BOX_REPLAY / 'replay_audit.json').read_text(encoding='utf-8'))
    np.testing.assert_array_equal([r['episode_id'] for r in rows],
                                  [r['episode_id'] for r in audit['detections']])
    peak = int(np.argmin([r['visible_area_ratio'] for r in rows]))
    assert len(rows) == 44 and peak == 15
    frames = []
    for i, (row, detection) in enumerate(zip(rows, audit['detections'], strict=True)):
        source = cv2.imread(str(HERE / row['image_path']))
        coords = np.asarray(detection['keypoints_uvc'])[:, :2]
        with np.load(HERE / row['depth_packet'], allow_pickle=False) as packet:
            uv, _ = project(np.asarray([[*box_truth[i], 0.]]), packet['k'])
        ground = np.rint(uv[0]).astype(int)
        panels = []
        truth_range = np.linalg.norm(box_truth[i])
        for title, xy, depth, hidden in [
                ('Original MLP-B / manual conditional gate', old_xy[i], old_depth[i], masked[i]),
                ('Learned occlusion / raw input', new_xy[i], new_depth[i], np.zeros(17, bool))]:
            rendered, _ = render(row, xy, occluder_mask=box_mask(source))
            colors = [REMOVED if drop else USED if z else NO_DEPTH for z, drop in zip(depth, hidden, strict=True)]
            draw_pose(rendered, coords, colors, radius=3, used=depth)
            mark_truth(rendered, ground)
            cv2.rectangle(rendered, (0, 0), (639, 33), BACKGROUND, -1)
            draw_text(rendered, title, 11, 23, .57)
            footer = np.full((68, 640, 3), BACKGROUND, dtype=np.uint8)
            error = 100 * np.linalg.norm(xy - box_truth[i])
            note = 'not available' if not np.isfinite(error) else f'{error:.1f} cm  |  Range {np.linalg.norm(xy):.2f} m'
            draw_text(footer, f'XY error {note}', 11, 24, .60)
            gated = f' | Gate {"ON" if gate[i] else "OFF"}' if 'manual' in title else ' | All YOLO joints retained'
            draw_text(footer, f'Frame {i+1:02d} | True range {truth_range:.2f} m | {depth.sum()}/17 with depth{gated}',
                      11, 53, .44)
            panels.append(np.vstack((rendered, footer)))
        figure = np.hstack(panels)
        frames.append(Image.fromarray(cv2.cvtColor(figure, cv2.COLOR_BGR2RGB)))
        if i == peak:
            assert cv2.imwrite(str(output / 'moving_box_peak_seed42.png'), figure)
    frames[0].save(output / 'moving_box_comparison_seed42.gif', save_all=True, append_images=frames[1:],
                   duration=100, loop=0, disposal=2, optimize=True)
    with Image.open(output / 'moving_box_comparison_seed42.gif') as gif:
        assert gif.n_frames == 44


def report_dynamic(raw, models, output, make_render):
    rows = read_jsonl(HERE / 'dynamic_results/frames.jsonl')
    data = load(HERE / 'dynamic_results/dataset119.npz')
    ids, truth = data['episode_id'], data['ground_truth_xy']
    np.testing.assert_array_equal(ids, [row['episode_id'] for row in rows])
    clip = np.array([row['clip_id'] == CLIP for row in rows])
    box = np.array(['-box-' in row['clip_id'] for row in rows])
    hidden = data['visible_area_ratio'] < .98
    assert len(ids) == 352 and clip.sum() == 44 and (clip & hidden).sum() == 19
    plain, conditional, legacy_features, gate, masked = baseline_for_dynamic(rows, data, clip)
    selected = align(raw, ids)
    clear, learned = (infer_release(selected, ids, truth, paths) for paths in models)
    groups = dict(dynamic_all=np.ones(len(ids), bool), dynamic_other_308=~clip,
                  box_reference_44=clip, box_reference_occluded_19=clip & hidden,
                  box_reference_near_clear_25=clip & ~hidden, box_reference_prior_gate_13=clip & gate,
                  box_all_occluded=box & hidden, box_other_occluded=box & hidden & ~clip,
                  person_occluded=~box & hidden, dynamic_near_clear=~hidden)
    result = dict(zip(MODELS, (plain, conditional, clear, learned), strict=True))
    report = summarize(result, truth, groups)
    np.savez_compressed(output / 'dynamic_predictions.npz', episode_id=ids, truth=truth, prior_gate=gate, **result)
    if make_render:
        legacy_depth = legacy_features.reshape(-1, 17, 7)[:, :, 6] == 1
        raw_depth = selected['features'].reshape(-1, 17, 7)[:, :, 6] == 1
        render_box(output, [row for row, selected in zip(rows, clip, strict=True) if selected],
                   truth[clip], conditional[0, clip], learned[0, clip], legacy_depth[clip],
                   raw_depth[clip], masked[clip], gate[clip])
    return report


def report_static(raw, models, output):
    data = load(HERE / 'results/dataset119.npz')
    dyn = load(HERE / 'dynamic_results/dataset119.npz')
    old = load(PHYSICAL_BASELINE / 'static_predictions.npz')
    ids, truth = data['episode_id'], data['ground_truth_xy']
    np.testing.assert_array_equal(ids, old['episode_id'])
    known = np.isin(data['split_group'], np.unique(dyn['split_group']))
    groups = static_subsets()
    group = groups['static_test_all']
    independent = group & ~known
    assert group.sum() == 96 and independent.sum() == 80
    groups['static_test_independent_80'] = independent
    groups['static_test_independent_partially_visible'] = independent & groups['static_test_partially_visible']
    selected = align(raw, ids[group])
    adapted = []
    for paths in models:
        xy = np.full_like(old['conditional'], np.nan)
        xy[:, group] = infer_release(selected, ids[group], truth[group], paths)
        adapted.append(xy)
    result = dict(zip(MODELS, (old['original'], old['conditional'], *adapted), strict=True))
    report = summarize(result, truth, groups)
    np.savez_compressed(output / 'static_predictions.npz', episode_id=ids[group], truth=truth[group],
                        prior_gate=old['gate'][group],
                        **{name: values[:, group] for name, values in result.items()})
    return report


def report_legs(models, output):
    from eval_gate_legs_head import LEG_BENCHMARK, OUT as LEG_BASELINE, leg_inputs
    from prepare import CameraMount, extract
    from raw_observed_depth import rebuild_features

    rows, inputs, truth, groups = leg_inputs()
    config = json.loads((LEG_BENCHMARK.parent / 'experiment.json').read_text(encoding='utf-8-sig'))['camera']
    camera = CameraMount(config['origin_base_m'], config.get('rpy_deg', (0., 0., 0.)))
    limits = config['near_m'], config['far_m']
    ids = np.asarray([row['episode_id'] for row in rows])
    features, coords, usable = [], [], []
    for obs, path in inputs:
        pose = None if obs is None else obs['keypoints_uvc']
        with np.load(path, allow_pickle=False) as packet:
            z, k = packet['depth_m'], packet['k']
        x, uv, pose_valid = extract(pose, z, k, camera, config['keypoint_threshold'], limits)
        features.append(rebuild_features(x.ravel(), uv, z, k, camera, limits))
        coords.append(uv)
        usable.append(pose_valid.any())
    old = load(LEG_BASELINE / 'legs_predictions.npz')
    np.testing.assert_array_equal(old['episode_id'], ids)
    np.testing.assert_array_equal(old['usable'], usable)
    np.testing.assert_allclose(old['truth'], truth, atol=1e-8, rtol=0)
    raw = dict(episode_id=ids, ground_truth_xy=truth, features=np.asarray(features),
               uv_valid=np.asarray(coords), usable=np.asarray(usable))
    clear, learned = (infer_release(raw, ids, truth, paths) for paths in models)
    result = dict(zip(MODELS, (old['MLP_B_original_input'], old['MLP_B'], clear, learned), strict=True))
    report = summarize(result, truth, groups)
    np.savez_compressed(output / 'legs_predictions.npz', episode_id=ids, truth=truth, **result)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--release', type=Path, default=RELEASE)
    parser.add_argument('--no-render', action='store_true')
    parser.add_argument('--legs', action='store_true')
    args = parser.parse_args()
    torch.set_num_threads(2)
    cv2.setNumThreads(1)
    new_models = [[args.release / f'{name}_{seed}.pt' for seed in SEEDS] for name in ('raw_clear', 'learned')]
    missing = [p for group in new_models for p in group if not p.is_file()]
    if missing:
        parser.error(f'Missing learned checkpoints: {missing}')
    output = args.release / 'evaluation'
    output.mkdir(exist_ok=True)
    reports = {}
    for name in ('near', 'wide', 'static', 'dynamic'):
        raw = load(args.release / f'{name}_raw.npz')
        if name in ('near', 'wide'):
            reports[name] = report_range(name, raw, new_models, output)
        elif name == 'static':
            reports[name] = report_static(raw, new_models, output)
        else:
            reports[name] = report_dynamic(raw, new_models, output, not args.no_render)
    if args.legs:
        reports['legs'] = report_legs(new_models, output)
    payload = dict(seed_order=SEEDS, new_input='raw feature cache passed directly to the 119-dimensional MLP',
                   baselines='original features; same original model with the previously published manual gate',
                   control='raw_clear uses the same input representation but was trained without physical draws',
                   coverage='uses the archived usable frame flag, unchanged from the original evaluation protocol',
                   ground_truth='full mesh base-link XY center; used only for evaluation',
                   scene_provenance='Original held-out Gazebo archives with archived target association',
                   datasets=reports)
    (output / 'metrics.json').write_text(json.dumps(payload, indent=2, allow_nan=False), encoding='utf-8')


if __name__ == '__main__':
    main()


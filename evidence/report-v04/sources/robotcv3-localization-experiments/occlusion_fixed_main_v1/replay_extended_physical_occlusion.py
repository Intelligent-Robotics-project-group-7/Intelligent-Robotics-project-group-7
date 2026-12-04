"""Evaluate the selected observable gate on stored physical Gazebo occlusions.

Offline target association and mesh-center labels are inherited from the capture
archive. The gate and XY inference use only the target's RGB-D observation.
"""

import argparse
from collections import Counter
from functools import lru_cache
import json
from pathlib import Path

import numpy as np
import torch

from compare_box_crossing_versions import checkpoints
from compare_body_center_distance import evaluate
from replay_mlp_occlusion_gate import body_depth_source, gate_features
from render_laser import HERE, predict, read_jsonl
from spatial_ratio_experiment import SEEDS
from train_near import OUT, ROOT, load

ARCHIVE = HERE / 'localization_laser' / 'extended_physical_occlusion_replay'
REFERENCE_CLIP = 'dynamic-38-box-+1'


def evaluate_group(truth, outputs, selection, gate, groups):
    common = selection.copy()
    for xy in outputs.values():
        common &= np.isfinite(xy).all(axis=(0, 2))
    result = {
        'frames': int(selection.sum()),
        'pose_groups': int(np.unique(groups[selection]).size),
        'matched_all_methods': int(common.sum()),
        'gate_on': int((selection & gate).sum()),
    }
    for method, runs in outputs.items():
        result[method] = {}
        for cohort, mask in [('all', selection), ('matched_all', common)]:
            per_seed = [evaluate(xy, truth, mask) for xy in runs]
            average = {key: float(np.mean([m[key] for m in per_seed]))
                       for key in per_seed[0] if key.endswith('_m')}
            result[method][cohort] = dict(mean=average, per_seed=per_seed,
                                          predicted=per_seed[0]['predicted'])
            assert all(m['predicted'] == per_seed[0]['predicted'] for m in per_seed)
    return result


def replay(archive, subsets):
    src = HERE / archive
    rows = read_jsonl(src / 'frames.jsonl')
    data = load(src / 'dataset119.npz')
    np.testing.assert_array_equal(data['episode_id'], [r['episode_id'] for r in rows])
    assert str(data['position_reference']) == 'full_mesh_base_link_xy_bounds_center'
    union = np.logical_or.reduce(list(subsets.values()))
    sources = np.full(len(rows), 'unused', dtype='<U40')
    for i in np.flatnonzero(union):
        row = rows[i]
        idx = row['selected_index']
        if idx is None:
            sources[i] = 'no_confirmed_target'
            continue
        detection = row['detections'][idx]
        with np.load(HERE / row['depth_packet'], allow_pickle=False) as packet:
            assert np.isfinite(packet['k']).all()
            sources[i] = body_depth_source(detection['keypoints_uvc'], detection['box_xyxy'],
                                           packet['depth_m'], packet['k'])
    features, uv, gate, removed = gate_features(data['features'], data['uv_valid'], sources)

    def infer(inputs, uv_valid):
        return np.stack([predict(p, inputs, uv_valid, data['usable'] & union)
                         for p in checkpoints()['original']])

    original, conditional = infer(data['features'], data['uv_valid']), infer(features, uv)
    np.testing.assert_allclose(conditional[:, ~gate], original[:, ~gate], atol=1e-6, rtol=0)
    assert not (gate & ~data['usable']).any()
    outputs = {'original': original, 'conditional': conditional,
               'leg_center': np.asarray([data['leg_center_xy']]),
               'keypoint_mean': np.asarray([data['keypoint_mean_xy']])}
    truth = data['ground_truth_xy']
    report = {name: evaluate_group(truth, outputs, mask, gate, data['split_group'])
              for name, mask in subsets.items()}
    audit_data = dict(episode_id=data['episode_id'], gate=gate, range_source=sources,
                      masked=removed, **outputs)
    return report, audit_data


def dynamic_subsets():
    rows = read_jsonl(HERE / 'dynamic_results' / 'frames.jsonl')
    clip = np.asarray([r['clip_id'] for r in rows])
    visible = np.asarray([r['visible_area_ratio'] for r in rows])
    box = np.array(['-box-' in c for c in clip])
    other = ~box
    occluded = (visible > 0) & (visible < .98)
    distinct = clip != REFERENCE_CLIP
    split_test = np.asarray([r['split'] == 'test' for r in rows])
    return {
        'box_occluded_reference': occluded & ~distinct,
        'box_occluded_three_other_clips': occluded & box & distinct,
        'box_occluded_other_target_pose': occluded & box & split_test,
        'person_occluded_all_four_clips': occluded & other,
        'person_occluded_other_target_pose': occluded & other & split_test,
        'largely_clear_other_clips': (visible >= .98) & distinct,
        'box_all_other_clips': box & distinct,
        'person_all_four_clips': other,
    }


def static_subsets():
    rows = read_jsonl(HERE / 'results' / 'frames.jsonl')
    mode = np.asarray([r['mode'] for r in rows])
    visible = np.asarray([r['visible_area_ratio'] for r in rows])
    test = np.asarray([r['split'] == 'test' for r in rows])
    occluded = (visible > 0) & (visible < .98)
    person = np.array([name.startswith('person_') for name in mode])
    return {
        'static_test_all': test,
        'static_test_partially_visible': test & occluded,
        'static_test_furniture_wall_upper_and_lower': test & occluded & ~person,
        'static_test_person_occluder': test & occluded & person,
        'static_test_fully_hidden': test & (visible <= 0),
        'static_test_clear_or_nearly_clear': test & (visible >= .98),
    }


def training_asset_inventory():
    @lru_cache(maxsize=None)
    def source_plans(path):
        return {row['episode_id']: row['asset'] for row in read_jsonl(path)}

    data = {}
    for subset, filename in [('wide', 'wide_reference.npz'), ('near', 'dataset119.npz')]:
        with np.load(OUT / filename, allow_pickle=False) as table:
            train = table['split'] == 'train'
            counts = Counter(source_plans((ROOT / path).parents[1] / 'plan.jsonl')[episode]
                             for episode, path in zip(table['episode_id'][train],
                                                      table['image_path'][train], strict=True))
        data[subset] = dict(counts)
    for name in ('stand', 'stand_scaled'):
        with np.load(ROOT / 'assets' / f'{name}.npz', allow_pickle=False) as asset:
            vertices = asset['vertices']
            data[name] = dict(vertices=len(vertices), bounds_extents_m=np.ptp(vertices, axis=0).tolist())
    provenance = json.loads((ROOT / 'assets' / 'provenance.json').read_text(encoding='utf-8'))
    data['source'] = {'asset': provenance['asset'], 'keyframe_index': provenance['keyframe_index'],
                      'credit': provenance['credit'], 'license': provenance['license']}
    for label, name in [('static', 'results'), ('moving', 'dynamic_results')]:
        plans = {row['episode_id']: row['asset'] for path in HERE.glob('*/frames/plan.jsonl')
                 for row in read_jsonl(path)}
        data[f'{label}_localization_targets'] = dict(Counter(
            plans[row['episode_id']] for row in read_jsonl(HERE / name / 'frames.jsonl')))
    return data


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', default=ARCHIVE, type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    torch.set_num_threads(2)
    report = {'seed_order': SEEDS,
              'target': 'one baked standing human asset',
              'identity_association': 'offline Gazebo matching for all methods',
              'asset_inventory': training_asset_inventory(),
              'metric_units': 'm'}
    for name, folders, masks in [('moving', 'dynamic_results', dynamic_subsets()),
                                 ('static', 'results', static_subsets())]:
        report[name], data = replay(folders, masks)
        np.savez_compressed(args.output / f'{name}_predictions.npz', **data)
        for cohort, result in report[name].items():
            print(cohort, f"{result['frames']} frames, {result['pose_groups']} poses, "
                  f"gate {result['gate_on']}, common {result['matched_all_methods']}:",
                  {method: [result[method]['all']['predicted'],
                            {metric: round(value * 100, 2)
                             for metric, value in result[method]['all']['mean'].items()
                             if metric in ('distance_mae_m', 'mean_planar_error_m')}]
                   for method in ('original', 'conditional', 'leg_center', 'keypoint_mean')})
    (args.output / 'metrics.json').write_text(
        json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf-8')


if __name__ == '__main__':
    main()


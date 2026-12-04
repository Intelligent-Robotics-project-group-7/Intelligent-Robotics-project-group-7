"""Summarize existing spatial-supplement models on the original holdouts."""

import json

import numpy as np
import torch
from matplotlib.figure import Figure

from compare_retrained import predict
from eval_spatial_model import build_cohorts
from eval_spatial_ratio import summarize, VERSIONS
from spatial_ratio_experiment import DEST as RATIO, OUT, SEEDS
from train_near import OUT as PRIOR, load, split_rows

DEST = OUT / 'final_comparison'
COLUMNS = ('range_mae_cm', 'y_mae_cm', 'xy_mean_cm', 'range_p95_cm', 'xy_p95_cm')


def errors(xy, truth):
    return np.linalg.norm(xy, axis=-1) - np.linalg.norm(truth, axis=1), xy - truth


def geometry_scores(mask, geometry, predictions, truth):
    common = mask & all_geometry_finite(geometry)
    report = {'frames': int(common.sum()), 'total': int(mask.sum()),
              'coverage': {key: int((mask & np.isfinite(xy).all(axis=1)).sum())
                           for key, xy in geometry.items()}}
    report.update(summarize(common, *errors(predictions, truth)))
    for method, xy in geometry.items():
        r, delta = errors(xy[None, None, :, :], truth)
        r, delta = r[0, 0, common], delta[0, 0, common]
        planar = np.linalg.norm(delta, axis=1)
        report[method] = dict(range_mae_cm=100 * abs(r).mean(), range_p95_cm=100 * np.quantile(abs(r), .95),
                              y_mae_cm=100 * abs(delta[:, 1]).mean(), xy_mean_cm=100 * planar.mean(),
                              xy_p95_cm=100 * np.quantile(planar, .95))
    return report


def all_geometry_finite(geometry):
    return np.logical_and.reduce([np.isfinite(xy).all(axis=1) for xy in geometry.values()])


def draw(scores):
    group_labels = {
        'all_test': 'All held-out frames',
        'near_all': 'Near holdout',
        'wide_all': 'Medium / far holdout',
        'left_4_5p5': 'Left, 4–5.5 m',
        'right_4_5p5_u384_512': 'Right, 4–5.5 m',
        'far_right_4_5p5': 'Far right, 4–5.5 m',
    }
    positions = np.arange(len(group_labels))
    labels = [f'{name}\n(n={scores[key]["n"]:,})' for key, name in group_labels.items()]
    fig = Figure(figsize=(13.4, 6.1), layout='constrained')
    axes = fig.subplots(1, 3, sharey=True)
    colors = ('#324c78', '#b75c24', '#0f766e')
    titles = ('Ground-distance MAE', 'Lateral Y MAE', 'Planar XY mean error')
    for ax, metric, title in zip(axes, COLUMNS[:3], titles, strict=True):
        for version, color, offset in zip(VERSIONS, colors, (-.23, 0, .23), strict=True):
            values = [scores[key][version][metric] for key in group_labels]
            means = [value['mean'] for value in values]
            y = positions + offset
            ax.barh(y, means, height=.19, color=color, alpha=.92, zorder=2)
            for yi, value in zip(y, means, strict=True):
                ax.text(value + .055, yi, f'{value:.2f}', va='center', fontsize=8, color='#263344')
        ax.set(title=title, xlabel='Error (cm)  ·  lower is better')
        ax.set_xlim(0, ax.get_xlim()[1] * 1.12)
        ax.grid(axis='x', alpha=.22, zorder=0)
        ax.spines[['top', 'right', 'left']].set_visible(False)
    axes[0].set_yticks(positions, labels)
    axes[0].invert_yaxis()
    fig.suptitle('Three MLP-B training sets on the same held-out frames', fontsize=15)
    fig.legend(axes[0].containers, ('Original training', '+1,440 poses, near share 26.72%',
               '+1,440 poses, near share 24.57%'), loc='outside lower center', ncols=3, frameon=False)
    fig.savefig(DEST / 'three_model_comparison.png', dpi=154)


def main():
    torch.set_num_threads(2)
    DEST.mkdir(exist_ok=True)
    wide, near = (load(PRIOR / name) for name in ('wide_reference.npz', 'dataset119.npz'))
    wide_mask, near_mask = (table['split'] == 'test' for table in (wide, near))
    assert (wide_mask.sum(), near_mask.sum()) == (2898, 324)
    fields = ('features', 'uv_valid', 'usable', 'episode_id', 'ground_truth_xy', 'raw_xy',
              'raw_valid', 'keypoint_mean_xy')
    test = {key: np.concatenate((wide[key][wide_mask], near[key][near_mask])) for key in fields}
    truth = test['ground_truth_xy']
    ids = test['episode_id']
    assert test['usable'].all() and len(set(ids)) == 3222
    exact = load(RATIO / 'paired_tests.npz')
    np.testing.assert_array_equal(ids[:2898], exact['episode_id'])
    np.testing.assert_array_equal(truth[:2898], exact['truth_xy'])
    np.testing.assert_array_equal(SEEDS, exact['seeds'])
    kwargs = {k: test[k] for k in ('features', 'uv_valid', 'usable')}
    checkpoints = (
        [PRIOR / 'wide_near.pt', *[OUT / f'baseline_{seed}.pt' for seed in SEEDS[1:]]],
        [OUT / f'spatial_{seed}.pt' for seed in SEEDS],
        [RATIO / f'ratio_{seed}.pt' for seed in SEEDS],
    )
    predictions = np.array([[predict(path, **kwargs) for path in paths] for paths in checkpoints])
    assert predictions.shape == (3, 3, 3222, 2) and np.isfinite(predictions).all()
    for replay, field in zip(predictions, ('original_xy', 'before_xy', 'after_xy'), strict=True):
        np.testing.assert_allclose(replay[:, :2898], exact[field], rtol=2e-6, atol=2e-6)
    masks, definition = build_cohorts(test, wide, near, wide_mask, near_mask)
    radius = np.linalg.norm(truth, axis=1)
    u = np.r_[exact['box_center_u_px'], np.full(324, np.nan)]
    far = (radius >= 4) & (radius < 5.5)
    right = (u >= 384) & (u < 512)
    masks.update({
        'left_4_5p5': far & (u < 256),
        'right_4_5p5_u384_512': far & right,
        'right_4_4p5': right & (radius >= 4) & (radius < 4.5),
        'right_4p5_5': right & (radius >= 4.5) & (radius < 5),
        'right_5_5p5': right & (radius >= 5) & (radius < 5.5),
        'far_right_4_5p5': far & (u >= 512) & (u < 640),
        'whole_right_4_5p5': far & (u >= 384) & (u < 640),
    })
    for lo, hi in zip((2.5, 3., 3.5, 4., 4.5, 5., 5.5), (3., 3.5, 4., 4.5, 5., 5.5, 6.6), strict=True):
        masks[f'wide_range_{lo:g}_{hi:g}'] = masks['wide_all'] & (radius >= lo) & (radius < hi)
    scores = {name: summarize(mask, *errors(predictions, truth)) for name, mask in masks.items() if mask.any()}
    geometry = {'leg_center': np.where(test['raw_valid'][:, None], test['raw_xy'], np.nan),
                'keypoint_mean': test['keypoint_mean_xy']}
    paired = {name: geometry_scores(masks[name], geometry, predictions, truth)
              for name in ('all_test', 'near_all', 'wide_all', 'right_4_5p5_u384_512', 'far_right_4_5p5')}
    summary = dict(seeds=SEEDS, near_share=(4536 / 18462, 5487 / 20536, 5046 / 20536),
                   training_unique_poses=(15438, 16878, 16878), train_draws=(18462, 20536, 20536),
                   wide_frames=2898, near_frames=324, versions=VERSIONS,
                   sparse_definition=definition, scores=scores, geometry_paired=paired)
    (DEST / 'metrics.json').write_text(json.dumps(summary, indent=2, allow_nan=False), encoding='utf-8')
    draw(scores)
    for group, result in scores.items():
        print(group, result['n'], [' '.join(f'{result[v][metric]["mean"]:.2f}' for v in VERSIONS)
                                   for metric in COLUMNS])
    for group, result in paired.items():
        print('GEOMETRY', group, result['frames'], result['coverage'],
              'range/XY', [(v, round(result[v]['range_mae_cm']['mean'], 2), round(result[v]['xy_mean_cm']['mean'], 2))
                           for v in VERSIONS] +
              [(v, round(result[v]['range_mae_cm'], 2), round(result[v]['xy_mean_cm'], 2)) for v in geometry])
    for group in ('near_all', 'wide_all', 'all_test'):
        for metric in ('range_mae_cm', 'xy_mean_cm'):
            print('SEEDS', group, metric, [[round(x, 2) for x in scores[group][v][metric]['per_seed']]
                                         for v in VERSIONS])


if __name__ == '__main__':
    main()


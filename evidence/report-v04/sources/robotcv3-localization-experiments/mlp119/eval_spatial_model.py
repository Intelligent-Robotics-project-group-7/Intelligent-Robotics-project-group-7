"""Compare the original and spatially supplemented MLP-B on unchanged test images."""

import json

import numpy as np
import torch
from matplotlib.figure import Figure

from compare_body_center_distance import evaluate
from compare_retrained import predict
from prepare import read_jsonl
from train_near import OUT as PREVIOUS, ROOT, load, split_rows

OUT = ROOT / 'mlp119/spatial_balance_v1'
SEEDS = (42, 43, 44)
DISTANCE = 'distance_mae_m'
MAIN_GROUPS = {
    'near_all': 'Near range',
    'wide_all': 'Medium/far range',
    'sparse_xy': 'Sparse XY cells',
    'wide_yaw_225_239': 'Medium/far · 225–239°',
}


def pose_metadata():
    records = {}
    for experiment in ('gaussian_20160', 'edge_retrain_B'):
        for row in read_jsonl(ROOT / 'mlp119' / experiment / 'plan.jsonl'):
            records[row['episode_id']] = row
    return records


def sparse_region(truth, wide, near):
    grid = json.loads((OUT / 'planning.json').read_text(encoding='utf-8'))['grid']
    coverage = json.loads((OUT / 'collection.json').read_text(encoding='utf-8'))
    x_edges, y_edges = (np.asarray(grid[key], dtype=float) for key in ('x_edges_m', 'y_edges_m'))
    train_xy = np.concatenate([table['ground_truth_xy'][split_rows(table, 'train')]
                               for table in (wide, near)])
    counts = np.histogram2d(*train_xy.T, bins=[x_edges, y_edges])[0]
    np.testing.assert_array_equal(counts, np.asarray(grid['training_before']))
    cell_area = np.diff(x_edges)[:, None] * np.diff(y_edges)[None, :]
    density = counts / cell_area
    eligible = np.asarray(grid['accessible_fraction']) >= coverage['density_cells_accessibility_threshold']
    cutoff = float(np.quantile(density[eligible], .25))
    sparse = eligible & (density <= cutoff + 1e-9)
    ix = np.searchsorted(x_edges, truth[:, 0], side='right') - 1
    iy = np.searchsorted(y_edges, truth[:, 1], side='right') - 1
    inside = (ix >= 0) & (ix < sparse.shape[0]) & (iy >= 0) & (iy < sparse.shape[1])
    mask = np.zeros(len(truth), dtype=bool)
    mask[inside] = sparse[ix[inside], iy[inside]]
    return mask, dict(training_density_quantile=.25, cutoff_poses_per_m2=cutoff, cells=int(sparse.sum()),
                      cell_width_m=grid['cell_width_m'], eligible_cells=int(eligible.sum()))


def build_cohorts(test, wide, near, wide_mask, near_mask):
    is_wide = np.arange(len(test['features'])) < wide_mask.sum()
    lookup = pose_metadata()
    archived = [lookup[key] for key in wide['episode_id'][wide_mask]]
    yaw = np.r_[[int(row['body_yaw_deg']) for row in archived], near['body_yaw_deg'][near_mask]]
    forward = np.r_[[row['distance_m'] for row in archived], near['distance_m'][near_mask]]
    bearing = np.r_[[row['bearing_deg'] for row in archived], near['bearing_deg'][near_mask]]
    sparse, definition = sparse_region(test['ground_truth_xy'], wide, near)
    low_yaw = (yaw >= 225) & (yaw < 240)
    masks = dict(all_test=np.ones_like(is_wide), near_all=~is_wide, wide_all=is_wide,
                 sparse_xy=sparse, sparse_near=~is_wide & sparse, sparse_wide=is_wide & sparse,
                 wide_yaw_225_239=is_wide & low_yaw, near_yaw_225_239=~is_wide & low_yaw,
                 nearest_085_120=~is_wide & (forward < 1.20),
                 far_side=is_wide & (forward >= 3.7) & (np.abs(bearing) >= 24))
    return masks, definition


def summarize(runs):
    summary = {}
    for name, metrics in runs.items():
        pairs = {}
        for metric in (DISTANCE, 'mean_planar_error_m', 'distance_p95_m'):
            old = np.asarray([row['baseline'][metric] for row in metrics.values()])
            new = np.asarray([row['with_spatial'][metric] for row in metrics.values()])
            delta = new - old
            pairs[metric] = dict(baseline_mean=float(old.mean()), with_spatial_mean=float(new.mean()),
                                 paired_delta_mean=float(delta.mean()),
                                 improved_seeds=int((delta < 0).sum()))
        summary[name] = dict(frames=next(iter(metrics.values()))['baseline']['frames'],
                             means=pairs, seeds=metrics)
    return summary


def draw_comparison(summary):
    fig = Figure(figsize=(9.5, 5.7), layout='constrained')
    ax = fig.subplots()
    ypos = np.arange(len(MAIN_GROUPS))[::-1]
    ax.set_yticks(ypos, [f"{label} (n={summary[key]['frames']:,})" for key, label in MAIN_GROUPS.items()])
    old_color, new_color = '#8492a6', '#146c73'
    for row, key in zip(ypos, MAIN_GROUPS, strict=True):
        details = summary[key]
        for seed, displacement in zip(SEEDS, [-.16, 0., .16], strict=True):
            pair = details['seeds'][str(seed)]
            old, new = (100 * pair[method][DISTANCE] for method in ('baseline', 'with_spatial'))
            ax.plot([old, new], [row + displacement] * 2, color='#c0c8ce', lw=1.7, zorder=1)
            ax.scatter([old, new], [row + displacement] * 2, s=28, c=[old_color, new_color], zorder=2)
    ax.scatter([], [], s=38, c=old_color, label='Original training')
    ax.scatter([], [], s=38, c=new_color, label='+1,440 spatial samples')
    ax.set_ylim(-.46, len(MAIN_GROUPS) - .52)
    ax.set_xlabel('Ground-distance MAE (cm), lower is better')
    ax.set_title('Spatial supplement on unchanged holdouts\nThree paired training seeds per group', loc='left')
    ax.grid(axis='x', alpha=.24)
    ax.spines[['top', 'right']].set_visible(False)
    ax.legend(frameon=False, loc='best')
    fig.savefig(OUT / 'training_comparison.png', dpi=165)


def main():
    torch.set_num_threads(2)
    wide = load(PREVIOUS / 'wide_reference.npz')
    near = load(PREVIOUS / 'dataset119.npz')
    fields = ('features', 'uv_valid', 'usable', 'ground_truth_xy', 'episode_id')
    wide_mask, near_mask = (table['split'] == 'test' for table in (wide, near))
    assert (int(wide_mask.sum()), int(near_mask.sum())) == (2898, 324)
    test = {key: np.concatenate((wide[key][wide_mask], near[key][near_mask])) for key in fields}
    assert len(np.unique(test['episode_id'])) == len(test['episode_id'])
    assert test['usable'].all()
    masks, sparse_definition = build_cohorts(test, wide, near, wide_mask, near_mask)
    runs = {key: {} for key, mask in masks.items() if mask.any()}
    for seed in SEEDS:
        baseline = PREVIOUS / 'wide_near.pt' if seed == 42 else OUT / f'baseline_{seed}.pt'
        models = dict(baseline=baseline, with_spatial=OUT / f'spatial_{seed}.pt')
        predictions = {key: predict(path, test['features'], test['uv_valid'], test['usable'])
                       for key, path in models.items()}
        for key, mask in masks.items():
            if mask.any():
                pair = {name: evaluate(xy, test['ground_truth_xy'], mask)
                        for name, xy in predictions.items()}
                assert all(row['frames'] == row['predicted'] for row in pair.values())
                runs[key][str(seed)] = pair
    summary = summarize(runs)
    report = dict(seeds=list(SEEDS), sparse_xy_definition=sparse_definition, cohorts=summary)
    (OUT / 'training_comparison.json').write_text(json.dumps(report, indent=2, allow_nan=False), encoding='utf-8')
    draw_comparison(summary)
    for name, detail in summary.items():
        distance = detail['means'][DISTANCE]
        print(f"{name}: n={detail['frames']}, {distance['baseline_mean'] * 100:.3f} -> "
              f"{distance['with_spatial_mean'] * 100:.3f} cm, "
              f"{distance['improved_seeds']}/{len(SEEDS)} seeds improved", flush=True)


if __name__ == '__main__':
    main()


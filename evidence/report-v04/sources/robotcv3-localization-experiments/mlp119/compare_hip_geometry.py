"""Keep the frozen MLP-B X estimate and reconstruct Y from reliable hip pixels."""

import argparse
import json
from pathlib import Path

from matplotlib.figure import Figure
import numpy as np

from compare_retrained import EDGE_DEG, FAR_M, ORIGINAL, predict
from prepare import COCO, ROOT, SOURCES, CameraMount, pixel_to_camera_point, read_jsonl
from train import metrics

HIP_INDICES = [COCO.index('left_hip'), COCO.index('right_hip')]


def hip_projection(x, pose, uv_valid, intrinsics, mount, threshold):
    if not np.isfinite(x):
        return np.nan, np.nan, 'no_mlp_output'
    hips = np.asarray(pose, dtype=float)[HIP_INDICES]
    if not (np.asarray(uv_valid)[HIP_INDICES].all() and (hips[:, 2] >= threshold).all()):
        return np.nan, np.nan, 'missing_reliable_hips'
    u, v = hips[:, :2].mean(axis=0)
    ray = np.asarray(mount.to_base(pixel_to_camera_point(u, v, 1., intrinsics))) - mount.offset_m
    if ray[0] <= 0 or x <= mount.offset_m[0]:
        return np.nan, float(u), 'nonforward_projection'
    depth = (x - mount.offset_m[0]) / ray[0]
    return float(mount.offset_m[1] + depth * ray[1]), float(u), 'predicted'


def plot_far_edge(path, bearing, mask, truth, models):
    fig = Figure(figsize=(9.2, 4.4), layout='constrained')
    ax = fig.subplots()
    styles = [('o', 'Current MLP-B'), ('s', 'MLP X + hip geometry Y'), ('^', 'leg_center')]
    for xy, (symbol, label) in zip(models.values(), styles, strict=True):
        dy = abs(xy[mask, 1] - truth[mask, 1]) * 100
        ax.scatter(bearing[mask], dy, marker=symbol, label=label)
    ax.set(xlabel='Signed camera bearing (degrees, positive left)', ylabel='Absolute Y error (cm)',
           title=f'Far-edge Y error on {mask.sum()} shared frames')
    ax.axvline(0, color='0.8', linewidth=1)
    ax.legend()
    ax.grid(alpha=.2)
    fig.savefig(path, dpi=150)


def compare(current, output):
    with np.load(ORIGINAL / 'dataset119.npz', allow_pickle=False) as frozen:
        test = frozen['split'] == 'test'
        ids, truth, mode, image_path, features, uv_valid, usable = (
            frozen[key][test] for key in ('episode_id', 'ground_truth_xy', 'mode', 'image_path',
                                          'features', 'uv_valid', 'usable')
        )
    with np.load(current / 'original_test_comparison.npz', allow_pickle=False) as reference:
        np.testing.assert_array_equal(ids, reference['episode_id'])
        np.testing.assert_array_equal(truth, reference['truth_xy'])
        np.testing.assert_array_equal(mode, reference['mode'])
        np.testing.assert_array_equal(image_path, reference['image_path'])
        geometry = reference['leg_center']
        mlp = predict(current / 'mlp_B.pt', features, uv_valid, usable)
        np.testing.assert_allclose(mlp, reference['new_mlp_B'], atol=1e-6, rtol=1e-6, equal_nan=True)
        np.testing.assert_array_equal(np.isfinite(mlp).all(axis=1), usable)
    observations = {}
    for source in SOURCES:
        camera = json.loads((source.parent / 'experiment.json').read_text())['camera']
        mount = CameraMount(camera['origin_base_m'], camera.get('rpy_deg', (0., 0., 0.)))
        for row in read_jsonl(source / 'observations.jsonl'):
            observations[row['episode_id']] = row, mount, camera['keypoint_threshold']
    hybrid = np.full(mlp.shape, np.nan, dtype=float)
    bearing, forward, hip_u = np.full((3, len(ids)), np.nan)
    state = []
    for i, episode in enumerate(ids):
        row, mount, threshold = observations[episode]
        bearing[i], forward[i] = row['bearing_deg'], row['distance_m']
        y, hip_u[i], reason = hip_projection(mlp[i, 0], row['yolo_keypoints_all'], uv_valid[i],
                                             row['camera_intrinsics'], mount, threshold)
        if np.isfinite(y):
            hybrid[i] = mlp[i, 0], y
        state.append(reason)
    valid_hybrid = np.isfinite(hybrid).all(axis=1)
    np.testing.assert_array_equal(hybrid[valid_hybrid, 0], mlp[valid_hybrid, 0])
    models = {'current_mlp_B': mlp, 'hip_geometry': hybrid, 'leg_center': geometry}
    clear, left, right = mode == 'clear', bearing > 0, bearing < 0
    edge = clear & (abs(bearing) >= EDGE_DEG)
    far_edge = edge & (forward >= FAR_M)
    groups = dict(all_test=np.ones(len(ids), dtype=bool), clear_all=clear, clear_left=clear & left,
                  clear_right=clear & right, clear_edge=edge, far_edge=far_edge,
                  far_left=far_edge & left, far_right=far_edge & right)
    groups.update({name: mode == name for name in np.unique(mode) if name != 'clear'})
    shared = np.isfinite(np.stack(list(models.values()))).all(axis=(0, 2))
    compared_mlps = np.isfinite(mlp).all(axis=1) & valid_hybrid
    report = {}
    for label, group in groups.items():
        report[label] = {}
        for comparison, mask in (('coverage', group), ('same_all_three', group & shared),
                                 ('same_two_mlp', group & compared_mlps)):
            row = {}
            methods = models if comparison != 'same_two_mlp' else {k: models[k] for k in list(models)[:2]}
            for name, xy in methods.items():
                row[name] = metrics(xy, truth, mask)
                available = mask & np.isfinite(xy).all(axis=1)
                if available.any():
                    row[name]['signed_mean_y_error_m'] = float((xy[available, 1] - truth[available, 1]).mean())
            report[label][comparison] = row
    summary = dict(far_forward_threshold_m=FAR_M, edge_abs_bearing_threshold_deg=EDGE_DEG,
                   status={reason: state.count(reason) for reason in sorted(set(state))}, groups=report)
    output.mkdir(parents=True, exist_ok=True)
    (output / 'metrics.json').write_text(json.dumps(summary, indent=2, allow_nan=False), encoding='utf-8')
    np.savez_compressed(output / 'predictions.npz', episode_id=ids, image_path=image_path, mode=mode,
                        truth_xy=truth, signed_bearing_deg=bearing, camera_forward_m=forward,
                        hip_center_u=hip_u, status=state, far_edge=far_edge, same_all_three=shared, **models)
    plot_far_edge(output / 'far_edge_y_error.png', bearing, far_edge & shared, truth, models)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--checkpoint-dir', type=Path, default=ROOT / 'mlp119/edge_retrain_B')
    parser.add_argument('--output', type=Path, default=ROOT / 'mlp119/hip_geometry_eval')
    args = parser.parse_args()
    compare(args.checkpoint_dir, args.output)

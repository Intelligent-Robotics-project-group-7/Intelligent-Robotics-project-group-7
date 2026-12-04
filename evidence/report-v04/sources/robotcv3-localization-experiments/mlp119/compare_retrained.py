"""Evaluate the retrained MLP-B, original MLP-B, and leg_center on the locked test set."""

import argparse
import json
from pathlib import Path

from matplotlib.figure import Figure
import numpy as np
import torch

from prepare import ROOT, SOURCES, read_jsonl
from train import ARCHITECTURES, LocalizationMLP, metrics, standardize

ORIGINAL = ROOT / 'mlp119/first_simulation'
FAR_M, EDGE_DEG = 3.7, 24.


def predict(checkpoint, features, uv_valid, usable):
    saved = torch.load(checkpoint, map_location='cpu', weights_only=True)
    if tuple(saved['widths']) != ARCHITECTURES['B']:
        raise ValueError(f'Expected MLP-B architecture in {checkpoint}')
    model = LocalizationMLP(saved['widths'])
    model.load_state_dict(saved['state_dict'])
    model.eval()
    scaler = {key: tensor.numpy() for key, tensor in saved['scaler'].items()}
    x = standardize(features[usable], uv_valid[usable], **scaler)
    xy = np.full((len(features), 2), np.nan, dtype=np.float32)
    with torch.inference_mode():
        xy[usable] = model(torch.from_numpy(x)).numpy()
    return xy


def comparison_plot(path, cameras, paired, truth, positions):
    idx = np.flatnonzero(paired)
    idx = idx[np.argsort(cameras[idx, 1])]
    canvas = Figure(figsize=(9, 4.6), layout='constrained')
    ax = canvas.subplots()
    for label, xy in positions.items():
        ax.plot(cameras[idx, 1], np.abs(xy[idx, 1] - truth[idx, 1]) * 100,
                'o-', markersize=4, label=label)
    ax.set(xlabel='Absolute camera bearing (degrees)', ylabel='Absolute lateral error (cm)',
           title=f'Y error on the same {len(idx)} distant, edge-of-view frames')
    ax.grid(alpha=.25)
    ax.legend()
    canvas.savefig(path, dpi=150)


def compare(output, reference=None):
    with np.load(ORIGINAL / 'dataset119.npz', allow_pickle=False) as data:
        test = data['split'] == 'test'
        episodes, truth, modes, usable, image_path, features, valid = (
            data[key][test] for key in ('episode_id', 'ground_truth_xy', 'mode', 'usable', 'image_path',
                                        'features', 'uv_valid')
        )
    with np.load(ORIGINAL / 'test_predictions.npz', allow_pickle=False) as saved:
        if not (np.array_equal(saved['episode_id'], episodes) and np.array_equal(saved['usable'], usable)
                and np.array_equal(saved['mode'], modes) and np.allclose(saved['ground_truth_xy'], truth)):
            raise ValueError('Original test set no longer agrees with the archived predictions')
        old, geometry = saved['mlp_B_xy'], saved['leg_center_xy']
    replay = predict(ORIGINAL / 'mlp_B.pt', features, valid, usable)
    np.testing.assert_allclose(replay, old, rtol=1e-6, atol=1e-6, equal_nan=True)
    new = predict(output / 'mlp_B.pt', features, valid, usable)

    clear_rows = {row['episode_id']: row for row in read_jsonl(SOURCES[0] / 'observations.jsonl')}
    camera = np.full((len(episodes), 2), np.nan)
    signed_bearing = np.full(len(episodes), np.nan)
    for i, episode in enumerate(episodes):
        if episode in clear_rows:
            signed_bearing[i] = clear_rows[episode]['bearing_deg']
            camera[i] = clear_rows[episode]['distance_m'], abs(signed_bearing[i])
    positions = {'old_mlp_B': old, 'new_mlp_B': new, 'leg_center': geometry}
    plot_positions = {'Original MLP-B': old, 'Retrained MLP-B': new, 'leg_center': geometry}
    if reference is not None:
        reference_xy = predict(reference / 'mlp_B.pt', features, valid, usable)
        positions['reference_mlp_B'] = reference_xy
        plot_positions = {'Gaussian 20k MLP-B': reference_xy, 'Edge-enriched 20k MLP-B': new,
                          'leg_center': geometry}
    clear = modes == 'clear'
    if not np.array_equal(clear, np.isfinite(camera).all(axis=1)):
        raise ValueError('Missing original clear-scene camera metadata')
    edge = clear & (camera[:, 1] >= EDGE_DEG)
    far_edge = edge & (camera[:, 0] >= FAR_M)
    sections = {'overall': np.ones(len(episodes), dtype=bool), 'clear': clear, 'clear_edge': edge,
                'clear_far_edge': far_edge, 'clear_far_left': far_edge & (signed_bearing > 0),
                'clear_far_right': far_edge & (signed_bearing < 0)}
    sections.update({mode: modes == mode for mode in np.unique(modes) if mode != 'clear'})
    sharing = np.isfinite(np.stack(list(positions.values()))).all(axis=(0, 2))
    summary = dict(camera_distance_threshold_m=FAR_M, abs_bearing_threshold_deg=EDGE_DEG, sections={})
    for label, group in sections.items():
        summary['sections'][label] = dict(
            original_frames={name: metrics(xy, truth, group) for name, xy in positions.items()},
            same_frames={name: metrics(xy, truth, group & sharing) for name, xy in positions.items()},
        )
    np.savez_compressed(output / 'original_test_comparison.npz', episode_id=episodes, image_path=image_path,
                        mode=modes, truth_xy=truth, camera_forward_m=camera[:, 0],
                        camera_abs_bearing_deg=camera[:, 1], camera_signed_bearing_deg=signed_bearing,
                        shared_all_three=sharing,
                        far_edge=far_edge, **positions)
    comparison_plot(output / 'far_edge_y_error.png', camera, far_edge & sharing, truth, plot_positions)
    (output / 'original_test_comparison.json').write_text(json.dumps(summary, indent=2, allow_nan=False),
                                                          encoding='utf-8')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('retrained', type=Path)
    parser.add_argument('--reference', type=Path)
    args = parser.parse_args()
    compare(args.retrained, args.reference)

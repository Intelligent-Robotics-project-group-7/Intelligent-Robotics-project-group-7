"""Frozen original MLP-B range replay, with the already selected sensor-only gate."""

import json
from pathlib import Path
import sys

import numpy as np
import torch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'occlusion_fixed_main_v1'))
from replay_mlp_occlusion_gate import body_depth_source, gate_features
from compare_box_crossing_versions import checkpoints
from compare_body_center_distance import evaluate
from compare_retrained import predict
from keypoint_distance import measure_head
from prepare import ROOT, read_jsonl
from render_laser import CAMERA, CONFIG
from spatial_ratio_experiment import SEEDS
from train_near import OUT as SOURCE, load

DEST = ROOT / 'mlp119/selected_gate_range_replay'
RANGE_KEY = 'distance_mae_m'
PLANAR_KEY = 'mean_planar_error_m'


def observed_data(data):
    """Recompute geometry from YOLO observations and stored stereo depth."""
    caches = {}
    sources, heads, fully, cameras, assets = [], [], [], [], []
    for index, (frame, name) in enumerate(zip(data['episode_id'], data['image_path'], strict=True)):
        path = ROOT / name
        folder = path.parents[1]
        if folder not in caches:
            records = read_jsonl(folder / 'observations.jsonl')
            caches[folder] = {r['episode_id']: r for r in records}
            assert len(caches[folder]) == len(records)
        row = caches[folder][frame]
        assert row['split'] == 'test' and Path(row['rgb_path']).name == path.name
        assert row['matched'] == data['matched'][index]
        fully.append(row['fully_in_frame'])
        cameras.append(row['distance_m'])
        assets.append(row['asset'])
        if not row['matched']:
            sources.append('no_pose')
            heads.append([np.nan] * 2)
            continue
        pose = row['yolo_keypoints_all']
        box = row['box_xyxy']
        assert len(pose) == 17 and len(box) == 4
        with np.load(path.with_suffix('.npz'), allow_pickle=False) as packet:
            depth, k = packet['depth_m'], packet['k']
        np.testing.assert_allclose(k, row['camera_intrinsics'], atol=1e-7, rtol=0)
        source = body_depth_source(pose, box, depth, k)
        assert (source != 'insufficient_depth') == data['raw_valid'][index]
        sources.append(source)
        keypoints = [(i + 1, *p) for i, p in enumerate(pose)]
        head = measure_head(depth, keypoints, k, threshold=CONFIG['keypoint_threshold'], camera=CAMERA)
        heads.append([head['position_m'][a] for a in ('x', 'y')] if head['valid'] else [np.nan] * 2)
        if (index + 1) % 500 == 0:
            print(f'Replayed sensors: {index + 1}/{len(data["episode_id"])}', flush=True)
    return np.asarray(sources), np.asarray(heads), np.asarray(fully), np.asarray(cameras), np.asarray(assets)


def aggregate(xys, truth, mask):
    stats = []
    for xy in xys:
        x = evaluate(xy, truth, mask)
        valid = mask & np.isfinite(xy).all(axis=1)
        if valid.any():
            planar = np.linalg.norm(xy[valid] - truth[valid], axis=1)
            x.update(planar_p95_m=float(np.quantile(planar, .95)), within_25cm=int((planar <= .25).sum()))
        stats.append(x)
    averages = {key: float(np.mean([result[key] for result in stats])) for key in stats[0]
                if key not in ('frames', 'predicted')}
    return dict(available=stats[0]['predicted'], average=averages, replicates=stats)


def run(name, dataset, cohorts):
    full = load(SOURCE / dataset)
    assert full['position_reference'].item() == 'full_mesh_base_link_xy_bounds_center'
    keys = ('features', 'uv_valid', 'usable', 'ground_truth_xy', 'episode_id', 'image_path', 'matched',
            'raw_xy', 'raw_valid', 'keypoint_mean_xy')
    selected = full['split'] == 'test'
    assert not set(full['split_group'][selected]).intersection(full['split_group'][~selected])
    data = {key: full[key][selected] for key in keys}
    if 'fully_in_frame' in full:
        data['fully_in_frame'] = full['fully_in_frame'][selected]
    assert len(data['episode_id']) == (324 if name == 'near' else 2898)
    sources, heads, fully, camera_x, assets = observed_data(data)
    assert set(assets) == {'stand'}
    truth = data['ground_truth_xy']
    ground_radius = np.linalg.norm(truth, axis=1)
    features, uv_valid, gate, _ = gate_features(data['features'], data['uv_valid'], sources)
    original = np.stack([predict(p, data['features'], data['uv_valid'], data['usable'])
                         for p in checkpoints()['original']])
    adaptive = np.stack([predict(p, features, uv_valid, data['usable']) for p in checkpoints()['original']])
    np.testing.assert_allclose(original[:, ~gate], adaptive[:, ~gate], atol=1e-6, rtol=0, equal_nan=True)
    verify = load(SOURCE / f'{name}_test_predictions.npz')
    np.testing.assert_array_equal(verify['episode_id'], data['episode_id'])
    np.testing.assert_allclose(original[0], verify['wide_near'], atol=1e-6, rtol=0, equal_nan=True)
    estimators = dict(adaptive=adaptive, original=original, head_point=heads[None],
                      leg_center=np.where(data['raw_valid'][:, None], data['raw_xy'], np.nan)[None],
                      keypoint_mean=data['keypoint_mean_xy'][None])
    have_mlp = np.isfinite(adaptive).all(axis=(0, 2))
    np.testing.assert_array_equal(np.isfinite(original).all(axis=(0, 2)), have_mlp)
    assert np.array_equal(np.isfinite(adaptive).all(axis=2), np.broadcast_to(have_mlp, adaptive.shape[:2]))
    if 'fully_in_frame' in data:
        np.testing.assert_array_equal(data['fully_in_frame'], fully)
    crop = ~fully
    output = {'archive': dataset, 'target': full['position_reference'].item(), 'pose_sha256': full['pose_model_sha256'].item(),
              'asset': 'stand', 'cohorts': {}}
    groups = {'all': np.ones(len(gate), bool), 'natural_crop': crop, 'fully_in_frame': fully}
    if name == 'near':
        for lo, hi in cohorts:
            groups[f'camera_forward_{lo:.2f}_{hi:.2f}_m'] = (camera_x >= lo) & (camera_x < hi)
    else:
        for lo, hi in cohorts:
            groups[f'ground_radius_{lo:.2f}_{hi:.2f}_m'] = (ground_radius >= lo) & (ground_radius < hi)
    for label, mask in groups.items():
        if not mask.any():
            continue
        info = dict(frames=int(mask.sum()), cropped=int((mask & crop).sum()), matched=int((mask & data['matched']).sum()),
                    gate_enabled=int((mask & gate).sum()),
                    ground_radius_m=[float(n) for n in (ground_radius[mask].min(), ground_radius[mask].max())],
                    camera_forward_m=[float(n) for n in (camera_x[mask].min(), camera_x[mask].max())],
                    estimators={n: aggregate(xy, truth, mask) for n, xy in estimators.items()},
                    paired={})
        for comparator in ('head_point', 'leg_center', 'keypoint_mean'):
            overlap = mask & have_mlp & np.isfinite(estimators[comparator][0]).all(axis=1)
            info['paired'][comparator] = dict(frames=int(overlap.sum()),
                                              adaptive=aggregate(adaptive, truth, overlap),
                                              baseline=aggregate(estimators[comparator], truth, overlap))
        output['cohorts'][label] = info
        print(name, label, info['frames'], 'gate', info['gate_enabled'],
              'coverage / range MAE cm / planar mean cm', {
                  n: (v['available'], *(round(100*v['average'][k],2) for k in (RANGE_KEY, PLANAR_KEY)))
                  if v['available'] else (0,) for n, v in info['estimators'].items()}, flush=True)
    np.savez_compressed(DEST / f'{name}_predictions.npz', episode_id=data['episode_id'], ground_xy=truth,
                        sources=sources, gate=gate, camera_forward_m=camera_x, ground_radius_m=ground_radius,
                        natural_crop=crop, **estimators)
    return output


def main():
    torch.set_num_threads(2)
    DEST.mkdir(exist_ok=True)
    near = run('near', 'dataset119.npz', [(.85, 1.20), (1.20, 1.65), (1.65, 2.15)])
    wide = run('wide', 'wide_reference.npz', [(4.,5.5), (5.5, np.inf), (4.,np.inf)])
    result = dict(seeds=SEEDS, focus='frozen pre-supplement original MLP-B and unchanged sensor-only gate',
                  head_point='highest-confidence valid head keypoint; score horizontal projection as full-mesh-center proxy',
                  near=near, wide=wide)
    (DEST / 'metrics.json').write_text(json.dumps(result, indent=2, allow_nan=False), encoding='utf-8')


if __name__ == '__main__':
    main()


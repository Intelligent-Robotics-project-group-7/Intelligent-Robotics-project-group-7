"""Re-score frozen predictions against the full mesh's horizontal bounds center."""

import argparse
import ast
import hashlib
import json
import math
from pathlib import Path

import numpy as np

from compare_retrained import ORIGINAL
from prepare import ROOT, SOURCES, CameraMount, read_jsonl
from keypoint_distance import measure_head

# scenes.py lives alongside the experiment's Gazebo collector.
import sys
sys.path.insert(0, str(ROOT))
from scenes import rotation, transform


def load_box_method(path):
    tree = ast.parse(path.read_text(encoding='utf-8-sig'), filename=str(path))
    function = next(node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == 'measure_center')
    namespace = {'math': math}
    exec(compile(ast.Module(body=[function], type_ignores=[]), str(path), 'exec'), namespace)
    return namespace['measure_center']


def evaluate(xy, truth_xy, mask):
    valid = mask & np.isfinite(xy).all(axis=1)
    result = dict(frames=int(mask.sum()), predicted=int(valid.sum()))
    if valid.any():
        signed = np.linalg.norm(xy[valid], axis=1) - np.linalg.norm(truth_xy[valid], axis=1)
        error = abs(signed)
        result.update(distance_mae_m=float(error.mean()), signed_distance_bias_m=float(signed.mean()),
                      distance_rmse_m=float(np.sqrt(np.mean(signed**2))), distance_p95_m=float(np.quantile(error, .95)),
                      mean_planar_error_m=float(np.linalg.norm(xy[valid] - truth_xy[valid], axis=1).mean()))
    return result


def compare(output):
    with np.load(ROOT / 'mlp119/hip_geometry_eval/predictions.npz', allow_pickle=False) as data:
        replay = dict(data)
    with np.load(ORIGINAL / 'test_predictions.npz', allow_pickle=False) as data:
        np.testing.assert_array_equal(replay['episode_id'], data['episode_id'])
        np.testing.assert_allclose(replay['truth_xy'], data['ground_truth_xy'], atol=1e-6)
        means = data['keypoint_mean_xy']
    box_source = ROOT / 'cv3/scripts/person_distance.py'
    measure_box = load_box_method(box_source)
    plans, observations, camera_by_episode, assets = {}, {}, {}, {}
    for source in SOURCES:
        cfg = json.loads((source.parent / 'experiment.json').read_text())['camera']
        manifest = (source.parent / 'input_hashes.txt').read_text()
        for row in read_jsonl(source / 'plan.jsonl'):
            plans[row['episode_id']] = row
        for row in read_jsonl(source / 'observations.jsonl'):
            episode = row['episode_id']
            observations[episode] = row
            camera_by_episode[episode] = cfg
            name = row['asset']
            if name not in assets:
                with (ROOT / 'assets' / f'{name}.dae').open('rb') as dae:
                    digest = hashlib.file_digest(dae, 'sha256').hexdigest()
                with np.load(ROOT / 'assets' / f'{name}.npz', allow_pickle=False) as mesh:
                    assets[name] = digest, mesh['vertices'], mesh['joints']
            if f'{assets[name][0]}  /experiment/assets/{name}.dae' not in manifest:
                raise ValueError(f'{source} used a different mesh for {name}')

    centers, bounds, box, heads = [], [], [], []
    for i, episode in enumerate(replay['episode_id']):
        row = observations[episode]
        body = plans[episode]['person_pose_world']
        base = row['base_pose_world']
        _, vertices, joints = assets[row['asset']]
        axes = rotation(base[3])
        points = (transform(vertices, body) - base[:3]) @ axes
        hips = (transform(joints[11:13], body) - base[:3]) @ axes
        np.testing.assert_allclose(hips.mean(axis=0)[:2], replay['truth_xy'][i], rtol=0, atol=1e-6)
        low, high = points.min(axis=0), points.max(axis=0)
        centers.append((low + high) / 2.)
        bounds.append([low, high])

        box_xy, head_xy = [np.nan, np.nan], [np.nan, np.nan]
        if row['box_xyxy'] is not None:
            cfg = camera_by_episode[episode]
            mount = CameraMount(cfg['origin_base_m'], cfg.get('rpy_deg', (0., 0., 0.)))
            with np.load((ROOT / replay['image_path'][i]).with_suffix('.npz'), allow_pickle=False) as packet:
                depth, k = packet['depth_m'], packet['k']
            np.testing.assert_allclose(k, row['camera_intrinsics'])
            xmin, ymin, xmax, ymax = row['box_xyxy']
            try:
                location = measure_box(depth, (xmin + xmax) / 2, (ymin + ymax) / 2, k)['position_m']
                box_xy = mount.to_base([location[axis] for axis in 'xyz'])[:2]
            except ValueError as error:
                if str(error) != 'invalid_center_depth':
                    raise
            nodes = [(j, *uvc) for j, uvc in enumerate(row['yolo_keypoints_all'], 1)]
            head = measure_head(depth, nodes, k, cfg['keypoint_threshold'], camera=mount)
            if head['valid']:
                head_xy = [head['position_m'][axis] for axis in 'xy']
        box.append(box_xy)
        heads.append(head_xy)

    original_truth = replay['truth_xy']
    center_xyz = np.asarray(centers)
    truth = center_xyz[:, :2]
    methods = {key: replay[key] for key in ('current_mlp_B', 'hip_geometry', 'leg_center')}
    methods.update(keypoint_mean=means, box_center=np.asarray(box), head_point=np.asarray(heads))
    valid = {key: np.isfinite(xy).all(axis=1) for key, xy in methods.items()}
    clear = replay['mode'] == 'clear'
    far_edge = replay['far_edge']
    groups = dict(all_test=np.ones(len(clear), dtype=bool), clear=clear, far_edge=far_edge,
                  far_left=far_edge & (replay['signed_bearing_deg'] > 0),
                  far_right=far_edge & (replay['signed_bearing_deg'] < 0))
    groups.update({mode: replay['mode'] == mode for mode in np.unique(replay['mode']) if mode != 'clear'})
    report = {}
    for group, mask in groups.items():
        common = mask & np.logical_and.reduce([valid[key] for key in methods if key != 'head_point'])
        report[group] = dict(
            coverage={key: evaluate(xy, truth, mask) for key, xy in methods.items()},
            common_center_methods={key: evaluate(xy, truth, common) for key, xy in methods.items() if key != 'head_point'},
            paired={name: {baseline: {k: evaluate(methods[k], truth, mask & valid[name] & valid[baseline])
                                      for k in (name, baseline)}
                           for baseline in ('leg_center', 'keypoint_mean', 'box_center', 'head_point')}
                    for name in ('current_mlp_B', 'hip_geometry')},
        )
    label_shift = abs(np.linalg.norm(truth, axis=1) - np.linalg.norm(original_truth, axis=1))
    summary = dict(target='Ground-plane distance from base_link to the center of full mesh X/Y bounds',
                   frames=len(truth), box_center_source=str(box_source),
                   pelvis_to_mesh_range_mae_m=float(label_shift.mean()),
                   pelvis_to_mesh_range_max_m=float(label_shift.max()), groups=report)
    output.mkdir(parents=True, exist_ok=True)
    (output / 'metrics.json').write_text(json.dumps(summary, indent=2, allow_nan=False), encoding='utf-8')
    np.savez_compressed(output / 'body_center_predictions.npz', episode_id=replay['episode_id'],
                        image_path=replay['image_path'], mode=replay['mode'],
                        mesh_center_xyz=center_xyz, mesh_bounds_xyz=np.asarray(bounds),
                        mesh_center_distance_m=np.linalg.norm(truth, axis=1),
                        pelvis_xy=original_truth, far_edge=far_edge,
                        signed_bearing_deg=replay['signed_bearing_deg'], **methods)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT / 'mlp119/body_center_distance_eval')
    compare(parser.parse_args().output)

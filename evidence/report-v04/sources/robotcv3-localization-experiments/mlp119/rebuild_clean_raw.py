"""Build raw-depth YOLO feature caches for the existing standing scene splits."""

from argparse import ArgumentParser
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import time

import numpy as np

from prepare import COCO, CHANNELS, CameraMount, ROOT, read_jsonl
from raw_observed_depth import rebuild_features

DEST = ROOT / 'mlp119/learned_occlusion_v1'
SOURCE = ROOT / 'mlp119/near_clear_2160'
EXPECTED = {'wide': ('wide_reference.npz', 20160), 'near': ('dataset119.npz', 2160)}


def rebuild_run(run, indices, data):
    config = json.loads((run.parent / 'experiment.json').read_text())['camera']
    mount = CameraMount(config['origin_base_m'], config.get('rpy_deg', (0.0, 0.0, 0.0)))
    limits = (config['near_m'], config['far_m'])
    rows = read_jsonl(run / 'observations.jsonl')
    observed = {row['episode_id']: row for row in rows}
    assert len(observed) == len(rows)
    feats, original_pose = [], []
    for i in indices:
        path = ROOT / data['image_path'][i]
        row = observed[data['episode_id'][i]]
        assert row['split'] == data['split'][i], row['episode_id']
        assert row['matched'] == data['matched'][i], row['episode_id']
        assert path.is_file() and Path(row['rgb_path']).name == path.name, row['episode_id']
        assert int(path.stem.rsplit('_', 1)[1]) == row['timestamp_ns'], row['episode_id']
        pose = np.asarray(row['yolo_keypoints_all'], dtype=float) if row['matched'] else np.zeros((17, 3))
        assert pose.shape == (17, 3), row['episode_id']
        original_pose.append(pose)
        with np.load(path.with_suffix('.npz'), allow_pickle=False) as bundle:
            depth, k = bundle['depth_m'], bundle['k'].ravel()
        assert depth.shape == (480, 640), path
        if not np.array_equal(k, row['camera_intrinsics']):
            raise RuntimeError(f'Camera intrinsics do not match {path}')
        feats.append(rebuild_features(data['features'][i], data['uv_valid'][i], depth, k, mount, limits))
    features = np.asarray(feats, dtype=np.float32).reshape(len(indices), 119)
    raw_nodes = np.asarray(original_pose)
    original = data['features'][indices].reshape(len(indices), 17, 7)
    old_valid = data['uv_valid'][indices]
    actual_valid = (np.isfinite(raw_nodes).all(axis=2) & (raw_nodes[:, :, 2] > 0) & (raw_nodes[:, :, 2] <= 1)
                    & (raw_nodes[:, :, :2] >= 0).all(axis=2) & (raw_nodes[:, :, :2] < [640, 480]).all(axis=2))
    np.testing.assert_array_equal(actual_valid, old_valid)
    np.testing.assert_allclose((raw_nodes / [640, 480, 1])[old_valid].astype(np.float32),
                               original[:, :, :3][old_valid], atol=1e-7, rtol=0)
    out = features.reshape(len(indices), 17, 7)
    np.testing.assert_array_equal(out[:, :, :3], original[:, :, :3])
    assert np.isfinite(out).all() and np.isin(out[:, :, 6], (0,1)).all()
    depth_valid = out[:, :, 6].astype(bool)
    assert not (depth_valid & ~old_valid).any()
    assert not np.any(out[:, :, 3:6][~depth_valid])
    assert np.all(out[:, :, 3][depth_valid] >= limits[0] - 1e-6)
    assert np.all(out[:, :, 3][depth_valid] <= limits[1] + 1e-6)
    camera = dict(origin_base_m=config['origin_base_m'], rpy_deg=config.get('rpy_deg',[0.0]*3), depth_limits_m=limits,
                  frame_count=len(indices))
    print(f'{run.parent.name}: {len(indices)} sensor frames checked', flush=True)
    return indices, features, camera


def run(name, workers):
    basename, expected_frames = EXPECTED[name]
    with np.load(SOURCE / basename, allow_pickle=False) as packet:
        data = dict(packet)
    assert len(data['episode_id']) == expected_frames and len(set(data['episode_id'])) == expected_frames
    assert data['position_reference'].item() == 'full_mesh_base_link_xy_bounds_center'
    np.testing.assert_array_equal(data['coco_order'], COCO)
    np.testing.assert_array_equal(data['channels'], CHANNELS)
    runs = {}
    for i, name_in_root in enumerate(data['image_path']):
        run = (ROOT / name_in_root).parents[1]
        runs.setdefault(run, []).append(i)
    original = data['features'].reshape(-1, 17, 7)
    result = np.empty_like(data['features'])
    cameras = {}
    with ThreadPoolExecutor(max_workers=workers) as pool:
        jobs = {run: pool.submit(rebuild_run, run, ids, data) for run, ids in runs.items()}
        for run, job in jobs.items():
            indices, feats, camera = job.result()
            result[indices] = feats
            cameras[run.parent.name] = camera
    before_count = original[:, :, 6].sum()
    fresh_count = result.reshape(-1, 17, 7)[:, :, 6].sum()
    for split in ('train', 'validation', 'test'):
        sel = data['split'] == split
        count = int(sel.sum())
        print(f'{name} {split}: {count} frames, {(sel & data["usable"]).sum()} originally usable', flush=True)
    data['features'] = result
    data['depth_representation'] = np.asarray('raw_center_pixel_physical_validity_only')
    DEST.mkdir(parents=True, exist_ok=True)
    final = DEST / f'{name}_raw.npz'
    temporary = DEST / f'{name}_raw.pending.npz'
    np.savez_compressed(temporary, **data)
    temporary.replace(final)
    report = dict(source=str(SOURCE / basename), output=str(final), frames=len(result),
                  old_valid_joint_depths=int(before_count), raw_valid_joint_depths=int(fresh_count),
                  pose_checkpoint_sha256=data['pose_model_sha256'].item(), run_cameras=cameras,
                  usable_policy='preserve original usable and UV-valid flags',
                  label_policy='unaltered full mesh centre and archive splits')
    (DEST / f'{name}_raw_audit.json').write_text(json.dumps(report, indent=2, allow_nan=False), encoding='utf-8')
    print(f'{final.name} complete: original {before_count:.0f} valid depths; raw {fresh_count:.0f}', flush=True)


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('datasets', nargs='+', choices=tuple(EXPECTED))
    parser.add_argument('--jobs', type=int, default=6)
    args = parser.parse_args()
    start = time.monotonic()
    for name in args.datasets:
        run(name, args.jobs)
    print(f'Cache ready after {time.monotonic()-start:.1f}s', flush=True)


if __name__ == '__main__':
    main()


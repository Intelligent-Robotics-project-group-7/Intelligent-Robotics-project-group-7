"""Rebuild sensor depth channels from physical-occlusion recordings."""

import json
from pathlib import Path

import numpy as np

from render_laser import HERE, ROOT, CameraMount, read_jsonl
from raw_observed_depth import rebuild_features

DEST = ROOT / 'mlp119' / 'learned_occlusion_v1'


def camera_settings(packet_path, cache):
    capture = packet_path.parents[2]
    if capture not in cache:
        config = json.loads((capture / 'experiment.json').read_text(encoding='utf-8-sig'))['camera']
        mount = CameraMount(config['origin_base_m'], config.get('rpy_deg', (0., 0., 0.)))
        cache[capture] = mount, (config['near_m'], config['far_m'])
    return cache[capture]


def build(name, directory):
    source = HERE / directory
    rows = read_jsonl(source / 'frames.jsonl')
    with np.load(source / 'dataset119.npz', allow_pickle=False) as original:
        arrays = {key: original[key] for key in original.files}
    np.testing.assert_array_equal(arrays['episode_id'], [row['episode_id'] for row in rows])
    np.testing.assert_array_equal(arrays['split_group'], [row['split_group'] for row in rows])
    np.testing.assert_array_equal(arrays['split'], [row['split'] for row in rows])
    original_features = arrays['features']
    rebuilt = original_features.copy()
    config = {}
    for i, row in enumerate(rows):
        index = row['selected_index']
        if index is None:
            assert not arrays['uv_valid'][i].any()
            continue
        packet_path = HERE / row['depth_packet']
        camera, depth_limits = camera_settings(packet_path, config)
        with np.load(packet_path, allow_pickle=False) as packet:
            rebuilt[i] = rebuild_features(original_features[i], arrays['uv_valid'][i],
                                          packet['depth_m'], packet['k'], camera, depth_limits)
    old = original_features.reshape(-1, 17, 7)
    new = rebuilt.reshape(-1, 17, 7)
    np.testing.assert_array_equal(new[..., :3], old[..., :3])
    depth_valid = new[..., 6] == 1
    assert not (depth_valid & ~arrays['uv_valid']).any()
    assert np.isfinite(rebuilt).all()
    summary = {
        'source': str(Path(directory) / 'dataset119.npz'),
        'frames': len(rows),
        'pose_available': int(arrays['usable'].sum()),
        'original_valid_depth_joints': int((old[..., 6] == 1).sum()),
        'reconstructed_valid_depth_joints': int(depth_valid.sum()),
        'reconstructed_valid_joints_below_0_70': int((depth_valid & (new[..., 2] < .70)).sum()),
        'splits': dict(zip(*np.unique(arrays['split'], return_counts=True), strict=True)),
        'recording_roots': [str(path.relative_to(HERE)) for path in config],
    }
    arrays['features'] = rebuilt
    destination = DEST / f'{name}_raw.npz'
    temporary = destination.with_suffix('.tmp.npz')
    np.savez_compressed(temporary, **arrays)
    temporary.replace(destination)
    print(json.dumps(summary, default=int), flush=True)
    return summary


def main():
    DEST.mkdir(exist_ok=True, parents=True)
    report = {name: build(name, directory) for name, directory in (
        ('static', 'results'), ('dynamic', 'dynamic_results'))}
    (DEST / 'physical_raw_depth_audit.json').write_text(
        json.dumps(report, default=int, indent=2), encoding='utf-8')


if __name__ == '__main__':
    main()


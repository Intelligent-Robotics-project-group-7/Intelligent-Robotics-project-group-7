"""Replace ordinary train rows with real Gazebo far-edge captures at fixed dataset size."""

import argparse
import json
from pathlib import Path

import numpy as np

from compare_retrained import EDGE_DEG, FAR_M
from prepare import ROOT, prepare, read_jsonl

GAUSSIAN = ROOT / 'mlp119/gaussian_20160'
REPLACEMENT_SEED = 47023
METADATA = ('coco_order', 'channels', 'pose_model_sha256')


def far_edge(row):
    return row['distance_m'] >= FAR_M and abs(row['bearing_deg']) >= EDGE_DEG


def count_far(records, mask):
    selected = [r for r, include in zip(records, mask, strict=True) if include and far_edge(r)]
    return dict(total=len(selected), left=sum(r['bearing_deg'] > 0 for r in selected),
                right=sum(r['bearing_deg'] < 0 for r in selected))


def make_mix(output):
    captures = [json.loads((output / f'{i:03}.json').read_text()) for i in range(10)]
    sources = [ROOT / 'runs' / r['run'] / 'continuous' for r in captures]
    extra_path = output / 'far_edge_captures119.npz'
    prepare(sources, extra_path)
    with np.load(extra_path, allow_pickle=False) as packet:
        extra = dict(packet)
    with np.load(GAUSSIAN / 'dataset119_gaussian.npz', allow_pickle=False) as packet:
        base = dict(packet)
    base_plan = read_jsonl(GAUSSIAN / 'plan.jsonl')
    expected_extra = read_jsonl(output / 'plan.jsonl')
    actual_extra = [r for source in sources for r in read_jsonl(source / 'plan.jsonl')]
    for actual, expected in zip(actual_extra, expected_extra, strict=True):
        if actual['episode_id'] != expected['episode_id'] or not np.allclose(
                actual['person_pose_world'], expected['person_pose_world'], atol=1e-10, rtol=0):
            raise ValueError(f"Far-edge capture plan differs for {actual['episode_id']}")
    for table, plan in ((base, base_plan), (extra, actual_extra)):
        if not np.array_equal(table['episode_id'], [r['episode_id'] for r in plan]):
            raise ValueError('Dataset rows and capture plan are out of order')
    if not all(np.array_equal(base[key], extra[key]) for key in METADATA):
        raise ValueError('Feature schema or pose weights differ between the two sources')
    if base['features'].shape != (20160, 119) or extra['features'].shape != (3600, 119):
        raise ValueError('Expected 20,160 original rows and 3,600 new edge rows')
    if set(extra['split']) != {'train'} or not extra['usable'].all() or not all(map(far_edge, actual_extra)):
        raise ValueError('All added edge rows must be eligible training poses')
    train = base['split'] == 'train'
    if set(extra['split_group']) & set(base['split_group'][~train]):
        raise ValueError('Added edge rows intersect a held-out group')
    candidates = train & ~np.array(list(map(far_edge, base_plan)))
    base_yaw = np.asarray([r['body_yaw_deg'] for r in base_plan])
    added_yaw = np.asarray([r['body_yaw_deg'] for r in actual_extra])
    rng = np.random.default_rng(REPLACEMENT_SEED)
    replaced = np.empty(len(actual_extra), dtype=np.intp)
    for yaw in range(360):
        additions = np.flatnonzero(added_yaw == yaw)
        pool = np.flatnonzero(candidates & (base_yaw == yaw))
        replaced[additions] = np.sort(rng.choice(pool, len(additions), replace=False))
    assert np.array_equal(base_yaw[replaced], added_yaw)
    mixed_plan = base_plan.copy()
    for ix, new in zip(replaced, actual_extra, strict=True):
        mixed_plan[ix] = new
    combined = {}
    for key, original in base.items():
        if key in METADATA:
            combined[key] = original
            continue
        # A common dtype keeps the longer path and episode strings from being truncated.
        new = original.astype(np.result_type(original.dtype, extra[key].dtype))
        new[replaced] = extra[key]
        np.testing.assert_array_equal(new[~train], original[~train])
        combined[key] = new
    assert np.array_equal(combined['split'], base['split'])
    assert len(set(combined['episode_id'])) == len(base_plan)
    assert len({tuple(row['person_pose_world'][:2]) for row in mixed_plan}) == len(mixed_plan)
    np.savez_compressed(output / 'dataset119_edge_mix.npz', **combined)
    report = dict(total=len(base_plan), training=int(train.sum()), validation=int((base['split']=='validation').sum()),
                  test=int((base['split']=='test').sum()), replacement_seed=REPLACEMENT_SEED,
                  before=count_far(base_plan, train), after=count_far(mixed_plan, train),
                  added=count_far(actual_extra, extra['split']=='train'),
                  removed_episode_ids=base['episode_id'][replaced].tolist())
    (output / 'mixture.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    print({key: value for key, value in report.items() if key != 'removed_episode_ids'}, flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    make_mix(parser.parse_args().output)

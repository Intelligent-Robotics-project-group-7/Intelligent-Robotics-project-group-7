"""Train MLP-B directly on observed YOLO joints and stereo depth."""

import argparse
import json

import numpy as np
import torch
from torch.utils.data import Sampler

from prepare import CHANNELS, COCO, ROOT
from train import ARCHITECTURES, fit_scaler, standardize, train_one
from train_near import NEAR_MULTIPLIER

DEST = ROOT / 'mlp119/learned_occlusion_v1'
SEEDS = (42, 43, 44)
PHYSICAL_FRACTION = .15
CACHE_FIELDS = ('features', 'uv_valid', 'ground_truth_xy', 'split', 'split_group',
                'episode_id', 'mode', 'usable')


def read_cache(name):
    with np.load(DEST / f'{name}_raw.npz', allow_pickle=False) as packet:
        fields = ('split_group', 'episode_id') if name == 'dynamic' else CACHE_FIELDS
        data = {key: packet[key] for key in fields}
    if name != 'dynamic':
        assert data['features'].shape == (len(data['episode_id']), 119)
        assert np.isfinite(data['features']).all()
        assert data['uv_valid'].shape == (len(data['episode_id']), 17)
    return data


def rows(table, partition, occluded=False):
    usable = (table['split'] == partition) & table['usable']
    if occluded:
        usable &= table['mode'] != 'clear'
    return np.flatnonzero(usable)


def extract_rows(table, selected):
    return tuple(table[key][selected] for key in ('features', 'uv_valid', 'ground_truth_xy'))


def combine(parts):
    return tuple(np.concatenate(columns) for columns in zip(*parts, strict=True))


def draw_count(before, physical):
    """Keep the original near share among the unobstructed draws."""
    total = sum(before)
    near = round((total - physical) * before[1] / total)
    return (total - physical - near, near, physical)


class ObservationSampler(Sampler):
    """Keep an exact number of direct-observation draws per source and epoch."""

    def __init__(self, sizes, quotas, seed):
        self.sizes = sizes
        self.quotas = quotas
        self.generator = torch.Generator().manual_seed(seed)

    def __len__(self):
        return sum(self.quotas)

    def __iter__(self):
        selected = []
        offset = 0
        for size, quota in zip(self.sizes, self.quotas, strict=True):
            repeats, remainder = divmod(quota, size)
            selected.append(torch.arange(size).repeat(repeats) + offset)
            selected.append(torch.randperm(size, generator=self.generator)[:remainder] + offset)
            offset += size
        indices = torch.cat(selected)
        return iter(indices[torch.randperm(len(indices), generator=self.generator)].tolist())


def partitions():
    wide, near, static, dynamic = (read_cache(name) for name in ('wide', 'near', 'static', 'dynamic'))
    sizes = (len(rows(wide, 'train')), len(rows(near, 'train')))
    assert sizes == (13926, 1512)
    no_dynamic_group = ~np.isin(static['split_group'], np.unique(dynamic['split_group']))
    train_real = rows(static, 'train', occluded=True)
    validate_real = rows(static, 'validation', occluded=True)
    train_real = train_real[no_dynamic_group[train_real]]
    validate_real = validate_real[no_dynamic_group[validate_real]]
    assert len(train_real) and len(validate_real)
    assert not set(static['split_group'][train_real]) & set(static['split_group'][validate_real])
    assert not set(static['split_group'][np.r_[train_real, validate_real]]) & set(dynamic['split_group'])
    assert not set(static['episode_id'][np.r_[train_real, validate_real]]) & set(dynamic['episode_id'])
    assert not set(static['split_group'][train_real]) & set(static['split_group'][static['split'] == 'test'])
    for archive in (wide, near):
        test = archive['split'] == 'test'
        assert not set(archive['split_group'][test]) & set(archive['split_group'][~test])
    training = [
        extract_rows(wide, rows(wide, 'train')),
        extract_rows(near, np.tile(rows(near, 'train'), NEAR_MULTIPLIER)),
        extract_rows(static, train_real),
    ]
    clear_val = [
        extract_rows(wide, rows(wide, 'validation')),
        extract_rows(near, np.tile(rows(near, 'validation'), NEAR_MULTIPLIER)),
    ]
    clear_val_count = sum(len(part[0]) for part in clear_val)
    assert clear_val_count == 4308
    n_valid_physical = round(clear_val_count * PHYSICAL_FRACTION / (1 - PHYSICAL_FRACTION))
    fixed_val_indices = np.random.default_rng(11).choice(validate_real, size=n_valid_physical, replace=True)
    validation = combine([*clear_val, extract_rows(static, fixed_val_indices)])
    partition_record = {
        'wide_training_episodes': sizes[0], 'near_training_episodes': sizes[1],
        'physical_training_episodes': len(train_real),
        'physical_training_pose_groups': len(set(static['split_group'][train_real])),
        'physical_training_modes': {str(key): int(value) for key, value in
                                    zip(*np.unique(static['mode'][train_real], return_counts=True), strict=True)},
        'clear_validation_draws': clear_val_count, 'physical_validation_draws': n_valid_physical,
        'physical_validation_episodes': len(validate_real),
        'physical_validation_pose_groups': len(set(static['split_group'][validate_real])),
        'excluded_dynamic_pose_groups': np.unique(dynamic['split_group']).tolist(),
        'physical_training_ids': static['episode_id'][train_real].tolist(),
        'physical_validation_ids': static['episode_id'][validate_real].tolist(),
    }
    return training, validation, partition_record


def fit(seed, kind, epochs):
    torch.set_num_threads(2)
    training, validation, record = partitions()
    sizes = tuple(len(part[0]) for part in training)
    assert sizes[:2] == (13926, 4536)
    total = sum(sizes[:2])
    scaler = fit_scaler(*combine(training[:2])[:2])
    sampler = None
    quotas = (*sizes[:2], 0)
    if kind == 'learned':
        x, uv, y = combine(training)
        quotas = draw_count(sizes[:2], round(total * PHYSICAL_FRACTION))
        sampler = ObservationSampler(sizes, quotas, seed)
        sample = np.asarray(list(ObservationSampler(sizes, quotas, seed)))
        assert len(sample) == total
        offsets = np.cumsum((0, *sizes))
        assert tuple(int(np.count_nonzero((sample >= lo) & (sample < hi)))
                     for lo, hi in zip(offsets[:-1], offsets[1:], strict=True)) == quotas
    else:
        x, uv, y = combine(training[:2])

    vx, vu, vy = validation
    tensors = (torch.from_numpy(standardize(x, uv, *scaler)), torch.as_tensor(y, dtype=torch.float32))
    val_tensors = (torch.from_numpy(standardize(vx, vu, *scaler)), torch.as_tensor(vy, dtype=torch.float32))
    print(seed, kind, 'draws (wide, near, physical):', quotas,
          'physical training scenes:', sizes[2], 'physical validation:', record['physical_validation_episodes'],
          flush=True)
    model, curve, best = train_one('B', tensors, val_tensors, epochs, seed, sampler)
    if sampler is not None:
        for epoch in curve:
            epoch['train_huber'] *= len(y) / total
    saved_scaler = {key: torch.from_numpy(value) for key, value in
                    zip(('mean', 'scale', 'available'), scaler, strict=True)}
    output = DEST / f'{kind}_{seed}.pt'
    temporary = output.with_suffix('.pt.part')
    torch.save(dict(widths=ARCHITECTURES['B'], state_dict=model.state_dict(), coco_order=COCO,
                    channels=CHANNELS, scaler=saved_scaler), temporary)
    temporary.replace(output)
    report = dict(seed=seed, kind=kind, draws_wide_near_physical=quotas, total_draws=total,
                  epochs_ran=len(curve), best_epoch=best, curve=curve, data=record,
                  input='Raw YOLO coordinates and confidence with finite center-pixel stereo depth; no manual masking.')
    (DEST / f'{kind}_{seed}_fit.json').write_text(json.dumps(report, indent=2, allow_nan=False),
                                                 encoding='utf-8')
    print(seed, kind, 'done', len(curve), 'best epoch', best, flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('seed', type=int, choices=SEEDS)
    parser.add_argument('kinds', nargs='+', choices=('learned', 'raw_clear'))
    parser.add_argument('--epochs', type=int, default=100)
    args = parser.parse_args()
    for name in args.kinds:
        fit(args.seed, name, args.epochs)


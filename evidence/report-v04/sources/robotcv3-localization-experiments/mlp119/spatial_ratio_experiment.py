"""Retest MLP-B with the original near sampling share and existing scenes."""

import argparse
import json

import numpy as np
import torch
from torch.utils.data import Sampler

from train_near import sample, split_rows
from train_spatial_model import OUT, subsets
from prepare import CHANNELS, COCO
from train import ARCHITECTURES, standardize, train_one

DEST = OUT / 'near_ratio_2457'
SEEDS = (42, 43, 44)


class EpochSampler(Sampler):
    """Cover every scene each epoch and rotate the extra draws in each stratum."""

    def __init__(self, counts, draws, seed):
        self.counts = counts
        self.draws = draws
        self.generator = torch.Generator().manual_seed(seed)

    def __len__(self):
        return sum(self.draws)

    def __iter__(self):
        offset = 0
        blocks = []
        for count, draws in zip(self.counts, self.draws, strict=True):
            repeats, extra = divmod(draws, count)
            blocks.append(torch.arange(offset, offset + count).repeat(repeats))
            blocks.append(offset + torch.randperm(count, generator=self.generator)[:extra])
            offset += count
        indices = torch.cat(blocks)
        return iter(indices[torch.randperm(len(self), generator=self.generator)].tolist())


def fit(seed):
    torch.set_num_threads(2)
    base, added = subsets()
    strata = [(base[0], added[0]), (base[1], added[1])]
    scene_counts = [sum(len(split_rows(table, 'train')) for table, _ in group) for group in strata]
    baseline_draws = [len(split_rows(table, 'train')) * weight for table, weight in base]
    draws_before = [n * group[0][1] for n, group in zip(scene_counts, strata, strict=True)]
    total = sum(draws_before)
    near = round(total * baseline_draws[1] / sum(baseline_draws))
    draws = [total - near, near]
    assert scene_counts == [15049, 1829] and draws_before == [15049, 5487]
    assert draws == [15490, 5046]
    audit_sampler = EpochSampler(scene_counts, draws, seed)
    epochs = [np.asarray(list(audit_sampler)) for _ in range(2)]
    for indices in epochs:
        assert len(np.unique(indices)) == sum(scene_counts)
        assert (indices >= scene_counts[0]).sum() == near
    assert not np.array_equal(np.bincount(epochs[0]), np.bincount(epochs[1]))

    x, uv, y = sample([(table, 1) for group in strata for table, _ in group], 'train')
    vx, vuv, vy = sample(base, 'validation')
    assert len(y) == sum(scene_counts) and len(vy) == 4308
    scaler = torch.load(OUT / f'spatial_{seed}.pt', map_location='cpu', weights_only=True)['scaler']
    stats = {key: value.numpy() for key, value in scaler.items()}
    train = (torch.from_numpy(standardize(x, uv, **stats)), torch.tensor(y, dtype=torch.float32))
    val = (torch.from_numpy(standardize(vx, vuv, **stats)), torch.tensor(vy, dtype=torch.float32))
    print(f'Seed {seed} started with {draws} wide/near draws, {len(vy)} validation draws', flush=True)
    model, curve, best = train_one('B', train, val, 100, seed, EpochSampler(scene_counts, draws, seed))
    # The shared trainer divides its logged loss by the size of the input table.
    for row in curve:
        row['train_huber'] *= len(y) / total

    torch.save(dict(widths=ARCHITECTURES['B'], state_dict=model.state_dict(), coco_order=COCO,
                    channels=CHANNELS, scaler=scaler), DEST / f'ratio_{seed}.pt')
    report = dict(seed=seed, scenes_wide_near=scene_counts, pre_supplement_draws=baseline_draws,
                  supplemented_draws=draws_before, adjusted_draws=draws,
                  train_draws=total, validation_draws=len(vy), best_epoch=best, curve=curve)
    (DEST / f'ratio_{seed}_fit.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    print(f'Seed {seed} finished after {len(curve)} epochs, best epoch {best}', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('seed', type=int, choices=SEEDS)
    args = parser.parse_args()
    DEST.mkdir(exist_ok=True)
    fit(args.seed)


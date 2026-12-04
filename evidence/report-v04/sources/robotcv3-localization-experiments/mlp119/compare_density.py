"""Compare original and denser training runs on the same original test frames."""

import argparse
import json
from pathlib import Path

import numpy as np

from prepare import ROOT, SOURCES, read_jsonl


def compare(original, candidates):
    with np.load(original / 'test_predictions.npz', allow_pickle=False) as archive:
        baseline = dict(archive)
    angles = {r['episode_id']: abs(r['bearing_deg']) for r in read_jsonl(SOURCES[0] / 'observations.jsonl')}
    angle = np.array([angles.get(episode, np.nan) for episode in baseline['episode_id']])
    shared_geometry = np.isfinite(baseline['leg_center_xy']).all(axis=1)
    selections = {mode: baseline['mode'] == mode for mode in np.unique(baseline['mode'])}
    selections.update(overall=np.ones(len(angle), dtype=bool),
                      clear_shared_with_geometry=shared_geometry & (angle >= 0),
                      clear_shared_center=shared_geometry & (angle < 12),
                      clear_shared_middle=shared_geometry & (angle >= 12) & (angle < 24),
                      clear_shared_edge=shared_geometry & (angle >= 24))
    summary = {}
    truth = baseline['ground_truth_xy']
    for candidate in (original, *candidates):
        with np.load(candidate / 'test_predictions.npz', allow_pickle=False) as archive:
            for field in ('episode_id', 'ground_truth_xy', 'usable', 'mode'):
                if not np.array_equal(baseline[field], archive[field]):
                    raise ValueError(f'Test {field} changed in {candidate}')
            xy = archive['mlp_B_xy']
        error = np.linalg.norm(xy - truth, axis=1)
        slices = {}
        for label, selection in selections.items():
            finite = selection & np.isfinite(error)
            slices[label] = dict(frames=int(selection.sum()), predicted=int(finite.sum()),
                                 within_25cm=int((error[finite] <= .25).sum()))
            if finite.any():
                slices[label].update(mean_xy_cm=float(error[finite].mean() * 100),
                                     p95_xy_cm=float(np.quantile(error[finite], .95) * 100),
                                     mae_y_cm=float(np.abs(xy[finite, 1] - truth[finite, 1]).mean() * 100))
        metrics = json.loads((candidate / 'metrics.json').read_text())
        summary[candidate.name] = dict(splits=metrics['split'], test=slices)
    return summary


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('candidates', nargs='+', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    summary = compare(ROOT / 'mlp119/first_simulation', args.candidates)
    args.output.write_text(json.dumps(summary, indent=2, allow_nan=False), encoding='utf-8')

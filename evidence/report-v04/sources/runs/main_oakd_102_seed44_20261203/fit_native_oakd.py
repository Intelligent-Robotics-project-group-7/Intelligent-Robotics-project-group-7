"""Re-train CV4 on native Gazebo OAK-D data with depth zero reserved for missing reads."""

import argparse
import copy
import csv
import hashlib
import json
from pathlib import Path
import sys

from matplotlib.figure import Figure
import numpy as np
import torch
from torch import nn
from torch.utils.data import DataLoader, TensorDataset


HERE = Path(__file__).resolve().parent
TOOLS = HERE.parents[1]
RELEASE = TOOLS / 'robotcv4-release-worktree'
EXPERIMENT = TOOLS / 'robotcv3-localization-experiments/mlp119'
sys.path[:0] = [str(RELEASE), str(EXPERIMENT)]
from localization_v4.predict_rgbd import CHANNELS, COCO, WIDTHS, load_estimator, pose_features
from train import BATCH_SIZE, HUBER_DELTA_M, PATIENCE, LocalizationMLP, fit_scaler, standardize
from train_observed_occlusion import ObservationSampler


SEED = 44
EPOCHS = 100
TRAIN_DRAWS = (13926, 4536)
VAL_DRAWS = 4308
LUCAS_WEIGHT = RELEASE / 'model_weights/v4/learned_44.pt'
LUCAS_HASH = 'b472bfbaecd104fa6af3a326ae21c6a061af75043fbbca511277a2c61beb85b0'
MODELS = ('original_119', 'native_119', 'native_102')
NATIVE_WEIGHT = HERE / 'main_oakd_seed44_102.pt'


def layout(features, visible, scaler, count, *, depth_in_metres=True):
    inputs = standardize(features, visible, *scaler)
    if not depth_in_metres:
        return inputs
    # Z is optical-axis depth in metres. This bypasses centering so that exactly
    # zero has one meaning. U/V and the robot-relative XY retain normalisation.
    raw_nodes = features.reshape(-1, 17, 7)
    columns = inputs.reshape(-1, 17, 7)
    columns[:, :, 3] = raw_nodes[:, :, 3]
    assert np.array_equal(columns[:, :, 3] > 0, raw_nodes[:, :, 6] == 1)
    if count == 119:
        return inputs
    return np.ascontiguousarray(columns[:, :, :6].reshape(-1, 102))


def build_model(input_count):
    model = LocalizationMLP(WIDTHS)
    if input_count == 102:
        # Match every shared initial weight and keep the dropout RNG aligned.
        first_layer = model[0]
        with torch.random.fork_rng(devices=[]):
            model[0] = nn.Linear(input_count, WIDTHS[0])
        with torch.no_grad():
            shared = first_layer.weight.reshape(WIDTHS[0], len(COCO), len(CHANNELS))[:, :, :6]
            model[0].weight.copy_(shared.reshape(WIDTHS[0], input_count))
            model[0].bias.copy_(first_layer.bias)
    return model


def records(path):
    with np.load(path, allow_pickle=False) as packet:
        data = dict(packet)
    count = len(data['episode_id'])
    assert len(set(data['episode_id'])) == count
    assert data['features'].shape == (count, 119) and data['uv_valid'].shape == (count, 17)
    assert np.array_equal(data['usable'], data['usable'].astype(bool))
    assert np.isfinite(data['features']).all() and np.isfinite(data['ground_truth_xy']).all()
    assert np.array_equal(data['features'][:, 3::7] > 0, data['features'][:, 6::7] == 1)
    assert set(data['mode']) == {'clear'}, 'This round should contain only clear scenes'
    split_names = ('train', 'validation', 'test')
    split_group = {s: set(data['split_group'][data['split'] == s]) for s in split_names}
    assert set(data['split']) == set(split_names) and all(split_group.values())
    assert sum(map(len, split_group.values())) == len(set.union(*split_group.values()))
    if 'split_neighborhood' in data:
        neighborhoods = [set(data['split_neighborhood'][data['split'] == s]) for s in split_names]
        assert sum(map(len, neighborhoods)) == len(set.union(*neighborhoods))
    return data


def partitions(data):
    near = data.get('camera_forward_m', data['ground_truth_xy'][:, 0] + .0596) < 2.15
    training = (data['split'] == 'train') & data['usable']
    train = [np.flatnonzero(training & mask) for mask in (~near, near)]
    if any(len(p) == 0 for p in train):
        raise ValueError(f'Missing a clear training stratum: wide/near counts {[len(x) for x in train]}')
    valid = (data['split'] == 'validation') & data['usable']
    rng = np.random.default_rng(11)
    validation_rows = np.concatenate((np.flatnonzero(valid & ~near), np.tile(np.flatnonzero(valid & near), 3)))
    if not len(validation_rows):
        raise ValueError('No usable validation frames')
    val = np.resize(rng.permutation(validation_rows), VAL_DRAWS)
    clear_scaler = np.concatenate((train[0], np.tile(train[1], 3)))
    return train, val, clear_scaler


def fit(data, train, val, scaler, input_size):
    model_name = f'native_{input_size}'
    torch.manual_seed(SEED)
    model = build_model(input_size)
    criterion = nn.HuberLoss(delta=HUBER_DELTA_M)
    optimizer = torch.optim.AdamW(model.parameters(), lr=.001, weight_decay=.0001)
    inputs = layout(data['features'], data['uv_valid'], scaler, input_size)
    targets = torch.as_tensor(data['ground_truth_xy'], dtype=torch.float32)
    idx = np.concatenate(train)
    sampler = ObservationSampler(tuple(map(len, train)), TRAIN_DRAWS, SEED)
    loader = DataLoader(TensorDataset(torch.from_numpy(inputs[idx]), targets[idx]), sampler=sampler,
                        batch_size=BATCH_SIZE, generator=torch.Generator().manual_seed(SEED))
    val_x = torch.from_numpy(inputs[val])
    val_y = targets[val]
    best = float('inf')
    best_epoch, best_state = 0, None
    history = []
    print(f'{model_name}: {list(map(len, train))} unique frames per source, quotas {TRAIN_DRAWS}', flush=True)
    with (HERE / f'{model_name}_loss.jsonl').open('w', encoding='utf-8', buffering=1) as log:
        for epoch in range(1, EPOCHS + 1):
            model.train()
            train_loss = 0.
            for x, y in loader:
                optimizer.zero_grad()
                loss = criterion(model(x), y)
                loss.backward()
                optimizer.step()
                train_loss += loss.item() * len(y)
            model.eval()
            with torch.inference_mode():
                score = float(criterion(model(val_x), val_y))
            if not np.isfinite(score):
                raise ValueError('Non-finite validation loss')
            if score < best:
                best, best_epoch, best_state = score, epoch, copy.deepcopy(model.state_dict())
            entry = dict(epoch=epoch, train_huber=train_loss / len(sampler), val_huber=score,
                         best_epoch=best_epoch)
            history.append(entry)
            log.write(json.dumps(entry) + '\n')
            if epoch == 1 or epoch % 5 == 0:
                print(model_name, epoch, 'val', round(score, 7), 'best', best_epoch, flush=True)
            if epoch - best_epoch >= PATIENCE:
                break
    model.load_state_dict(best_state)
    model.eval()
    return model, dict(best_epoch=best_epoch, validation_huber=best, epochs=len(history))


def infer(model, normalizer, data, select, count, *, depth_in_metres):
    positions = np.full((len(data['episode_id']), 2), np.nan)
    x = layout(data['features'][select], data['uv_valid'][select], normalizer, count,
               depth_in_metres=depth_in_metres)
    with torch.inference_mode():
        positions[select] = model(torch.from_numpy(x)).numpy()
    assert np.isfinite(positions[select]).all()
    return positions


def measure(estimate, truth):
    error = 100 * (estimate - truth)
    x, y = error.T
    plan = np.linalg.norm(error, axis=1)
    return dict(x_mae_cm=float(np.abs(x).mean()), y_mae_cm=float(np.abs(y).mean()),
                x_bias_cm=float(x.mean()), y_bias_cm=float(y.mean()),
                xy_mean_cm=float(plan.mean()), xy_p95_cm=float(np.quantile(plan, .95)))


def assess(data, models, scalers):
    test = data['split'] == 'test'
    usable = data['usable'].astype(bool)
    predictions = {name: infer(net, scaler, data, test & usable, width,
                               depth_in_metres=name != 'original_119')
                   for name, net, scaler, width in zip(MODELS, models, scalers, (119, 119, 102), strict=True)}
    flag = data['features'][:, 6::7].astype(bool)
    observed = data['uv_valid'].astype(bool)
    assert np.all(~flag | observed)
    missing = observed & ~flag
    forward = data.get('camera_forward_m', data['ground_truth_xy'][:, 0] + .0596)
    bearing = data['bearing_deg']
    groups = {
        'test_all': test, 'close_clear': test & (forward < 2.15),
        'wide_clear': test & (forward >= 2.15),
        'far_clear': test & (forward >= 4.8),
        'far_left': test & (forward >= 4.) & (bearing >= 20.),
        'far_right': test & (forward >= 4.) & (bearing <= -20.),
        'missing_depth': test & usable & missing.any(axis=1),
        'all_17_depths': test & usable & flag.all(axis=1),
    }
    truth = data['ground_truth_xy']
    report = {}
    for group, mask in groups.items():
        same = mask & usable
        report[group] = dict(
            frames=int(mask.sum()), common=int(same.sum()),
            frames_with_any_missing_depth=int((mask & missing.any(axis=1)).sum()),
            missing_depth_reads=int(missing[mask].sum()), observed_2d_joints=int(observed[mask].sum()),
            frames_without_usable_pose=int((mask & ~usable).sum()),
            models={name: measure(xy[same], truth[same]) for name, xy in predictions.items()} if same.any() else {},
        )
    with (HERE / 'native_oakd_test_predictions.csv').open('w', newline='', encoding='utf-8-sig') as stream:
        writer = csv.writer(stream)
        writer.writerow(['episode_id', 'split_group', 'mode', 'pose_available', 'joints_with_valid_depth',
                         'detected_joints_missing_depth', 'truth_x_m', 'truth_y_m',
                         *[f'{name}_{axis}_m' for name in MODELS for axis in 'xy']])
        for i in np.flatnonzero(test):
            writer.writerow([data['episode_id'][i], data['split_group'][i], data['mode'][i], int(usable[i]),
                             int(flag[i].sum()), int(missing[i].sum()), *truth[i],
                             *[v if np.isfinite(v) else '' for xy in predictions.values() for v in xy[i]]])
    return report


def plot(report):
    figure = Figure(figsize=(11.8, 4.6), layout='constrained')
    panels = figure.subplots(1, 2, sharey=True)
    for panel, group, label in zip(
            panels, ('test_all', 'close_clear'), ('All clear holdouts', 'Close clear holdouts'), strict=True):
        row = report[group]
        if not row['common']:
            continue
        for j, (name, legend, color) in enumerate(zip(
                MODELS, ('Released 119D', 'Native 119D', 'Native 102D'), ('#446680', '#b57445', '#226c63'),
                strict=True)):
            values = [row['models'][name][k] for k in ('x_mae_cm', 'y_mae_cm', 'xy_mean_cm')]
            bars = panel.bar(np.arange(3) + (j - 1) * .25, values, width=.23, label=legend, color=color)
            panel.bar_label(bars, fmt='%.1f', padding=3, fontsize=9)
        panel.set_title(f'{label} · {row["common"]} matched views', loc='left')
        panel.set_xticks(np.arange(3), ('Forward X', 'Lateral Y', 'Planar XY'))
        panel.set_ylabel('Mean error (cm)')
        panel.legend(frameon=False, fontsize=9)
        panel.grid(axis='y', alpha=.25)
        panel.set_axisbelow(True)
        panel.spines[['top', 'right']].set_visible(False)
    figure.suptitle('TurtleBot 4 · native OAK-D holdout', fontsize=17, fontweight='bold')
    figure.savefig(HERE / 'native_oakd_comparison.png', dpi=145)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset', type=Path, default=HERE / 'training_data.npz')
    args = parser.parse_args()
    data = records(args.dataset)
    torch.set_num_threads(2)
    train, val, clear_scaler = partitions(data)
    scaler = fit_scaler(data['features'][clear_scaler], data['uv_valid'][clear_scaler])
    assert hashlib.sha256(LUCAS_WEIGHT.read_bytes()).hexdigest() == LUCAS_HASH
    original, raw_scaler = load_estimator(LUCAS_WEIGHT)
    old_scaler = tuple(raw_scaler[key].numpy() for key in ('mean', 'scale', 'available'))
    native_119, report_119 = fit(data, train, val, scaler, 119)
    native_102, report_102 = fit(data, train, val, scaler, 102)
    for model, width, fit_info in ((native_102, 102, report_102), (native_119, 119, report_119)):
        # Both native models share the same six inputs per joint. Only the control
        # receives the original explicit validity bit as a seventh input.
        file = NATIVE_WEIGHT if width == 102 else HERE / 'main_oakd_seed44_119_control.pt'
        checkpoint = dict(
            native_oakd_version=1, input_features=width, widths=WIDTHS,
            channels=CHANNELS[:6] if width == 102 else CHANNELS, coco_order=COCO,
            depth_encoding='positive_metres_zero_missing',
            weights=model.state_dict(),
            normalization={key: torch.from_numpy(value)
                           for key, value in zip(('mean', 'scale', 'available'), scaler, strict=True)},
        )
        torch.save(checkpoint, file)
        disk = torch.load(file, map_location='cpu', weights_only=True)
        restored = build_model(width).eval()
        restored.load_state_dict(disk['weights'])
        batch = torch.from_numpy(layout(data['features'][val[:16]], data['uv_valid'][val[:16]], scaler, width))
        with torch.inference_mode():
            torch.testing.assert_close(restored(batch), model(batch), atol=0, rtol=0)
        fit_info.update(checkpoint=str(file), sha256=hashlib.sha256(file.read_bytes()).hexdigest())

    report = assess(data, (original, native_119, native_102), (old_scaler, scaler, scaler))
    output = {
        'dataset': str(args.dataset.resolve()), 'seed': SEED, 'draws_per_epoch': TRAIN_DRAWS,
        'validation_draw_count': VAL_DRAWS, 'batch_size': BATCH_SIZE, 'early_stopping_patience': PATIENCE,
        'training_scope': 'Clear only. Box occlusion is deferred.',
        'native_control': 'Same native features and training draws as 102D, plus one validity bit per joint.',
        'learning_rate': .001, 'weight_decay': .0001, 'huber_delta_m': HUBER_DELTA_M,
        'split_totals': {name: int((data['split'] == name).sum()) for name in ('train', 'validation', 'test')},
        'unique_usable_training_per_source': list(map(len, train)),
        'native_119_fit': report_119, 'native_102_fit': report_102,
        'released_119_checkpoint_sha256': LUCAS_HASH,
        'metrics': report,
    }
    (HERE / 'native_oakd_metrics.json').write_text(json.dumps(output, indent=2, allow_nan=False), encoding='utf-8')
    plot(report)
    for name, row in report.items():
        print(name, row, flush=True)


if __name__ == '__main__':
    main()

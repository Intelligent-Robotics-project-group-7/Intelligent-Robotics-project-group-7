"""Fit the native OAK-D CV4 MLP with 119 inputs and a frozen holdout."""

import argparse
import copy
import csv
import hashlib
import json
import math
from pathlib import Path
import sys

from matplotlib.figure import Figure
import numpy as np
import torch
from torch import nn
from torch.utils.data import DataLoader, TensorDataset


HERE = Path(__file__).resolve().parent
PREVIOUS = HERE.parent / 'main_oakd_102_seed44_20261203'
sys.path.insert(0, str(PREVIOUS))
from fit_native_oakd import (
    BATCH_SIZE, CHANNELS, COCO, EPOCHS, HUBER_DELTA_M, LUCAS_HASH, LUCAS_WEIGHT,
    PATIENCE, SEED, TRAIN_DRAWS, WIDTHS, ObservationSampler, build_model, fit_scaler,
    infer, layout, load_estimator, measure, partitions, records,
)


OLD_DATA = PREVIOUS / 'training_data.npz'
OLD_NATIVE_WEIGHT = PREVIOUS / 'main_oakd_seed44_119_control.pt'
OLD_DATA_HASH = 'b34a2a54bbb60750070a270466f0f5c85734e33277eb9b454900feb0ddaf12c2'
OLD_NATIVE_HASH = 'fc4cf7d46aed2c73dcb07a11fc08eaae82fa0d9af57f6ec693a57b43aaa132bf'
EXPECTED = 20_160
NEAR_M = 2.15
NEAR_SHARE = TRAIN_DRAWS[1] / sum(TRAIN_DRAWS)
WIDTH = 119
NORMALIZER_KEYS = ('mean', 'scale', 'available')
MODELS = ('original_119', 'previous_native_119', 'dense_native_119')


def sha256(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def spatial_neighborhoods(forward, bearing):
    distance_edges = (.65, 1.43, 2.15, 2.75, 3.36, 4., 4.71, 5.53)
    radius_bands = np.searchsorted(distance_edges, forward, side='right') - 1
    limit = np.interp(forward, [.84, 1.43, 2.75, 5.53], [18., 22., 27., 31.])
    angle_bands = np.floor((bearing / limit + 1.) * 4).astype(int)
    if ((radius_bands < 0) | (radius_bands >= 7) | (angle_bands < 0) | (angle_bands >= 8)).any():
        raise ValueError('Dense coordinates are outside the planned camera field')
    return np.asarray([f'n{d}-{a}' for d, a in zip(radius_bands, angle_bands, strict=True)])


def load_dense(path, old, pilot):
    with np.load(path, allow_pickle=False) as archive:
        fields = ('features', 'uv_valid', 'ground_truth_xy', 'episode_id', 'mode',
                  'split', 'split_group', 'split_neighborhood', 'camera_forward_m',
                  'bearing_deg', 'body_yaw_deg', 'usable')
        data = {key: archive[key] for key in fields}
    n = len(data['episode_id'])
    if n == 0 or (not pilot and n != EXPECTED):
        raise ValueError(f'Expected {EXPECTED:,} fresh captures for the complete experiment, found {n:,}')
    if set(data['split']) != {'train'} or set(data['mode']) != {'clear'}:
        raise ValueError('Dense data must contain clear training scenes only')
    if len(set(data['episode_id'])) != n:
        raise ValueError('Duplicate dense episode ID')
    if (data['features'].shape != (n, WIDTH) or data['uv_valid'].shape != (n, 17)
            or data['ground_truth_xy'].shape != (n, 2) or data['usable'].shape != (n,)):
        raise ValueError('Invalid dense data layout')
    if not np.isin(data['usable'], (0, 1)).all():
        raise ValueError('Dense pose availability must be binary')
    if not np.isin(data['uv_valid'], (0, 1)).all():
        raise ValueError('Dense joint presence must be binary')
    for field in ('features', 'ground_truth_xy', 'camera_forward_m', 'bearing_deg', 'body_yaw_deg'):
        if not np.isfinite(data[field]).all():
            raise ValueError(f'Nonfinite values in dense field {field}')
    depth = data['features'][:, 3::7]
    mask = data['features'][:, 6::7]
    if (not np.isin(mask, (0, 1)).all() or (depth < 0).any() or (mask > data['uv_valid']).any()
            or not np.array_equal(depth > 0, mask == 1)):
        raise ValueError('Dense data must encode valid native depth as positive metres')
    heldout = old['split'] != 'train'
    allowed = set(old['split_neighborhood'][~heldout])
    actual = spatial_neighborhoods(data['camera_forward_m'], data['bearing_deg'])
    if not np.array_equal(data['split_neighborhood'], actual) or not set(actual) <= allowed:
        raise ValueError('Dense data entered a reserved validation or test neighborhood')
    for field in ('episode_id', 'split_group'):
        if set(data[field]) & set(old[field][heldout]):
            raise ValueError(f'Dense scenes overlap frozen validation/test on {field}')
    if not pilot and set(data['episode_id']) & set(old['episode_id']):
        raise ValueError('Dense experiment expects newly captured episode IDs')
    data['usable'] = data['usable'].astype(bool)
    data['uv_valid'] = data['uv_valid'].astype(bool)
    return data


def exact_quotas(sizes):
    wide, near = sizes
    if min(sizes) < 1:
        raise ValueError('Dense training requires both near and wider views')
    total = max(sum(TRAIN_DRAWS), math.ceil(wide / (1. - NEAR_SHARE)), math.ceil(near / NEAR_SHARE))
    n_near = round(total * NEAR_SHARE)
    assert total - n_near >= wide and n_near >= near
    return total - n_near, n_near


def prepare_training(data, old):
    near = data['camera_forward_m'] < NEAR_M
    rows = tuple(np.flatnonzero(data['usable'] & mask) for mask in (~near, near))
    sizes = tuple(map(len, rows))
    quotas = exact_quotas(sizes)
    dense_rows = np.concatenate(rows)
    scaler_rows = np.r_[rows[0], np.tile(rows[1], 3)]
    scaler = fit_scaler(data['features'][scaler_rows], data['uv_valid'][scaler_rows])
    inputs = layout(data['features'][dense_rows], data['uv_valid'][dense_rows], scaler, WIDTH)
    targets = data['ground_truth_xy'][dense_rows].astype(np.float32, copy=False)
    _, val, _ = partitions(old)
    val_x = layout(old['features'][val], old['uv_valid'][val], scaler, WIDTH)
    val_y = old['ground_truth_xy'][val].astype(np.float32, copy=False)
    assert len(set(val)) == 143
    print(f'Usable real frames: wide={sizes[0]}, near={sizes[1]}. '
          f'Per epoch: wide={quotas[0]}, near={quotas[1]}. '
          f'Frozen validation: {len(set(val))} distinct frames.', flush=True)
    return scaler, sizes, quotas, TensorDataset(torch.from_numpy(inputs), torch.from_numpy(targets)), (
        torch.from_numpy(val_x), torch.from_numpy(val_y))


def fit(dataset, val, sizes, quotas, epochs, log_file):
    torch.manual_seed(SEED)
    model = build_model(WIDTH)
    criterion = nn.HuberLoss(delta=HUBER_DELTA_M)
    optimizer = torch.optim.AdamW(model.parameters(), lr=.001, weight_decay=.0001)
    sampler = ObservationSampler(sizes, quotas, SEED)
    loader = DataLoader(dataset, sampler=sampler, batch_size=BATCH_SIZE,
                        generator=torch.Generator().manual_seed(SEED))
    best, best_epoch, best_state = float('inf'), 0, None
    with log_file.open('w', encoding='utf-8', buffering=1) as log:
        for epoch in range(1, epochs + 1):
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
                score = float(criterion(model(val[0]), val[1]))
            if not np.isfinite(score) or not np.isfinite(train_loss):
                raise ValueError('Non-finite training or validation loss')
            if score < best:
                best, best_epoch, best_state = score, epoch, copy.deepcopy(model.state_dict())
            log.write(json.dumps(dict(epoch=epoch, train_huber=train_loss / len(sampler),
                                      val_huber=score, best_epoch=best_epoch)) + '\n')
            if epoch == 1 or epoch % 5 == 0:
                print(f'Epoch {epoch:3d} validation Huber {score:.8f} best {best_epoch}', flush=True)
            if epoch - best_epoch >= PATIENCE:
                break
    model.load_state_dict(best_state)
    return model.eval(), dict(best_epoch=best_epoch, validation_huber=best, epochs=epoch)


def write_checkpoint(path, model, scaler, features):
    checkpoint = dict(
        native_oakd_version=1, input_features=WIDTH, widths=WIDTHS,
        channels=CHANNELS, coco_order=COCO, depth_encoding='positive_metres_zero_missing',
        weights=model.state_dict(),
        normalization={key: torch.from_numpy(value)
                       for key, value in zip(NORMALIZER_KEYS, scaler, strict=True)},
    )
    temp = path.with_suffix('.pending')
    torch.save(checkpoint, temp)
    state = torch.load(temp, map_location='cpu', weights_only=True)
    restored = build_model(WIDTH).eval()
    restored.load_state_dict(state['weights'])
    with torch.inference_mode():
        torch.testing.assert_close(model(features), restored(features), atol=0, rtol=0)
    temp.replace(path)


def previous_models():
    if sha256(OLD_NATIVE_WEIGHT) != OLD_NATIVE_HASH or sha256(LUCAS_WEIGHT) != LUCAS_HASH:
        raise ValueError('Frozen baseline checkpoint content changed')
    old, scale = load_estimator(LUCAS_WEIGHT)
    saved = torch.load(OLD_NATIVE_WEIGHT, map_location='cpu', weights_only=True)
    if (saved['input_features'] != WIDTH or saved['depth_encoding'] != 'positive_metres_zero_missing'
            or tuple(saved['channels']) != CHANNELS):
        raise ValueError('Unexpected previous native baseline preprocessing')
    native = build_model(WIDTH).eval()
    native.load_state_dict(saved['weights'])
    return (
        (old, tuple(scale[key].numpy() for key in NORMALIZER_KEYS), False),
        (native, tuple(saved['normalization'][key].numpy() for key in NORMALIZER_KEYS), True),
    )


def assess(old, models, csv_file):
    test = old['split'] == 'test'
    same = test & old['usable']
    truth = old['ground_truth_xy']
    if (int(test.sum()), int(same.sum())) != (144, 140):
        raise ValueError('Unexpected frozen test coverage')
    predicted = {name: infer(model, scaler, old, same, WIDTH, depth_in_metres=metric_z)
                 for name, (model, scaler, metric_z) in zip(MODELS, models, strict=True)}
    x = old['camera_forward_m']
    bearing = old['bearing_deg']
    left, right = bearing >= 20., bearing <= -20.
    depth_valid = old['features'][:, 6::7].astype(bool)
    missing = old['uv_valid'] & ~depth_valid
    groups = {
        'test_all': test,
        'near_1_3': test & (x < 1.3),
        'close_clear': test & (x < NEAR_M),
        'wide_clear': test & (x >= NEAR_M),
        'far_clear': test & (x >= 4.8),
        'left_edge': test & left,
        'right_edge': test & right,
        'far_left': test & (x >= 4.) & left,
        'far_right': test & (x >= 4.) & right,
        'missing_depth': same & missing.any(axis=1),
    }
    report = {}
    for label, group in groups.items():
        paired = group & same
        report[label] = dict(frames=int(group.sum()), common=int(paired.sum()),
                             positions=int(np.unique(old['split_group'][paired]).size),
                             models={name: measure(prediction[paired], truth[paired])
                                     for name, prediction in predicted.items()} if paired.any() else {})
    for label, a, b in (('edge_macro', 'left_edge', 'right_edge'),
                        ('far_edge_macro', 'far_left', 'far_right')):
        lhs, rhs = report[a], report[b]
        report[label] = dict(
            left_common=lhs['common'], right_common=rhs['common'],
            method='Equal arithmetic mean of the two side-specific metrics, including side-specific P95.',
            models={name: {metric: (value + rhs['models'][name][metric]) / 2.
                           for metric, value in lhs['models'][name].items()}
                    for name in lhs['models']} if rhs['models'] else {},
        )
    with csv_file.open('w', newline='', encoding='utf-8-sig') as stream:
        writer = csv.writer(stream)
        writer.writerow(['episode_id', 'split_group', 'split_neighborhood', 'pose_available',
                         'camera_forward_m', 'bearing_deg', 'joints_with_valid_depth',
                         'truth_x_m', 'truth_y_m',
                         *[f'{model}_{axis}_m' for model in MODELS for axis in 'xy']])
        for i in np.flatnonzero(test):
            writer.writerow([old['episode_id'][i], old['split_group'][i], old['split_neighborhood'][i],
                             int(same[i]), x[i], bearing[i], int(depth_valid[i].sum()), *truth[i],
                             *[v if same[i] else '' for estimates in predicted.values() for v in estimates[i]]])
    return report


def plot(report, dst, pilot):
    figure = Figure(figsize=(14, 7), layout='constrained')
    axes = figure.subplots(2, 4).flat
    groups = [('test_all', 'All holdouts'), ('near_1_3', 'Forward <1.3 m'),
              ('close_clear', 'Forward <2.15 m'), ('far_clear', 'Forward ≥4.8 m'),
              ('edge_macro', 'Left / right equal mean'), ('left_edge', 'Left edge ≥20°'),
              ('right_edge', 'Right edge ≤−20°'), ('far_edge_macro', 'Far edge equal mean')]
    for ax, (key, title) in zip(axes, groups, strict=True):
        row = report[key]
        if not row['models']:
            ax.set_visible(False)
            continue
        if 'common' in row:
            subtitle = f'{row["common"]} frames · {row["positions"]} positions'
        else:
            subtitle = f'{row["left_common"]} left / {row["right_common"]} right'
        for index, (model, label, color) in enumerate((
                ('previous_native_119', 'Previous 119D', '#556b80'),
                ('dense_native_119', 'Pilot 119D' if pilot else 'Dense 119D', '#117c71'))):
            vals = [row['models'][model][field] for field in ('x_mae_cm', 'y_mae_cm', 'xy_mean_cm')]
            bars = ax.bar(np.arange(3) + (index - .5) * .32, vals, width=.30, color=color, label=label)
            ax.bar_label(bars, fmt='%.1f', padding=2, fontsize=8)
        ax.set_title(f'{title}\n{subtitle}', loc='left', fontsize=10)
        ax.set_xticks(range(3), ('X MAE', 'Y MAE', 'XY mean'))
        ax.set_ylabel('Mean error (cm)')
        ax.margins(y=.20)
        ax.grid(axis='y', alpha=.22)
        ax.set_axisbelow(True)
        ax.spines[['top', 'right']].set_visible(False)
    figure.axes[0].legend(frameon=False, fontsize=9)
    figure.suptitle('Native OAK-D localisation · frozen clear holdout', fontweight='bold')
    figure.savefig(dst, dpi=135)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset', type=Path, default=HERE / 'training_data.npz')
    parser.add_argument('--output', type=Path, default=HERE)
    parser.add_argument('--epochs', type=int, default=EPOCHS)
    parser.add_argument('--pilot', action='store_true',
                        help='Label outputs as an intermediate fit on fewer captured rows')
    args = parser.parse_args()
    if not 1 <= args.epochs <= EPOCHS:
        parser.error(f'--epochs must be 1–{EPOCHS}')
    torch.set_num_threads(2)
    if sha256(OLD_DATA) != OLD_DATA_HASH:
        raise ValueError('Frozen holdout data changed')
    old = records(OLD_DATA)
    data = load_dense(args.dataset, old, args.pilot)
    prefix = 'pilot' if args.pilot else 'dense'
    args.output.mkdir(parents=True, exist_ok=True)
    scaler, sizes, quotas, dataset, val = prepare_training(data, old)
    candidates = previous_models()
    model, history = fit(dataset, val, sizes, quotas, args.epochs,
                         args.output / f'{prefix}_119_loss.jsonl')
    weights = args.output / f'main_oakd_seed44_119_{prefix}.pt'
    write_checkpoint(weights, model, scaler, val[0][:16])
    report = assess(old, (*candidates, (model, scaler, True)),
                    args.output / f'{prefix}_119_test_predictions.csv')
    heading_bins = np.floor(data['body_yaw_deg'] % 360).astype(int)
    captured_by_heading = np.bincount(heading_bins, minlength=360)
    usable_by_heading = np.bincount(heading_bins[data['usable']], minlength=360)
    result = dict(
        complete_capture=not args.pilot, dataset=str(args.dataset.resolve()), dataset_sha256=sha256(args.dataset),
        actual_capture_count=len(data['episode_id']), usable_training_count=sum(sizes),
        usable_by_distance={'wide': sizes[0], 'near': sizes[1]},
        draws_per_epoch={'wide': quotas[0], 'near': quotas[1]}, near_draw_share=quotas[1] / sum(quotas),
        body_yaw_bins=int(np.count_nonzero(captured_by_heading)),
        usable_body_yaw_bins=int(np.count_nonzero(usable_by_heading)),
        captured_per_body_yaw_degree=captured_by_heading.tolist(),
        usable_per_body_yaw_degree=usable_by_heading.tolist(),
        train_neighborhoods=int(len(np.unique(data['split_neighborhood']))),
        setup=dict(seed=SEED, learning_rate=.001, weight_decay=.0001, batch_size=BATCH_SIZE,
                   huber_delta_m=HUBER_DELTA_M, depth_features='metric_Z_and_validity',
                   maximum_epochs=args.epochs, early_stopping_patience=PATIENCE,
                   frozen_validation_frames=143, source_training_frames_only=True),
        frozen_data_sha256=OLD_DATA_HASH, frozen_previous_native_sha256=OLD_NATIVE_HASH,
        released_119_checkpoint_sha256=LUCAS_HASH,
        checkpoint=dict(path=str(weights.resolve()), sha256=sha256(weights)),
        fit=history, metrics=report,
    )
    (args.output / f'{prefix}_119_metrics.json').write_text(json.dumps(result, indent=2, allow_nan=False),
                                                            encoding='utf-8')
    plot(report, args.output / f'{prefix}_119_comparison.png', args.pilot)
    for name, row in report.items():
        print(name, row, flush=True)


if __name__ == '__main__':
    main()

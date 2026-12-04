"""Train and compare MLPs that predict absolute pelvis XY in base_link."""

import argparse
import copy
import json
from pathlib import Path

import numpy as np
from sklearn.preprocessing import StandardScaler
import torch
from torch import nn
from torch.utils.data import DataLoader, TensorDataset

from prepare import CHANNELS, COCO


ARCHITECTURES = {'A': (128, 64, 32), 'B': (256, 128, 64, 32), 'C': (512, 256, 128, 64)}
DROPOUT = (.10, .10, .05)
BATCH_SIZE = 256
PATIENCE = 15
HUBER_DELTA_M = .25
SUCCESS_M = .25


class LocalizationMLP(nn.Sequential):
    def __init__(self, widths):
        layers = []
        incoming = len(COCO) * len(CHANNELS)
        for index, width in enumerate(widths):
            layers.append(nn.Linear(incoming, width))
            if index < len(widths) - 1:
                layers.extend((nn.LayerNorm(width), nn.ReLU(), nn.Dropout(DROPOUT[index])))
            else:
                layers.append(nn.ReLU())
            incoming = width
        layers.append(nn.Linear(incoming, 2))
        super().__init__(*layers)


def scaling_inputs(features, uv_valid):
    nodes = features.reshape(-1, len(COCO), len(CHANNELS))
    standard = np.concatenate((nodes[:, :, :2], nodes[:, :, 3:6]), axis=2)
    valid = np.concatenate((np.repeat(uv_valid[:, :, None], 2, axis=2),
                            np.repeat(nodes[:, :, 6:7] == 1, 3, axis=2)), axis=2)
    return np.where(valid, standard, np.nan).reshape(len(nodes), -1)


def fit_scaler(features, uv_valid):
    columns = scaling_inputs(features, uv_valid)
    available = np.isfinite(columns).any(axis=0)
    # Entirely absent fields are never estimable from the training partition.
    scaler = StandardScaler().fit(np.where(available, columns, 0))
    mean = scaler.mean_.astype(np.float32)
    scale = scaler.scale_.astype(np.float32)
    return mean, scale, available


def standardize(features, uv_valid, mean, scale, available):
    columns = scaling_inputs(features, uv_valid)
    scaled = np.where(np.isfinite(columns) & available, (columns - mean) / scale, 0)
    nodes = features.copy().reshape(-1, len(COCO), len(CHANNELS))
    nodes[:, :, [0, 1, 3, 4, 5]] = scaled.reshape(len(nodes), len(COCO), 5)
    return nodes.reshape(features.shape)


def train_one(name, train, validation, epochs, seed, sampler=None):
    torch.manual_seed(seed)
    model = LocalizationMLP(ARCHITECTURES[name])
    loss = nn.HuberLoss(delta=HUBER_DELTA_M)
    optimizer = torch.optim.AdamW(model.parameters(), lr=.001, weight_decay=.0001)
    loader = DataLoader(TensorDataset(*train), batch_size=BATCH_SIZE, shuffle=sampler is None, sampler=sampler,
                        generator=torch.Generator().manual_seed(seed))
    best_loss, best_epoch, best_state = float('inf'), 0, None
    history = []
    for epoch in range(1, epochs + 1):
        model.train()
        train_loss = 0.
        for features, truth in loader:
            optimizer.zero_grad()
            batch_loss = loss(model(features), truth)
            batch_loss.backward()
            optimizer.step()
            train_loss += batch_loss.item() * len(truth)
        model.eval()
        with torch.inference_mode():
            validation_loss = loss(model(validation[0]), validation[1]).item()
        if not np.isfinite(validation_loss):
            raise ValueError(f'{name} validation loss is nonfinite')
        history.append(dict(epoch=epoch, train_huber=train_loss / len(train[1]),
                            validation_huber=validation_loss))
        if validation_loss < best_loss:
            best_loss, best_epoch = validation_loss, epoch
            best_state = copy.deepcopy(model.state_dict())
        if epoch - best_epoch >= PATIENCE:
            break
    model.load_state_dict(best_state)
    return model, history, best_epoch


def metrics(predictions, targets, mask):
    available = mask & np.isfinite(predictions).all(axis=1)
    diff = predictions[available] - targets[available]
    distances = np.linalg.norm(diff, axis=1)
    summary = dict(frames=int(mask.sum()), predicted=int(available.sum()),
                   within_25cm=int((distances <= SUCCESS_M).sum()))
    if len(distances):
        summary.update(mean_xy_error_m=float(distances.mean()), rmse_xy_m=float(np.sqrt((distances**2).mean())),
                       p95_xy_m=float(np.quantile(distances, .95)),
                       mae_x_m=float(abs(diff[:, 0]).mean()), mae_y_m=float(abs(diff[:, 1]).mean()))
    return summary


def run(dataset, output, epochs, seed, architectures=ARCHITECTURES):
    torch.set_num_threads(2)
    with np.load(dataset, allow_pickle=False) as packet:
        table = dict(packet)
    usable, split, features = (table[key] for key in ('usable', 'split', 'features'))
    targets = table['ground_truth_xy'].astype(np.float32)
    train = usable & (split == 'train')
    validation = usable & (split == 'validation')
    test = split == 'test'
    mean, scale, available = fit_scaler(features[train], table['uv_valid'][train])
    x = torch.from_numpy(standardize(features, table['uv_valid'], mean, scale, available))
    y = torch.from_numpy(targets)
    modes = {mode: test & (table['mode'] == mode) for mode in np.unique(table['mode'])}
    modes['overall'] = test
    raw = np.where(table['raw_valid'][:, None], table['raw_xy'], np.nan)
    point_mean = table['keypoint_mean_xy']
    results = dict(
        config=dict(seed=seed, torch_version=str(torch.__version__), epochs_max=epochs,
                    patience=PATIENCE, batch_size=BATCH_SIZE, learning_rate=.001,
                    weight_decay=.0001, huber_delta_m=HUBER_DELTA_M, success_m=SUCCESS_M),
        split={part: dict(collected=int((split == part).sum()),
                          usable=int(((split == part) & usable).sum()))
               for part in ('train', 'validation', 'test')},
        baselines={name: {mode: metrics(positions, targets, mask) for mode, mask in modes.items()}
                   for name, positions in [('leg_center', raw), ('keypoint_mean', point_mean)]},
        models={},
    )
    predictions = dict(episode_id=table['episode_id'][test], mode=table['mode'][test],
                       ground_truth_xy=targets[test], usable=usable[test], yolo_matched=table['matched'][test],
                       leg_center_xy=raw[test], keypoint_mean_xy=point_mean[test])
    for name in architectures:
        widths = ARCHITECTURES[name]
        model, history, epoch = train_one(name, (x[train], y[train]), (x[validation], y[validation]), epochs, seed)
        checkpoint = output / f'mlp_{name}.pt'
        torch.save(dict(state_dict=model.state_dict(), widths=list(widths), coco_order=list(COCO),
                        channels=list(CHANNELS), scaler=dict(mean=torch.from_numpy(mean),
                        scale=torch.from_numpy(scale), available=torch.from_numpy(available)),
                        pose_model_sha256=table['pose_model_sha256'].item()), checkpoint)
        saved = torch.load(checkpoint, map_location='cpu', weights_only=True)
        restored = LocalizationMLP(saved['widths'])
        restored.load_state_dict(saved['state_dict'])
        restored.eval()
        positions = np.full(targets.shape, np.nan, dtype=np.float32)
        evaluation = test & usable
        saved_scaler = {key: value.numpy() for key, value in saved['scaler'].items()}
        restored_x = torch.from_numpy(standardize(features[evaluation], table['uv_valid'][evaluation],
                                                   **saved_scaler))
        with torch.inference_mode():
            pred = restored(restored_x)
            torch.testing.assert_close(pred, model(x[evaluation]))
            positions[evaluation] = pred.numpy()
        predictions[f'mlp_{name}_xy'] = positions[test]
        results['models'][name] = dict(
            widths=widths, epochs_ran=len(history), best_epoch=epoch,
            best_validation_huber=history[epoch-1]['validation_huber'],
            test={mode: metrics(positions, targets, mask) for mode, mask in modes.items()},
            paired={baseline: {
                mode: dict(mlp=metrics(positions, targets, mask & np.isfinite(base).all(axis=1) & usable),
                           baseline=metrics(base, targets, mask & np.isfinite(base).all(axis=1) & usable))
                for mode, mask in modes.items()}
                for baseline, base in [('leg_center', raw), ('keypoint_mean', point_mean)]},
        )
        (output / f'loss_{name}.json').write_text(json.dumps(history, indent=2), encoding='utf-8')
        print(name, 'best epoch', epoch, results['models'][name]['test']['overall'], flush=True)
    results['lowest_validation_loss_model'] = min(
        results['models'], key=lambda name: results['models'][name]['best_validation_huber'])
    np.savez_compressed(output / 'test_predictions.npz', **predictions)
    (output / 'metrics.json').write_text(json.dumps(results, indent=2, allow_nan=False), encoding='utf-8')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset', type=Path)
    parser.add_argument('--epochs', type=int, default=200)
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--models', nargs='+', choices=ARCHITECTURES, default=tuple(ARCHITECTURES))
    parser.add_argument('--output', type=Path, help='Directory for checkpoints and metrics')
    args = parser.parse_args()
    if args.epochs <= 0:
        parser.error('--epochs must be positive')
    output = args.output or args.dataset.parent
    output.mkdir(parents=True, exist_ok=True)
    run(args.dataset, output, args.epochs, args.seed, args.models)

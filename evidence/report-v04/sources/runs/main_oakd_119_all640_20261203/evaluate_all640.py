"""Evaluate frozen 119-D checkpoints only on genuine native 640×480 RGB-D test frames."""

import argparse
import csv
import json
from pathlib import Path
import sys

import numpy as np
import torch


HERE = Path(__file__).resolve().parent
DENSE = HERE.parent / 'main_oakd_119_dense20160_20261203'
WALL_RUN = HERE.parent / 'main_oakd_119_rear_wall_1to40m_20261203'
CAPTURE = WALL_RUN / 'capture'
WALL_DATA = WALL_RUN / 'wall_pose_data.npz'
WALL_REPORT = WALL_RUN / 'wall_depth_stats.json'
CACHED = DENSE / 'native_640_holdout'
DEFAULT_CHECKPOINT = HERE / 'main_oakd_seed44_119_all640.pt'
sys.path.insert(0, str(DENSE))
from build_dense_dataset import MODEL, MODEL_SHA256, checked_camera, json_rows, read_native_packet, save_json
from fit_dense_oakd import (CHANNELS, COCO, LUCAS_WEIGHT, NORMALIZER_KEYS, OLD_DATA, OLD_DATA_HASH,
                           OLD_NATIVE_WEIGHT, WIDTH, WIDTHS, build_model, infer, measure, previous_models, sha256)


def frozen_test():
    old_digest = sha256(OLD_DATA)
    if old_digest != OLD_DATA_HASH:
        raise ValueError('The original test assignment file changed')
    if sha256(MODEL) != MODEL_SHA256:
        raise ValueError('The original YOLO26x-Pose checkpoint changed')
    wall_report = json.loads(WALL_REPORT.read_text(encoding='utf-8'))
    if wall_report['dataset_sha256'] != sha256(WALL_DATA) or wall_report['pose_model_sha256'] != MODEL_SHA256:
        raise ValueError('Native high-resolution frame cache failed its provenance checks')

    with np.load(OLD_DATA, allow_pickle=False) as old:
        frozen = old['split'] == 'test'
        original = {key: old[key][frozen] for key in ('episode_id', 'split_group', 'split_neighborhood',
                     'ground_truth_xy', 'camera_forward_m', 'bearing_deg')}
    with np.load(WALL_DATA, allow_pickle=False) as observed:
        assert observed['native_camera_width'].item() == 640 and observed['native_camera_height'].item() == 480
        assert observed['pose_model_sha256'].item() == MODEL_SHA256
        clean = observed['variant'] == 'clean'
        keys = ('episode_id', 'source_episode_id', 'split', 'mode', 'ground_truth_xy', 'camera_forward_m',
                'bearing_deg', 'body_yaw_deg', 'features', 'uv_valid', 'usable', 'status', 'timestamp_ns',
                'image_path', 'depth_packet')
        data = {key: observed[key][clean] for key in keys}
    assert len(data['episode_id']) == len(set(data['episode_id'])) == 144
    assert len(set(data['source_episode_id'])) == 144
    assert set(data['source_episode_id']) == set(original['episode_id'])
    assert set(data['split']) == {'test'} and set(data['mode']) == {'clear'}
    assert data['features'].shape == (144, WIDTH) and data['uv_valid'].shape == (144, len(COCO))
    assert data['usable'].sum() == 143 and np.array_equal(data['uv_valid'].any(axis=1), data['usable'])
    assert not np.any(data['features'][~data['usable']])
    old_index = {episode: i for i, episode in enumerate(original['episode_id'])}
    idx = [old_index[episode] for episode in data['source_episode_id']]
    np.testing.assert_allclose(data['ground_truth_xy'], original['ground_truth_xy'][idx], atol=.005, rtol=0)
    for key in ('camera_forward_m', 'bearing_deg'):
        np.testing.assert_array_equal(data[key], original[key][idx])
    data.update({key: original[key][idx] for key in ('split_group', 'split_neighborhood')})
    return data, old_digest, wall_report


def check_raw_packets(data):
    rows = [row for row in json_rows(CAPTURE / 'frames.jsonl') if row['variant'] == 'clean']
    assert [row['source_episode_id'] for row in rows] == data['source_episode_id'].tolist()
    capture_config = json.loads((CAPTURE / 'capture_config.json').read_text(encoding='utf-8'))
    old_config = json.loads((OLD_DATA.parent / 'capture/capture_config.json').read_text(encoding='utf-8'))
    high = checked_camera(capture_config, old_config)
    if high[:2] != (640, 480) or capture_config['mesh_source_sha256'] != old_config['mesh_source_sha256']:
        raise ValueError('Test capture differs in camera resolution or person asset')
    model_depth = data['features'][:, 3::7]
    depth_valid = data['features'][:, 6::7] == 1
    assert np.array_equal(model_depth > 0., depth_valid) and np.isfinite(model_depth).all()
    for i, row in enumerate(rows):
        assert row['episode_id'] == data['episode_id'][i] and row['timestamp_ns'] == data['timestamp_ns'][i]
        np.testing.assert_array_equal(row['ground_truth_xy'], data['ground_truth_xy'][i])
        for key in ('image_path', 'depth_packet'):
            assert (CAPTURE / row[key]).resolve() == (WALL_RUN / data[key][i]).resolve()
        _, depth = read_native_packet(row, CAPTURE, high, 'image_path', 'depth_packet')
        observed = data['uv_valid'][i]
        uvs = data['features'][i].reshape(17, 7)[observed, :2].astype(float) * high[:2]
        pixels = np.minimum(np.floor(uvs + .5).astype(int), np.asarray(high[:2]) - 1)
        values = depth[pixels[:, 1], pixels[:, 0]]
        valid = np.isfinite(values) & (values >= .05) & (values <= 15.)
        np.testing.assert_array_equal(valid, depth_valid[i, observed])
        np.testing.assert_array_equal(values[valid], model_depth[i, depth_valid[i]])
    return {key: capture_config[key] for key in ('width', 'height', 'camera_frame', 'depth_encoding', 'k',
                                                 'camera_offset_m', 'camera_rotation', 'mesh_source_sha256')}


def check_all640_partitions(test, camera):
    train_path, validation_path = DENSE / 'training_data.npz', HERE / 'validation_640.npz'
    train_summary = json.loads((DENSE / 'validity_stats.json').read_text(encoding='utf-8'))
    val_summary = json.loads((HERE / 'validation_640_summary.json').read_text(encoding='utf-8'))
    train_hash, val_hash = sha256(train_path), sha256(validation_path)
    if train_summary['dataset_sha256'] != train_hash:
        raise ValueError('The native 640 training archive content changed')
    validation_manifest = HERE / 'capture/frames.jsonl'
    if val_summary['manifest_sha256'] != sha256(validation_manifest):
        raise ValueError('The native 640 validation manifest content changed')
    with np.load(train_path, allow_pickle=False) as train, np.load(validation_path, allow_pickle=False) as val:
        for archive, name, n in ((train, 'train', 20160), (val, 'validation', 144)):
            assert archive['native_camera_width'].item() == 640 and archive['native_camera_height'].item() == 480
            assert set(archive['split']) == {name} and set(archive['mode']) == {'clear'}
            assert len(archive['episode_id']) == len(set(archive['episode_id'])) == n
            assert archive['pose_model_sha256'].item() == MODEL_SHA256
        partitions = (set(train['split_neighborhood']), set(val['split_neighborhood']), set(test['split_neighborhood']))
        assert sum(map(len, partitions)) == len(set.union(*partitions))
        with np.load(OLD_DATA, allow_pickle=False) as old:
            assert set(val['source_episode_id']) == set(old['episode_id'][old['split'] == 'validation'])
        for key in ('camera_intrinsics', 'camera_offset_m', 'camera_rotation'):
            reference = camera['k' if key == 'camera_intrinsics' else key]
            np.testing.assert_allclose(np.ravel(reference), np.ravel(train_summary[key]), atol=1e-7, rtol=0)
            np.testing.assert_allclose(np.ravel(reference), np.ravel(val[key]), atol=1e-7, rtol=0)
        stages = {'training': {'archive': str(train_path), 'sha256': train_hash, 'frames': 20160,
                               'usable': int(train['usable'].sum()), 'neighborhoods': len(partitions[0])},
                  'validation': {'archive': str(validation_path), 'sha256': val_hash, 'frames': 144,
                                 'usable': int(val['usable'].sum()), 'neighborhoods': len(partitions[1]),
                                 'manifest_sha256': val_summary['manifest_sha256']}}
    return stages


def native_checkpoint(path):
    saved = torch.load(path, map_location='cpu', weights_only=True)
    if (saved['input_features'] != WIDTH or tuple(saved['widths']) != WIDTHS or tuple(saved['channels']) != CHANNELS
            or tuple(saved['coco_order']) != COCO or saved['depth_encoding'] != 'positive_metres_zero_missing'):
        raise ValueError(f'Unexpected native 119-D architecture or input layout: {path}')
    model = build_model(WIDTH).eval()
    model.load_state_dict(saved['weights'])
    scaler = tuple(saved['normalization'][key].numpy() for key in NORMALIZER_KEYS)
    return model, scaler, True


def check_cached_predictions(data, predictions):
    path = CACHED / 'native_640_test_predictions.csv'
    with path.open(newline='', encoding='utf-8-sig') as stream:
        rows = list(csv.DictReader(stream))
    assert [row['source_episode_id'] for row in rows] == data['source_episode_id'].tolist()
    assert [row['pose_status'] for row in rows] == data['status'].tolist()
    for i, row in enumerate(rows):
        assert row['position'] == data['split_group'][i] and int(row['timestamp_ns']) == data['timestamp_ns'][i]
        np.testing.assert_allclose([float(row[f'truth_{axis}_m']) for axis in 'xy'],
                                   data['ground_truth_xy'][i], rtol=0., atol=1e-6)
        for old_key, key in (('high_rgb', 'image_path'), ('high_depth', 'depth_packet')):
            assert Path(row[old_key]).resolve() == (WALL_RUN / data[key][i]).resolve()
    names = {'released_stereo44': 'stereo_mixed44', 'native119_small_320': 'native_119_previous',
             'native119_dense_selected320': 'native_119_dense_640'}
    for name, cached in names.items():
        expected = np.asarray([[float(row[f'{cached}_{axis}_m']) if row[f'{cached}_{axis}_m'] else np.nan
                                for axis in 'xy'] for row in rows])
        np.testing.assert_allclose(predictions[name], expected, rtol=0, atol=3e-6, equal_nan=True)


def score(data, predictions):
    x, bearing, truth = data['camera_forward_m'], data['bearing_deg'], data['ground_truth_xy']
    far, left, right = x >= 4.8, bearing >= 20., bearing <= -20.
    groups = {'overall': np.ones(len(x), dtype=bool), 'near_lt_1_3': x < 1.3,
              'close_lt_2_15': x < 2.15, 'far_ge_4_8': far, 'far_right_ge_4_8': far & right,
              'far_left_ge_4_8': far & left, 'left_edge': left, 'right_edge': right,
              'centre_bearing': ~(left | right)}
    results = {}
    for name, included in groups.items():
        outputs = {key: included & np.isfinite(xy).all(axis=1) for key, xy in predictions.items()}
        common = np.logical_and.reduce(list(outputs.values()))
        results[name] = info = dict(frames=int(included.sum()), paired=int(common.sum()),
                                    positions=len(set(data['split_group'][common])),
                                    neighborhoods=len(set(data['split_neighborhood'][common])), models={})
        for key, positions in predictions.items():
            info['models'][key] = entry = {'outputs': int(outputs[key].sum())}
            if common.any():
                pred, target = positions[common], truth[common]
                entry.update(measure(pred, target))
                ground_range_error = 100 * (np.linalg.norm(pred, axis=1) - np.linalg.norm(target, axis=1))
                entry.update(x_underestimates=int((pred[:, 0] < target[:, 0]).sum()),
                             range_mae_cm=float(np.abs(ground_range_error).mean()),
                             range_bias_cm=float(ground_range_error.mean()))
    return results


def write_rows(data, predictions):
    path = HERE / 'all640_test_predictions.csv'
    temporary = path.with_suffix('.pending.csv')
    with temporary.open('w', newline='', encoding='utf-8-sig') as stream:
        writer = csv.writer(stream)
        writer.writerow(['source_episode_id', 'episode_id', 'split_group', 'split_neighborhood',
                         'timestamp_ns', 'pose_status', 'camera_forward_m', 'bearing_deg', 'body_yaw_deg',
                         'valid_depth_joints', 'truth_x_m', 'truth_y_m', 'high_rgb', 'high_depth',
                         *[f'{name}_{key}' for name in predictions for key in ('x_m', 'y_m', 'x_error_cm', 'y_error_cm')]])
        for i, episode in enumerate(data['source_episode_id']):
            truth = data['ground_truth_xy'][i]
            writer.writerow([episode, data['episode_id'][i], data['split_group'][i], data['split_neighborhood'][i],
                             data['timestamp_ns'][i], data['status'][i], data['camera_forward_m'][i],
                             data['bearing_deg'][i], data['body_yaw_deg'][i], int(data['features'][i, 6::7].sum()),
                             *truth, str(WALL_RUN / data['image_path'][i]), str(WALL_RUN / data['depth_packet'][i]),
                             *[float(v) if np.isfinite(v) else '' for xy in predictions.values()
                               for v in (*xy[i], *(100 * (xy[i] - truth)))]])
    temporary.replace(path)


def run(checkpoint, dry_run):
    torch.set_num_threads(2)
    data, assignment_hash, capture_report = frozen_test()
    camera = check_raw_packets(data)
    native_stages = check_all640_partitions(data, camera)
    stereo, native = previous_models()
    dense_path = DENSE / 'main_oakd_seed44_119_dense.pt'
    dense_report = json.loads((DENSE / 'dense_119_metrics.json').read_text(encoding='utf-8'))
    if dense_report['checkpoint']['sha256'] != sha256(dense_path):
        raise ValueError('The prior dense checkpoint content changed')
    models = {'released_stereo44': stereo, 'native119_small_320': native,
              'native119_dense_selected320': native_checkpoint(dense_path)}
    metadata = {
        'released_stereo44': (LUCAS_WEIGHT, (640, 480), (640, 480), 'historical Lucas StereoSGBM'),
        'native119_small_320': (OLD_NATIVE_WEIGHT, (320, 240), (320, 240), 'native OAK-D'),
        'native119_dense_selected320': (dense_path, (640, 480), (320, 240), 'native OAK-D'),
    }
    if not dry_run:
        models['native119_all640'] = native_checkpoint(checkpoint)
        metadata['native119_all640'] = (checkpoint, (640, 480), (640, 480), 'native OAK-D')
    predictions = {name: infer(net, scaler, data, data['usable'], WIDTH, depth_in_metres=metric)
                   for name, (net, scaler, metric) in models.items()}
    check_cached_predictions(data, predictions)
    results = score(data, predictions)
    for group, info in results.items():
        print(group, f'{info["paired"]}/{info["frames"]}',
              {name: {k: round(m[k], 3) for k in ('x_bias_cm', 'y_bias_cm', 'xy_mean_cm') if k in m}
               for name, m in info['models'].items()}, flush=True)
    if dry_run:
        print('Dry run passed: the retained 640x480 inputs reproduced all three prior baseline predictions.', flush=True)
        return
    report = {
        'native_all640_training_provenance': native_stages,
        'final_test': {'condition': 'empty background', 'camera': camera,
                       'raw_capture_manifest': str(CAPTURE / 'frames.jsonl'), 'native_feature_archive': str(WALL_DATA),
                       'feature_archive_sha256': capture_report['dataset_sha256'],
                       'test_assignment_sha256': assignment_hash, 'pose_model_sha256': MODEL_SHA256,
                       'archived_baseline_csv': str(CACHED / 'native_640_test_predictions.csv'),
                       'sampled_usable_optical_depth_max_m': float(data['features'][:, 3::7].max())},
        'models': {name: {'checkpoint': str(path), 'sha256': sha256(path), 'training_rgbd_resolution': train,
                          'validation_rgbd_resolution': validation, 'training_sensor': sensor}
                   for name, (path, train, validation, sensor) in metadata.items()},
        'metrics': results,
    }
    write_rows(data, predictions)
    save_json(HERE / 'all640_test_metrics.json', report)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--checkpoint', default=DEFAULT_CHECKPOINT, type=Path)
    parser.add_argument('--dry-run', action='store_true', help='Check retained test inputs and frozen baselines without saving.')
    args = parser.parse_args()
    run(args.checkpoint.resolve(), args.dry_run)

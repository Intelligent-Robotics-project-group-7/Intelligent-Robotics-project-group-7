"""Compare frozen 119-D estimators on two disjoint native OAK-D 640×480 test cohorts."""

import argparse
from collections import Counter
import csv
import json
from pathlib import Path
import sys

import numpy as np
import torch


HERE = Path(__file__).resolve().parent
BALANCED = HERE.parent
RUNS = BALANCED.parent
ALL640 = RUNS / 'main_oakd_119_all640_20261203'
COARSE = RUNS / 'main_oakd_119_uniform_exact640_20261203'
ARCHIVE = BALANCED / 'balanced360_features_640.npz'
sys.path.insert(0, str(ALL640))
from evaluate_all640 import (CAPTURE, DEFAULT_CHECKPOINT, MODEL_SHA256, WALL_DATA, WALL_RUN,
                              WIDTH, check_raw_packets, frozen_test, infer, json_rows, native_checkpoint,
                              save_json, score, sha256)
from fit_dense_oakd import OLD_DATA


MODELS = {
    'previous_all640': DEFAULT_CHECKPOINT,
    'balanced_uniform': HERE / 'balanced119_uniform.pt',
    'balanced_near_weighted': HERE / 'balanced119_near_weighted.pt',
}
SOURCES = {
    'fresh_capture': (BALANCED, 'balanced360_new_features_640.npz', 'balanced360_new_feature_audit.json',
                      'manifest_sha256'),
    'existing_exact': (COARSE, 'uniform_exact_640_features.npz', 'uniform_exact_640_feature_audit.json',
                       'raw_manifest_sha256'),
}


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))


def verify_balanced_sources(data, camera):
    sources = {}
    for label, (root, filename, audit_name, manifest_key) in SOURCES.items():
        path, manifest = root / filename, root / 'capture/frames.jsonl'
        audit = read_json(root / audit_name)
        observed_hash, manifest_hash = sha256(path), sha256(manifest)
        if (audit['dataset_sha256'] != observed_hash or audit[manifest_key] != manifest_hash
                or audit['pose_model_sha256'] != MODEL_SHA256):
            raise ValueError(f'Native source hashes changed: {label}')
        config = read_json(root / 'capture/capture_config.json')
        for key in ('width', 'height', 'camera_frame', 'depth_encoding', 'mesh_source_sha256'):
            if config[key] != camera[key]:
                raise ValueError(f'Mismatched {key} in {label}')
        for key in ('k', 'camera_offset_m', 'camera_rotation'):
            np.testing.assert_allclose(config[key], camera[key], rtol=0, atol=1e-7)

        selection = np.flatnonzero(data['source_capture'] == label)
        with np.load(path, allow_pickle=False) as source:
            if (int(source['native_camera_width']), int(source['native_camera_height'])) != (640, 480):
                raise ValueError(f'{label} is not native 640×480')
            lookup = {key: i for i, key in enumerate(source['episode_id'])}
            source_rows = [lookup[value] for value in data['source_episode_id'][selection]]
            for key in ('features', 'uv_valid', 'usable', 'status', 'ground_truth_xy', 'body_yaw_deg',
                        'timestamp_ns', 'split', 'split_neighborhood', 'camera_forward_m', 'bearing_deg'):
                np.testing.assert_array_equal(data[key][selection], source[key][source_rows], err_msg=f'{label} {key}')
            for key in ('image_path', 'depth_packet'):
                raw = [root / value for value in source[key][source_rows]]
                if any(Path(master).resolve() != item.resolve() or not item.is_file()
                       for master, item in zip(data[key][selection], raw, strict=True)):
                    raise ValueError(f'Wrong raw asset reference for {label}: {key}')
        sources[label] = dict(archive=str(path), archive_sha256=observed_hash,
                              raw_manifest=str(manifest), raw_manifest_sha256=manifest_hash,
                              test_frames=len(selection))
    return sources


def balanced_test(original, camera):
    fields = ('episode_id', 'source_episode_id', 'source_capture', 'split', 'split_group', 'split_neighborhood',
              'ground_truth_xy', 'requested_center_xy', 'features', 'uv_valid', 'usable', 'status', 'timestamp_ns',
              'image_path', 'depth_packet', 'camera_forward_m', 'bearing_deg', 'body_yaw_deg')
    with np.load(ARCHIVE, allow_pickle=False) as master, np.load(OLD_DATA, allow_pickle=False) as old:
        assert master['pose_model_sha256'].item() == MODEL_SHA256
        assert (int(master['native_camera_width']), int(master['native_camera_height'])) == (640, 480)
        assert Counter(master['split']) == {'train': 17664, 'validation': 2496, 'test': 2880}
        memberships = {label: set(old['split_neighborhood'][old['split'] == label])
                       for label in ('train', 'validation', 'test')}
        assert sum(map(len, memberships.values())) == len(set.union(*memberships.values()))
        assigned = {label: set(master['split_neighborhood'][master['split'] == label]) for label in memberships}
        for label, expected in memberships.items():
            assert assigned[label] <= expected
        assert assigned['test'] == memberships['test']
        selected = master['split'] == 'test'
        data = {key: master[key][selected] for key in fields}
    assert len(set(data['episode_id'])) == len(set(data['source_episode_id'])) == 2880
    assert len(set(data['split_group'])) == 120 and set(Counter(data['split_group']).values()) == {24}
    assert data['features'].shape == (2880, WIDTH) and data['uv_valid'].shape == (2880, 17)
    assert int(data['usable'].sum()) == 2843 and np.array_equal(data['uv_valid'].any(axis=1), data['usable'])
    assert not np.any(data['features'][~data['usable']])
    assert set(data['source_capture']) == set(SOURCES)

    plan_path = BALANCED / 'balanced360_targets.jsonl'
    plan = [row for row in json_rows(plan_path) if row['split'] == 'test']
    assert [row['episode_id'] for row in plan] == data['episode_id'].tolist()
    assert [row['reuse_coarse_episode_id'] or row['episode_id'] for row in plan] == data['source_episode_id'].tolist()
    for key in ('split_group', 'split_neighborhood', 'requested_center_xy', 'body_yaw_deg'):
        np.testing.assert_array_equal(data[key], [row[key] for row in plan])
    assert set(data['source_episode_id']).isdisjoint(original['source_episode_id'])
    for key in ('image_path', 'depth_packet'):
        assert {Path(p).resolve() for p in data[key]}.isdisjoint((WALL_RUN / p).resolve() for p in original[key])
    exact_sites = np.unique(data['requested_center_xy'], axis=0)
    nearest_site_m = float(np.linalg.norm(exact_sites[:, None, :] - original['ground_truth_xy'][None, :, :], axis=2).min())
    assert nearest_site_m > 0.005
    return data, dict(feature_archive=str(ARCHIVE), feature_archive_sha256=sha256(ARCHIVE),
                      planned_sites=str(plan_path), planned_sites_sha256=sha256(plan_path),
                      n_test_positions=120, neighborhoods_by_split={label: sorted(values) for label, values in assigned.items()},
                      same_robot_camera_and_actor_as_original=True, no_shared_raw_packets_or_source_ids=True,
                      nearest_commanded_balanced_site_to_original_measured_centre_m=nearest_site_m,
                      raw_source_provenance=verify_balanced_sources(data, camera))


def compare(data, predictors):
    predictions = {name: infer(model, scaler, data, data['usable'], WIDTH, depth_in_metres=metric)
                   for name, (model, scaler, metric) in predictors.items()}
    groups = score(data, predictions)
    forward, bearing = data['camera_forward_m'], data['bearing_deg']
    selections = {'overall': np.ones(len(forward), bool), 'near_lt_1_3': forward < 1.3,
                  'close_lt_2_15': forward < 2.15, 'far_ge_4_8': forward >= 4.8,
                  'far_right_ge_4_8': (forward >= 4.8) & (bearing <= -20),
                  'far_left_ge_4_8': (forward >= 4.8) & (bearing >= 20), 'left_edge': bearing >= 20,
                  'right_edge': bearing <= -20, 'centre_bearing': np.abs(bearing) < 20}
    far_edges = (forward >= 4.8) & (np.abs(bearing) >= 20)
    selections['far_either_edge_ge_4_8'] = far_edges
    groups['far_either_edge_ge_4_8'] = score({key: values[far_edges] for key, values in data.items()},
                                            {name: values[far_edges] for name, values in predictions.items()})['overall']
    paired_available = np.logical_and.reduce([np.isfinite(xy).all(axis=1) for xy in predictions.values()])
    assert np.array_equal(data['usable'], paired_available)
    for group, selected in selections.items():
        entry = groups[group]
        entry['raw_positions'] = len(set(data['split_group'][selected]))
        entry['pose_status_counts'] = dict(Counter(data['status'][selected]))
        paired = selected & paired_available
        site, index = np.unique(data['split_group'][paired], return_inverse=True)
        if not len(site):
            continue
        baseline_error = 100 * np.linalg.norm(predictions['previous_all640'][paired] - data['ground_truth_xy'][paired], axis=1)
        for name, xy in predictions.items():
            result = entry['models'][name]
            error = 100 * np.linalg.norm(xy[paired] - data['ground_truth_xy'][paired], axis=1)
            means = np.bincount(index, weights=error) / np.bincount(index)
            result['site_macro_xy_mean_cm'] = float(means.mean())
            if name != 'previous_all640':
                difference = error - baseline_error
                result.update(xy_mean_delta_vs_previous_cm=float(difference.mean()),
                              xy_frames_better_than_previous=int((difference < 0).sum()),
                              xy_frames_equal_to_previous=int((difference == 0).sum()))
    return groups, predictions


def write_rows(datasets, predictions):
    path = HERE / 'balanced119_test_predictions.csv'
    pending = path.with_suffix('.pending.csv')
    with pending.open('w', newline='', encoding='utf-8-sig') as stream:
        writer = csv.writer(stream)
        writer.writerow(['dataset', 'episode_id', 'source_episode_id', 'source_capture', 'site_id', 'split_neighborhood',
                         'timestamp_ns', 'pose_status', 'usable', 'camera_forward_m', 'bearing_deg', 'body_yaw_deg',
                         'valid_depth_joints', 'truth_x_m', 'truth_y_m', 'rgb_640_path', 'depth_640_path',
                         *[f'{name}_{key}' for name in MODELS
                           for key in ('x_m', 'y_m', 'x_error_cm', 'y_error_cm', 'xy_error_cm')]])
        for label, data in datasets.items():
            for i, episode in enumerate(data['episode_id']):
                truth = data['ground_truth_xy'][i]
                values = []
                for xy in predictions[label].values():
                    pred = xy[i]
                    error = 100 * (pred - truth)
                    values.extend([*pred, *error, np.linalg.norm(error)] if np.isfinite(pred).all() else [''] * 5)
                writer.writerow([label, episode, data['source_episode_id'][i], data['source_capture'][i],
                                 data['split_group'][i], data['split_neighborhood'][i], data['timestamp_ns'][i],
                                 data['status'][i], int(data['usable'][i]), data['camera_forward_m'][i],
                                 data['bearing_deg'][i], data['body_yaw_deg'][i], int(data['features'][i, 6::7].sum()),
                                 *truth, data['image_path'][i], data['depth_packet'][i], *values])
    pending.replace(path)


def run(dry_run):
    torch.set_num_threads(2)
    original, assignment_hash, original_audit = frozen_test()
    camera = check_raw_packets(original)
    balanced, balanced_audit = balanced_test(original, camera)
    previous_report = read_json(ALL640 / 'all640_test_metrics.json')
    digest = sha256(DEFAULT_CHECKPOINT)
    if digest != previous_report['models']['native119_all640']['sha256']:
        raise ValueError('The previous all640 baseline checkpoint changed')
    paths = {'previous_all640': DEFAULT_CHECKPOINT} if dry_run else MODELS
    model_metadata = {name: dict(checkpoint=str(path), sha256=sha256(path)) for name, path in paths.items()}
    if not dry_run:
        fit_report = read_json(HERE / 'balanced119_fit.json')
        if fit_report['data_sha256'] != balanced_audit['feature_archive_sha256']:
            raise ValueError('Trained checkpoints have a different feature archive')
        for label, candidate in fit_report['candidates'].items():
            metadata = model_metadata[f'balanced_{label}']
            if candidate['sha256'] != metadata['sha256']:
                raise ValueError(f'Trained checkpoint has changed: {label}')
            metadata.update(fit=candidate['fit'], epoch_draws=candidate['epoch_draws'],
                            selected_by_validation=label == fit_report['selected_by_validation'])
    models = {name: native_checkpoint(path) for name, path in paths.items()}
    original['source_capture'] = np.repeat('original_clean_replay', len(original['episode_id']))
    for key in ('image_path', 'depth_packet'):
        original[key] = np.asarray([str((WALL_RUN / value).resolve()) for value in original[key]])
    datasets = {'original_144': original, 'expanded_2880': balanced}
    metrics, outputs = {}, {}
    for label, data in datasets.items():
        metrics[label], outputs[label] = compare(data, models)
        for group in ('overall', 'near_lt_1_3', 'far_ge_4_8', 'far_right_ge_4_8', 'far_left_ge_4_8',
                      'left_edge', 'right_edge'):
            result = metrics[label][group]
            print(label, group, f'{result["paired"]}/{result["frames"]}', f'{result["positions"]} paired positions',
                  {model: (round(row['xy_mean_cm'], 3), round(row['xy_p95_cm'], 3)) if 'xy_mean_cm' in row else None
                   for model, row in result['models'].items()}, flush=True)
    for group in ('overall', 'far_right_ge_4_8'):
        expected = previous_report['metrics'][group]['models']['native119_all640']
        actual = metrics['original_144'][group]['models']['previous_all640']
        for key in ('xy_mean_cm', 'xy_p95_cm', 'x_mae_cm', 'y_mae_cm'):
            np.testing.assert_allclose(actual[key], expected[key], rtol=0, atol=1e-5)
    if dry_run:
        print('Verified exact original baseline parity and both disjoint native 640×480 datasets; no outputs written.',
              flush=True)
        return

    report = dict(
        benchmark=dict(camera=camera, feature_width=WIDTH, pose_model_sha256=MODEL_SHA256,
                       position_reference='Gazebo full-body geometry centre in base_link', condition='unoccluded Gazebo',
                       groups='Optical forward distance, right bearing ≤ −20°, left bearing ≥ +20°.',
                       sign='Prediction minus truth in base_link. +X forward, +Y left.',
                       pairing='All checkpoint errors use the same usable observations within each dataset.',
                       limitation='Both independent frame/pose lists use the same actor and reserved spatial neighborhoods. '
                                  'Multiple headings at one site share that location.'),
        datasets=dict(original_144=dict(feature_archive=str(WALL_DATA),
                                        feature_archive_sha256=original_audit['dataset_sha256'],
                                        original_assignment_sha256=assignment_hash,
                                        raw_manifest=str(CAPTURE / 'frames.jsonl'),
                                        raw_manifest_sha256=sha256(CAPTURE / 'frames.jsonl')),
                      expanded_2880=balanced_audit),
        models=model_metadata, metrics=metrics)
    write_rows(datasets, outputs)
    save_json(HERE / 'balanced119_test_metrics.json', report)


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--dry-run', action='store_true', help='Verify both datasets and archived baseline without writing.')
    run(cli.parse_args().dry_run)

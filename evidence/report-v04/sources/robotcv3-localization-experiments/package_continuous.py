"""Verify saved Gazebo observations and export matched rows for supervised training."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path

import cv2
from matplotlib.figure import Figure
import numpy as np

from report_run import annotation, read
from scenes import ROOT, camera_project, rotation, transform


def save_coverage(run, rows):
    xy = np.array([r['ground_truth_xy'] for r in rows])
    yaw = np.array([r['body_yaw_deg'] for r in rows])
    figure = Figure(figsize=(8, 6), layout='constrained')
    axis = figure.subplots()
    points = axis.scatter(xy[:, 1], xy[:, 0], c=yaw, s=17, cmap='twilight', vmin=0, vmax=360)
    axis.scatter(0, 0, marker='^', color='black', s=70, label='Lucas base')
    axis.set(xlabel='Lateral Y in base_link (m, positive left)', ylabel='Forward X in base_link (m)',
             title=f'{len(rows)} Gazebo pelvis positions')
    axis.invert_xaxis()
    axis.set_aspect('equal')
    axis.grid(alpha=.2)
    axis.legend(loc='lower right')
    figure.colorbar(points, ax=axis, ticks=[0, 90, 180, 270, 360], label='Body yaw relative to facing camera (deg)')
    figure.savefig(run / 'position_coverage.png', dpi=150)


def package(run):
    folder = run / 'continuous'
    rows = read(folder / 'observations.jsonl')
    plan = {r['episode_id']: r for r in read(folder / 'plan.jsonl')}
    episodes = read(folder / 'episodes.jsonl')
    assert len(episodes) == len(plan) and sum(r['captured_frames'] for r in episodes) == len(rows)
    assert len(set(r['episode_id'] for r in rows)) == len(rows)
    assert len({tuple(e['person_pose_world'][:2]) for e in episodes}) == len(episodes)
    assert len({tuple(e['person_pose_world']) for e in episodes}) == len(episodes)
    table = dict(np.load(folder / 'dataset.npz', allow_pickle=False))
    assert table['features'].shape == (len(rows), 167)
    assert np.array_equal(table['episode_id'], [r['episode_id'] for r in rows])
    assert np.array_equal(table['timestamp_ns'], [r['timestamp_ns'] for r in rows])
    assert np.array_equal(table['matched'], [r['matched'] for r in rows])
    expected = json.loads((run / 'experiment.json').read_text())
    assert 'yolo26x-pose.onnx' in (run / 'input_hashes.txt').read_text()
    inference = json.loads((run/'inference.json').read_text())
    assert inference['model'] == 'yolo26x-pose.onnx' and inference['frames'] == len(rows)
    offset = np.array(expected['camera']['origin_base_m'])
    spawn = np.array(expected['robot_spawn_world_xyz_yaw'])
    vertices = np.load(ROOT / 'assets/stand.npz')['vertices']
    files = {int(f.stem.rsplit('_', 1)[1]): f for f in (folder / 'examples').glob('*.png')}
    assert len(files) == len(rows) == len(list((folder / 'examples').glob('*.npz')))
    annotations = folder / 'annotated'
    annotations.mkdir(exist_ok=True)
    render_error, base_error, yaw_error, selected = [], [], [], []
    frame_paths, tiles = [], []
    for i, row in enumerate(rows):
        item = plan[row['episode_id']]
        raw = files[row['timestamp_ns']]
        frame_paths.append(str(raw.relative_to(folder).as_posix()))
        base = np.array(row['base_pose_world'])
        base_error.append(np.linalg.norm(base[:3] - spawn[:3]))
        yaw_error.append(abs(math.remainder(base[3] - spawn[3], 2 * math.pi)))
        with np.load(raw.with_suffix('.npz'), allow_pickle=False) as packet:
            labels, depth, k = packet['labels'], packet['depth_m'], packet['k']
        assert labels.shape == depth.shape == (480, 640) and np.allclose(k, row['camera_intrinsics'])
        ys, xs = np.where(labels == 11)
        projected = camera_project((transform(vertices, item['person_pose_world']) - base[:3])
                                   @ rotation(base[3]) - offset, k)
        predicted = [*projected.min(0), *projected.max(0)]
        bounds = [xs.min(), ys.min(), xs.max()+1, ys.max()+1] if xs.size else None
        assert bounds == row['target_box_xyxy']
        error = np.max(np.abs(np.subtract(bounds, predicted))) if bounds else np.inf
        render_error.append(float(error))
        # Visible clean mesh bounds must agree with the planned mesh projection.
        selected.append(bool(row['matched'] and row['fully_in_frame'] and error <= 4 and any(row['detected_visibility'])))
        if row['matched']:
            assert np.isfinite(table['features'][i]).all()
            assert np.allclose(table['raw_xy'][i] + table['target_delta_xy'][i], row['ground_truth_xy'])
        else:
            assert np.isnan(table['features'][i]).all()
        tile = annotation(raw, row, annotations / (raw.stem + '.jpg'))
        if i in np.linspace(0, len(rows)-1, min(12, len(rows)), dtype=int):
            tiles.append(cv2.resize(tile, (320, 275)))
    assert len(list(annotations.glob('*.jpg'))) == len(rows)
    table['rgb_path'] = np.array(frame_paths)
    selected = np.array(selected)
    np.savez_compressed(folder / 'mlp_dataset.npz', **{key: value[selected] for key, value in table.items()})
    tile_count = len(tiles)
    tiles += [np.zeros_like(tiles[0])] * (-tile_count % 3)
    cv2.imwrite(str(run / 'sample_gallery.jpg'), np.vstack([np.hstack(tiles[i:i+3]) for i in range(0, len(tiles), 3)]))
    result = dict(planned=len(plan), captured=len(rows), matched=int(table['matched'].sum()),
                  training_eligible=int(selected.sum()), split_counts=dict(Counter(table['split'][selected].tolist())),
                  no_stereo_sync=[e['episode_id'] for e in episodes if not e['captured_frames']],
                  rgb_frames=len(files), annotated_frames=len(rows), aligned_depth_frames=len(files),
                  max_base_error_m=max(base_error), max_abs_yaw_error_deg=math.degrees(max(yaw_error)),
                  geometry_qc_rejected=sum(v>4 for v in map(float, render_error)),
                  yaw_deg_range=[min(r['body_yaw_deg'] for r in rows), max(r['body_yaw_deg'] for r in rows)],
                  camera_forward_m_range=[min(r['distance_m'] for r in rows), max(r['distance_m'] for r in rows)],
                  valid_raw=sum(r['raw_valid'] for r in rows))
    (run / 'training_summary.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
    save_coverage(run, rows)
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    print(json.dumps(package(parser.parse_args().run), indent=2))

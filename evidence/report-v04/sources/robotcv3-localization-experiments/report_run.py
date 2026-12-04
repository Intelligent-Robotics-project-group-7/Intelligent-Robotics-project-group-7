"""Summarize and annotate a captured Gazebo trial."""

import argparse
import csv
import json
from pathlib import Path

import cv2
import numpy as np

NAMES = ('nose', 'left eye', 'right eye', 'left ear', 'right ear', 'left shoulder', 'right shoulder',
         'left elbow', 'right elbow', 'left wrist', 'right wrist', 'left hip', 'right hip', 'left knee',
         'right knee', 'left ankle', 'right ankle')
LINKS = ((5, 6), (5, 7), (7, 9), (6, 8), (8, 10), (5, 11), (6, 12), (11, 12),
         (11, 13), (13, 15), (12, 14), (14, 16))


def read(path):
    return [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines()]


def metrics(rows, key):
    values = np.asarray([row[key] for row in rows if row[key] is not None])
    if not values.size:
        return {'valid': 0, 'mae_cm': None, 'rmse_cm': None, 'p95_cm': None}
    return {'valid': len(values), 'mae_cm': float(100 * values.mean()),
            'rmse_cm': float(100 * np.sqrt(np.square(values).mean())),
            'p95_cm': float(100 * np.percentile(values, 95))}


def summarize(rows, episodes, tolerance):
    eligible = [r for r in rows if r['target_pixels'] > 0]
    matched = [r for r in eligible if r['matched']]
    equal = [r for r in eligible if r['raw_error_m'] is not None and r['keypoint_mean_error_m'] is not None]
    both_legs = [r for r in eligible if not any(r['ground_truth_visibility'][5:11])
                 and any(r['ground_truth_visibility'][i] for i in (11, 13, 15))
                 and any(r['ground_truth_visibility'][i] for i in (12, 14, 16))]
    exact_pattern = [r for r in eligible if r['planned_pattern_matched']]
    prefix = lambda key: sum(r[key] for r in episodes)
    return {
        'episodes': len(episodes), 'requested_frames': prefix('requested_frames'), 'frames': len(rows),
        'frames_pelvis_in_view_full_body': sum(r['fully_in_frame'] for r in eligible),
        'no_target_pixels': len(rows) - len(eligible), 'visible_target_frames': len(eligible),
        'target_matches': len(matched), 'person_box_without_target_match': sum(r['person_detections'] > 0
                                                                             for r in eligible if not r['matched']),
        'frames_with_pose': sum(any(r['detected_visibility']) for r in matched),
        'frames_with_depth_nodes': sum(any(r['depth_valid']) for r in matched),
        'exact_leg_pattern_frames': len(exact_pattern),
        'exact_leg_pattern_target_matches': sum(r['matched'] for r in exact_pattern),
        'two_leg_frames': len(both_legs), 'two_leg_target_matches': sum(r['matched'] for r in both_legs),
        'leg_center': metrics(eligible, 'raw_error_m'), 'keypoint_mean': metrics(eligible, 'keypoint_mean_error_m'),
        'paired': {'leg_center': metrics(equal, 'raw_error_m'), 'keypoint_mean': metrics(equal, 'keypoint_mean_error_m')},
        'leg_center_success': sum(r['raw_error_m'] is not None and r['raw_error_m'] <= tolerance for r in eligible),
        'keypoint_mean_success': sum(r['keypoint_mean_error_m'] is not None and r['keypoint_mean_error_m'] <= tolerance
                                     for r in eligible),
    }


def annotation(file, row, output):
    frame = cv2.imread(str(file))
    debug = np.load(file.with_suffix('.npz'))
    semantic = debug['labels'] == (11 if row['asset'] == 'stand' else 12)
    contours, _ = cv2.findContours(semantic.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cv2.drawContours(frame, contours, -1, (180, 215, 245), 1)
    pose = row['keypoints_uvc']
    valid = row['detected_visibility']
    for start, end in LINKS:
        if valid[start] and valid[end]:
            cv2.line(frame, tuple(np.round(pose[start][:2]).astype(int)), tuple(np.round(pose[end][:2]).astype(int)),
                     (75, 235, 210), 2, cv2.LINE_AA)
    for i, keypoint in enumerate(pose):
        if valid[i]:
            uv = tuple(np.round(keypoint[:2]).astype(int))
            color = (80, 235, 100) if row['depth_valid'][i] else (35, 160, 250)
            cv2.circle(frame, uv, 4, color, -1, cv2.LINE_AA)
            cv2.putText(frame, str(i + 1), (uv[0] + 5, uv[1] - 2), cv2.FONT_HERSHEY_SIMPLEX, .36,
                        color, 1, cv2.LINE_AA)
    if row['matched']:
        x, y, u, v = map(int, row['box_xyxy'])
        cv2.rectangle(frame, (x, y), (u, v), (255, 220, 75), 2)
    frame = cv2.copyMakeBorder(frame, 0, 70, 0, 0, cv2.BORDER_CONSTANT, value=(30, 27, 24))
    location = ', '.join(f'{value:.3f}' for value in row['ground_truth_xy'])
    label = (f'{row["mode"]} | Xcam {row["distance_m"]:g} m | bearing {row["bearing_deg"]:g} deg'
             f' | body {row["body_yaw_deg"]:g} deg')
    stats = (f'Pelvis base ({location}) m | target {"matched" if row["matched"] else "miss"}'
             f' | pose/depth {sum(valid)}/{sum(row["depth_valid"])}')
    for y, text in ((frame.shape[0] - 45, label), (frame.shape[0] - 18, stats)):
        cv2.putText(frame, text, (12, y), cv2.FONT_HERSHEY_SIMPLEX, .49, (240, 239, 233), 1, cv2.LINE_AA)
    cv2.imwrite(str(output), frame)
    return frame


def plot_xy(run, cfg, rows_by_group):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, (ax, close) = plt.subplots(1, 2, figsize=(11, 5), layout='constrained')
    cam_x, cam_y, _ = cfg['camera']['origin_base_m']
    for panel, limit in ((ax, 5.0), (close, 2.1)):
        panel.set_aspect('equal')
        panel.set_xlim(-.25, limit)
        panel.set_ylim(-(.75 * limit), .75 * limit)
        panel.set_xlabel('Forward  X in base_link  (m)')
        panel.set_ylabel('Left  Y in base_link  (m)')
        panel.grid(alpha=.22)
        panel.scatter([0], [0], color='#17334a', marker='s', s=34, label='base_link at Main spawn', zorder=4)
        panel.scatter([cam_x], [cam_y], color='#ec8e40', marker='>', s=45, label='Lucas left optical centre', zorder=4)
        for side in (-1, 1):
            panel.plot([cam_x, limit], [cam_y, cam_y + side * (limit - cam_x)], '--',
                       color='#7c8894', linewidth=.8)
    for group, panel, title in (('clean', ax, 'Clear views'), ('leg_only', close, 'Close-range views')):
        rows = rows_by_group.get(group, [])
        panel.set_title(title, loc='left', weight='bold')
        for row in rows:
            truth = row['ground_truth_xy']
            if row['raw_valid']:
                x, y = row['raw_xy']
                panel.plot([truth[0], x], [truth[1], y], color='#bd582f', alpha=.3)
                panel.scatter([x], [y], color='#bd582f', marker='x', s=22)
        if rows:
            gt = np.array([row['ground_truth_xy'] for row in rows])
            panel.scatter(gt[:, 0], gt[:, 1], facecolors='none', edgecolors='#128070', s=55, label='Pelvis truth')
        panel.scatter([], [], color='#bd582f', marker='x', s=22, label='Valid leg_center result')
        panel.legend(fontsize=8, loc='upper left')
    fig.suptitle('Lucas Gazebo trial | observed pelvis positions and baseline XY', weight='bold')
    fig.savefig(run / 'positions_xy.png', dpi=170)
    plt.close(fig)


def report(run):
    cfg = json.loads((run / 'experiment.json').read_text())
    spawn = np.asarray(cfg['robot_spawn_world_xyz_yaw'])
    tolerance = cfg['collection']['localization_tolerance_m']
    summary = {}
    rows_by_group = {}
    for group in ('clean', 'leg_only', 'occlusion'):
        folder = run / group
        if not (folder / 'observations.jsonl').exists():
            continue
        rows, episodes = read(folder / 'observations.jsonl'), read(folder / 'episodes.jsonl')
        if not rows:
            continue
        rows_by_group[group] = rows
        ids = {r['episode_id'] for r in episodes}
        assert ids <= {r['episode_id'] for r in read(folder / 'plan.jsonl')}
        assert all(r['episode_id'] in ids for r in rows)
        with np.load(folder / 'dataset.npz') as data:
            assert data['features'].shape == (len(rows), 167)
            keep = data['matched']
            assert np.isfinite(data['features'][keep]).all() and np.isnan(data['features'][~keep]).all()
            assert np.allclose(data['ground_truth_xy'][keep] - data['raw_xy'][keep], data['target_delta_xy'][keep])
            assert np.array_equal(data['timestamp_ns'], [r['timestamp_ns'] for r in rows])
        robot_poses = np.asarray([r['base_pose_world'] for r in rows])
        difference = robot_poses - spawn
        difference[:, 3] = np.arctan2(np.sin(difference[:, 3]), np.cos(difference[:, 3]))
        summary[group] = {
            'all': summarize(rows, episodes, tolerance),
            'by_mode': {mode: summarize([r for r in rows if r['mode'] == mode],
                                        [r for r in episodes if r['mode'] == mode], tolerance)
                        for mode in dict.fromkeys(r['mode'] for r in episodes)},
            'by_yaw': {yaw: summarize([r for r in rows if r['body_yaw_deg'] == yaw],
                                      [r for r in episodes if r['body_yaw_deg'] == yaw], tolerance)
                       for yaw in dict.fromkeys(r['body_yaw_deg'] for r in episodes)},
            'by_distance': {distance: summarize([r for r in rows if r['distance_m'] == distance],
                                                [r for r in episodes if r['distance_m'] == distance], tolerance)
                            for distance in dict.fromkeys(r['distance_m'] for r in episodes)},
            'robot_spawn_xyz_yaw': spawn.tolist(),
            'robot_first_observed_xyz_yaw': robot_poses[0].tolist(),
            'max_abs_spawn_error_xyz_yaw': np.abs(difference).max(axis=0).tolist(),
            'max_abs_odom_offset_ms': max(abs(r['odom_offset_ns']) for r in rows) / 1e6,
            'max_abs_semantic_offset_ms': max(abs(r.get('semantic_offset_ns', 0)) for r in rows) / 1e6,
        }
        with (folder / 'frames.csv').open('w', newline='', encoding='utf-8-sig') as stream:
            writer = csv.writer(stream)
            writer.writerow(['episode_id', 'timestamp_ns', 'distance_m', 'bearing_deg', 'body_yaw_deg', 'mode',
                             'base_world_x', 'base_world_y', 'base_world_z', 'base_world_yaw',
                             'pelvis_base_x', 'pelvis_base_y', 'target_pixels', 'person_detections', 'matched',
                             'pose_points', 'depth_points', 'matched_pattern', 'visible_lower_body',
                             'leg_center_x', 'leg_center_y', 'leg_center_error_m',
                             'keypoint_mean_x', 'keypoint_mean_y', 'keypoint_mean_error_m'])
            for r in rows:
                points = ', '.join(NAMES[i] for i in range(11, 17) if r['ground_truth_visibility'][i])
                writer.writerow([*(r[k] for k in ('episode_id', 'timestamp_ns', 'distance_m', 'bearing_deg',
                                                'body_yaw_deg', 'mode')), *r['base_pose_world'],
                                 *r['ground_truth_xy'], r['target_pixels'], r['person_detections'], r['matched'],
                                 sum(r['detected_visibility']), sum(r['depth_valid']), r['planned_pattern_matched'],
                                 points, *(r['raw_xy'] or ['', '']), r['raw_error_m'],
                                 *(r['keypoint_mean_xy'] or ['', '']), r['keypoint_mean_error_m']])
        by_stamp = {r['timestamp_ns']: r for r in rows}
        annotated = folder / 'annotated'
        annotated.mkdir(exist_ok=True)
        tiles = []
        for file in sorted((folder / 'examples').glob('*.jpg')):
            row = by_stamp[int(file.stem.rsplit('_', 1)[1])]
            tiles.append(annotation(file, row, annotated / file.name))
        if tiles:
            tiles.extend([np.zeros_like(tiles[0])] * (-len(tiles) % 3))
            page = np.vstack([np.hstack(tiles[i:i + 3]) for i in range(0, len(tiles), 3)])
            cv2.imwrite(str(run / (group + '_gallery.jpg')), page)
    (run / 'summary.json').write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding='utf-8')
    plot_xy(run, cfg, rows_by_group)
    return summary


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    args = parser.parse_args()
    print(json.dumps(report(args.run), indent=2, ensure_ascii=False))

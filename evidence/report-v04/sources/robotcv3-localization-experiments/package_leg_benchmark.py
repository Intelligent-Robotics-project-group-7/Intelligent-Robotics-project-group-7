"""Audit and illustrate every saved frame in the near-range leg benchmark."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path

import cv2
import numpy as np

from generate_leg_benchmark import MODES
from report_run import annotation, read
from scenes import LEG_TARGETS


def package(run):
    folder = run / 'leg_benchmark'
    plan = read(folder / 'plan.jsonl')
    episodes = read(folder / 'episodes.jsonl')
    rows = read(folder / 'observations.jsonl')
    expected = json.loads((run / 'experiment.json').read_text())['robot_spawn_world_xyz_yaw']
    inference = json.loads((run / 'inference.json').read_text())
    assert inference['model'] == 'yolo26x-pose.onnx' and inference['frames'] == len(rows)
    identifiers = [r['episode_id'] for r in rows]
    assert identifiers == [r['episode_id'] for r in plan] == [r['episode_id'] for r in episodes]
    assert len(set(identifiers)) == len(rows) and all(r['captured_frames'] == 1 for r in episodes)
    counts = Counter((r['split_group'], r['mode']) for r in plan)
    assert all(counts[group, mode] == 1 for group in {r['split_group'] for r in plan} for mode in MODES)
    files = list((folder / 'examples').glob('*.png'))
    packets = list((folder / 'examples').glob('*.npz'))
    assert len(files) == len(packets) == len(rows)
    annotations = folder / 'annotated'
    annotations.mkdir(exist_ok=True)
    counts = {mode: Counter(captured=0, pattern_verified=0, matched=0, no_person_box=0,
                            unmatched_person_box=0, valid_raw_xy=0, pose_points_verified=0)
              for mode in MODES}
    rejected, misses, tiles = [], [], []
    poses = np.array([r['base_pose_world'] for r in rows])
    max_translation = float(np.linalg.norm(poses[:, :3] - expected[:3], axis=1).max())
    max_yaw = math.degrees(max(abs(math.remainder(yaw - expected[3], 2 * math.pi)) for yaw in poses[:, 3]))
    assert max_translation < .01 and max_yaw < math.degrees(.01)
    with np.load(folder / 'dataset.npz', allow_pickle=False) as table:
        assert table['features'].shape == (len(rows), 167)
        assert np.array_equal(table['episode_id'], identifiers)
        assert np.array_equal(table['matched'], [r['matched'] for r in rows])
        assert np.array_equal(table['planned_pattern_matched'], [r['planned_pattern_matched'] for r in rows])
        assert np.array_equal(table['rgb_path'], [r['rgb_path'] for r in rows])
        for i, row in enumerate(rows):
            mode = row['mode']
            raw = folder / row['rgb_path']
            with np.load(raw.with_suffix('.npz'), allow_pickle=False) as packet:
                labels = packet['labels']
                assert labels.shape == packet['depth_m'].shape == (480, 640)
                assert np.allclose(packet['k'], row['camera_intrinsics'])
            ys, xs = np.where(labels == 11)
            bounds = [xs.min(), ys.min(), xs.max()+1, ys.max()+1] if xs.size else None
            assert bounds == row['target_box_xyxy'] and xs.size == row['target_pixels']
            visible = tuple(j for j, seen in enumerate(row['ground_truth_visibility']) if seen)
            verified = bool(bounds) and visible == LEG_TARGETS[mode]
            assert verified == row['planned_pattern_matched']
            counts[mode]['captured'] += 1
            if verified:
                counts[mode]['pattern_verified'] += 1
                counts[mode][row['prediction_status']] += 1
                counts[mode]['valid_raw_xy'] += row['raw_valid']
                counts[mode]['pose_points_verified'] += all(row['detected_visibility'][j] for j in visible)
            else:
                rejected.append(dict(episode_id=row['episode_id'], visible_coco_ids=[j+1 for j in visible]))
            if row['matched']:
                assert row['match_iou'] >= .25 and np.array(row['yolo_keypoints_all']).shape == (17, 3)
                assert np.isfinite(table['features'][i]).all()
                assert np.allclose(table['raw_xy'][i] + table['target_delta_xy'][i], row['ground_truth_xy'])
            else:
                assert row['prediction_status'] in ('no_person_box', 'unmatched_person_box')
                assert np.isnan(table['features'][i]).all()
                misses.append(dict(episode_id=row['episode_id'], mode=mode, status=row['prediction_status'],
                                   pattern_verified=verified, rgb_path=row['rgb_path']))
            tile = annotation(raw, row, annotations / (raw.stem + '.jpg'))
            if i < 9:
                tiles.append(cv2.resize(tile, (384, 330), interpolation=cv2.INTER_AREA))
    assert len(list(annotations.glob('*.jpg'))) == len(rows)
    if not cv2.imwrite(str(run / 'leg_gallery.jpg'),
                       np.vstack([np.hstack(tiles[i:i+3]) for i in range(0, len(tiles), 3)])):
        raise IOError('Could not save leg gallery')
    with (folder / 'misses.jsonl').open('w', encoding='utf-8') as stream:
        for row in misses:
            stream.write(json.dumps(row) + '\n')
    summary = dict(frames=len(rows), position_groups=len(rows)//len(MODES), by_mode=counts,
                   unmatched_frames=len(misses), incorrect_visibility=rejected, max_base_error_m=max_translation,
                   max_abs_yaw_error_deg=max_yaw, camera_forward_m_range=[min(r['distance_m'] for r in rows),
                                                                          max(r['distance_m'] for r in rows)])
    (run / 'leg_summary.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')
    return summary


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    print(json.dumps(package(parser.parse_args().run), indent=2))

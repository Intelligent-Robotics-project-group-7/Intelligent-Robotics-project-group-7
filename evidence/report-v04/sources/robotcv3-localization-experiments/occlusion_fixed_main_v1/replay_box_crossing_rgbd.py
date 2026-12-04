"""Replay the exact box crossing from its original RGB and depth packets."""

import hashlib
import json

import cv2
import numpy as np

from process import MODEL, EXPECTED, HERE, CameraMount, extract, feature_vector, model_session, predict
from inspect_occlusion_clip import CLIP
from prepare import read_jsonl

DEST = HERE / 'localization_laser' / 'box_crossing_model_comparison'


def main():
    cv2.setNumThreads(1)
    DEST.mkdir(exist_ok=True)
    source = HERE / 'dynamic_results'
    all_rows = read_jsonl(source / 'frames.jsonl')
    take = np.array([r['clip_id'] == CLIP for r in all_rows])
    rows = [row for row, keep in zip(all_rows, take, strict=True) if keep]
    assert len(rows) == 44 and [r['sequence_frame'] for r in rows] == list(range(44))
    np.testing.assert_array_equal(np.diff([r['timestamp_ns'] for r in rows]), np.full(43, 100_000_000))
    with (MODEL.open('rb')) as stream:
        assert hashlib.file_digest(stream, 'sha256').hexdigest() == EXPECTED
    with np.load(source / 'dataset119.npz', allow_pickle=False) as saved:
        assert saved['position_reference'].item() == 'full_mesh_base_link_xy_bounds_center'
        assert saved['pose_model_sha256'].item() == EXPECTED
        np.testing.assert_array_equal(saved['episode_id'], [row['episode_id'] for row in all_rows])
        archived = {key: saved[key][take] for key in (
            'episode_id', 'features', 'uv_valid', 'usable', 'ground_truth_xy', 'visible_area_ratio',
            'leg_center_xy', 'keypoint_mean_xy')}
    config = json.loads((HERE / 'cv3_occ_dynamic_3wjlp6' / 'experiment.json').read_text())['camera']
    mount = CameraMount(config['origin_base_m'])
    session = model_session(MODEL)
    result = {key: [] for key in ('features', 'uv_valid', 'usable', 'leg_center_xy', 'keypoint_mean_xy')}
    yolo_audit = []
    max_pose_difference = 0.
    for i, row in enumerate(rows):
        image = cv2.imread(str(HERE / row['image_path']))
        people = predict(session, image, config['yolo_confidence'])
        assert row['selected_index'] == 0 and len(row['detections']) == 1
        if len(people) != 1:
            raise RuntimeError(f'Expected one person detection in {row["episode_id"]}, got {len(people)}')
        box, score, pose = people[0]
        original = row['detections'][0]
        difference = float(np.max(abs(pose[:, :2] - np.asarray(original['keypoints_uvc'])[:, :2])))
        max_pose_difference = max(max_pose_difference, difference)
        with np.load(HERE / row['depth_packet'], allow_pickle=False) as packet:
            z, k = packet['depth_m'], packet['k']
        x, uv, valid = extract(pose, z, k, mount, config['keypoint_threshold'],
                               (config['near_m'], config['far_m']))
        _, leg, leg_valid, mean, _, _ = feature_vector(z, k, pose, box, config['origin_base_m'],
                                                       config['keypoint_threshold'])
        result['features'].append(x.ravel())
        result['uv_valid'].append(uv)
        result['usable'].append(bool(valid.any()))
        result['leg_center_xy'].append(leg if leg_valid else [np.nan, np.nan])
        result['keypoint_mean_xy'].append(mean if mean is not None else [np.nan, np.nan])
        yolo_audit.append(dict(episode_id=row['episode_id'], box_xyxy=box.tolist(), score=score,
                               keypoints_uvc=pose.tolist()))
        if (i + 1) % 11 == 0:
            print(f'YOLO + depth replay: {i + 1}/44', flush=True)
    comparison = {}
    result = {k: np.asarray(v) for k, v in result.items()}
    for key, observed in result.items():
        reference = archived[key]
        common = np.isfinite(observed) & np.isfinite(reference)
        comparison[key] = dict(changed_validity=int((np.isfinite(observed) != np.isfinite(reference)).sum()),
                               unequal_values=int((observed[common] != reference[common]).sum()),
                               max_absolute_change=float(np.max(abs(observed[common].astype(float) -
                                                                   reference[common].astype(float)))))
    np.savez_compressed(DEST / 'replay.npz', **result,
                        **{k: archived[k] for k in ('episode_id', 'ground_truth_xy', 'visible_area_ratio')})
    (DEST / 'replay_audit.json').write_text(json.dumps(dict(clip=CLIP, yolo_sha256=EXPECTED,
        provider=session.get_providers(), max_pose_difference_px=max_pose_difference,
        input_comparison=comparison, detections=yolo_audit), indent=2, allow_nan=False), encoding='utf-8')
    print('Maximum archived/replayed YOLO point difference (pixels):', max_pose_difference, flush=True)
    print('Archived/replayed input audit:', comparison, flush=True)


if __name__ == '__main__':
    main()


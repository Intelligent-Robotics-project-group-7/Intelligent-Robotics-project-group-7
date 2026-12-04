"""Audit synchronized Gazebo captures and export their measured spatial coverage."""

import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import re
import sys
from tempfile import TemporaryDirectory

import cv2
from matplotlib.figure import Figure
from matplotlib.colors import LogNorm
from matplotlib.font_manager import FontProperties
import numpy as np

from prepare import CHANNELS, COCO, ROOT, prepare, read_jsonl

sys.path.insert(0, str(ROOT))
from scenes import LABELS, camera_project, rotation, transform

OUT = ROOT / 'mlp119/spatial_balance_v1'
PRIOR = ROOT / 'mlp119/near_clear_2160'
ROWS_PER_RUN = 360
RUNS = 4
RUN_BASENAME = re.compile(r'lucas_[0-9]{8}T[0-9]{6}Z_[A-Za-z0-9]{6}')
XY_REFERENCE = 'full_mesh_base_link_xy_bounds_center'
WIDE_SPLITS = np.random.default_rng(913).permutation(600)
NEAR_SPLITS = np.array([np.random.default_rng([20261209, 79, i]).permutation(120) for i in range(3)])


def load_npz(path):
    with np.load(path, allow_pickle=False) as data:
        return dict(data)


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))


def file_sha256(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def world_key(row):
    x, y, z, heading = row['person_pose_world']
    return tuple(round(value, 10) for value in (x, y, z, heading % math.tau))


def check_scene_split(plan, config):
    robot = config['robot_spawn_world_xyz_yaw']
    offset = config['camera']['origin_base_m']
    relative = (np.asarray(plan['person_pose_world'][:3]) - robot[:3]) @ rotation(robot[3]) - offset
    forward, lateral = relative[:2]
    bearing = math.degrees(math.atan2(lateral, forward))
    yaw = plan['body_yaw_deg']
    if not isinstance(yaw, int) or not 0 <= yaw < 360 or not .85 <= forward < 5.:
        raise ValueError(f'{plan["episode_id"]} falls outside the experiment domain')
    np.testing.assert_allclose([forward, bearing], [plan['distance_m'], plan['bearing_deg']], atol=1e-7, rtol=0)
    expected_heading = robot[3] + math.atan2(-lateral, -forward) + math.radians(yaw)
    if abs(math.remainder(plan['person_pose_world'][3] - expected_heading, math.tau)) > 1e-7:
        raise ValueError(f'{plan["episode_id"]} uses an unexpected body yaw')
    if forward < 2.15:
        if not -32 <= bearing < 32:
            raise ValueError('Near pose outside the original near bearing domain')
        depth_bin = 0 if forward < 1.20 else 1 if forward < 1.65 else 2
        bearing_bin = min(int((bearing + 32) / 12.8), 4)
        group = bearing_bin * 24 + yaw // 15
        group_name = f'near-cell-{depth_bin}-{group:03d}'
        allowed = NEAR_SPLITS[depth_bin, group] < 84
        mode = 'near_clear'
    else:
        if not -36 <= bearing < 36:
            raise ValueError('Wide pose outside the original bearing domain')
        depth_bin = min(int((forward - 2.15) / .57), 4)
        bearing_bin = min(int((bearing + 36) / 14.4), 4)
        cell = (depth_bin * 5 + bearing_bin) * 24 + yaw // 15
        group_name = f'cell-{cell}'
        allowed = WIDE_SPLITS[cell] < 420
        mode = 'clear'
    if not allowed or plan['split'] != 'train' or plan['split_group'] != group_name or plan['mode'] != mode:
        raise ValueError(f'Invalid training-cell assignment for {plan["episode_id"]}: {group_name}')


def baseline_metadata(wide, near):
    previous = [ROOT/'mlp119/gaussian_20160/plan.jsonl', ROOT/'mlp119/edge_retrain_B/plan.jsonl']
    for run in read_json(PRIOR/'collection.json')['runs']:
        previous.append(ROOT/'runs'/run/'continuous/plan.jsonl')
    old_plans = {p['episode_id']: p for file in previous for p in read_jsonl(file)}
    keys = np.r_[wide['episode_id'], near['episode_id']]
    yaws = np.asarray([int(old_plans[key]['body_yaw_deg']) for key in keys])
    poses = {world_key(pose) for pose in old_plans.values()}
    groups = dict(zip(np.r_[wide['split_group'], near['split_group']], np.r_[wide['split'], near['split']], strict=True))
    return keys, yaws, poses, groups


def get_box_predictions(row):
    detections = row['predictions']
    if len(detections) != row['person_detections']:
        raise ValueError('YOLO detection list disagrees with count')
    for detection in detections:
        points = np.asarray(detection['keypoints_uvc'])
        if points.shape != (17, 3) or not np.isfinite(points).all():
            raise ValueError('Incomplete YOLO pose record')
    if row['matched']:
        numeric = np.asarray(row['yolo_keypoints_all'])
        if numeric.shape != (17, 3) or not any(
            np.array_equal(numeric, det['keypoints_uvc']) for det in detections
        ):
            raise ValueError('Matched keypoints are absent from the YOLO output records')
    elif row['yolo_keypoints_all'] is not None:
        raise ValueError('Unmatched row has matched keypoints')
    return detections


def check_packet(source, plan, ref, row, config, verts, hips):
    identity = ('episode_id', 'split', 'body_yaw_deg', 'asset', 'mode', 'group', 'distance_m', 'bearing_deg')
    if any(ref[key] != plan[key] or row[key] != ref[key] for key in identity):
        raise ValueError(f'Plan and observations disagree for {plan["episode_id"]}')
    for key in ('timestamp_ns', 'ground_truth_xy', 'base_pose_world', 'semantic_offset_ns',
                'odom_offset_ns', 'target_pixels', 'camera_intrinsics'):
        if ref[key] != row[key]:
            raise ValueError(f'YOLO pass unexpectedly changed {key}')
    if (int(ref['target_pixels']) <= 0 or ref['timestamp_ns'] <= 0 or ref['semantic_offset_ns'] != 0 or
            abs(ref['odom_offset_ns']) > 20_000_000 or any(x is True for x in ref['fixture_blocked'])):
        raise ValueError(f'Invalid synchronized, unobstructed capture for {plan["episode_id"]}')
    if plan['mode'] == 'clear' and not ref['fully_in_frame']:
        raise ValueError(f'Wide pose unexpectedly cut off: {plan["episode_id"]}')
    robot = config['robot_spawn_world_xyz_yaw']
    base = np.array(ref['base_pose_world'], dtype=float)
    if (np.linalg.norm(base[:3] - robot[:3]) > .01 or
            abs(math.remainder(base[3] - robot[3], math.tau)) > .015):
        raise ValueError(f'Robot moved unexpectedly for {plan["episode_id"]}')

    path = (source / row['rgb_path']).resolve()
    if path.parent != (source / 'examples').resolve() or not path.stem.endswith(f'_{ref["timestamp_ns"]}'):
        raise ValueError(f'RGB path and capture timestamp disagree for {plan["episode_id"]}')
    image = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if image is None or image.shape != (480, 640, 3):
        raise ValueError(f'Missing or malformed RGB file {path}')
    get_box_predictions(row)
    depth_file = path.with_suffix('.npz')
    with np.load(depth_file, allow_pickle=False) as packet:
        depth, labels, intrinsics = (packet[key] for key in ('depth_m', 'labels', 'k'))
        if depth.shape != image.shape[:2] or labels.shape != image.shape[:2] or not np.any(
            (depth > 0) & np.isfinite(depth)
        ):
            raise ValueError(f'Missing or malformed stereo depth file {depth_file}')
        np.testing.assert_allclose(intrinsics, ref['camera_intrinsics'], atol=1e-9, rtol=0)
        py, px = np.nonzero(labels == LABELS[plan['asset']])
        mask_box = np.array([px.min(), py.min(), px.max()+1, py.max()+1]) if px.size else None
        if int(px.size) != ref['target_pixels'] or not np.array_equal(mask_box, ref['target_box_xyxy']):
            raise ValueError(f'Semantic packet and reference disagree for {plan["episode_id"]}')
    pose = plan['person_pose_world']
    axes = rotation(base[3])
    measured_origin = (transform(hips, pose) - base[:3]) @ axes
    np.testing.assert_allclose(measured_origin.mean(0)[:2], ref['ground_truth_xy'], atol=1e-6, rtol=0)
    measured_mesh = (transform(verts, pose) - base[:3]) @ axes
    center = (measured_mesh[:, :2].min(0) + measured_mesh[:, :2].max(0)) / 2
    np.testing.assert_allclose(center, plan['planned_center_xy_base_m'], atol=.01, rtol=0)
    uv = camera_project(measured_mesh - config['camera']['origin_base_m'], intrinsics)
    predicted_box = np.r_[uv.min(0), uv.max(0)].clip(0, [640, 480, 640, 480])
    overlap = np.maximum(0, np.minimum(predicted_box[2:], mask_box[2:]) -
                         np.maximum(predicted_box[:2], mask_box[:2])).prod()
    area = lambda box: (box[2:] - box[:2]).prod()
    pose_mask_iou = float(overlap / (area(mask_box) + area(predicted_box) - overlap))
    if not pose_mask_iou >= .90:
        raise ValueError(f'Rendered human does not match the settled pose: {plan["episode_id"]}')
    return center, path, dict(
        episode_id=plan['episode_id'], run=source.parent.name, timestamp_ns=ref['timestamp_ns'],
        odom_offset_ns=ref['odom_offset_ns'], semantic_offset_ns=ref['semantic_offset_ns'],
        rgb=path.relative_to(ROOT).as_posix(), rgb_sha256=file_sha256(path),
        depth=depth_file.relative_to(ROOT).as_posix(), depth_sha256=file_sha256(depth_file),
        matched=row['matched'], pose_status=row['prediction_status'], target_pixels=ref['target_pixels'],
        projected_pose_mask_iou=pose_mask_iou,
        body_yaw_deg=plan['body_yaw_deg'], ground_truth_xy=center.tolist(),
    )


def validate(out, wide, near, config):
    master = read_jsonl(out/'plan.jsonl')
    ids = [p['episode_id'] for p in master]
    previous, yaws, old_poses, old_groups = baseline_metadata(wide, near)
    if (len(master) != ROWS_PER_RUN * RUNS or len(set(ids)) != len(master) or set(previous).intersection(ids) or
            len({world_key(p) for p in master}) != len(master) or any(world_key(p) in old_poses for p in master)):
        raise ValueError('Expected 1,440 newly planned distinct poses')
    model_hash = str(wide['pose_model_sha256'].item())
    if near['pose_model_sha256'].item() != model_hash:
        raise ValueError('Existing training sources disagree on the YOLO model hash')
    with np.load(ROOT/'assets/stand.npz', allow_pickle=False) as mesh:
        verts, hips = mesh['vertices'], mesh['joints'][11:13]
    mesh_hash = file_sha256(ROOT/'assets/stand.dae')

    sources, captured, points, audit = [], [], [], []
    for i in range(RUNS):
        run = read_json(out/f'{i:02}.json')['run']
        if not RUN_BASENAME.fullmatch(run) or any(run == p.parent.name for p in sources):
            raise ValueError(f'Invalid or repeated Gazebo run {run}')
        root = ROOT/'runs'/run
        source = root/'continuous'
        run_config = read_json(root/'experiment.json')
        if any(run_config[key] != config[key] for key in ('camera', 'robot_spawn_world_xyz_yaw', 'ground_size_m')):
            raise ValueError(f'Unexpected rig configuration in {run}')
        inference = read_json(root/'inference.json')
        if (inference['model'] != 'yolo26x-pose.onnx' or inference['sha256'] != model_hash or
                inference['frames'] != ROWS_PER_RUN):
            raise ValueError(f'YOLO model/coverage mismatch in {run}')
        hashes = (root/'input_hashes.txt').read_text(encoding='utf-8')
        if (f'{model_hash}  /workspace/downloads/phase2/models/yolo26x-pose.onnx' not in hashes or
                f'{mesh_hash}  /experiment/assets/stand.dae' not in hashes):
            raise ValueError(f'Gazebo model integrity mismatch in {run}')
        plans = read_jsonl(source/'plan.jsonl')
        batch = master[i * ROWS_PER_RUN:(i + 1) * ROWS_PER_RUN]
        if plans != batch:
            raise ValueError(f'Captured shard {run} differs from the supplementary plan')
        refs = read_jsonl(source/'reference.jsonl')
        rows = read_jsonl(source/'observations.jsonl')
        events = read_jsonl(source/'episodes.jsonl')
        if any(len(entries) != len(batch) for entries in (refs, rows, events)):
            raise ValueError(f'Incomplete frame records for {run}')
        timestamps = [ref['timestamp_ns'] for ref in refs]
        if any(a >= b for a, b in zip(timestamps, timestamps[1:])):
            raise ValueError(f'Non-increasing image timestamps in {run}')
        for plan, ref, row, event in zip(batch, refs, rows, events, strict=True):
            check_scene_split(plan, config)
            if old_groups.get(f'continuous/{plan["split_group"]}', 'train') != 'train':
                raise ValueError(f'Supplement intersects prior held-out groups: {plan["split_group"]}')
            if (event['episode_id'] != plan['episode_id'] or event['captured_frames'] != 1 or
                    event['requested_frames'] != 1):
                raise ValueError(f'Missing single-frame capture event for {plan["episode_id"]}')
            center, _, details = check_packet(source, plan, ref, row, config, verts, hips)
            points.append(center)
            captured.append(row)
            audit.append(details)
        sources.append(source)
        print(f'Verified {len(captured)}/{len(master)} frames from {run}', flush=True)
    if len({row['rgb_sha256'] for row in audit}) != len(audit):
        raise ValueError('At least two planned scenes have byte-identical RGB files')
    return sources, captured, np.asarray(points), audit, yaws


def density_stats(hist, eligible, area):
    density = (hist / area)[eligible]
    p10, median, p90 = np.percentile(density, (10, 50, 90))
    return dict(cells=int(eligible.sum()), empty_cells=int((density == 0).sum()), p10_per_m2=float(p10),
                median_per_m2=float(median), p90_per_m2=float(p90),
                variation=float(density.std() / density.mean()),
                p90_p10_ratio=float(p90 / p10) if p10 > 0 else None)


def density_figure(path, x, y, before, after, additions, area, old_yaw, new_yaw):
    from matplotlib import pyplot as plt

    fnt = FontProperties(fname='C:/Windows/Fonts/msyh.ttc')
    head = FontProperties(fname='C:/Windows/Fonts/msyhbd.ttc')
    fig = Figure(figsize=(13.6, 8.2), facecolor='#f8fafb')
    grid = fig.add_gridspec(2, 3, height_ratios=(3.6, 1), left=.07, right=.95, top=.86, bottom=.10,
                           hspace=.52, wspace=.32)
    density_scale = LogNorm(vmin=1 / float(area.max()), vmax=float((after / area).max()))
    specs = [(before / area, '补采前 · 实际训练', density_scale, 'viridis'),
             (after / area, '补采后 · 实际可用训练', density_scale, 'viridis'),
             (additions / area, '新增 · 成功采集及提取', None, 'YlOrBr')]
    images, axes = [], []
    for i, (counts, title, norm, cmap) in enumerate(specs):
        ax = fig.add_subplot(grid[0, i])
        values = np.ma.masked_less_equal(counts, 0)
        artist = ax.pcolormesh(y, x, values, shading='flat', cmap=cmap, norm=norm)
        ax.set_facecolor('#eef3f5')
        ax.set_aspect('equal')
        ax.set_xlim(y[-1], y[0])
        ax.set_ylim(x[0], x[-1])
        ax.set_title(title, fontproperties=head, fontsize=14, loc='left', color='#173142')
        ax.set_xlabel('横向 Y（米，左侧为正）', fontproperties=fnt)
        if i == 0:
            ax.set_ylabel('前向 X（米）', fontproperties=fnt)
        ax.tick_params(labelsize=9)
        images.append(artist)
        axes.append(ax)
    shared = fig.colorbar(images[1], ax=axes[:2], fraction=.04, pad=.03)
    shared.set_label('位姿 / ㎡（对数刻度）', fontproperties=fnt, fontsize=9)
    fig.colorbar(images[-1], ax=axes[-1], fraction=.07, pad=.025).set_label('新增位姿 / ㎡', fontproperties=fnt, fontsize=9)
    angles = fig.add_subplot(grid[1, :])
    angles.step(np.arange(360), old_yaw, color='#829aa5', alpha=.9, where='mid', label='补采前')
    angles.step(np.arange(360), new_yaw, color='#267d70', alpha=.95, where='mid', label='补采后')
    angles.set_xlim(0, 359)
    angles.set_xticks((0, 90, 180, 270, 359))
    angles.set_xlabel('人体朝向（度）', fontproperties=fnt)
    angles.set_ylabel('实际可用位姿', fontproperties=fnt)
    angles.grid(alpha=.20)
    angles.legend(loc='lower right', prop=fnt)
    fig.text(.07, .944, 'Gazebo 实际补采前后 · 空间与朝向覆盖', fontproperties=head,
             fontsize=23, color='#173142')
    fig.text(.072, .895, '相同面积网格与相同色标比较原始和合并数据，每个真实采集位姿计一次。',
             fontproperties=fnt, fontsize=11.3, color='#587181')
    fig.savefig(path, dpi=150)
    plt.close(fig)


def photo_preview(path, rows, coords):
    fig = Figure(figsize=(11.8, 6.9), layout='constrained', facecolor='#f8fafb')
    axes = fig.subplots(2, 2)
    choices = []
    for ranking in (np.argsort(coords[:, 0]), np.argsort(-coords[:, 0]),
                    np.argsort(coords[:, 1]), np.argsort(-coords[:, 1])):
        choices.append(next(int(i) for i in ranking if rows[i]['matched'] and int(i) not in choices))
    edges = ((5,6),(5,7),(7,9),(6,8),(8,10),(5,11),(6,12),(11,12),(11,13),(13,15),(12,14),(14,16))
    for ax, i in zip(axes.ravel(), choices, strict=True):
        row = rows[i]
        image = cv2.imread(str(ROOT/row['rgb']))
        native = ROOT/row['rgb']
        source = native.parent.parent
        observation = next(x for x in read_jsonl(source/'observations.jsonl') if x['episode_id'] == row['episode_id'])
        pose = np.asarray(observation['yolo_keypoints_all'])
        for a, b in edges:
            if pose[a, 2] >= .70 and pose[b, 2] >= .70:
                cv2.line(image, tuple(pose[a, :2].astype(int)), tuple(pose[b, :2].astype(int)), (65, 210, 80), 2)
        for u, v, score in pose:
            if score >= .70:
                cv2.circle(image, (int(u), int(v)), 3, (80, 234, 92), -1)
        ax.imshow(cv2.cvtColor(image, cv2.COLOR_BGR2RGB))
        ax.set_title(f'X {coords[i,0]:.2f} m   Y {coords[i,1]:+.2f} m   yaw {row["body_yaw_deg"]:03}°', fontsize=10)
        ax.axis('off')
    fig.suptitle('Captured Gazebo RGB with measured YOLO26x-Pose joints', fontsize=15)
    fig.savefig(path, dpi=145)


def make_archive(out, sources, captured, centers, audit, wide, near, yaw):
    with TemporaryDirectory(dir=out, prefix='.features-') as scratch:
        path = Path(scratch)/'samples.npz'
        prepare(sources, path)
        tab = load_npz(path)
    np.testing.assert_array_equal(tab['episode_id'], [row['episode_id'] for row in captured])
    if tab['features'].shape != (len(captured), 119) or not np.isfinite(tab['features']).all():
        raise ValueError('Invalid regenerated 119-feature batch')
    np.testing.assert_array_equal(tab['channels'], CHANNELS)
    np.testing.assert_array_equal(tab['coco_order'], COCO)
    tab['ground_truth_xy'] = centers
    tab['position_reference'] = XY_REFERENCE
    for key in ('body_yaw_deg', 'bearing_deg', 'distance_m', 'fully_in_frame'):
        tab[key] = np.array([row[key] for row in captured])
    good = tab['usable']
    baseline_train = np.r_[(wide['split'] == 'train') & wide['usable'], (near['split'] == 'train') & near['usable']]
    old_xy = np.r_[wide['ground_truth_xy'], near['ground_truth_xy']][baseline_train]
    old_yaw = np.bincount(yaw[baseline_train], minlength=360)
    new_yaw = old_yaw + np.bincount(tab['body_yaw_deg'][good], minlength=360)
    grid = read_json(out/'planning.json')['grid']
    x, y = np.array(grid['x_edges_m']), np.array(grid['y_edges_m'])
    area = np.diff(x)[:, None] * np.diff(y)[None, :]
    if not np.allclose(area, area.flat[0], atol=1e-10, rtol=0):
        raise ValueError('Density report expects equal-area bins')
    eligible = np.array(grid['accessible_fraction']) >= .28
    before = np.histogram2d(old_xy[:, 0], old_xy[:, 1], bins=(x, y))[0]
    additions = np.histogram2d(centers[good, 0], centers[good, 1], bins=(x, y))[0]
    if before.sum() != len(old_xy) or additions.sum() != good.sum():
        raise ValueError('The specified plot grid truncates the measured training set')
    if not np.array_equal(before, grid['training_before']):
        raise ValueError('The planning histogram differs from the verified prior training set')
    after = before + additions
    report = dict(
        new_captured=len(tab['episode_id']), rgb_files_verified=len(audit), depth_files_verified=len(audit),
        yolo_model='yolo26x-pose.onnx', pose_model_sha256=tab['pose_model_sha256'].item(),
        new_yolo_matched=int(tab['matched'].sum()), new_training_usable=int(good.sum()),
        new_usable_with_depth=int((tab['features'][good, 6::7].max(1) > 0).sum()),
        full_body_frames=int(tab['fully_in_frame'].sum()), modes=dict(Counter(tab['mode'].tolist())),
        before_training=int(baseline_train.sum()), after_training=int(baseline_train.sum()+good.sum()),
        before_yaw_min=int(old_yaw.min()), after_yaw_min=int(new_yaw.min()),
        before_yaw_below_40=int((old_yaw < 40).sum()), after_yaw_below_40=int((new_yaw < 40).sum()),
        max_odom_timestamp_delta_ms=max(abs(row['odom_offset_ns']) for row in audit)/1e6,
        min_projected_pose_mask_iou=min(row['projected_pose_mask_iou'] for row in audit),
        split='train', existing_validation_and_test_unchanged=True,
        runs=[s.parent.name for s in sources], grid_cell_area_m2=float(area.flat[0]),
        density_cells_accessibility_threshold=.28, density_before=density_stats(before, eligible, area),
        density_after=density_stats(after, eligible, area),
        figures=['density_before_after.png', 'capture_preview.png'],
    )
    density_figure(out/'density_before_after.png', x, y, before, after, additions, area, old_yaw, new_yaw)
    photo_preview(out/'capture_preview.png', audit, centers)
    np.savez_compressed(out/'dataset119.npz', **tab)
    (out/'capture_audit.jsonl').write_text(''.join(json.dumps(row, allow_nan=False)+'\n' for row in audit), encoding='utf-8')
    (out/'collection.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n', encoding='utf-8')
    print(json.dumps(report, indent=2), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=OUT)
    args = parser.parse_args()
    out = args.output.resolve()
    wide = load_npz(PRIOR/'wide_reference.npz')
    near = load_npz(PRIOR/'dataset119.npz')
    config = read_json(ROOT/'experiment.json')
    sources, captures, centers, audit, yaw = validate(out, wide, near, config)
    make_archive(out, sources, captures, centers, audit, wide, near, yaw)


if __name__ == '__main__':
    main()


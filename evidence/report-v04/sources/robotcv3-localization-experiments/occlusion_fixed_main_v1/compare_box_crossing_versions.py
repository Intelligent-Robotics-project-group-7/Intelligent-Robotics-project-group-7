"""Run and render the three MLP-B versions and geometric comparisons."""

import json

import cv2
from matplotlib.figure import Figure
import numpy as np
from PIL import Image
import torch

from render_laser import CAMERA, CONFIG, HERE, predict, project, read_jsonl, render
from replay_box_crossing_rgbd import CLIP, DEST
from spatial_ratio_experiment import DEST as RATIO, OUT, SEEDS
from train_near import OUT as PRIOR
from compare_body_center_distance import evaluate
from prepare import extract
from mean_depth_geometry import consensus, BASELINE_METRES, DEST as MEAN_ARCHIVE

NAMES = {
    'original': 'MLP-B original',
    'supplemented': 'MLP-B +1,440 / 26.72%',
    'adjusted': 'MLP-B +1,440 / 24.57%',
    'leg_center': 'leg_center',
    'keypoint_mean': 'keypoint_mean',
    'mean_depth_consensus': 'Pose mean x 85% + depth consensus',
    'keypoint_mean_all': 'keypoint_mean | all valid nodes',
}
COLORS = ('#31558a', '#be662b', '#187971', '#964d9a', '#515a65', '#b82b55', '#0085b6')
MEAN_RULE = {'alpha': .85, 'floor': .20, 'ceiling': .70, 'band_m': .23,
             'reject_ambiguous_depth': True, 'range_offset_m': 0.0}


def checkpoints():
    return {
        'original': [PRIOR / 'wide_near.pt', *[OUT / f'baseline_{seed}.pt' for seed in SEEDS[1:]]],
        'supplemented': [OUT / f'spatial_{seed}.pt' for seed in SEEDS],
        'adjusted': [RATIO / f'ratio_{seed}.pt' for seed in SEEDS],
    }


def enhanced_means(rows):
    """Compare the previous consensus rule with continuous all-node weights."""
    source = json.loads((DEST / 'replay_audit.json').read_text(encoding='utf-8'))['detections']
    positions = np.full((len(rows), 2), np.nan)
    consensus_xy = np.full_like(positions, np.nan)
    audit = []
    with np.load(MEAN_ARCHIVE / 'dynamic_predictions.npz', allow_pickle=False) as packet:
        archived = dict(zip(packet['episode_id'], packet['mean_plus_depth'], strict=True))
    for i, (row, detection) in enumerate(zip(rows, source, strict=True)):
        assert row['episode_id'] == detection['episode_id']
        pose = np.asarray(detection['keypoints_uvc'], dtype=float)
        scores = pose[:, 2]
        assert scores.shape == (17,) and np.isfinite(scores).all()
        mean_score = float(scores.mean())
        with np.load(HERE / row['depth_packet'], allow_pickle=False) as packet:
            fb = float(packet['k'][0]) * BASELINE_METRES
            nodes, _, _ = extract(pose, packet['depth_m'], packet['k'], CAMERA, pose_threshold=0.,
                                  depth_limits=(CONFIG['near_m'], CONFIG['far_m']))
        cutoff = float(np.clip(MEAN_RULE['alpha'] * mean_score, MEAN_RULE['floor'], MEAN_RULE['ceiling']))
        consensus_xy[i], support = consensus(nodes, cutoff, fb, MEAN_RULE['band_m'], ambiguity=True)
        replay, _ = consensus(nodes, cutoff, fb, MEAN_RULE['band_m'], ambiguity=False)
        np.testing.assert_allclose(replay, archived[row['episode_id']], atol=3e-6, rtol=0, equal_nan=True)
        valid = nodes[:, 6] == 1
        depths = nodes[valid, 3].astype(float)
        weights = np.zeros(17)
        anchor = None
        if valid.any():
            relative = scores[valid] / max(mean_score, 1e-6)
            confidence_weights = .05 + (relative / (1 + relative)) ** 2
            bands = np.maximum(.18, .05 * depths)
            differences = depths[:, None] - depths
            local_support = (np.abs(differences) <= bands[:, None]) @ confidence_weights
            choice = int(np.argmax(local_support))
            anchor = float(depths[choice])
            depth_weights = 1 / (1 + (differences[choice] / bands[choice]) ** 2)
            weight = confidence_weights * depth_weights
            weights[valid] = weight / weight.sum()
            assert np.array_equal(weights > 0, valid)
            positions[i] = weights[valid] @ nodes[valid, 4:6]
        audit.append(dict(episode_id=row['episode_id'], mean_confidence_all_17=mean_score,
                          scores=scores.tolist(), valid_depth=valid.tolist(), weights=weights.tolist(),
                          used=int(valid.sum()), used_below_point70=int((valid & (scores < .70)).sum()),
                          consensus_cutoff=cutoff, consensus_support=int(support),
                          ambiguity_rejected=bool(np.isfinite(replay).all() and not support),
                          anchor_depth_m=anchor))
    return consensus_xy, positions, audit


def summarize(methods, truth, visible):
    groups = {'all': np.ones(len(truth), dtype=bool), 'occluded': visible < .98, 'clear': visible >= .98}
    common = np.logical_and.reduce([np.isfinite(p).all(axis=-1).all(axis=0) for p in methods.values()])
    report = {}
    for segment, scope in groups.items():
        report[segment] = section = {'frames': int(scope.sum()), 'common_frames': int((scope & common).sum())}
        for method, positions in methods.items():
            counts = np.isfinite(positions).all(axis=-1)[:, scope].sum(axis=1)
            values = [evaluate(p, truth, scope & common) for p in positions]
            summary = {key: float(np.mean([entry[key] for entry in values])) for key in values[0]
                       if key.endswith('_m')}
            section[method] = dict(coverage=counts.tolist(), paired_mean=summary, runs=values)
    return report


def plot_errors(methods, truth, visible, times):
    fig = Figure(figsize=(11.7, 7.2), layout='constrained')
    top, bottom = fig.subplots(2, 1, sharex=True)
    occ = visible < .98
    for ax, label in ((top, 'Signed distance error (cm)'), (bottom, 'Planar XY error (cm)')):
        ax.fill_between(times, 0, 1, where=occ, transform=ax.get_xaxis_transform(),
                        step='mid', color='#e9c97b', alpha=.28, linewidth=0)
        ax.set_ylabel(label)
        ax.grid(alpha=.21)
        ax.spines[['top', 'right']].set_visible(False)
    for (name, position), color in zip(methods.items(), COLORS, strict=True):
        signed = (np.linalg.norm(position, axis=-1) - np.linalg.norm(truth, axis=-1)) * 100
        planar = np.linalg.norm(position - truth, axis=-1) * 100
        for ax, data in zip((top, bottom), (signed, planar), strict=True):
            mean = data.mean(axis=0)
            ax.plot(times, mean, color=color, label=NAMES[name], linewidth=1.8, marker='.', markersize=3)
            if len(position) > 1:
                ax.fill_between(times, data.min(axis=0), data.max(axis=0), color=color, alpha=.12)
    top.axhline(0, color='#363e45', linewidth=.8)
    top.set_title('Same box crossing · shaded time = 19 occluded frames', loc='left', fontsize=14)
    top.legend(loc='upper center', bbox_to_anchor=(.5, 1.00), ncols=3, fontsize=9, framealpha=.9)
    bottom.set_xlabel('Simulation time (s) · MLP lines show the mean, bands show the range across three seeds')
    fig.savefig(DEST / 'error_curves.png', dpi=155)


def text(im, label, x, y, scale=.60, color=(234, 241, 245)):
    cv2.putText(im, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


def mark_truth(image, point):
    x, y = point
    if 0 <= x < 640 and 0 <= y < 480:
        cv2.drawMarker(image, (x, y), (31, 213, 255), cv2.MARKER_CROSS, 19, 2, cv2.LINE_AA)


def box_mask(image):
    # Use this clip's two Gazebo box face colors to avoid stereo depth bleeding
    # into the plain background beside the box. The mask is only for drawing.
    front = cv2.inRange(image, (110, 107, 107), (114, 111, 111))
    side = cv2.inRange(image, (59, 58, 58), (63, 62, 62))
    mask = cv2.morphologyEx(front | side, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    if count == 1:
        return np.zeros(image.shape[:2], dtype=bool)
    best = stats[1:, cv2.CC_STAT_AREA].argmax() + 1
    return (labels == best) & (stats[best, cv2.CC_STAT_AREA] >= 100)


def panel(row, name, xy, truth, truth_pixel, color, mask, node_audit):
    image, record = render(row, xy, occluder_mask=mask)
    mark_truth(image, truth_pixel)
    cv2.rectangle(image, (0, 0), (639, 31), (25, 31, 40), -1)
    cv2.rectangle(image, (0, 0), (5, 31), color, -1)
    label = NAMES[name] + (' | seed 42' if name in ('original', 'supplemented', 'adjusted') else '')
    text(image, label, 14, 22, .66)
    footer = np.full((64, 640, 3), (25, 31, 40), dtype=np.uint8)
    true_r = np.linalg.norm(truth)
    if not np.isfinite(xy).all():
        text(footer, 'NO POSITION OUTPUT', 12, 24, color=(95, 146, 253))
        detail = f'True distance {true_r:.3f} m'
        if name == 'mean_depth_consensus':
            reason = 'ambiguous depth groups' if node_audit['ambiguity_rejected'] else 'insufficient depth support'
            detail += f'   |   Cutoff {node_audit["consensus_cutoff"]:.2f}   |   {reason}'
        text(footer, detail, 12, 49, .55)
    else:
        distance = np.linalg.norm(xy)
        dr = (distance - true_r) * 100
        err = np.linalg.norm(xy - truth) * 100
        text(footer, f'Range error {dr:+.1f} cm   |   XY error {err:.1f} cm', 12, 24, .68)
        detail = f'Pred {distance:.3f} m   |   True {true_r:.3f} m'
        if name == 'keypoint_mean_all':
            detail += f'   |   {node_audit["used"]}/17 with depth ({node_audit["used_below_point70"]} below .70)'
        if name == 'mean_depth_consensus':
            detail += f'   |   Cutoff {node_audit["consensus_cutoff"]:.2f}   |   {node_audit["consensus_support"]}/17 used'
        if record['status'] == 'BEAM OUTSIDE CAMERA':
            detail += '   |   Beam outside view'
        text(footer, detail, 12, 49, .55)
    return np.vstack((image, footer)), record


def render_gif(rows, methods, truth, visible, audit):
    occluded = visible < .98
    colors = [tuple(bytes.fromhex(value[1:])[::-1]) for value in COLORS]
    frames, log = [], []
    peak = int(visible.argmin())
    for i, row in enumerate(rows):
        true_xy = truth[i]
        mask = box_mask(cv2.imread(str(HERE / row['image_path'])))
        if occluded[i] and not mask.any():
            raise ValueError(f'Missing visible box pixels in {row["episode_id"]}')
        with np.load(HERE / row['depth_packet'], allow_pickle=False) as packet:
            uv, _ = project(np.array([[*true_xy, 0.]]), packet['k'])
        truth_pixel = np.rint(uv[0]).astype(int)
        images, frame = [], {'episode_id': row['episode_id'], 'box_pixels': int(mask.sum()), 'predicted': {}}
        for (name, xy), color in zip(methods.items(), colors, strict=True):
            image, detail = panel(row, name, xy[0, i], true_xy, truth_pixel, color, mask, audit[i])
            images.append(image)
            frame['predicted'][name] = detail
        reference = cv2.imread(str(HERE / row['image_path']))
        mark_truth(reference, truth_pixel)
        cv2.rectangle(reference, (0, 0), (639, 31), (25, 31, 40), -1)
        text(reference, 'Gazebo ground truth', 14, 22, .66)
        footer = np.full((64, 640, 3), (25, 31, 40), dtype=np.uint8)
        text(footer, f'True distance {np.linalg.norm(true_xy):.3f} m   |   Yellow cross = true XY', 12, 24, .60)
        text(footer, 'Green dashed line = beam segment behind box', 12, 49, .57)
        images.insert(3, np.vstack((reference, footer)))
        side_by_side = np.vstack((np.hstack(images[:4]), np.hstack(images[4:])))
        header = np.full((36, side_by_side.shape[1], 3), (19, 24, 32), dtype=np.uint8)
        phase = 'Occluded' if occluded[i] else 'Clear / nearly clear'
        text(header, f'Frame {i + 1:02d}/44  |  {row["elapsed_sim_s"]:.1f} s  |  {phase}  |  '
             f'Visible body {min(visible[i], 1.):.0%}  |  Yellow cross = true XY  |  Green beam = predicted XY',
             14, 24, .64)
        side_by_side = np.vstack((header, side_by_side))
        if i == peak:
            assert cv2.imwrite(str(DEST / 'peak_occlusion.png'), side_by_side)
        if i == 0:
            assert cv2.imwrite(str(DEST / 'clear_frame.png'), side_by_side)
        small = cv2.resize(side_by_side, (1920, 843), interpolation=cv2.INTER_AREA)
        frames.append(Image.fromarray(cv2.cvtColor(small, cv2.COLOR_BGR2RGB)))
        log.append(frame)
    path = DEST / 'box_crossing_comparison.gif'
    frames[0].save(path, save_all=True, append_images=frames[1:], duration=100, loop=0, disposal=2, optimize=True)
    with Image.open(path) as gif:
        assert gif.n_frames == 44
        for i in range(gif.n_frames):
            gif.seek(i)
            assert gif.info['duration'] == 100
    return log, peak


def main():
    cv2.setNumThreads(1)
    torch.set_num_threads(2)
    rows = [r for r in read_jsonl(HERE / 'dynamic_results/frames.jsonl') if r['clip_id'] == CLIP]
    with np.load(DEST / 'replay.npz', allow_pickle=False) as replay:
        data = dict(replay)
    np.testing.assert_array_equal(data['episode_id'], [r['episode_id'] for r in rows])
    truth, visible = data['ground_truth_xy'], data['visible_area_ratio']
    np.testing.assert_array_equal(truth, [r['ground_truth_xy'] for r in rows])
    assert len(rows) == 44 and (visible < .98).sum() == 19
    inputs = {key: data[key] for key in ('features', 'uv_valid', 'usable')}
    methods = {name: np.stack([predict(path, **inputs) for path in paths]) for name, paths in checkpoints().items()}
    methods.update({name: data[f'{name}_xy'][None, :] for name in ('leg_center', 'keypoint_mean')})
    consensus_xy, all_nodes, node_audit = enhanced_means(rows)
    methods['mean_depth_consensus'] = consensus_xy[None, :]
    methods['keypoint_mean_all'] = all_nodes[None, :]
    metrics = summarize(methods, truth, visible)
    for group, section in metrics.items():
        print(group, section['frames'], 'common', section['common_frames'], flush=True)
        for method in methods:
            entry = section[method]
            print(method, 'coverage', entry['coverage'], 'range/XY',
                  [(round(100 * run['distance_mae_m'], 3), round(100 * run['mean_planar_error_m'], 3))
                   for run in entry['runs']], flush=True)
    times = np.asarray([r['elapsed_sim_s'] for r in rows])
    plot_errors(methods, truth, visible, times)
    frames, peak = render_gif(rows, methods, truth, visible, node_audit)
    for method in ('leg_center', 'keypoint_mean'):
        assert frames[peak]['predicted'][method]['behind_obstacle_pixels'] > 0, method
    (DEST / 'metrics.json').write_text(json.dumps(dict(clip=CLIP, seed_order=SEEDS, rendered_seed=42,
        phase_rule='visible silhouette below 98 percent of the clear reference',
        ground_truth='full_mesh_base_link_xy_bounds_center', peak_frame=peak,
        groups=metrics, render_log=frames, pose_mean_rule=MEAN_RULE, all_node_weights=node_audit), indent=2,
        allow_nan=False), encoding='utf-8')
    np.savez_compressed(DEST / 'predictions.npz', episode_id=data['episode_id'],
                        times=times, truth=truth, visible=visible, **methods)
    print('Rendered 44 frames. Peak frame:', peak + 1, 'visible fraction:', visible[peak], flush=True)


if __name__ == '__main__':
    main()


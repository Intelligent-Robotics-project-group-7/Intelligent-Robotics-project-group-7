"""Switch the original MLP input using a sensor-only lower-body cue."""

import json

import cv2
import numpy as np
from PIL import Image
import torch

from compare_box_crossing_versions import checkpoints
from compare_body_center_distance import evaluate
from keypoint_distance import measure_leg_center
from render_depth_input_nodes import BACKGROUND, USED, draw_text, panel, readout
from render_laser import CAMERA, CONFIG, HERE, predict, project, read_jsonl
from replay_box_crossing_rgbd import CLIP, DEST as REPLAY
from replay_mlp_depth_only import DEST as PREVIOUS, mask_depth_outliers
from spatial_ratio_experiment import SEEDS
from train_near import load

DEST = PREVIOUS / 'observable_occlusion_gate'
HEAD_FALLBACK = 'head_depth_with_torso_support'


def body_depth_source(pose, box, depth, intrinsics):
    """Inspect the existing geometric branch using observed RGB-D data."""
    x0, y0, x1, y1 = box
    keys = [(i + 1, *node) for i, node in enumerate(pose)]
    result = measure_leg_center(depth, keys, intrinsics, (x0 + x1) / 2, (y0 + y1) / 2,
                                threshold=CONFIG['keypoint_threshold'], camera=CAMERA)
    return result.get('range_source', 'insufficient_depth')


def gate_features(features, uv_valid, sources):
    """Use the original input unless geometry has fallen back to supported head depth."""
    cleaned, _ = mask_depth_outliers(features)
    original = features.reshape(-1, 17, 7)
    clean = cleaned.reshape(-1, 17, 7)
    keep = clean[:, :, 6] == 1
    gate = (sources == HEAD_FALLBACK) & (keep.sum(axis=1) >= 3)
    masked = gate[:, None] & ~keep
    selected = original.copy()
    selected[gate] = clean[gate]
    selected[masked] = 0
    selected_uv = uv_valid & ~masked
    np.testing.assert_array_equal(selected[~gate], original[~gate])
    np.testing.assert_array_equal(selected_uv[~gate], uv_valid[~gate])
    assert not selected[masked].any()
    return selected.reshape(features.shape), selected_uv, gate, masked


def report_errors(results, truth, masks):
    summary = {}
    for group, subset in masks.items():
        report = {'frames': int(subset.sum())}
        for label, xy in results.items():
            stats = [evaluate(r, truth, subset) for r in xy]
            assert all(x['predicted'] == report['frames'] for x in stats)
            average = {key: float(np.mean([entry[key] for entry in stats])) for key in stats[0]
                       if key.endswith('_m')}
            report[label] = {'mean': average, 'per_seed': stats}
        summary[group] = report
    return summary


def draw_clip(rows, observed, features, truth, results, gate, masked, visible):
    raw = np.asarray([r['keypoints_uvc'] for r in observed])
    nodes = features.reshape(-1, 17, 7)
    old_inputs = load(REPLAY / 'replay.npz')['features'].reshape(-1, 17, 7)
    low = np.maximum(0, np.floor(raw[:, :, :2].min(axis=(0, 1)) - [22, 19])).astype(int)
    high = np.minimum([640, 480], np.ceil(raw[:, :, :2].max(axis=(0, 1)) + [23, 20])).astype(int)
    crop = (*low, *high)
    peak = int(np.argmin(visible))
    frames = []
    for i, row in enumerate(rows):
        show = raw[i, :, :2]
        rgb = cv2.imread(str(HERE / row['image_path']))
        with np.load(HERE / row['depth_packet'], allow_pickle=False) as packet:
            uv, _ = project(np.array([[*truth[i], 0.]]), packet['k'])
        ground = np.rint(uv[0]).astype(int)
        used = nodes[i, :, 6] == 1
        left = panel(row, rgb, results['original'][0, i], truth[i], ground,
                     show, used, masked[i], crop, filtered=False)
        right = panel(row, rgb, results['adaptive'][0, i], truth[i], ground,
                      show, used, masked[i], crop, filtered=True)
        cv2.rectangle(right, (0, 0), (639, 37), BACKGROUND, -1)
        state = 'MASK ON: HEAD DEPTH FALLBACK' if gate[i] else 'MASK OFF: ORIGINAL MLP INPUT'
        draw_text(right, state, 13, 24, .60)
        msg = f'{used.sum()}/17 with depth  |  {masked[i].sum()} masked'
        draw_text(right, msg, 390, 24, .49, USED)
        cv2.rectangle(right, (0, 516), (639, 554), BACKGROUND, -1)
        draw_text(right, 'Cyan: depth used  |  Orange: input masked  |  Gray: 2D kept', 13, 534, .50)
        table = readout(raw[i], old_inputs[i], used, masked[i], i + 1)
        frame = np.hstack((left, right, table))
        if i in (0, peak):
            name = 'clear_frame.png' if i == 0 else 'peak_occlusion.png'
            assert cv2.imwrite(str(DEST / name), frame)
        frames.append(Image.fromarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)))
    output = DEST / 'conditional_mask.gif'
    frames[0].save(output, save_all=True, append_images=frames[1:], duration=100, loop=0, disposal=2, optimize=True)
    with Image.open(output) as gif:
        assert gif.n_frames == 44 and gif.size == (1646, 555)
        for i in range(gif.n_frames):
            gif.seek(i)
            assert gif.info['duration'] == 100


def main():
    torch.set_num_threads(2)
    cv2.setNumThreads(1)
    DEST.mkdir(exist_ok=True)
    data = load(REPLAY / 'replay.npz')
    prior = load(PREVIOUS / 'predictions.npz')
    observed = json.loads((REPLAY / 'replay_audit.json').read_text(encoding='utf-8'))['detections']
    rows = [r for r in read_jsonl(HERE / 'dynamic_results/frames.jsonl') if r['clip_id'] == CLIP]
    ids = [r['episode_id'] for r in rows]
    assert len(ids) == 44
    np.testing.assert_array_equal(ids, prior['clip_episode_id'])
    np.testing.assert_array_equal(ids, data['episode_id'])
    np.testing.assert_array_equal(ids, [r['episode_id'] for r in observed])
    sources = []
    for row, obs in zip(rows, observed, strict=True):
        with np.load(HERE / row['depth_packet'], allow_pickle=False) as packet:
            source = body_depth_source(obs['keypoints_uvc'], obs['box_xyxy'], packet['depth_m'], packet['k'])
        sources.append(source)
    features, uv, gate, masked = gate_features(data['features'], data['uv_valid'], np.array(sources))

    def infer(x, uv_valid):
        return np.stack([predict(p, x, uv_valid, data['usable']) for p in checkpoints()['original']])

    results = {'original': infer(data['features'], data['uv_valid']), 'adaptive': infer(features, uv)}
    np.testing.assert_allclose(results['original'], prior['clip_before'], atol=1e-6, rtol=0)
    np.testing.assert_allclose(results['adaptive'][:, ~gate], results['original'][:, ~gate], atol=1e-6, rtol=0)
    # Simulator truth is loaded here for error measurement and display only.
    truth, visible = data['ground_truth_xy'], data['visible_area_ratio']
    occluded = visible < .98
    assert occluded.sum() == 19
    masks = {'all': np.ones(len(occluded), bool), 'occluded': occluded, 'near_clear': ~occluded, 'gate_on': gate}
    summary = report_errors(results, truth, masks)
    gate_counts = dict(on=int(gate.sum()), on_occluded=int((gate & occluded).sum()),
                       on_near_clear=int((gate & ~occluded).sum()), missed_occluded=int((~gate & occluded).sum()))
    print('Gate counts:', gate_counts, flush=True)
    for group, stats in summary.items():
        print(group, stats['frames'],
              {method: [round(stats[method]['mean'][metric] * 100, 2)
                        for metric in ('distance_mae_m', 'mean_planar_error_m')]
               for method in results}, flush=True)
    peak = int(np.argmin(visible))
    actual = float(np.linalg.norm(truth[peak]))
    peak_stats = dict(frame=peak + 1, range_m=actual, gated=bool(gate[peak]),
                      predicted_ranges_m={key: np.linalg.norm(x[:, peak], axis=1).tolist()
                                          for key, x in results.items()},
                      xy_error_cm={key: (100 * np.linalg.norm(x[:, peak] - truth[peak], axis=1)).tolist()
                                   for key, x in results.items()})
    print('Peak:', peak_stats, flush=True)
    (DEST / 'metrics.json').write_text(json.dumps(dict(clip=CLIP, seed_order=SEEDS,
        rule='supported head-depth fallback and at least three retained depths',
        groups=summary, gate_counts=gate_counts, gate_mask=gate.tolist(), depth_source=sources,
        removed_point_mask=masked.tolist(), peak=peak_stats), indent=2, allow_nan=False), encoding='utf-8')
    np.savez_compressed(DEST / 'predictions.npz', episode_id=ids, truth=truth, gate=gate, masked=masked, **results)
    draw_clip(rows, observed, features, truth, results, gate, masked, visible)


if __name__ == '__main__':
    main()


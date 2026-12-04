"""Render representative held-out near/far RGB-D frames for GitHub documentation."""

import json
from pathlib import Path
import sys

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'occlusion_fixed_main_v1'))
from render_laser import ROOT, blend_mask, project, project_segment
from render_depth_input_nodes import draw_pose, NO_DEPTH, REMOVED, USED
from replay_mlp_occlusion_gate import gate_features
from selected_gate_range_replay import DEST, SOURCE
from prepare import read_jsonl
from train_near import load

WIDTH, HEIGHT = 1360, 793
PANEL_X = (28, 692)
IMG_TOP = 151
BG, CARD = '#141c29', '#1c2737'
TEXT, MUTED, HEADLINE = '#f0f6ff', '#b6c5d7', '#9adeff'
PRED_RGB, TRUE_RGB, NODE_RGB = '#80ff86', '#ffda57', '#36c0ec'


def font(size, semibold=False):
    folder = Path('C:/Windows/Fonts')
    face = folder / ('seguisb.ttf' if semibold else 'segoeui.ttf')
    return ImageFont.truetype(str(face), size)


def record_index(data, candidates):
    """Load only source-run observations needed to select the representative frame."""
    caches, records = {}, {}
    for index in np.flatnonzero(candidates):
        image = ROOT / data['image_path'][index]
        run = image.parents[1]
        if run not in caches:
            caches[run] = {r['episode_id']: r for r in read_jsonl(run / 'observations.jsonl')}
        note = caches[run][data['episode_id'][index]]
        assert note['split'] == 'test' and Path(note['rgb_path']).name == image.name
        records[index] = note
    return records


def select_sample(name):
    report = load(DEST / f'{name}_predictions.npz')
    raw_table = load(SOURCE / ('dataset119.npz' if name == 'near' else 'wide_reference.npz'))
    data = {key: raw_table[key][raw_table['split'] == 'test']
            for key in ('features', 'uv_valid', 'episode_id', 'image_path')}
    np.testing.assert_array_equal(data['episode_id'], report['episode_id'])
    pred, truth = report['adaptive'][0], report['ground_xy']
    error = np.linalg.norm(pred - truth, axis=1)
    possible = np.isfinite(error)
    if name == 'near':
        distance = report['camera_forward_m']
        possible &= (distance >= .85) & (distance < 1.20) & report['natural_crop']
        possible &= ~np.isfinite(report['head_point'][0]).all(axis=1)
    else:
        distance = report['ground_radius_m']
        possible &= (distance >= 4.0) & (distance < 5.5) & (truth[:, 1] < 0)
    records = record_index(data, possible)
    if name == 'wide':
        records = {idx: row for idx, row in records.items()
                   if (row['box_xyxy'][0] + row['box_xyxy'][2]) / 2 >= 480}
    candidates = np.array(sorted(records))
    assert len(candidates)
    median = float(np.median(error[candidates]))
    idx = min(candidates, key=lambda i: (abs(error[i] - median), data['episode_id'][i]))
    amended, _, gate, masked = gate_features(data['features'][[idx]], data['uv_valid'][[idx]],
                                             report['sources'][[idx]])
    assert gate[0] == report['gate'][idx]
    depth_valid = amended[0].reshape(17, 7)[:, 6] == 1
    row = records[idx]
    return dict(source=name, episode_id=str(data['episode_id'][idx]), image_path=str(data['image_path'][idx]),
                prediction_xy_m=pred[idx].astype(float).tolist(), reference_xy_m=truth[idx].tolist(),
                ground_range_m=float(report['ground_radius_m'][idx]), predicted_range_m=float(np.linalg.norm(pred[idx])),
                camera_forward_m=float(report['camera_forward_m'][idx]), xy_discrepancy_cm=float(100*error[idx]),
                seed42=True, gate=bool(gate[0]), masked=masked[0].tolist(),
                depth_valid=depth_valid.tolist(), raw_keypoints=row['yolo_keypoints_all'],
                candidate_count=len(candidates), median_xy_discrepancy_cm=100*median,
                raw_head_point_xy=report['head_point'][0, idx].tolist(),
                center_u_px=(row['box_xyxy'][0] + row['box_xyxy'][2]) / 2)


def annotated_image(sample):
    path = ROOT / sample['image_path']
    image = cv2.imread(str(path))
    assert image is not None and image.shape == (480, 640, 3)
    with np.load(path.with_suffix('.npz'), allow_pickle=False) as archive:
        k = archive['k']
    xy = np.asarray(sample['prediction_xy_m'])
    segment = project_segment(xy, k)
    assert segment is not None
    _, pixels, _, foot = segment
    assert (foot >= 0).all() and (foot < (640, 480)).all()
    mask = np.zeros(image.shape[:2], np.uint8)
    cv2.polylines(mask, [pixels.astype(np.int32)], False, 255, 1, cv2.LINE_AA)
    wide = cv2.dilate(mask, np.ones((5, 5), np.uint8))
    glow = cv2.GaussianBlur(wide, (15, 15), 3)
    image = blend_mask(image, glow, (90, 252, 84), .57)
    image = blend_mask(image, wide, (91, 243, 112), .49)
    image = blend_mask(image, mask, (176, 255, 182), 1.)
    cv2.circle(image, tuple(np.rint(foot).astype(int)), 5, (90, 250, 92), 1, cv2.LINE_AA)
    supported = np.asarray(sample['depth_valid'])
    masked = np.asarray(sample['masked'])
    colors = [USED if yes else REMOVED if drop else NO_DEPTH for yes, drop in zip(supported, masked)]
    uv = np.asarray(sample['raw_keypoints'])[:, :2]
    draw_pose(image, uv, colors, 4, used=supported)
    ground = np.rint(project(np.array([[*sample['reference_xy_m'], 0.0]]), k)[0][0]).astype(int)
    assert (ground >= 0).all() and (ground < (640, 480)).all()
    cv2.drawMarker(image, tuple(ground), (30, 31, 47), cv2.MARKER_CROSS, 21, 4, cv2.LINE_AA)
    cv2.drawMarker(image, tuple(ground), (87, 218, 255), cv2.MARKER_CROSS, 19, 2, cv2.LINE_AA)
    sample['reference_pixel'] = ground.tolist()
    sample['prediction_pixel'] = foot.tolist()
    return Image.fromarray(cv2.cvtColor(image, cv2.COLOR_BGR2RGB))


def draw_fig(samples):
    figure = Image.new('RGB', (WIDTH, HEIGHT), BG)
    draw = ImageDraw.Draw(figure)
    draw.text((28, 20), 'Near and far localization in Gazebo', font=font(29, True), fill=TEXT)
    draw.text((29, 59), 'Selected MLP-B with conditional masking  ·  Same frozen checkpoint  ·  Seed 42',
              font=font(17), fill=MUTED)
    legends = ((PRED_RGB, 'Predicted ground XY'), (TRUE_RGB, 'Gazebo reference'), (NODE_RGB, 'Depth-supported joint'))
    xx = 776
    for color, label in legends:
        draw.ellipse((xx, 64, xx+8, 72), fill=color)
        draw.text((xx+14, 57), label, font=font(14), fill=MUTED)
        xx += round(draw.textlength(label, font=font(14))) + 29
    for sample, x in zip(samples, PANEL_X, strict=True):
        draw.rounded_rectangle((x, 94, x+639, 751), radius=12, fill=CARD)
        name = 'Near field · Natural crop' if sample['source'] == 'near' else 'Far field · Right side of view'
        desc = 'Camera forward 0.85–1.20 m · head point unavailable' if sample['source'] == 'near' else 'Ground range 4.00–5.50 m · box center in rightmost quarter'
        draw.text((x+17, 102), name, font=font(21, True), fill=TEXT)
        draw.text((x+17, 130), desc, font=font(14), fill=MUTED)
        figure.paste(annotated_image(sample), (x, IMG_TOP))
        r, y = sample['ground_range_m'], sample['predicted_range_m']
        stats = [('Actual ground range', f'{r:.2f} m'), ('Predicted ground range', f'{y:.2f} m'),
                 ('Planar XY error', f'{sample["xy_discrepancy_cm"]:.1f} cm')]
        for i, (key, value) in enumerate(stats):
            col = x + 18 + 209*i
            draw.text((col, 650), key, font=font(13), fill=MUTED)
            draw.text((col, 670), value, font=font(24, True), fill=HEADLINE if i == 2 else TEXT)
        details = f'Camera forward {sample["camera_forward_m"]:.2f} m  ·  {sum(sample["depth_valid"])}/17 depth-supported joints'
        draw.text((x+18, 718), details, font=font(14), fill=MUTED)
    draw.text((29, 763), 'Representative held-out frames selected nearest to each group’s median planar XY error.',
              font=font(14), fill=MUTED)
    output = DEST / 'selected_mlp_near_far.png'
    figure.save(output, optimize=True)
    return output


def main():
    samples = [select_sample(name) for name in ('near', 'wide')]
    figure = draw_fig(samples)
    metadata = dict(seed=42,
                    selection_rule='Nearest frame to median seed-42 planar XY error per subset. Ties by episode ID.',
                    near_constraints='Camera forward from 0.85 to <1.20 m, naturally cropped, head_point unavailable.',
                    far_constraints='Ground range from 4.0 to <5.5 m, target on robot right (Y<0), YOLO horizontal box center at least 480 px.',
                    frames=samples)
    for sample in samples:
        if not np.isfinite(sample['raw_head_point_xy']).all():
            sample['raw_head_point_xy'] = None
    (DEST / 'selected_mlp_near_far.json').write_text(json.dumps(metadata, indent=2, allow_nan=False), encoding='utf-8')
    print(figure)
    print([(r['episode_id'], r['candidate_count'], round(r['xy_discrepancy_cm'], 3),
            round(r['median_xy_discrepancy_cm'], 3)) for r in samples])


if __name__ == '__main__':
    main()


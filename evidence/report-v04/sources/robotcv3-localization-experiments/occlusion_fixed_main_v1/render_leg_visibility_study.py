"""Render a representative matched near-field Gazebo visibility comparison."""

import json
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from eval_gate_legs_head import LEG_BENCHMARK, OUT
from prepare import COCO, extract
from render_laser import CAMERA, CONFIG, project, read_jsonl, render

MODES = ('both_legs', 'knees_and_ankles', 'both_ankles_only')
TITLES = ('Both legs visible', 'Only knees and ankles', 'Only ankles visible')
DELIVERY = OUT / 'renders'
BG, FG, SECONDARY = '#111a22', '#f2f7f9', '#aebfc8'
CYAN, GREEN, YELLOW = '#40e5f2', '#81ff66', '#ffdc55'
CARDS = ('#87efcd', '#ffac7d', '#ffcb95')
WIDTH, HEIGHT = 1872, 824
MARGIN, GAP, CARD_WIDTH = 36, 18, 588
FONT_DIR = Path('C:/Windows/Fonts')


def font(size, bold=False):
    return ImageFont.truetype(str(FONT_DIR / ('segoeuib.ttf' if bold else 'segoeui.ttf')), size=size)


def draw_labelled_joints(draw, raw_uv, active, rgb_width, image_top):
    """Label only the joints that supplied depth to the MLP."""
    yx = []
    for at in np.flatnonzero(active):
        xy = raw_uv[at] * rgb_width / 640
        yx.append((int(at), float(xy[0]), float((raw_uv[at, 1] - 27) * rgb_width / 640 + image_top)))
    for at, x, y in sorted(yx, key=lambda row: -row[2]):
        name = COCO[at].replace('left_', 'L ').replace('right_', 'R ').replace('_', ' ')
        label = f'{at + 1:02d} {name}'
        xpos = max(13, x - 124) if name.startswith('R ') else min(rgb_width - 119, x + 19)
        yoff = y + (4 if 'ankle' in name else -17)
        if any(abs(y - other_y) < 18 and abs(x - other_x) < 40 for j, other_x, other_y in yx if at != j):
            yoff += -8 if name.startswith('R ') else 9
        end_x = xpos + 98 if name.startswith('R ') else xpos
        draw.line((x, y, end_x, yoff + 9), fill=CYAN, width=2)
        draw.rounded_rectangle((xpos, yoff, xpos + 98, yoff + 22), radius=4, fill='#101b22')
        draw.text((xpos + 6, yoff + 3), label, font=font(14, True), fill=CYAN)
        draw.ellipse((x - 5, y - 5, x + 5, y + 5), fill=CYAN, outline='#112126', width=2)


def render_card(row, plan, truth, estimate, details, number):
    truth_range = float(np.linalg.norm(truth))
    valid = bool(np.isfinite(estimate).all())
    box = row['predictions']
    path = LEG_BENCHMARK / row['rgb_path']
    shot = dict(episode_id=row['episode_id'], image_path=path, depth_packet=path.with_suffix('.npz'),
                mode=row['mode'])
    with np.load(shot['depth_packet'], allow_pickle=False) as packet:
        k, depth = packet['k'], packet['depth_m']
        pixels, _ = project(np.array([[*truth, 0.]]), k)
        if box:
            pose = np.asarray(box[0]['keypoints_uvc'])
            nodes, _, _ = extract(pose, depth, k, CAMERA, CONFIG['keypoint_threshold'],
                                  (CONFIG['near_m'], CONFIG['far_m']))
            used = nodes[:, 6] == 1
            assert used.sum() == details['depth']
    fixture = (row['base_pose_world'], plan['blockers_world'])
    rendered, record = render(shot, estimate, fixture)
    if valid:
        assert record['status'] == 'BEAM', row['episode_id']
    view = Image.fromarray(cv2.cvtColor(rendered[27:], cv2.COLOR_BGR2RGB))
    view = view.resize((CARD_WIDTH, round(453 * CARD_WIDTH / 640)), Image.Resampling.LANCZOS)
    image_top = 86
    card = Image.new('RGB', (CARD_WIDTH, 651), '#1b2833')
    card.paste(view, (0, image_top))
    draw = ImageDraw.Draw(card)
    draw.rounded_rectangle((0, 0, CARD_WIDTH - 1, 650), radius=15, outline='#3a4d57', width=2)
    draw.text((21, 15), f'{number + 1:02d}   {TITLES[number]}', font=font(28, True), fill=FG)
    draw.text((22, 53), 'Depth-supported joints highlighted' if box else 'No YOLO person detection in this frame',
              font=font(17), fill=SECONDARY)
    if box:
        draw_labelled_joints(draw, pose[:, :2], used, CARD_WIDTH, image_top)
    x, y = (pixels[0] - [0, 27]) * CARD_WIDTH / 640 + [0, image_top]
    for radius, color, size in [(12, '#182229', 6), (11, YELLOW, 4)]:
        draw.line((x - radius, y, x + radius, y), fill=color, width=size)
        draw.line((x, y - radius, x, y + radius), fill=color, width=size)
    # Label the common target and the single-seed prediction separately from the cohort.
    if valid:
        predicted_range = float(np.linalg.norm(estimate))
        xy_error = float(np.linalg.norm(estimate - truth)) * 100
        main = f'{xy_error:.1f} cm XY error'
        line = f'True range {truth_range:.2f} m   ·   Predicted {predicted_range:.2f} m   ·   {details["depth"]} depth joints'
    else:
        main = 'No valid XY estimate'
        line = f'True range {truth_range:.2f} m   ·   0 depth joints'
    draw.text((21, 513), main, font=font(28, True), fill=CARDS[number])
    draw.text((22, 554), line, font=font(18), fill=FG)
    draw.line((21, 589, CARD_WIDTH - 22, 589), fill='#435967', width=1)
    draw.text((22, 604), details['coverage'], font=font(19, True), fill=SECONDARY)
    return card, record


def representative_triplet(rows, values):
    """Select one common pose near both seed-42 XY error medians."""
    positions = {}
    for index, row in enumerate(rows):
        positions.setdefault(row['episode_id'].rsplit('-', 1)[0], {})[row['mode']] = index
    candidates = np.array([[position[mode] for mode in MODES] for position in positions.values()])
    assert candidates.shape == (48, 3)
    errors = np.linalg.norm(values['MLP_B'][0] - values['truth'], axis=1)[candidates[:, :2]]
    quartiles = np.percentile(errors, (25, 50, 75), axis=0)
    loss = np.sum(np.abs(errors - quartiles[1]) / (quartiles[2] - quartiles[0]), axis=1)
    no_detection = np.array([not rows[i]['predictions'] for i in candidates[:, 2]])
    return candidates[np.argmin(np.where(no_detection, loss, np.inf))]


def main():
    DELIVERY.mkdir(exist_ok=True, parents=True)
    rows = read_jsonl(LEG_BENCHMARK / 'observations.jsonl')
    plans = {row['episode_id']: row for row in read_jsonl(LEG_BENCHMARK / 'plan.jsonl')}
    with np.load(OUT / 'legs_predictions.npz', allow_pickle=False) as records:
        values = {name: records[name] for name in ('episode_id', 'truth', 'depth_count', 'MLP_B')}
    np.testing.assert_array_equal(values['episode_id'], [row['episode_id'] for row in rows])
    report = json.loads((OUT / 'metrics.json').read_text(encoding='utf-8'))['results']['legs']
    indices = representative_triplet(rows, values)
    truth = values['truth'][indices]
    np.testing.assert_allclose(truth, np.broadcast_to(truth[:1], truth.shape), rtol=0, atol=1e-5)
    canvas = Image.new('RGB', (WIDTH, HEIGHT), BG)
    draw = ImageDraw.Draw(canvas)
    draw.text((MARGIN, 24), 'Near-field localization with the head hidden', font=font(40, True), fill=FG)
    draw.text((MARGIN + 1, 81),
              'Same human placement in Gazebo   ·   3 physical visibility conditions   ·   Frozen MLP-B, seed 42',
              font=font(21), fill=SECONDARY)
    selected = []
    for number, index in enumerate(indices):
        row = rows[index]
        summary = report[row['mode']]['all']['MLP_B']['mean']
        count = int(summary['predicted'])
        err = f'   ·   Mean XY {summary["mean_planar_error_m"] * 100:.2f} cm' if count else ''
        assert all(row['predicted'] == count for row in report[row['mode']]['all']['MLP_B']['runs'])
        details = dict(depth=int(values['depth_count'][index]),
                       coverage=f'{count}/48 outputs per seed{err}')
        frame, projection = render_card(row, plans[row['episode_id']], values['truth'][index],
                                        values['MLP_B'][0, index], details, number)
        canvas.paste(frame, (MARGIN + number * (CARD_WIDTH + GAP), 119))
        selected.append(dict(episode_id=row['episode_id'], capture=row['rgb_path'],
                             seed=42, projected_status=projection['status']))
    legend = ((CYAN, 'Depth-supported joint'), (GREEN, 'MLP beam'),
              (YELLOW, 'True mesh centre'), ('#a0acb4', 'Dashed beam runs behind occluder'))
    x = MARGIN + 2
    for color, text in legend:
        draw.ellipse((x, 790, x + 13, 803), fill=color)
        draw.text((x + 22, 785), text, font=font(18), fill=SECONDARY)
        x += draw.textlength(text, font=font(18)) + 54
    canvas.save(DELIVERY / 'near_leg_visibility.png', optimize=True)
    manifest = dict(method='Seed-42 matched pose nearest to the medians of both visible-leg cohorts, '
                           'normalized by per-cohort IQR, constrained to an ankle frame without a detection',
                    selected=selected, source='Archived physical Gazebo RGB-D recaptures')
    (DELIVERY / 'near_leg_visibility.json').write_text(json.dumps(manifest, indent=2), encoding='utf-8')
    print(DELIVERY / 'near_leg_visibility.png', indices.tolist())


if __name__ == '__main__':
    main()


"""Create a publication figure from the archived conditional-mask replay."""

import json
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from compare_box_crossing_versions import box_mask, mark_truth
from render_depth_input_nodes import draw_pose, RAW, USED, REMOVED
from render_laser import HERE, project, read_jsonl, render
from replay_box_crossing_rgbd import CLIP, DEST as REPLAY
from replay_mlp_occlusion_gate import DEST as GATE_REPLAY
from train_near import load

DEST = GATE_REPLAY / 'extended_audit'
INK = '#eff5fd'
MUTED = '#b4c5db'
ACCENT = '#64d9f5'
VIOLET = '#e5b6f1'
BACK = '#101a29'
PANEL = '#182538'
LINE = '#33485f'


def fonts():
    folder = Path('C:/Windows/Fonts')
    return {
        size: (ImageFont.truetype(str(folder/'segoeui.ttf'), size),
               ImageFont.truetype(str(folder/'segoeuib.ttf'), size))
        for size in (17, 18, 20, 23, 27, 31, 43, 54)
    }


def rounded_paste(canvas, source, rect):
    x, y, w, h = rect
    mask = Image.new('L', (w, h))
    ImageDraw.Draw(mask).rounded_rectangle((0, 0, w-1, h-1), radius=12, fill=255)
    canvas.paste(source.resize((w, h), Image.Resampling.LANCZOS), (x, y), mask)


def main():
    DEST.mkdir(exist_ok=True)
    data = load(GATE_REPLAY/'predictions.npz')
    replay = load(REPLAY/'replay.npz')
    np.testing.assert_array_equal(data['episode_id'], replay['episode_id'])
    rows = [r for r in read_jsonl(HERE/'dynamic_results/frames.jsonl') if r['clip_id'] == CLIP]
    observed = json.loads((REPLAY/'replay_audit.json').read_text(encoding='utf-8'))['detections']
    np.testing.assert_array_equal(data['episode_id'], [r['episode_id'] for r in rows])
    np.testing.assert_array_equal(data['episode_id'], [r['episode_id'] for r in observed])
    i = int(np.argmin(replay['visible_area_ratio']))
    assert i == 15 and data['gate'][i]
    row, truth = rows[i], data['truth'][i]
    raw = np.asarray(observed[i]['keypoints_uvc'])
    masked = data['masked'][i]
    kept = ~masked
    assert kept.sum() == 4
    depth_valid = replay['features'].reshape(-1, 17, 7)[i, :, 6] == 1
    np.testing.assert_array_equal(kept, depth_valid)
    img = cv2.imread(str(HERE / row['image_path']))
    occluder = box_mask(img)
    with np.load(HERE / row['depth_packet'], allow_pickle=False) as packet:
        uv, _ = project(np.array([[*truth, 0.]]), packet['k'])
    ground = np.rint(uv[0]).astype(int)

    canvas = Image.new('RGB', (1360, 824), BACK)
    draw = ImageDraw.Draw(canvas)
    font = fonts()

    def text(x, y, wording, size, fill=INK, bold=False):
        draw.text((x, y), wording, fill=fill, font=font[size][bold])

    text(38, 24, 'Occlusion-aware person localisation', 43, bold=True)
    text(40, 86, 'Gazebo box crossing  ·  Frame 16 of 44  ·  MLP-B seed 42', 20, MUTED)
    text(1060, 86, f'True range  {np.linalg.norm(truth):.3f} m', 20, '#f4d365', True)

    for index, (method, title, sub, accent) in enumerate([
        ('original', 'Original input', '17 image landmarks  ·  4 valid depths', VIOLET),
        ('adaptive', 'Conditional masking', '4 depth-supported landmarks  ·  13 masked', ACCENT),
    ]):
        x = 35 + index * 653
        draw.rounded_rectangle((x, 132, x + 635, 747), radius=21, fill=PANEL, outline=LINE, width=1)
        draw.rounded_rectangle((x + 20, 157, x + 25, 193), radius=2, fill=accent)
        text(x + 35, 148, title, 31, bold=True)
        text(x + 37, 198, sub, 18, MUTED)
        xy = data[method][0, i]
        view, record = render(row, xy, occluder_mask=occluder)
        colors = [USED if ok else (RAW if index == 0 else REMOVED) for ok in kept]
        draw_pose(view, raw[:, :2], colors, radius=3, used=kept if index else None)
        mark_truth(view, ground)
        start_x, start_y, end_x, end_y = 28, 64, 341, 300
        assert start_x < ground[0] < end_x and start_y < ground[1] < end_y
        assert start_x < record['ground_pixel_uv'][0] < end_x
        cropped = Image.fromarray(cv2.cvtColor(view[start_y:end_y, start_x:end_x], cv2.COLOR_BGR2RGB))
        rounded_paste(canvas, cropped, (x + 19, 235, 597, 450))
        xy_error = 100.0*np.linalg.norm(xy-truth)
        rng = np.linalg.norm(xy)
        text(x + 20, 695, f'{xy_error:.1f} cm', 27, accent, True)
        text(x + 153, 703, 'XY error', 18, MUTED)
        text(x + 360, 703, f'Estimated range  {rng:.3f} m', 18, INK)

    for x, color, label in [(40, '#5df772', 'Predicted position'), (289, '#f4d365', 'Mesh-centre reference'),
                            (580, '#4ac4f1', 'Depth used'), (780, '#e598eb', 'YOLO 2D only'),
                            (1012, '#ffa05c', 'Node masked')]:
        draw.ellipse((x, 780, x+12, 792), fill=color)
        text(x + 22, 773, label, 17, MUTED)
    output = DEST/'conditional_mask_comparison.png'
    canvas.save(output, optimize=True)
    with Image.open(output) as check:
        assert check.size == (1360, 824)
    print(output, row['episode_id'])


if __name__ == '__main__':
    main()


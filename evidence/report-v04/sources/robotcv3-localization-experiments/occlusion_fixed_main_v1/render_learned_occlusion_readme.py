"""Render the held-out raw-input experiment as a static README comparison."""

import json

import cv2
import numpy as np
from PIL import Image, ImageDraw

from compare_box_crossing_versions import box_mask, mark_truth
from prepare import ROOT
from render_conditional_mask_readme import ACCENT, BACK, INK, LINE, MUTED, PANEL, VIOLET, fonts, rounded_paste
from render_depth_input_nodes import draw_pose, REMOVED, USED
from render_laser import HERE, project, read_jsonl, render
from replay_box_crossing_rgbd import DEST as REPLAY
from replay_mlp_occlusion_gate import DEST as GATE
from train_near import load

EXPERIMENT = ROOT / 'mlp119/learned_occlusion_v1'


def main():
    episode = 'dynamic-38-box-+1-015'
    row = next(r for r in read_jsonl(HERE/'dynamic_results/frames.jsonl') if r['episode_id'] == episode)
    pose = next(r for r in json.loads((REPLAY/'replay_audit.json').read_text(encoding='utf-8'))['detections']
                if r['episode_id'] == episode)
    data = load(EXPERIMENT/'evaluation/dynamic_predictions.npz')
    raw = load(EXPERIMENT/'dynamic_raw.npz')
    prior = load(GATE/'predictions.npz')
    np.testing.assert_array_equal(data['episode_id'], raw['episode_id'])
    i = int(np.flatnonzero(data['episode_id'] == episode).item())
    previous_i = int(np.flatnonzero(prior['episode_id'] == episode).item())
    truth = data['truth'][i]
    np.testing.assert_allclose(prior['truth'][previous_i], truth, rtol=0, atol=1e-8)
    np.testing.assert_allclose(prior['adaptive'][0,previous_i], data['original_conditional'][0,i], rtol=0, atol=1e-5)

    mask = box_mask(cv2.imread(str(HERE/row['image_path'])))
    with np.load(HERE/row['depth_packet'],allow_pickle=False) as packet:
        uv, _ = project(np.array([[*truth, 0.]]), packet['k'])
    ground = np.rint(uv[0]).astype(int)
    canvas = Image.new('RGB', (1360, 824), BACK)
    draw = ImageDraw.Draw(canvas)
    font = fonts()

    def text(x, y, content, size, color=INK, bold=False):
        draw.text((x, y), content, fill=color, font=font[size][bold])

    text(38, 24, 'Learning from occluded pose observations', 43, bold=True)
    text(40, 86, 'Held-out Gazebo box crossing  |  Frame 16 of 44  |  Seed 42', 20, MUTED)
    text(1060, 86, f'True range  {np.linalg.norm(truth):.3f} m', 20, '#f4d365', True)
    old_keep = ~prior['masked'][previous_i]
    new_keep = raw['features'][i].reshape(17,7)[:,6] == 1
    assert old_keep.sum() == 4 and new_keep.sum() == 17
    methods = (
        ('original_conditional', 'Conditional masking', '4 measured depths  |  13 nodes masked', VIOLET, old_keep),
        ('learned_raw', 'Trained on occluded frames', '17 measured depths  |  No node masking', ACCENT, new_keep),
    )
    for column, (key, title, caption, accent, kept) in enumerate(methods):
        x = 35 + column * 653
        draw.rounded_rectangle((x,132,x+635,747), radius=21, fill=PANEL, outline=LINE, width=1)
        draw.rounded_rectangle((x+20,157,x+25,193), radius=2, fill=accent)
        text(x+35,148,title,31,bold=True)
        text(x+37,198,caption,18,MUTED)
        prediction = data[key][0,i]
        rendered, _ = render(row, prediction, occluder_mask=mask)
        draw_pose(rendered, np.asarray(pose['keypoints_uvc'])[:,:2], [USED if use else REMOVED for use in kept],
                  radius=3, used=kept)
        mark_truth(rendered, ground)
        crop = Image.fromarray(cv2.cvtColor(rendered[64:300,28:341],cv2.COLOR_BGR2RGB))
        rounded_paste(canvas,crop,(x+19,235,597,450))
        text(x+20,695,f'{100*np.linalg.norm(prediction-truth):.1f} cm',27,accent,True)
        text(x+153,703,'XY error',18,MUTED)
        text(x+360,703,f'Estimated range  {np.linalg.norm(prediction):.3f} m',18)
    for x,color,label in [(40,'#5df772','Predicted position'),(335,'#f4d365','Mesh-centre reference'),
                          (670,'#4ac4f1','Measured depth supplied'),(1021,'#ffa05c','Node masked')]:
        draw.ellipse((x,780,x+12,792),fill=color)
        text(x+22,773,label,17,MUTED)
    canvas.save(EXPERIMENT/'evaluation/learned_occlusion_comparison.png',optimize=True)


if __name__ == '__main__':
    main()


"""Show recorded YOLO observations and native depth reads on two held-out frames."""

import json
from pathlib import Path
import sys

from matplotlib.figure import Figure
from matplotlib.image import imread
from matplotlib.lines import Line2D
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / 'robotcv4-release-worktree'))
from localization_v4.predict_rgbd import COCO, pose_features


def read_examples(ids):
    audit = HERE / 'pose_observations.jsonl'
    if not audit.is_file():
        audit = HERE / 'pose_observations.pending.jsonl'
    examples = {}
    for line in audit.read_text(encoding='utf-8-sig').splitlines():
        try:
            row = json.loads(line)
        except json.JSONDecodeError:
            # The ongoing writer may have published only part of its last row.
            continue
        if row['episode_id'] in ids:
            assert row['status'] == 'matched' and row['split'] == 'test'
            examples[row['episode_id']] = row
    return [examples[episode_id] for episode_id in ids]


def draw_frame(figure, x, row, title, displayed_joints):
    rgb = imread(HERE / 'capture' / row['image_path'])
    with np.load(HERE / 'capture' / row['depth_packet'], allow_pickle=False) as packet:
        assert int(packet['timestamp_ns'].item()) == row['timestamp_ns']
        depth = packet['depth_m']
        observation = row['detections'][row['selected_index']]
        pose = np.asarray(observation['keypoints_uvc'])
        nodes, present = pose_features(pose, depth, packet['k'], packet['camera_rotation'],
                                      packet['camera_offset_m'], (.05, 15.))
    measured = nodes[:, 6].astype(bool)
    assert int(measured.sum()) == row['valid_depth_count']
    image_panel = figure.add_axes([x, .35, .43, .47])
    image_panel.imshow(rgb)
    image_panel.set_xlim(-.5, rgb.shape[1] - .5)
    image_panel.set_ylim(rgb.shape[0] - .5, -.5)
    image_panel.set_axis_off()
    image_panel.scatter(*pose[measured, :2].T, c='#65f4bc', s=23, edgecolors='#173a32', linewidths=.9)
    missing = present & ~measured
    image_panel.scatter(*pose[missing, :2].T, c='#ffaf58', marker='x', s=33, linewidths=1.55)
    figure.text(x, .843, title, size=13.5, weight='bold', color='#142627')
    figure.text(x, .321, f'{measured.sum()} / {present.sum()} YOLO pixels have usable depth',
                size=11, weight='bold', color='#142627')
    figure.text(x, .293, row['episode_id'], size=8.6, family='monospace', color='#526669')
    figure.text(x, .248, 'Joint', size=9, weight='bold', color='#526669')
    figure.text(x + .205, .248, 'YOLO score', size=9, weight='bold', color='#526669')
    figure.text(x + .328, .248, 'Input Z', size=9, weight='bold', color='#526669')
    for order, name in enumerate(displayed_joints):
        index = COCO.index(name)
        y = .213 - order * .035
        z = f'{nodes[index, 3]:.3f} m' if measured[index] else '0 (missing)'
        figure.text(x, y, name.replace('_', ' ').capitalize(), size=10, color='#142627')
        figure.text(x + .205, y, f'{pose[index, 2]:.3f}', size=10, color='#142627')
        figure.text(x + .328, y, z, size=10, color='#142627' if measured[index] else '#91431c')


def main():
    examples = read_examples(('oakd102-p00-12-y1', 'oakd102-p19-02-y2'))
    figure = Figure(figsize=(11, 7.55), facecolor='#f7f9f7')
    figure.text(.045, .94, 'Pose and depth inputs from two Gazebo frames',
                size=20, weight='bold', color='#142627')
    figure.text(.045, .897, 'YOLO26x-Pose on RGB  |  Native OAK-D depth read at the same pixels',
                size=11, color='#526669')
    displayed_joints = ('nose', 'left_ear', 'right_elbow', 'left_knee', 'left_ankle')
    draw_frame(figure, .045, examples[0], 'Near view with upper body cropped', displayed_joints)
    draw_frame(figure, .525, examples[1], 'Far view with full body in frame', displayed_joints)
    legend = [
        Line2D([], [], color='#173a32', marker='o', markerfacecolor='#65f4bc',
               linestyle='', label='YOLO pixel with usable Z'),
        Line2D([], [], color='#ba601e', marker='x', linestyle='', label='YOLO pixel with missing Z'),
    ]
    figure.legend(handles=legend, loc='lower left', bbox_to_anchor=(.035, .026),
                  ncol=2, frameon=False, labelcolor='#526669', fontsize=10)
    figure.savefig(HERE / 'native_oakd_input_examples.png', dpi=125)


if __name__ == '__main__':
    main()

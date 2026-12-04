"""Plan comparable near-range Gazebo views of both legs, lower legs, and ankles."""
import argparse
import itertools
import json
from pathlib import Path

import numpy as np

from scenes import ROOT, LEG_TARGETS, blocked_by_fixture, camera_project, group_split, rotation, transform

MODES = ('both_legs', 'knees_and_ankles', 'both_ankles_only')
CAMERA_K = (320., 0., 320., 0., 320., 240., 0., 0., 1.)


def fixtures(episode, joints_world, config):
    """Use physical screens with a lower opening and, for hip views, side wings."""
    robot = config['robot_spawn_world_xyz_yaw']
    origin = np.asarray(config['camera']['origin_base_m'])
    j = (joints_world - robot[:3]) @ rotation(robot[3])
    displacement = j - origin
    dx = episode['distance_m']
    panel_x = origin[0] + .67 * dx
    panel_y = origin[1] + .67 * dx * np.tan(np.deg2rad(episode['bearing_deg']))
    hits = origin + displacement * ((panel_x - origin[0]) / displacement[:, 0:1])
    mode = episode['mode']
    low = hits[list(LEG_TARGETS[mode]), 2].max()
    panel_height = low + (.030 if mode == 'both_legs' else .035 if mode == 'knees_and_ankles' else .025)
    blocking = {'upper_panel': [panel_x, panel_y, float(panel_height)]}
    if mode == 'both_legs':
        hip_right, hip_left = sorted(hits[11:13, 1])
        wrist_right, wrist_left = sorted(hits[9:11, 1])
        bottom = hits[13:15, 2].max() + .035
        left = (hip_left + wrist_left) * .5
        right = (hip_right + wrist_right) * .5
        blocking['leg_screen_left'] = [panel_x, float(left), float(bottom)]
        blocking['leg_screen_right'] = [panel_x, float(right), float(bottom)]
    return {name: (*transform(location, robot), robot[3]) for name, location in blocking.items()}


def planned_groups(config, joints, repeats, seed, start_repeat=0):
    robot = config['robot_spawn_world_xyz_yaw']
    offset = np.asarray(config['camera']['origin_base_m'])
    origin = transform(offset, robot)
    cells = itertools.product(range(4), range(3), (0, 180), range(start_repeat, start_repeat + repeats))
    for distance_bin, bearing_bin, heading, repeat in cells:
        rng = np.random.default_rng([seed, distance_bin, bearing_bin, heading, repeat])
        group = f'{seed}-{distance_bin}-{bearing_bin}-{heading}-{repeat}'
        for attempt in range(160):
            dx = .94 + .14 * (distance_bin + rng.random())
            bearing = -18 + 12 * (bearing_bin + rng.random())
            yaw = (heading + rng.uniform(-32, 32)) % 360
            dy = float(dx * np.tan(np.deg2rad(bearing)))
            xyz = transform([dx + offset[0], dy + offset[1], 0.], robot)
            pose = (*xyz, float(robot[3] + np.arctan2(-dy, -dx) + np.deg2rad(yaw)))
            world_joints = transform(joints, pose)
            uv = camera_project((world_joints - origin) @ rotation(robot[3]), CAMERA_K)
            in_frame = np.all((uv >= 6) & (uv < [634, 474]), axis=1)
            if not in_frame[11:17].all() or abs(uv[15, 0] - uv[16, 0]) < 24:
                continue
            candidates = []
            for mode in MODES:
                ep = dict(episode_id=f'leg-{group}-{mode}', group='leg_benchmark', mode=mode,
                          split_group=group, split=group_split(group), asset='stand',
                          distance_m=dx, bearing_deg=bearing, body_yaw_deg=yaw, person_pose_world=pose)
                obstacles = fixtures(ep, world_joints, config)
                unobstructed = in_frame & ~blocked_by_fixture(world_joints, origin, obstacles)
                if tuple(np.flatnonzero(unobstructed)) != LEG_TARGETS[mode]:
                    break
                candidates.append(dict(ep, blockers_world=obstacles))
            if len(candidates) == len(MODES):
                yield candidates
                break
        else:
            raise RuntimeError(f'Could not plan matching geometry for group {group}')


def place_planned(episode, _joints, _config):
    return {'stand': episode['person_pose_world'], **episode['blockers_world']}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=ROOT / 'experiment.json')
    parser.add_argument('--assets', type=Path, default=ROOT / 'assets')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--repeats', type=int, default=2)
    parser.add_argument('--seed', type=int, default=20261130)
    parser.add_argument('--start-repeat', type=int, default=0)
    parser.add_argument('--pilot', action='store_true')
    parser.add_argument('--plan-only', action='store_true')
    args = parser.parse_args()
    if args.repeats <= 0 or args.seed < 0 or args.start_repeat < 0:
        parser.error('expected positive repeats and nonnegative seed and repeat start')
    config = json.loads(args.config.read_text())
    with np.load(args.assets / 'stand.npz') as asset:
        groups = list(planned_groups(config, asset['joints'], args.repeats, args.seed, args.start_repeat))
    np.random.default_rng(args.seed).shuffle(groups)
    if args.pilot:
        groups = groups[:6]
    plan = [episode for group in groups for episode in group]
    args.output.mkdir(parents=True, exist_ok=False)
    with (args.output / 'plan.jsonl').open('x', encoding='utf-8') as stream:
        for episode in plan:
            stream.write(json.dumps(episode, allow_nan=False) + '\n')
    print(f'{len(plan)} leg visibility scenes planned', flush=True)
    if not args.plan_only:
        from capture_training_frames import capture
        capture(args, config, plan, place_planned)

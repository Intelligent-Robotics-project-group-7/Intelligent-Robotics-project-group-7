"""Collect reproducible continuous poses throughout the forward full-body field of view."""
import argparse
from itertools import islice
import json
import math
from pathlib import Path

import numpy as np

from scenes import ROOT, camera_project, rotation, transform


def sample(config, seed, start, count, yaw_subdivisions=1):
    # Each cycle covers every distance / horizontal angle / body yaw stratum once.
    shape = (5, 5, 24 * yaw_subdivisions)
    cells = math.prod(shape)
    split_order = np.random.default_rng(913).permutation(600)
    for cycle in range(start // cells, (start + count - 1) // cells + 1):
        order = np.random.default_rng([seed, cycle]).permutation(cells)
        for index in range(max(start, cycle * cells), min(start + count, (cycle + 1) * cells)):
            cell = order[index % cells]
            d, b, a = np.unravel_index(cell, shape)
            rng = np.random.default_rng([seed, index, 23])
            distance = 2.15 + (d + rng.random()) * (5.0 - 2.15) / shape[0]
            bearing = -36.0 + (b + rng.random()) * 72.0 / shape[1]
            angle = (a + rng.random()) * 360.0 / shape[2]
            robot = config['robot_spawn_world_xyz_yaw']
            dx, dy, _ = config['camera']['origin_base_m']
            side = distance * math.tan(math.radians(bearing))
            xyz = transform(np.array([distance + dx, side + dy, 0]), robot)
            yaw = robot[3] + math.atan2(-side, -distance) + math.radians(angle)
            coarse_cell = (d * shape[1] + b) * 24 + a // yaw_subdivisions
            rank = split_order[coarse_cell]
            label = 'continuous' if yaw_subdivisions == 1 else 'continuous-5deg'
            yield dict(episode_id=f'{label}-{seed}-{index:07d}', group='continuous', mode='clear',
                       asset='stand', asset_family='actor_stand', repeat=cycle, distance_m=distance,
                       bearing_deg=bearing, body_yaw_deg=angle, person_pose_world=[*xyz, yaw],
                       split_group=f'cell-{coarse_cell}',
                       split='train' if rank < 420 else 'validation' if rank < 510 else 'test')


def degree_positions(config, vertices, seed, start, count, edge=False):
    robot = config['robot_spawn_world_xyz_yaw']
    offset = np.asarray(config['camera']['origin_base_m'])
    origin = transform(offset, robot)
    axes = rotation(robot[3])
    k = [320., 0., 320., 0., 320., 240., 0., 0., 1.]
    split_order = np.random.default_rng(913).permutation(600)
    # Some original held-out yaw cells have no training position on one edge.
    # Assign a side per degree while keeping every capture in the original training cells.
    if edge:
        train_cells = split_order.reshape(5, 5, 24) < 420
        can_neg = np.repeat(train_cells[2:, 0, :].any(axis=0), 15)
        can_pos = np.repeat(train_cells[2:, 4, :].any(axis=0), 15)
        if not (can_neg | can_pos).all():
            raise ValueError('An integer heading has no train cell on either edge')
    for repeat in range(start // 360, (start + count - 1) // 360 + 1):
        yaws = np.random.default_rng([seed, repeat]).permutation(360)
        if edge:
            side = np.ones(360, dtype=int)
            side[~can_pos] = -1
            flexible = np.flatnonzero(can_neg & can_pos)
            assigned = np.random.default_rng([seed, repeat, 45]).choice(
                flexible, size=180 - np.sum(side == -1), replace=False)
            side[assigned] = -1
        for index in range(max(start, repeat * 360), min(start + count, (repeat + 1) * 360)):
            yaw = int(yaws[index % 360])
            rng = np.random.default_rng([seed, index, 91])
            for _ in range(200):
                if edge:
                    forward = rng.uniform(3.7, 5.)
                    bearing = side[yaw] * rng.uniform(24., 36.)
                    lateral = forward * math.tan(math.radians(bearing))
                else:
                    forward, lateral = rng.normal([3.575, 0.], [.75, 1.15])
                    bearing = math.degrees(math.atan2(lateral, forward))
                if not 2.15 <= forward < 5. or not -36 <= bearing < 36:
                    continue
                heading = robot[3] + math.atan2(-lateral, -forward) + math.radians(yaw)
                xy = transform(np.array([forward + offset[0], lateral + offset[1], 0.]), robot)
                pose = [*xy, heading]
                camera_mesh = (transform(vertices, pose) - origin) @ axes
                pixels = camera_project(camera_mesh, k)
                if (pixels.min(axis=0) < [2, 2]).any() or (pixels.max(axis=0) > [638, 478]).any():
                    continue
                cell = (int((forward - 2.15) / .57) * 5 + int((bearing + 36) / 14.4)) * 24 + yaw // 15
                rank = split_order[cell]
                if edge and rank >= 420:
                    continue
                label = 'edge-degree' if edge else 'gaussian-degree'
                yield dict(episode_id=f'{label}-{seed}-{index:07d}', group='continuous', mode='clear',
                           asset='stand', asset_family='actor_stand', repeat=repeat, body_yaw_deg=yaw,
                           distance_m=forward, bearing_deg=bearing, person_pose_world=pose, split_group=f'cell-{cell}',
                           split='train' if rank < 420 else 'validation' if rank < 510 else 'test')
                break
            else:
                raise ValueError(f'Could not find an in-frame pose for index {index}')


def near_positions(config, vertices, seed, start, count):
    """Sample unobstructed close views, including natural vertical truncation."""
    robot = config['robot_spawn_world_xyz_yaw']
    offset = np.asarray(config['camera']['origin_base_m'])
    origin = transform(offset, robot)
    axes = rotation(robot[3])
    k = [320., 0., 320., 0., 320., 240., 0., 0., 1.]
    depth_bounds = (.85, 1.20, 1.65, 2.15)
    split_order = [np.random.default_rng([seed, 79, i]).permutation(120) for i in range(3)]
    for repeat in range(start//360,(start+count-1)//360+1):
        order = np.random.default_rng([seed,repeat]).permutation(360)
        for index in range(max(start,repeat*360),min(start+count,(repeat+1)*360)):
            yaw = int(order[index%360])
            rng = np.random.default_rng([seed,index,91])
            depth_bin = (yaw+repeat)%3
            bearing_bin = (yaw//3+repeat)%5
            for _ in range(100):
                forward = rng.uniform(*depth_bounds[depth_bin:depth_bin+2])
                bearing = rng.uniform(-32+12.8*bearing_bin,-32+12.8*(bearing_bin+1))
                lateral = forward*math.tan(math.radians(bearing))
                pivot = transform([forward+offset[0],lateral+offset[1],0.],robot)
                heading = robot[3]+math.atan2(-lateral,-forward)+math.radians(yaw)
                pose = [*pivot,heading]
                cam = (transform(vertices,pose)-origin)@axes
                pixels = camera_project(cam,k)
                in_frame = ((pixels>=[2,2])&(pixels<[638,478])).all(axis=1)&(cam[:,0]>.10)
                if in_frame.mean()<.13 or cam[:,0].min()<.12:
                    continue
                group = bearing_bin*24+yaw//15
                rank = split_order[depth_bin][group]
                yield dict(episode_id=f'near-clear-{seed}-{index:07d}', group='continuous',
                           mode='near_clear', asset='stand', asset_family='actor_stand',
                           repeat=repeat, body_yaw_deg=yaw, distance_m=forward, bearing_deg=bearing,
                           person_pose_world=pose, split_group=f'near-cell-{depth_bin}-{group:03d}',
                           split='train' if rank<84 else 'validation' if rank<102 else 'test')
                break
            else:
                raise ValueError(f'Could not find an observable close pose for {index}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=ROOT / 'experiment.json')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--assets', type=Path, default=ROOT / 'assets')
    parser.add_argument('--seed', type=int, default=20261130)
    parser.add_argument('--start', type=int, default=0)
    parser.add_argument('--limit', type=int, default=600)
    parser.add_argument('--frames-per-episode', type=int, choices=[1], default=1)
    parser.add_argument('--far-edge-train', action='store_true',
                        help='Sample training cells at distance >= 3.7 m and absolute bearing >= 24 degrees')
    parser.add_argument('--yaw-5deg', action='store_true',
                        help='Sample 72 five-degree sectors in each distance and bearing cell')
    parser.add_argument('--degree-gaussian', action='store_true',
                        help='Sample every degree once per 360 scenes at Gaussian-distributed positions')
    parser.add_argument('--degree-edge', action='store_true',
                        help='Sample each degree once per batch with balanced far left/right training views')
    parser.add_argument('--degree-near', action='store_true',
                        help='Sample each degree in unobstructed close views')
    parser.add_argument('--input-plan', type=Path,
                        help='Capture a previously validated JSONL scene plan')
    parser.add_argument('--plan-only', action='store_true')
    parser.add_argument('--fast-stationary', action='store_true',
                        help='Collect after 0.1 s with exact semantic and RGB synchronization')
    parser.add_argument('--direct-gazebo', action='store_true',
                        help='Read timestamp-matched sensor packets directly from Gazebo Transport')
    args = parser.parse_args()
    if args.start < 0 or args.seed < 0 or args.limit <= 0:
        parser.error('Expected positive count and nonnegative seed and start')
    config = json.loads(args.config.read_text())
    if sum((args.far_edge_train, args.yaw_5deg, args.degree_gaussian, args.degree_edge,
            args.degree_near, args.input_plan is not None)) > 1:
        parser.error('select one sampling mode')
    if args.input_plan is not None:
        with args.input_plan.open(encoding='utf-8') as stream:
            plan = [json.loads(line) for line in islice(stream,args.start,args.start+args.limit)]
        if len(plan)!=args.limit or len({r['episode_id'] for r in plan})!=len(plan):
            parser.error('Input plan must have the requested number of unique scenes')
        if not all(r['group']=='continuous' and r['split']=='train' and r['asset']=='stand'
                   and r['mode'] in ('clear','near_clear') and len(r['person_pose_world'])==4
                   and np.isfinite(r['person_pose_world']).all() for r in plan):
            parser.error('Expected unobstructed finite training scenes for the stand asset')
    elif args.degree_near:
        with np.load(args.assets / 'stand.npz', allow_pickle=False) as asset:
            plan = list(near_positions(config, asset['vertices'], args.seed, args.start, args.limit))
    elif args.degree_gaussian or args.degree_edge:
        with np.load(args.assets / 'stand.npz', allow_pickle=False) as asset:
            plan = list(degree_positions(config, asset['vertices'], args.seed, args.start, args.limit,
                                         edge=args.degree_edge))
    elif args.far_edge_train:
        candidates = sample(config, args.seed, args.start, args.limit * 40)
        plan = list(islice((row for row in candidates if row['split'] == 'train'
                            and row['distance_m'] >= 3.7 and abs(row['bearing_deg']) >= 24), args.limit))
        if len(plan) != args.limit:
            parser.error('could not fill the requested far-edge sample count')
    else:
        plan = list(sample(config, args.seed, args.start, args.limit, 3 if args.yaw_5deg else 1))
    args.output.mkdir(parents=True, exist_ok=False)
    with (args.output / 'plan.jsonl').open('x') as file:
        for item in plan:
            file.write(json.dumps(item) + '\n')
    print(f'{len(plan)} continuous scenes planned', flush=True)
    if not args.plan_only:
        from capture_training_frames import capture
        capture(args, config, plan)

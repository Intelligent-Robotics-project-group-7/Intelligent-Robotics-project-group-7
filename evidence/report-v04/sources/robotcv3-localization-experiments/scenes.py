"""Plan static Lucas scenes independently of perception outcomes."""

import argparse
import hashlib
import itertools
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
ASSETS = ('stand', 'stand_scaled')
LABELS = {model: 11 + index for index, model in enumerate(ASSETS)}
PARK = (150.0, 0.0, 0.0, 0.0)
BLOCKS = {
    'upper_panel': ((.04, 2.4, 1.8, 0., 0., .9),),
    'side_panel': ((.035, 1.2, 1.9, 0., -.6, .95),),
    'box': ((.35, .61, .72, 0., 0., .36),),
    'table': ((.46, .88, .08, 0., 0., .70),
              (.10, .10, .66, 0., -.36, .33), (.10, .10, .66, 0., .36, .33)),
    'chair': ((.39, .46, .07, 0., 0., .45),
              (.08, .42, .55, 0., 0., .72),
              (.12, .12, .45, 0., -.17, .225), (.12, .12, .45, 0., .17, .225)),
    'sofa': ((.44, 1.55, .68, 0., 0., .34),),
    'wall': ((.13, 1.8, 2.1, 0., -.9, 1.05),),
    'doorway': ((.16, .95, 2.15, 0., -.92, 1.075), (.16, .95, 2.15, 0., .92, 1.075),
                (.16, .89, .32, 0., 0., 1.99)),
    # Set the wings slightly forward to keep their rendered faces from fighting the upper panel.
    'leg_screen_left': ((.04, 1.5, .75, -.008, .75, .375),),
    'leg_screen_right': ((.04, 1.5, .75, -.008, -.75, .375),),
}
LEG_TARGETS = {
    'natural_crop': None,
    'both_legs': (11, 12, 13, 14, 15, 16),
    'knees_and_ankles': (13, 14, 15, 16),
    'both_ankles_only': (15, 16),
    'left_leg_only': (11, 13, 15),
    'right_leg_only': (12, 14, 16),
}


def rotation(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def transform(points, pose):
    return points @ rotation(pose[3]).T + np.array(pose[:3])


def camera_project(points, k):
    with np.errstate(invalid='ignore', divide='ignore'):
        return np.column_stack((k[2] - k[0] * points[:, 1] / points[:, 0],
                                k[5] - k[4] * points[:, 2] / points[:, 0]))


def group_split(group):
    value = int(hashlib.sha256(group.encode()).hexdigest()[:8], 16) / 2**32
    return 'train' if value < .70 else 'validation' if value < .85 else 'test'


def generate(config, group, pilot, quick):
    clean = group in ('clean', 'occlusion')
    options = config['clean' if clean else 'leg_only']
    prefix = 'pilot_' if pilot or quick else ''
    distances, bearings = (options[prefix + field] for field in ('distance_m', 'bearing_deg'))
    if quick:
        bearings = [0] if group != 'clean' else [min(bearings), 0, max(bearings)]
        distances = [distances[0], distances[-1]] if group == 'clean' else distances
    modes = {
        'clean': ('clear',),
        'leg_only': tuple(LEG_TARGETS),
        'occlusion': ('box', 'table', 'chair', 'sofa', 'wall', 'doorway', 'other_person'),
    }[group]
    repeats = range(options.get('repeats', 1) if not quick else 1)
    models = ASSETS if not quick else ('stand',)
    yaws = range(0, 360, options['yaw_step_deg'])
    if quick and group == 'clean':
        yaws = (0, 90, 180, 270, *(yaw for yaw in yaws if yaw % 90))
    if quick and group != 'clean':
        yaws = (0, 45, 90, 135, 180, 225, 270, 315)
    for index, (yaw, x, bearing, model, mode, repeat) in enumerate(
            itertools.product(yaws, distances, bearings, models, modes, repeats)):
        rng = np.random.default_rng([config['seed'], index])
        dx = x + (rng.uniform(-.025, .025) if repeat else 0)
        dy = dx * np.tan(np.deg2rad(bearing)) + (rng.uniform(-.02, .02) if repeat else 0)
        ox, oy, _ = config['camera']['origin_base_m']
        # The asset +X faces the optical centre at 0 degrees.
        heading = np.arctan2(-dy, -dx) + np.deg2rad(yaw)
        bx, by, _, base_yaw = config['robot_spawn_world_xyz_yaw']
        world_xy = rotation(base_yaw) @ [ox + dx, oy + dy, 0.]
        pose = (bx + world_xy[0], by + world_xy[1], 0., float(base_yaw + heading))
        scene_group = f'{x}/{bearing}/{yaw}'
        yield {
            'episode_id': f'{group}-{scene_group.replace("/", "_")}-{model}-{mode}-{repeat}',
            'group': group, 'split_group': scene_group, 'split': group_split(scene_group),
            'asset': model, 'asset_family': 'actor_stand', 'repeat': repeat, 'mode': mode,
            'distance_m': x, 'left_camera_forward_m': dx, 'bearing_deg': bearing,
            'body_yaw_deg': yaw, 'person_pose_world': pose,
        }


def scene_entities(episode, joints_world, robot_pose, camera_origin):
    model, mode = episode['asset'], episode['mode']
    world_pose = episode['person_pose_world']
    axes = rotation(robot_pose[3])
    base = np.array(robot_pose[:3])
    origin = np.array(camera_origin)
    x, y, z = (np.array(world_pose[:3]) - base) @ axes
    heading = world_pose[3] - robot_pose[3]
    joints_world = (joints_world - base) @ axes
    entities = {}
    fraction = .63 if episode['group'] == 'leg_only' else .82
    plane = origin + fraction * (np.array([x, y, 0]) - origin)
    plane_x, plane_y, _ = plane
    if mode in LEG_TARGETS and LEG_TARGETS[mode]:
        keep = LEG_TARGETS[mode]
        projected_z = origin[2] + (joints_world[:, 2] - origin[2]) * (
            (plane_x - origin[0]) / (joints_world[:, 0] - origin[0]))
        remaining = (13, 14) if mode == 'both_ankles_only' else (11, 12) if mode == 'knees_and_ankles' else (5, 6)
        cutoff = (max(projected_z[list(keep)]) + min(projected_z[list(remaining)])) / 2
        entities['upper_panel'] = (plane_x, plane_y, float(cutoff), 0.)
        if mode in ('left_leg_only', 'right_leg_only'):
            projected_y = origin[1] + (joints_world[:, 1] - origin[1]) * (
                (plane_x - origin[0]) / (joints_world[:, 0] - origin[0]))
            left, right = projected_y[[13, 14]]
            hide_image_left = (left < right) != (mode == 'left_leg_only')
            entities['side_panel'] = (plane_x - .045, float((left + right) / 2), 0.,
                                      0. if hide_image_left else np.pi)
    elif mode in BLOCKS:
        shift = .15 if mode == 'wall' else .33 if mode == 'doorway' else 0.
        entities[mode] = (plane_x, plane_y + shift, 0., 0.)
    elif mode == 'other_person':
        other = next(asset for asset in ASSETS if asset != model)
        entities[other] = (plane_x, plane_y + .19, 0., heading + .7)
    world_entities = {model: world_pose}
    for name, position in entities.items():
        xyz = transform(np.array(position[:3]), robot_pose)
        world_entities[name] = (*xyz, position[3] + robot_pose[3])
    return world_entities


def blocked_by_fixture(points, origin, entities):
    """Test camera-to-joint rays against each physical box, including fixture rotation."""
    occluded = np.zeros(len(points), dtype=bool)
    for name, pose in entities.items():
        if name not in BLOCKS:
            continue
        axes = rotation(pose[3])
        rays = (points - origin) @ axes
        start = (origin - np.array(pose[:3])) @ axes
        for sx, sy, sz, dx, dy, dz in BLOCKS[name]:
            half = np.array([sx, sy, sz]) / 2
            center = np.array([dx, dy, dz])
            parallel = abs(rays) < 1e-12
            with np.errstate(divide='ignore', invalid='ignore'):
                a = (center - half - start) / rays
                b = (center + half - start) / rays
            minimum = np.where(parallel, -np.inf, np.minimum(a, b))
            maximum = np.where(parallel, np.inf, np.maximum(a, b))
            intersects = (np.maximum(0, minimum.max(axis=1)) <= np.minimum(1, maximum.min(axis=1)))
            occluded |= intersects & ~np.any(parallel & (abs(center - start) > half), axis=1)
    return occluded


def cli(group):
    parser = argparse.ArgumentParser(description='Generate a scene plan or collect it in a running Gazebo world.')
    parser.add_argument('--config', type=Path, default=ROOT / 'experiment.json')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--assets', type=Path, default=ROOT / 'assets')
    parser.add_argument('--pilot', action='store_true')
    parser.add_argument('--quick', action='store_true')
    parser.add_argument('--plan-only', action='store_true')
    parser.add_argument('--frames-per-episode', type=int)
    parser.add_argument('--limit', type=int)
    parser.add_argument('--start', type=int, default=0)
    args = parser.parse_args()
    if args.start < 0 or any(value is not None and value <= 0 for value in (args.limit, args.frames_per_episode)):
        parser.error('expected nonnegative start and positive limit/frame count')
    config = json.loads(args.config.read_text(encoding='utf-8'))
    plan = list(itertools.islice(generate(config, group, args.pilot, args.quick), args.start,
                                 None if args.limit is None else args.start + args.limit))
    if not plan:
        parser.error('selected episode range is empty')
    args.output.mkdir(parents=True, exist_ok=True)
    with (args.output / 'plan.jsonl').open('x', encoding='utf-8') as stream:
        for episode in plan:
            stream.write(json.dumps(episode) + '\n')
    print(f'{group}: {len(plan)} episodes planned', flush=True)
    if not args.plan_only:
        from dataset_collector import collect
        collect(args, config, plan)

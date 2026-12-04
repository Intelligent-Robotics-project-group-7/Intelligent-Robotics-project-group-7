"""Paired Gazebo captures of one fixed target with different physical occluders."""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scenes import camera_project, group_split, rotation, transform

MODES = (
    'clear', 'box', 'table', 'chair', 'sofa', 'wall_left', 'wall_right',
    'door_left', 'door_right', 'head_screen', 'torso_band', 'legs_only',
    'person_left', 'person_center', 'person_right', 'full_screen',
)
SEED = 20261205


def plan(config, mesh, start, count):
    robot = config['robot_spawn_world_xyz_yaw']
    offset = np.asarray(config['camera']['origin_base_m'])
    cells = np.random.default_rng(SEED).permutation(60)
    for index in range(start, start + count):
        rng = np.random.default_rng([SEED, index])
        d, b, _ = np.unravel_index(cells[index], (3, 5, 4))
        angle = index * 6
        for _ in range(100):
            dx = float(rng.uniform(2.20 + d * .92, 2.20 + (d+1)*.92))
            bearing = float(rng.uniform(-36 + b*14.4, -36 + (b+1)*14.4))
            dy = dx * np.tan(np.deg2rad(bearing))
            body = [*transform([dx+offset[0], dy+offset[1], 0], robot),
                    robot[3] + np.arctan2(-dy, -dx) + np.deg2rad(angle)]
            vertices = (transform(mesh['vertices'], body) - robot[:3]) @ rotation(robot[3])
            camera = vertices - offset
            uv = camera_project(camera, (320,0,320,0,320,240))
            if np.all(uv.min(0) >= 2) and np.all(uv.max(0) < [638,478]):
                break
        else:
            raise ValueError('No full-body control in camera view')
        group = f'paired-{SEED}-{index:03}'
        fraction = float(rng.uniform(.60, .76))
        x, y = offset[:2] + fraction*np.array([dx,dy])
        joints = (transform(mesh['joints'], body) - robot[:3]) @ rotation(robot[3])
        hits = offset + (joints-offset) * ((x-offset[0])/(joints[:,0:1]-offset[0]))
        shoulder = float(np.mean(hits[5:7,2]))
        hip = float(np.mean(hits[11:13,2]))
        # All placements are in base axes before transforming to Gazebo world.
        layout = {
            'clear': None, 'box': ('box', x,y,0,0), 'table': ('table',x,y,0,0),
            'chair': ('chair',x,y,0,0), 'sofa': ('sofa',x,y,0,0),
            'wall_left': ('wall', x,y,0,np.pi), 'wall_right': ('wall',x,y,0,0),
            'door_left': ('doorway',x,y-.445,0,0), 'door_right': ('doorway',x,y+.445,0,0),
            'head_screen': ('upper_panel',x,y,shoulder+.015,0),
            'torso_band': ('table',x,y,(hip+shoulder)/2-.70,0),
            'legs_only': ('upper_panel',x,y,hip+.035,0),
            'person_left': ('stand_scaled',x,y+.22,0,body[3]-robot[3]+.7),
            'person_center': ('stand_scaled',x,y,0,body[3]-robot[3]+.7),
            'person_right': ('stand_scaled',x,y-.22,0,body[3]-robot[3]+.7),
            'full_screen': ('upper_panel',x,y,-.03,0),
        }
        for mode, fixture in layout.items():
            blockers = {}
            if fixture:
                name, fx, fy, fz, yaw = fixture
                blockers[name] = [*transform([fx,fy,fz], robot), float(yaw+robot[3])]
            yield dict(episode_id=f'{group}-{mode}', split_group=group, group='occlusion',
                       split=group_split(group), body_yaw_deg=angle, distance_m=dx, bearing_deg=bearing,
                       mode=mode, asset='stand', person_pose_world=body, blockers_world=blockers)


def place(episode, joints, config):
    return {'stand': episode['person_pose_world'], **episode['blockers_world']}


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('output',type=Path)
    parser.add_argument('start',type=int)
    parser.add_argument('count',type=int)
    args = parser.parse_args()
    args.assets = ROOT/'assets'
    args.fast_stationary = True
    config = json.loads((ROOT/'experiment.json').read_text())
    with np.load(args.assets/'stand.npz') as mesh:
        episodes = list(plan(config, mesh, args.start, args.count))
    args.output.mkdir()
    with (args.output/'plan.jsonl').open('x') as stream:
        for row in episodes:
            stream.write(json.dumps(row,allow_nan=False)+'\n')
    from capture_training_frames import capture
    capture(args,config,episodes,place)


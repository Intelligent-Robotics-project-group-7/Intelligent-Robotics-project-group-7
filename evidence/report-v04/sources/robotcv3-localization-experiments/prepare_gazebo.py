"""Create an isolated Lucas world, with mesh actors and a co-located semantic camera."""

import argparse
import copy
import json
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

from scenes import ASSETS, BLOCKS, LABELS


def tag(parent, element, value=None, **attributes):
    child = ET.SubElement(parent, element, attributes)
    child.text = value
    return child


def container(world, name):
    model = tag(world, 'model', name=name)
    tag(model, 'static', 'true')
    tag(model, 'pose', '150 0 0 0 0 0')
    return model, tag(model, 'link', name='body')


def prepare(lucas, assets, output, config):
    shutil.copytree(lucas / 'models', output / 'models', dirs_exist_ok=True)
    car_path = output / 'models/rescue_robot/car.sdf'
    car = ET.parse(car_path)
    left = car.find(".//sensor[@name='stereo_left']")
    left_camera = left.find('camera')
    base = car.find(".//link[@name='base_link']")
    if left not in list(base):
        raise ValueError('Left camera must be mounted directly in base_link')
    left_mount = list(map(float, left.findtext('pose').split()))
    if left_mount != [*config['camera']['origin_base_m'], 0., 0., 0.]:
        raise ValueError(f'Configured camera extrinsics disagree with Lucas model: {left_mount}')
    sensor = tag(base, 'sensor', name='left_semantic', type='segmentation')
    for key in ('pose', 'always_on', 'update_rate'):
        sensor.append(copy.deepcopy(left.find(key)))
    tag(sensor, 'topic', '/cv3/semantic')
    camera = tag(sensor, 'camera')
    for key in ('horizontal_fov', 'image', 'clip'):
        camera.append(copy.deepcopy(left_camera.find(key)))
    aa = camera.find('./image/anti_aliasing')
    if aa is not None:
        camera.find('image').remove(aa)
    tag(sensor, 'segmentation_type', 'semantic')
    for unused in base.findall('sensor'):
        if unused.get('type') in ('gpu_lidar', 'imu'):
            base.remove(unused)
    car.write(car_path, encoding='utf-8', xml_declaration=True)

    tree = ET.parse(lucas / 'worlds/navigation_test.sdf')
    world = tree.find('world')
    bx, by, bz, yaw = config['robot_spawn_world_xyz_yaw']
    world.find("include[uri='model://rescue_robot']/pose").text = f'{bx} {by} {bz} 0 0 {yaw}'
    for size in world.findall("model[@name='ground_plane']//plane/size"):
        size.text = ' '.join(map(str, config['ground_size_m']))
    for model in list(world.findall('model')):
        if model.get('name') != 'ground_plane':
            world.remove(model)
    for name in ASSETS:
        model, link = container(world, name)
        material = tag(model, 'plugin', filename='gz-sim-label-system', name='gz::sim::systems::Label')
        tag(material, 'label', str(LABELS[name]))
        visual = tag(link, 'visual', name='person')
        tag(tag(tag(visual, 'geometry'), 'mesh'), 'uri', str(assets / f'{name}.dae'))
    for index, (name, blocks) in enumerate(BLOCKS.items()):
        _, link = container(world, name)
        for block_index, (sx, sy, sz, dx, dy, dz) in enumerate(blocks):
            visual = tag(link, 'visual', name=f'part_{block_index}')
            tag(visual, 'pose', f'{dx} {dy} {dz} 0 0 0')
            tag(tag(tag(visual, 'geometry'), 'box'), 'size', f'{sx} {sy} {sz}')
            mat = tag(visual, 'material')
            color = ['.53 .48 .43 1', '.43 .48 .52 1', '.35 .35 .37 1'][index % 3]
            tag(mat, 'ambient', color)
            tag(mat, 'diffuse', color)
    tree.write(output / 'world.sdf', encoding='utf-8', xml_declaration=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('lucas', type=Path)
    parser.add_argument('assets', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('config', type=Path)
    args = parser.parse_args()
    prepare(args.lucas, args.assets, args.output, json.loads(args.config.read_text(encoding='utf-8')))

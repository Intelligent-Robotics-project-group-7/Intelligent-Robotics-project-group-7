"""Independent ray/triangle references from the known Gazebo visual OBJ mesh."""
import math
from pathlib import Path

import numpy as np

CAMERA_ORIGIN = np.array([0., 0., .9])
CASES = [
    {'id': 'near_2_5m', 'people': [[2.5, 0., math.pi]]},
    {'id': 'front_3_5m', 'people': [[3.5, 0., math.pi]]},
    {'id': 'far_5_5m', 'people': [[5.5, 0., math.pi]]},
    {'id': 'side_3_5m', 'people': [[3.5, .8, math.pi]]},
    {'id': 'occlusion', 'people': [[3.5, 0., math.pi]], 'occluder': True},
    {'id': 'two_people', 'people': [[3.0, -.65, math.pi], [4.5, .7, math.pi]]},
]


def load_obj(path):
    vertices, faces = [], []
    for line in Path(path).read_text().splitlines():
        fields = line.split()
        if not fields:
            continue
        if fields[0] == 'v':
            vertices.append([float(x) for x in fields[1:4]])
        elif fields[0] == 'f':
            indices = [int(x.split('/')[0]) for x in fields[1:]]
            indices = [x-1 if x > 0 else len(vertices)+x for x in indices]
            faces.extend([[indices[0], indices[i], indices[i+1]] for i in range(1, len(indices)-1)])
    vertices = np.array(vertices)
    return vertices, vertices[np.array(faces)]


def transform(points, pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    rotation = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
    return points @ rotation.T + np.array([x, y, 0.])


def ray_depth(triangles, origin, direction):
    """Moller-Trumbore intersection; direction X=1 means returned t is optical Z."""
    edge1 = triangles[:, 1] - triangles[:, 0]
    edge2 = triangles[:, 2] - triangles[:, 0]
    h = np.cross(np.broadcast_to(direction, edge2.shape), edge2)
    determinant = np.einsum('ij,ij->i', edge1, h)
    usable = np.abs(determinant) > 1e-10
    inverse = np.zeros_like(determinant)
    inverse[usable] = 1. / determinant[usable]
    offset = origin - triangles[:, 0]
    u = inverse * np.einsum('ij,ij->i', offset, h)
    q = np.cross(offset, edge1)
    v = inverse * (q @ direction)
    t = inverse * np.einsum('ij,ij->i', edge2, q)
    hits = usable & (u >= -1e-8) & (v >= -1e-8) & (u+v <= 1+1e-8) & (t > 0)
    return float(t[hits].min()) if hits.any() else None


def make_world(project, output, camera_height=.9, camera_x=0., horizontal_fov=math.pi/3,
               clip_near=.1, clip_far=20.):
    import copy
    import xml.etree.ElementTree as ET
    if not all(math.isfinite(v) for v in (camera_height,camera_x,horizontal_fov,clip_near,clip_far)):
        raise ValueError('Camera parameters must be finite')
    if camera_height<=0 or not 0<horizontal_fov<math.pi or not 0<clip_near<clip_far:
        raise ValueError('Invalid camera geometry')
    tree = ET.parse(Path(project) / 'worlds/camera_smoke.sdf')
    world = tree.getroot().find('world')
    world.set('name', 'pose_accuracy')
    for model in list(world.findall('model')):
        if model.get('name') == 'depth_reference':
            world.remove(model)
    plugin = ET.SubElement(world, 'plugin', {'filename': 'gz-sim-sensors-system', 'name': 'gz::sim::systems::Sensors'})
    ET.SubElement(plugin, 'render_engine').text = 'ogre2'
    model = ET.SubElement(world, 'model', {'name': 'reference_camera'})
    ET.SubElement(model, 'static').text = 'true'
    ET.SubElement(model, 'pose').text = f'{camera_x} 0 {camera_height} 0 0 0'
    link = ET.SubElement(model, 'link', {'name': 'camera'})
    for name, kind, topic in [('rgbd', 'rgbd_camera', '/accuracy/rgbd'),
                              ('labels', 'segmentation', '/accuracy/semantic')]:
        sensor = ET.SubElement(link, 'sensor', {'name': name, 'type': kind})
        ET.SubElement(sensor, 'always_on').text = 'true'
        ET.SubElement(sensor, 'update_rate').text = '5'
        ET.SubElement(sensor, 'topic').text = topic
        camera = ET.SubElement(sensor, 'camera')
        ET.SubElement(camera, 'horizontal_fov').text = str(horizontal_fov)
        image = ET.SubElement(camera, 'image')
        ET.SubElement(image, 'width').text = '320'
        ET.SubElement(image, 'height').text = '240'
        ET.SubElement(image, 'format').text = 'R8G8B8'
        clip = ET.SubElement(camera, 'clip')
        ET.SubElement(clip, 'near').text = str(clip_near)
        ET.SubElement(clip, 'far').text = str(clip_far)
        if kind == 'segmentation':
            ET.SubElement(camera, 'segmentation_type').text = 'semantic'
    source = ET.parse(Path(project) / 'downloads/phase2/Scrubs/model.sdf').getroot().find('model')
    for i in range(2):
        person = copy.deepcopy(source)
        person.set('name', f'person_{i+1}')
        ET.SubElement(person, 'pose').text = f'30 {i*3} 0 0 0 0'
        for link in person.findall('link'):
            for collision in list(link.findall('collision')):
                link.remove(collision)
        plugin = ET.SubElement(person, 'plugin', {'filename': 'gz-sim-label-system', 'name': 'gz::sim::systems::Label'})
        ET.SubElement(plugin, 'label').text = str(11+i)
        world.append(person)
    model = ET.SubElement(world, 'model', {'name': 'occluder'})
    ET.SubElement(model, 'static').text = 'true'
    ET.SubElement(model, 'pose').text = '30 0 .55 0 0 0'
    link = ET.SubElement(model, 'link', {'name': 'body'})
    visual = ET.SubElement(link, 'visual', {'name': 'visual'})
    geometry = ET.SubElement(visual, 'geometry')
    ET.SubElement(ET.SubElement(geometry, 'box'), 'size').text = '.15 .25 1.1'
    material = ET.SubElement(visual, 'material')
    ET.SubElement(material, 'diffuse').text = '.1 .2 .5 1'
    tree.write(output, encoding='unicode', xml_declaration=True)


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('project')
    parser.add_argument('output')
    parser.add_argument('--camera-height',type=float,default=.9)
    parser.add_argument('--camera-x',type=float,default=0.)
    parser.add_argument('--hfov',type=float,default=math.pi/3)
    parser.add_argument('--clip-near',type=float,default=.1)
    parser.add_argument('--clip-far',type=float,default=20.)
    args = parser.parse_args()
    make_world(args.project,args.output,args.camera_height,args.camera_x,args.hfov,args.clip_near,args.clip_far)

"""Bake the existing Gazebo actor at a known animation keyframe, with matching joints."""

import argparse
import copy
import hashlib
import io
from pathlib import Path
import tempfile
import urllib.request
import xml.etree.ElementTree as ET
import zipfile

import numpy as np

FUEL_URL = "https://fuel.gazebosim.org/1.0/Mingfei/models/actor_stand/1/actor_stand.zip"
ZIP_SHA256 = "5f15462351200143e59083be67c81ccea7adf0ce6751ff84337f325948426a2e"
SOURCE_SHA256 = "ba1e23e637389ab10dfb029ebf9e5bef9771562a15cf0ff444b88e27043989be"
MESH_SHA256 = "bb8186b755bebcc8843f44fc16a71b4946e218167e044cbdc87da2c91be61e70"
VERTICES_NM_SHA256 = "b3086176e3852ae0b05c5f30cdd75b0ac8217600a641a459d3af93f37f6f739d"


def read_vertices(directory):
    if hashlib.sha256((directory / "stand.dae").read_bytes()).hexdigest() != MESH_SHA256:
        raise ValueError("The baked DAE differs from the native 640 training asset")
    with np.load(directory / "stand.npz", allow_pickle=False) as packed:
        vertices = packed["vertices"]
    if vertices.shape != (7845, 3) or not np.isfinite(vertices).all():
        raise ValueError("Unexpected vertex dimensions or nonfinite coordinates")
    vertex_nm = np.rint(vertices * 1e9).astype("<i8")
    if hashlib.sha256(vertex_nm.tobytes()).hexdigest() != VERTICES_NM_SHA256:
        raise ValueError("The ground-truth mesh vertices differ from the training asset")
    return vertices

# COCO uses these 12 limb joints. This asset has no facial landmarks.
JOINTS = (None,) * 5 + (
    'LeftArm', 'RightArm', 'LeftForeArm', 'RightForeArm', 'LeftHand', 'RightHand',
    'LeftUpLeg', 'RightUpLeg', 'LeftLeg', 'RightLeg', 'LeftFoot', 'RightFoot',
)


def bake(source, output, keyframe=0):
    root = ET.parse(source).getroot()
    ns = root.tag.split('}')[0] + '}'
    for element in root.iter():
        element.tag = element.tag.removeprefix(ns)
    if root.findtext('./asset/up_axis') != 'Z_UP' or root.find('./asset/unit').get('meter') != '1':
        raise ValueError('Expected the group stand.dae asset in metres and Z-up')
    by_id = {element.get('id'): element for element in root.iter() if element.get('id')}

    def source_array(url, dtype=float):
        element = by_id[url.removeprefix('#')]
        accessor = element.find('./technique_common/accessor')
        stride = int(accessor.get('stride', 1))
        values = by_id[accessor.get('source')[1:]].text.split()
        return np.asarray(values, dtype=dtype).reshape(-1, stride)

    transforms = {}
    for channel in root.findall('.//channel'):
        sampler = by_id[channel.get('source')[1:]]
        out = sampler.find("input[@semantic='OUTPUT']").get('source')
        frames = source_array(out).reshape(-1, 4, 4)
        if keyframe >= len(frames):
            raise ValueError('Animation keyframe outside asset range')
        transforms[channel.get('target').split('/')[0]] = frames[keyframe]

    def visit(node, parent, world):
        local = transforms.get(node.get('id'))
        if local is None:
            matrix = node.findtext('matrix')
            local = np.eye(4) if matrix is None else np.fromstring(matrix, sep=' ').reshape(4, 4)
        absolute = parent @ local
        world[node.get('id')] = absolute
        for child in node.findall('node'):
            visit(child, absolute, world)

    world = {}
    for node in root.findall('.//visual_scene/node'):
        visit(node, np.eye(4), world)
    geometry = root.find('.//library_geometries/geometry/mesh')
    positions = source_array(geometry.find('vertices/input').get('source'))
    skin = root.find('.//controller/skin')
    joints = skin.find('joints')
    names = source_array(joints.find("input[@semantic='JOINT']").get('source'), str).ravel()
    inverse_binds = source_array(joints.find("input[@semantic='INV_BIND_MATRIX']").get('source')).reshape(-1, 4, 4)
    bind_shape = np.fromstring(skin.findtext('bind_shape_matrix'), sep=' ').reshape(4, 4)
    matrices = np.stack([world[name] for name in names]) @ inverse_binds @ bind_shape
    weights = skin.find('vertex_weights')
    values = source_array(weights.find("input[@semantic='WEIGHT']").get('source')).ravel()
    counts = np.fromstring(weights.findtext('vcount'), dtype=int, sep=' ')
    pairs = np.fromstring(weights.findtext('v'), dtype=int, sep=' ').reshape(-1, 2)
    vertex_index = np.repeat(np.arange(len(positions)), counts)
    homogeneous = np.pad(positions, ((0, 0), (0, 1)), constant_values=1.0)
    contributions = np.einsum('nij,nj->ni', matrices[pairs[:, 0]], homogeneous[vertex_index])
    posed = np.zeros_like(homogeneous)
    np.add.at(posed, vertex_index, contributions * values[pairs[:, 1], None])
    vertices = posed[:, :3] / posed[:, 3:4]

    joint_xyz = {name: world[name][:3, 3].copy() for name in JOINTS if name is not None}
    # The direction from the ankles to the toes defines +X for the experiment asset.
    facing = sum(world[name][:2, 3] - joint_xyz[foot][:2] for name, foot in
                 (('LeftToeBase', 'LeftFoot'), ('RightToeBase', 'RightFoot')))
    facing /= np.linalg.norm(facing)
    basis = np.array([[facing[0], facing[1], 0], [-facing[1], facing[0], 0], [0, 0, 1]])
    origin = np.r_[(joint_xyz['LeftUpLeg'][:2] + joint_xyz['RightUpLeg'][:2]) / 2, vertices[:, 2].min()]
    vertices = (vertices - origin) @ basis.T
    joints_local = [(joint_xyz[name] - origin) @ basis.T if name else np.full(3, np.nan) for name in JOINTS]
    if not 1.0 < np.ptp(vertices[:, 2]) < 2.2 or not np.isfinite(vertices).all():
        raise ValueError('Baked skeleton and mesh have unexpected dimensions')

    output.mkdir(parents=True, exist_ok=True)
    triangles = []
    for poly in geometry.findall('polylist'):
        counts = np.fromstring(poly.findtext('vcount'), sep=' ', dtype=int)
        inputs = poly.findall('input')
        stride = 1 + max(int(value.get('offset')) for value in inputs)
        offset = int(poly.find("input[@semantic='VERTEX']").get('offset'))
        indices = np.fromstring(poly.findtext('p'), sep=' ', dtype=int).reshape(-1, stride)[:, offset]
        faces = np.split(indices, np.cumsum(counts)[:-1])
        triangles.append(np.array([(f[0], f[i], f[i + 1]) for f in faces for i in range(1, len(f) - 1)]))

    original_shirt = by_id['sweater-green-effect'].findtext('.//diffuse/color').split()[:3]
    name, scale, shirt = 'stand', (1., 1., 1.), original_shirt
    scaled = vertices * scale
    np.savez(output / (name + '.npz'), vertices=scaled, joints=np.array(joints_local) * scale)
    baked = copy.deepcopy(root)
    baked.set('xmlns', ns[:-1])
    mesh = baked.find('.//library_geometries/geometry/mesh')
    position_array = mesh.find("source[@id='_6-mesh-positions']/float_array")
    position_array.text = ' '.join(f'{value:.8g}' for value in scaled.ravel())
    normal_source = mesh.find("source[@id='_6-mesh-normals']")
    normal_array = normal_source.find('float_array')
    norm = np.zeros_like(scaled)
    for group in triangles:
        points = scaled[group]
        normals = np.cross(points[:, 1] - points[:, 0], points[:, 2] - points[:, 0])
        for column in range(3):
            np.add.at(norm, group[:, column], normals)
    norm /= np.maximum(np.linalg.norm(norm, axis=1, keepdims=True), 1e-12)
    normal_array.set('count', str(norm.size))
    normal_array.text = ' '.join(f'{value:.8g}' for value in norm.ravel())
    normal_source.find('./technique_common/accessor').set('count', str(len(norm)))
    for poly in mesh.findall('polylist'):
        indices = np.fromstring(poly.findtext('p'), dtype=int, sep=' ').reshape(-1, 3)
        indices[:, 1] = indices[:, 0]
        poly.find('p').text = ' '.join(map(str, indices.ravel()))
    scene = baked.find('.//visual_scene')
    binding = scene.find('.//instance_controller/bind_material')
    for child in list(scene):
        scene.remove(child)
    node = ET.SubElement(scene, 'node', {'id': 'person_mesh', 'type': 'NODE'})
    instance = ET.SubElement(node, 'instance_geometry', {'url': '#_6-mesh'})
    instance.append(binding)
    for removable in ('library_controllers', 'library_animations', 'library_animation_clips'):
        element = baked.find(removable)
        if element is not None:
            baked.remove(element)
    material = baked.find(".//effect[@id='sweater-green-effect']//diffuse/color")
    material.text = ' '.join(map(str, (*shirt, 1)))
    ET.ElementTree(baked).write(output / (name + '.dae'), encoding='utf-8', xml_declaration=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--source", type=Path, help="Local unbaked actor_stand v1 stand.dae. Omit to fetch the pinned Fuel model.")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    if any((args.output / name).exists() for name in ("stand.dae", "stand.npz")):
        read_vertices(args.output)
    else:
        if args.source:
            original = args.source.read_bytes()
        else:
            with urllib.request.urlopen(FUEL_URL, timeout=60) as response:
                archive = response.read()
            if hashlib.sha256(archive).hexdigest() != ZIP_SHA256:
                raise ValueError("Unexpected Fuel archive hash")
            with zipfile.ZipFile(io.BytesIO(archive)) as package:
                original = package.read("meshes/stand.dae")
        original = original.replace(b"\r\n", b"\n")
        if hashlib.sha256(original).hexdigest() != SOURCE_SHA256:
            raise ValueError("Unexpected source mesh. Expected actor_stand v1, meshes/stand.dae")
        with tempfile.TemporaryDirectory(dir=args.output) as temporary:
            staging = Path(temporary)
            source = staging / "original.dae"
            source.write_bytes(original)
            bake(source, staging)
            # Retain the original training DAE's line endings across XML writers.
            mesh = staging / "stand.dae"
            mesh.write_bytes(mesh.read_bytes().replace(b"\r\n", b"\n").replace(b"\n", b"\r\n"))
            read_vertices(staging)
            for name in ("stand.dae", "stand.npz"):
                (staging / name).replace(args.output / name)
    print(f"Verified actor_stand v1, baked frame 0: {args.output}")


if __name__ == "__main__":
    main()

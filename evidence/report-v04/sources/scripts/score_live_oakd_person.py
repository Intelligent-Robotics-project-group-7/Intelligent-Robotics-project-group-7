"""Score a freshly captured dual-camera Gazebo fixture against the original actor asset."""

import argparse
import hashlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import onnxruntime as ort


TOOLS = Path(__file__).resolve().parents[1]
MAIN = TOOLS.parent / 'treerobot-main-2026-12-03'
CV = MAIN / 'src/robot-CV'
WORLD = MAIN / 'src/turtlebot4_scene/group7_test.sdf'
MODEL = TOOLS.parent / 'treerobot-CV/downloads/phase2/models/yolo26x-pose.onnx'
MODEL_SHA256 = '29d044a63d4d6dd4742e67b4467168fad3a5ad66a36dad3ab14b6d512ea88a1d'
WEIGHTS = CV / 'model_weights/oakd_mlp_119.npz'
WEIGHTS_SHA256 = 'bebb79cf278cac6fb344f47c944bb0a1d6e514e3da00768aadc6668618ce032b'
OPTICAL_TO_FLU = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
POSE_MIN_SCORE = .25
JOINT_MIN_SCORE = .0001
sys.path[:0] = [str(CV / 'scripts'), str(TOOLS / 'robotcv3-localization-experiments')]
from infer_training_frames import predict as infer_pose
from oakd_mlp import OakdMlp


def digest(path):
    with path.open('rb') as source:
        return hashlib.file_digest(source, 'sha256').hexdigest()


def actor_source(world):
    actor = ET.parse(world).find("./world/actor[@name='rescue_person']")
    skin = actor.findtext('./skin/filename')
    animation = actor.findtext('./animation/filename')
    if (skin != animation or actor.findall('./script/trajectory')
            or actor.findtext('./script/loop') != 'true' or actor.findtext('./script/delay_start') != '0.0'):
        raise ValueError('Expected the original looping Rescue actor without a movement trajectory')
    pose = np.fromstring(actor.findtext('./pose'), sep=' ')
    return world.parent / skin, float(actor.findtext('./skin/scale')), pose


def interpolate_rotation(times, frames, sample_time):
    upper = int(np.clip(np.searchsorted(times, sample_time), 1, len(times) - 1))
    lower = upper - 1
    fraction = (sample_time - times[lower]) / (times[upper] - times[lower])
    first, second = frames[[lower, upper]]
    delta = cv2.Rodrigues(first.T @ second)[0]
    return first @ cv2.Rodrigues(delta * fraction)[0]


def quaternion_rotation(quaternion):
    length = np.linalg.norm(quaternion)
    if not np.isfinite(length) or length <= 0:
        raise ValueError('Invalid Gazebo base_link quaternion')
    x, y, z, w = quaternion / length
    return np.array([[1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
                     [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
                     [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)]])


class ActorMesh:
    def __init__(self, path, scale):
        root = ET.parse(path).getroot()
        for element in root.iter():
            element.tag = element.tag.split('}')[-1]
        if root.findtext('./asset/up_axis') != 'Z_UP' or root.find('./asset/unit').get('meter') != '1':
            raise ValueError('Expected the original Z-up actor mesh in metres')
        by_id = {element.get('id'): element for element in root.iter() if element.get('id')}

        def values(address, dtype=float):
            accessor = by_id[address[1:]].find('./technique_common/accessor')
            field = by_id[accessor.get('source')[1:]]
            return np.asarray(field.text.split(), dtype=dtype).reshape(-1, int(accessor.get('stride', 1)))

        self.animation = {}
        for channel in root.findall('./library_animations//channel'):
            sampler = by_id[channel.get('source')[1:]]
            times = values(sampler.find("input[@semantic='INPUT']").get('source')).ravel()
            frames = values(sampler.find("input[@semantic='OUTPUT']").get('source')).reshape(-1, 4, 4)
            node = channel.get('target').removesuffix('/transform')
            self.animation[node] = (times, frames[:, :3, 3], frames[:, :3, :3])
        self.period_ms = int(1000 * max(times[-1] for times, _, _ in self.animation.values()))
        self.root_nodes = root.findall('.//visual_scene/node')

        skin = root.find('.//controller/skin')
        mesh = by_id[skin.get('source')[1:]].find('mesh')
        positions = values(mesh.find("vertices/input[@semantic='POSITION']").get('source'))
        self.homogeneous = np.pad(positions, ((0, 0), (0, 1)), constant_values=1.0)
        joints = skin.find('joints')
        self.names = values(joints.find("input[@semantic='JOINT']").get('source'), str).ravel()
        inverse_binds = values(joints.find("input[@semantic='INV_BIND_MATRIX']").get('source')).reshape(-1, 4, 4)
        bind_shape = np.fromstring(skin.findtext('bind_shape_matrix'), sep=' ').reshape(4, 4)
        self.bind_matrices = inverse_binds @ bind_shape
        groups = skin.find('vertex_weights')
        weights = values(groups.find("input[@semantic='WEIGHT']").get('source')).ravel()
        counts = np.fromstring(groups.findtext('vcount'), dtype=int, sep=' ')
        pairs = np.fromstring(groups.findtext('v'), dtype=int, sep=' ').reshape(-1, 2)
        self.joint_index = pairs[:, 0]
        self.weights = weights[pairs[:, 1], None]
        self.vertex_index = np.repeat(np.arange(len(positions)), counts)
        self.scale = scale

    def vertices(self, phase_seconds):
        transforms = {}

        def visit(node, parent):
            name = node.get('id')
            local = np.eye(4)
            if name in self.animation:
                times, xyz, rotations = self.animation[name]
                sample_time = np.clip(phase_seconds, times[0], times[-1])
                local[:3, :3] = interpolate_rotation(times, rotations, sample_time)
                local[:3, 3] = [np.interp(sample_time, times, axis) for axis in xyz.T]
            else:
                matrix = node.findtext('matrix')
                if matrix is not None:
                    local = np.fromstring(matrix, sep=' ').reshape(4, 4)
            absolute = parent @ local
            transforms[name] = absolute
            for child in node.findall('node'):
                visit(child, absolute)

        for node in self.root_nodes:
            visit(node, np.eye(4))
        skinned_joints = np.stack([transforms[name] for name in self.names]) @ self.bind_matrices
        contributions = np.einsum('nij,nj->ni', skinned_joints[self.joint_index], self.homogeneous[self.vertex_index])
        posed = np.zeros_like(self.homogeneous)
        np.add.at(posed, self.vertex_index, contributions * self.weights)
        vertices = posed[:, :3] / posed[:, 3:4] * self.scale
        if not np.isfinite(vertices).all() or not 1.0 < np.ptp(vertices[:, 2]) < 2.2:
            raise ValueError('Unexpected original actor mesh dimensions')
        return vertices


def actor_truth(asset, frame):
    anchor = np.asarray(frame['person_pose_world'])
    if anchor.shape == (4,):
        actor_rotation = cv2.Rodrigues(np.array([0., 0., anchor[3]]))[0]
    elif anchor.shape == (6,):
        roll, pitch, yaw = anchor[3:]
        actor_rotation = (cv2.Rodrigues(np.array([0., 0., yaw]))[0]
                          @ cv2.Rodrigues(np.array([0., pitch, 0.]))[0]
                          @ cv2.Rodrigues(np.array([roll, 0., 0.]))[0])
    else:
        raise ValueError('Expected the verified Gazebo actor pose as XYZ and yaw or RPY')
    world_base = np.asarray(frame.get('base_world_xyz', frame.get('base_pose_world_xyz')))
    base_quat = np.asarray(frame.get('base_world_quaternion_xyzw', frame.get('base_pose_world_quaternion_xyzw')))
    if world_base.shape != (3,) or base_quat.shape != (4,) or not np.isfinite(world_base).all():
        raise ValueError('Missing verified Gazebo world pose for base_link')
    base_rotation = quaternion_rotation(base_quat)
    stamp_ns = frame['timestamp_ns']
    phase_seconds = ((stamp_ns // 1_000_000) % asset.period_ms) / 1000
    world_vertices = asset.vertices(phase_seconds) @ actor_rotation.T + anchor[:3]
    base_vertices = (world_vertices - world_base) @ base_rotation
    world_bounds = np.array([world_vertices.min(axis=0), world_vertices.max(axis=0)])
    base_bounds = np.array([base_vertices.min(axis=0), base_vertices.max(axis=0)])
    return phase_seconds, world_bounds.mean(axis=0), base_bounds.mean(axis=0), base_vertices


def box_overlap(first, second):
    intersection = np.maximum(np.minimum(first[2:], second[2:]) - np.maximum(first[:2], second[:2]), 0).prod()
    union = (first[2:] - first[:2]).prod() + (second[2:] - second[:2]).prod() - intersection
    return float(intersection / union)


def camera_packet(directory, row, model, session, width, truth, vertices):
    prefix = 'stock_' if width == 320 else ''
    filename = directory / row[prefix + 'image_path']
    image = cv2.imread(str(filename))
    if image is None or image.shape != (width * 3 // 4, width, 3):
        raise ValueError(f'Wrong native camera RGB dimensions: {filename}')
    with np.load(directory / row[prefix + 'depth_packet'], allow_pickle=False) as packet:
        assert packet['timestamp_ns'].item() == row['timestamp_ns'], 'RGB-D observations must share the truth timestamp'
        depth, k = packet['depth_m'], packet['k'].ravel()[[0, 4, 2, 5]]
        rotation = packet['camera_rotation'] @ OPTICAL_TO_FLU
        offset = packet['camera_offset_m']
    assert depth.shape == image.shape[:2], 'The aligned depth must use the same camera pixel grid'
    size = [width, width * 3 // 4]
    result = dict(size_px=size, image_path=str(filename))
    inference_image = cv2.resize(image, (640, 480), interpolation=cv2.INTER_LINEAR) if width == 320 else image
    detections = infer_pose(session, inference_image, POSE_MIN_SCORE)
    result['detections'] = len(detections)
    optical_vertices = (vertices - offset) @ rotation
    positive_z = optical_vertices[:, 2] > 0
    if not positive_z.any():
        raise ValueError('The independently placed actor is behind the test camera')

    def project(points):
        fx, fy, cx, cy = k
        return points[:, :2] / points[:, 2:3] * (fx, fy) + (cx, cy)

    projected = project(optical_vertices[positive_z])
    projected_min, projected_max = projected.min(axis=0), projected.max(axis=0)
    mesh_box = np.r_[projected_min, projected_max]
    result['asset_projected_bbox_px'] = mesh_box.tolist()
    if len(detections) != 1:
        result['status'] = 'no_unique_pose'
        return result

    box, score, keypoints = detections[0]
    ratio = width / 640
    box *= ratio
    keypoints[:, :2] *= ratio
    overlap = box_overlap(mesh_box, box)
    result.update(box_score=float(score), pose_bbox_px=box.tolist(), keypoints_uvc=keypoints.tolist(),
                  projected_mesh_to_pose_box_iou=overlap)
    if overlap < .25:
        result['status'] = 'pose_not_matched_to_actor'
        return result
    keypoints = [(i, u, v, score) for i, (u, v, score) in enumerate(keypoints, start=1) if score >= JOINT_MIN_SCORE]
    try:
        xy, count = model.predict(keypoints, depth, k, rotation, offset)
    except ValueError:
        result['status'] = 'unusable_pose'
        return result

    # Floor projection for comparing horizontal truth and model output in the image.
    floor_base = np.array([[*truth[:2], 0], [*xy, 0]])
    floor_optical = (floor_base - offset) @ rotation
    projected_floors = project(floor_optical).tolist() if np.all(floor_optical[:, 2] > 0) else None
    result.update(status='valid' if count else 'no_joint_depth', xy_m=xy.tolist(),
                  xy_error_cm=float(np.linalg.norm(xy - truth[:2]) * 100), valid_joint_depths=count,
                  tracker_depth_support=count >= 8, floor_pixels_truth_prediction=projected_floors)
    return result


def visual_sample(output, frame):
    panels = []
    for estimate in frame['streams']:
        image = cv2.imread(estimate['image_path'])
        scale = 640 / image.shape[1]
        canvas = np.full((556, 640, 3), (13, 19, 27), dtype=np.uint8)
        canvas[42:522] = cv2.resize(image, (640, 480), interpolation=cv2.INTER_LINEAR)
        width, height = estimate['size_px']
        cv2.putText(canvas, f'Native {width} x {height}', (18, 29), cv2.FONT_HERSHEY_SIMPLEX, .65,
                    (240, 239, 232), 1, cv2.LINE_AA)
        if 'pose_bbox_px' in estimate:
            x0, y0, x1, y1 = np.rint(np.asarray(estimate['pose_bbox_px']) * scale).astype(int)
            cv2.rectangle(canvas[42:522], (x0, y0), (x1, y1), (222, 197, 115), 1, cv2.LINE_AA)
        if estimate.get('floor_pixels_truth_prediction') is not None:
            for uv, color, marker in zip(estimate['floor_pixels_truth_prediction'], ((235, 232, 68), (95, 148, 255)),
                                         (cv2.MARKER_CROSS, cv2.MARKER_DIAMOND), strict=True):
                pixel = tuple(np.rint(np.asarray(uv) * scale).astype(int))
                cv2.drawMarker(canvas[42:522], pixel, color, marker, 16, 2, cv2.LINE_AA)
        if estimate['status'] == 'valid':
            footer = (f"XY error {estimate['xy_error_cm']:.2f} cm  |  "
                      f"Depth joints {estimate['valid_joint_depths']}/17  |  Cross truth / diamond MLP")
        else:
            footer = estimate['status'].replace('_', ' ')
        cv2.putText(canvas, footer, (16, 546), cv2.FONT_HERSHEY_SIMPLEX, .49, (240, 239, 232), 1, cv2.LINE_AA)
        panels.append(canvas)
    if not cv2.imwrite(str(output), np.hstack(panels)):
        raise OSError(f'Could not write {output}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('manifest', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if digest(MODEL) != MODEL_SHA256 or digest(WEIGHTS) != WEIGHTS_SHA256:
        raise ValueError('The validated Pose or MLP checkpoint changed')
    actor, scale, original_pose = actor_source(WORLD)
    asset = ActorMesh(actor, scale)
    model = OakdMlp(WEIGHTS)
    opts = ort.SessionOptions()
    opts.intra_op_num_threads = 2
    opts.inter_op_num_threads = 1
    session = ort.InferenceSession(str(MODEL), sess_options=opts, providers=['CPUExecutionProvider'])

    frames = []
    directory = args.manifest.resolve().parent
    with args.manifest.open(encoding='utf-8-sig') as manifest:
        for row in map(json.loads, manifest):
            if row['gazebo_pose_timestamp_ns'] != row['timestamp_ns']:
                raise ValueError('The Gazebo base_link pose must share the image timestamp')
            expected_pose = original_pose[[0, 1, 2, 5]] if len(row['person_pose_world']) == 4 else original_pose
            np.testing.assert_allclose(row['person_pose_world'], expected_pose, atol=1e-8, rtol=0)
            phase, world_center, base_center, vertices = actor_truth(asset, row)
            streams = [camera_packet(directory, row, model, session, width, base_center, vertices) for width in (320, 640)]
            frames.append(dict(timestamp_ns=row['timestamp_ns'], phase_seconds=phase,
                               world_mesh_center_m=world_center.tolist(), base_link_mesh_center_m=base_center.tolist(),
                               streams=streams))
    if not frames:
        raise ValueError('No freshly captured camera frames')

    paired = [frame for frame in frames if all(stream['status'] == 'valid' for stream in frame['streams'])]
    native_common = [[frame['streams'][i] for frame in paired] for i in (0, 1)]
    summary = {'captured_pairs': len(frames), 'paired_valid': len(paired), 'native_sizes': [[320, 240], [640, 480]],
               'truth_reference': 'Original DAE skinned vertices on the default Gazebo animation phase, transformed from actor world pose into base_link before computing mesh AABB midpoint',
               'truth_basis': 'Reconstructed from original asset and simulator timestamps, no camera data used for truth',
               'world_actor_pose_source': 'Fixed original SDF actor pose; default animation has no waypoint translation',
               'world_base_pose_source': 'Gazebo exact-stamp simulator pose',
               'actor_asset_sha256': digest(actor), 'pose_onnx_sha256': MODEL_SHA256, 'mlp_sha256': WEIGHTS_SHA256,
               'counts': [sum(frame['streams'][i]['status'] == 'valid' for frame in frames) for i in (0, 1)],
               'paired_mean_xy_error_cm': [float(np.mean([s['xy_error_cm'] for s in group])) for group in native_common] if paired else None,
               'paired_min_projected_mesh_to_pose_box_iou': [min(s['projected_mesh_to_pose_box_iou'] for s in group)
                                                           for group in native_common] if paired else None,
               'frames': frames}
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / 'live_scores.json').write_text(json.dumps(summary, indent=2, allow_nan=False), encoding='utf-8')
    if paired:
        visual_sample(args.output / 'live_score_sample.png', paired[len(paired) // 2])
    print(json.dumps({key: value for key, value in summary.items() if key != 'frames'}, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()

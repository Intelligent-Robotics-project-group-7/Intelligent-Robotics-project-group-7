"""Rebuild CV4 119D features from synchronized native 640×480 RGB-D captures."""

import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
from tempfile import NamedTemporaryFile

import cv2
import numpy as np
import onnxruntime as ort

from localization_v4.predict_rgbd import CHANNELS, COCO, pose_features


MODEL_SHA256 = '29d044a63d4d6dd4742e67b4467168fad3a5ad66a36dad3ab14b6d512ea88a1d'
WIDTH, HEIGHT = 640, 480
CONFIDENCE = .25
DEPTH_LIMITS_M = (.05, 15.)
ROW_FIELDS = (
    'episode_id', 'split', 'split_group', 'split_neighborhood', 'mode', 'timestamp_ns',
    'camera_forward_m', 'bearing_deg', 'body_yaw_deg', 'ground_truth_xy', 'image_path', 'depth_packet',
)
OPTIONAL_FIELDS = (
    'source_episode_id', 'source_capture', 'reuse_coarse_episode_id', 'requested_center_xy', 'sample_stratum', 'variant',
    'wall_gap_m', 'wall_front_world_x_m', 'wall_width_m', 'wall_height_m', 'measured_wall_world_xyz',
)


def sha256(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def model_session(model, dml_device):
    if sha256(model) != MODEL_SHA256:
        raise ValueError(f'Expected the project YOLO26x-Pose ONNX (SHA-256 {MODEL_SHA256}).')

    options = ort.SessionOptions()
    options.intra_op_num_threads = 4
    options.inter_op_num_threads = 1
    providers = ['CPUExecutionProvider']
    if dml_device is not None:
        if 'DmlExecutionProvider' not in ort.get_available_providers():
            raise RuntimeError('DirectML is unavailable. Install onnxruntime-directml or omit --dml-device.')
        options.enable_mem_pattern = False
        options.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
        providers.insert(0, ('DmlExecutionProvider', {'device_id': dml_device}))
    session = ort.InferenceSession(str(model), options, providers=providers)
    if dml_device is not None and session.get_providers()[0] != 'DmlExecutionProvider':
        raise RuntimeError('ONNX Runtime could not enable the requested DirectML provider.')
    return session


def detect_poses(session, image):
    # Historical image transform: 80px top/bottom, then RGB float32.
    # 历史图像预处理：上下各补 80 像素，转换为 RGB float32。
    padded = cv2.copyMakeBorder(image, 80, 80, 0, 0, cv2.BORDER_CONSTANT, value=(114, 114, 114))
    tensor = np.ascontiguousarray(padded[:, :, ::-1].transpose(2, 0, 1)[None], dtype=np.float32) / 255.
    output = session.run(None, {session.get_inputs()[0].name: tensor})[0]
    if output.shape != (1, 56, 8400):
        raise ValueError('Expected a single-class COCO-17 pose export with 8,400 anchors.')
    anchors = output[0].T
    rows = anchors[anchors[:, 4] >= CONFIDENCE]
    if not len(rows):
        return []

    corners = np.column_stack((rows[:, 0] - rows[:, 2] / 2, rows[:, 1] - rows[:, 3] / 2 - 80,
                               rows[:, 0] + rows[:, 2] / 2, rows[:, 1] + rows[:, 3] / 2 - 80))
    corners = np.clip(corners, [0, 0, 0, 0], [WIDTH, HEIGHT, WIDTH, HEIGHT])
    rectangles = corners.copy()
    rectangles[:, 2:] -= rectangles[:, :2]
    retained = cv2.dnn.NMSBoxes(rectangles.tolist(), rows[:, 4].tolist(), CONFIDENCE, .45)
    detections = []
    for index in np.asarray(retained, dtype=int).ravel()[:100]:
        pose = rows[index, 5:].reshape(17, 3).copy()
        pose[:, 1] -= 80
        pose[:, :2] = np.clip(pose[:, :2], [0, 0], [WIDTH, HEIGHT])
        detections.append((corners[index], float(rows[index, 4]), pose))
    return detections


def read_calibration(config):
    info = json.loads(config.read_text(encoding='utf-8-sig'))
    exact = info.get('exact_rgbd_stamp', info.get('exact_dual_stamp', False))
    if (info['width'], info['height'], info['depth_encoding']) != (WIDTH, HEIGHT, '32FC1') or not exact:
        raise ValueError('Expected exact-stamp native 640×480 RGB and 32FC1 depth in metres.')
    k = np.asarray(info['k'], dtype=float).reshape(3, 3)
    rotation = np.asarray(info['camera_rotation'], dtype=float)
    offset = np.asarray(info['camera_offset_m'], dtype=float)
    if not np.isfinite(k).all() or min(k[0, 0], k[1, 1]) <= 0:
        raise ValueError('Expected finite camera intrinsics and positive focal lengths.')
    if (rotation.shape != (3, 3) or offset.shape != (3,) or not np.isfinite(offset).all()
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6, rtol=0)
            or not np.isclose(np.linalg.det(rotation), 1., atol=1e-6, rtol=0)):
        raise ValueError('Invalid forward-left-up camera-to-base transform.')
    return k, rotation, offset


def read_manifest(manifest):
    with manifest.open(encoding='utf-8-sig') as source:
        rows = [json.loads(line) for line in source if line.strip()]
    if not rows:
        raise ValueError(f'No captured frames in {manifest}.')

    ids, groups, neighborhoods = set(), {}, {}
    for row in rows:
        episode, split = row['episode_id'], row['split']
        if (episode in ids or split not in {'train', 'validation', 'test'}
                or groups.setdefault(row['split_group'], split) != split
                or neighborhoods.setdefault(row['split_neighborhood'], split) != split):
            raise ValueError(f'Duplicate episode or spatial split conflict: {episode}.')
        truth = np.asarray(row['ground_truth_xy'], dtype=float)
        stamp = row['timestamp_ns']
        if (truth.shape != (2,) or not np.isfinite(truth).all()
                or type(stamp) is not int or stamp < 0):
            raise ValueError(f'Invalid XY supervision or image timestamp: {episode}.')
        ids.add(episode)
    return rows


def raw_path(capture, relative_path):
    source = (capture / relative_path).resolve()
    if Path(relative_path).is_absolute() or not source.is_relative_to(capture):
        raise ValueError(f'Expected a file path inside the capture directory: {relative_path}.')
    return source


def read_packet(capture, row, calibration):
    k, rotation, offset = calibration
    image_path = raw_path(capture, row['image_path'])
    depth_path = raw_path(capture, row['depth_packet'])
    image = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
    with np.load(depth_path, allow_pickle=False) as packet:
        depth = packet['depth_m']
        if packet['timestamp_ns'].item() != row['timestamp_ns']:
            raise ValueError(f'Native depth packet stamp differs from the manifest: {depth_path}.')
        for key, expected in (('k', k.ravel()), ('camera_rotation', rotation), ('camera_offset_m', offset)):
            np.testing.assert_allclose(packet[key], expected, atol=1e-7, rtol=0, err_msg=str(depth_path))
    if image is None or image.shape != (HEIGHT, WIDTH, 3) or depth.shape != (HEIGHT, WIDTH) or depth.dtype != np.float32:
        raise ValueError(f'Expected native 640×480 camera RGB and float32 depth: {image_path}.')
    return image, depth


def extract(detections, depth, calibration):
    # Ambiguous and missing poses stay in the archive as observations without input.
    # 漏检和多框歧义仍保留在归档中，并标记为无可用输入。
    if len(detections) == 1:
        pose = detections[0][2]
        uv, confidence = pose[:, :2], pose[:, 2]
        observed = (np.isfinite(pose).all(axis=1) & (confidence > 0) & (confidence <= 1)
                    & (uv >= 0).all(axis=1) & (uv < (WIDTH, HEIGHT)).all(axis=1))
        if observed.any():
            nodes, visible = pose_features(pose, depth, *calibration, DEPTH_LIMITS_M)
            return nodes, visible, 'matched'
        status = 'no_usable_pose_pixels'
    else:
        status = 'no_person_box' if not detections else 'ambiguous_person_boxes'
    return np.zeros((len(COCO), len(CHANNELS)), np.float32), np.zeros(len(COCO), bool), status


def build(capture, manifest, model, output, dml_device=None):
    if output.suffix.lower() != '.npz':
        raise ValueError('The feature output must use an .npz filename.')
    config = capture / 'capture_config.json'
    manifest_hash, config_hash = sha256(manifest), sha256(config)
    rows = read_manifest(manifest)
    calibration = read_calibration(config)
    k, rotation, offset = calibration
    session = model_session(model, dml_device)
    cv2.setNumThreads(1)
    features = np.empty((len(rows), len(COCO) * len(CHANNELS)), dtype=np.float32)
    visible = np.empty((len(rows), len(COCO)), dtype=bool)
    statuses = []
    people_counts = []
    for index, row in enumerate(rows):
        image, depth = read_packet(capture, row, calibration)
        detections = detect_poses(session, image)
        nodes, visible[index], status = extract(detections, depth, calibration)
        features[index] = nodes.ravel()
        statuses.append(status)
        people_counts.append(len(detections))
        if (index + 1) % 100 == 0:
            print(f'{index + 1:,}/{len(rows):,} frames processed', flush=True)

    if (sha256(manifest), sha256(config)) != (manifest_hash, config_hash):
        raise ValueError('The capture manifest or calibration changed during feature extraction.')
    metadata = {key: np.asarray([row[key] for row in rows]) for key in ROW_FIELDS}
    for key in OPTIONAL_FIELDS:
        if not any(key in row for row in rows):
            continue
        values = [row.get(key) for row in rows]
        if key in ('source_episode_id', 'source_capture', 'reuse_coarse_episode_id', 'sample_stratum', 'variant'):
            metadata[key] = np.asarray(['' if value is None else value for value in values], dtype=str)
        elif key in ('requested_center_xy', 'measured_wall_world_xyz'):
            width = 2 if key == 'requested_center_xy' else 3
            metadata[key] = np.asarray([[np.nan] * width if value is None else value for value in values], dtype=float)
        else:
            metadata[key] = np.asarray(values, dtype=float)
    if any(values.dtype.hasobject for values in metadata.values()):
        raise ValueError('Capture metadata must be consistent, numeric or text, and readable without pickle.')
    usable = visible.any(axis=1)
    count = features[:, 6::7].sum(axis=1).astype(np.int64)
    output.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(dir=output.parent, prefix=f'{output.stem}.', suffix='.npz', delete=False) as staging:
        pending = Path(staging.name)
    try:
        np.savez_compressed(
            pending, **metadata, features=features, uv_valid=visible, status=np.asarray(statuses),
            usable=usable, matched=usable, people_count=np.asarray(people_counts), valid_depth_count=count,
            has_valid_depth=count > 0,
            coco_order=np.asarray(COCO), channels=np.asarray(CHANNELS), pose_model_sha256=np.asarray(MODEL_SHA256),
            native_camera_width=np.asarray(WIDTH), native_camera_height=np.asarray(HEIGHT),
            depth_limits_m=np.asarray(DEPTH_LIMITS_M), depth_source=np.asarray('gazebo_native_oakd_32fc1_m'),
            position_reference=np.asarray('full_mesh_base_link_xy_bounds_center'),
            camera_intrinsics=k.ravel(), camera_rotation=rotation, camera_offset_m=offset,
            capture_manifest_sha256=np.asarray(manifest_hash),
            capture_calibration_sha256=np.asarray(config_hash),
        )
        pending.replace(output)
    finally:
        pending.unlink(missing_ok=True)
    print(json.dumps(dict(frames=len(rows), usable=int(usable.sum()), status_counts=Counter(statuses),
                          providers=session.get_providers(), output=str(output))))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture', type=Path, required=True, help='Directory containing raw files and calibration.')
    parser.add_argument('--manifest', type=Path, help='Sealed JSONL index (defaults to CAPTURE/frames.jsonl).')
    parser.add_argument('--model', type=Path, required=True, help='Pinned project yolo26x-pose.onnx file.')
    parser.add_argument('--output', type=Path, required=True, help='Destination for the unnormalized feature archive.')
    parser.add_argument('--dml-device', type=int, help='Optional Windows DirectML adapter index. Defaults to CPU.')
    args = parser.parse_args()
    capture = args.capture.resolve()
    build(capture, args.manifest or capture / 'frames.jsonl', args.model, args.output, args.dml_device)


if __name__ == '__main__':
    main()

"""Build fixed-schema features from camera calibration, stereo depth and YOLO only."""

import numpy as np

from keypoint_distance import CameraMount, measure_keypoints, measure_leg_center, pixel_to_camera_point

JOINT_COUNT = 17
FEATURE_SIZE = 167


def feature_vector(depth, k, pose, box, camera_offset, threshold):
    height, width = depth.shape
    present = (np.isfinite(pose).all(1) & (pose[:, 2] >= threshold) & (pose[:, 2] <= 1)
               & (pose[:, 0] >= 0) & (pose[:, 0] < width) & (pose[:, 1] >= 0) & (pose[:, 1] < height))
    confidence = np.where(np.isfinite(pose[:, 2]), np.clip(pose[:, 2], 0, 1), 0)
    uv = np.where(present[:, None], pose[:, :2] / [width, height], 0)
    xyz = np.zeros((JOINT_COUNT, 3))
    quality = np.zeros(JOINT_COUNT)
    depth_valid = np.zeros(JOINT_COUNT, dtype=bool)
    nodes = [(i + 1, *pose[i]) for i in np.flatnonzero(present)]
    camera = CameraMount(camera_offset)
    x0, y0, x1, y1 = box
    u, v = (x0 + x1) / 2, (y0 + y1) / 2
    raw = measure_leg_center(depth, nodes, k, u, v, threshold=threshold, camera=camera)
    raw_xy = [raw['position_m'][a] for a in ('x', 'y')] if raw['valid'] else [0., 0.]
    mean = measure_keypoints(depth, nodes, k, threshold=threshold)
    mean_xy = (camera.to_base(tuple(mean['position_m'][a] for a in ('x', 'y', 'z')))[:2]
               if mean['valid'] else None)
    for index in np.flatnonzero(present):
        px, py = pose[index, :2]
        i, j = min(width - 1, int(px + .5)), min(height - 1, int(py + .5))
        patch = depth[max(0, j - 2):j + 3, max(0, i - 2):i + 3]
        useful = np.isfinite(patch) & (patch > 0)
        if useful.sum() < 3:
            continue
        values = patch[useful]
        median = np.median(values)
        mad = np.median(abs(values - median))
        depth_valid[index] = True
        quality[index] = useful.mean() / (1 + mad / .05)
        xyz[index] = camera.to_base(pixel_to_camera_point(i, j, median, k))
    bounds = np.clip([int(x0), int(y0), int(np.ceil(x1)), int(np.ceil(y1))], [0, 0, 0, 0],
                     [width, height, width, height])
    i, j, end_i, end_j = bounds
    roi = depth[j:end_j, i:end_i]
    samples = roi[np.isfinite(roi) & (roi > 0)]
    region = np.percentile(samples, [25, 50, 75]) if samples.size else [0., 0., 0.]
    differences = [xyz[left, 0] - xyz[right, 0] if depth_valid[left] and depth_valid[right] else 0.
                   for left, right in ((5, 6), (11, 12))]
    vector = np.concatenate([
        xyz.ravel(), uv.ravel(), confidence, present, depth_valid, quality,
        raw_xy, [raw['valid'], u / width, v / height, (x1 - x0) / width, (y1 - y0) / height,
                 present.mean(), depth_valid.mean()], region, differences,
    ]).astype(np.float32)
    if vector.shape != (FEATURE_SIZE,) or not np.isfinite(vector).all():
        raise ValueError('Invalid feature vector')
    return vector, raw_xy, bool(raw['valid']), mean_xy, present, depth_valid

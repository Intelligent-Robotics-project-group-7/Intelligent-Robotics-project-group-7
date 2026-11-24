"""Adapt robotcv3 foreground keypoint ranging to the camera optical frame."""
import math

from depth_estimation import DEPTH_LIMITS_M


POSE_TOPIC = '/perception/people/poses2d'
HIP_IDS = (12, 13)
LEG_IDS = (14, 15, 16, 17)
DEPTH_TOLERANCE_M = 0.5


def estimate_pose_planar(depth, box, keypoints, intrinsics):
    """Return the foreground range point and box direction for stamped TF."""
    height, width = depth.shape
    fx, fy, cx, cy = intrinsics
    x1, y1, x2, y2 = box
    center_u, center_v = (x1 + x2) / 2, (y1 + y2) / 2
    if not (0 <= center_u < width and 0 <= center_v < height):
        return None

    samples = {}
    low, high = DEPTH_LIMITS_M
    for node_id, u, v, score in keypoints:
        if not (.7 <= score <= 1 and 0 <= u < width and 0 <= v < height):
            continue
        px, py = min(width - 1, int(u + .5)), min(height - 1, int(v + .5))
        z = float(depth[py, px])
        if low <= z <= high:
            samples[node_id] = ((px - cx) * z / fx, (py - cy) * z / fy, z, score)

    selected = []
    if all(node in samples for node in HIP_IDS):
        left, right = (samples[node][2] for node in HIP_IDS)
        if abs(left - right) <= DEPTH_TOLERANCE_M:
            center = (left + right) / 2
            foreground = {node: sample for node, sample in samples.items()
                          if abs(sample[2] - center) <= DEPTH_TOLERANCE_M}
            if all(node in foreground for node in LEG_IDS):
                selected = [foreground[node] for node in LEG_IDS]
                source = 'knee_ankle_foreground'
            elif len(foreground) >= 3:
                selected = list(foreground.values())
                source = 'hip_anchored_body_range'

    if not selected:
        head = max((samples[node] for node in range(1, 6) if node in samples),
                   key=lambda sample: sample[3], default=None)
        if head is None or sum(abs(samples[node][2] - head[2]) <= DEPTH_TOLERANCE_M
                               for node in range(6, 14) if node in samples) < 2:
            return None
        selected = [head]
        source = 'head_depth_with_torso_support'

    xyz = [sum(sample[axis] for sample in selected) / len(selected) for axis in range(3)]
    z = xyz[2]
    return {'range_xyz_m': xyz, 'bearing_xyz_m': [(center_u - cx) * z / fx, (center_v - cy) * z / fy, z],
            'source': source}


def pose_position_xy(candidate, to_base):
    """Combine foreground horizontal distance with the box bearing in base_link."""
    x_range, y_range, _ = to_base(candidate['range_xyz_m'])
    x_bearing, y_bearing, _ = to_base(candidate['bearing_xyz_m'])
    distance, bearing_norm = math.hypot(x_range, y_range), math.hypot(x_bearing, y_bearing)
    if not (math.isfinite(distance) and distance > 1e-9 and math.isfinite(bearing_norm) and bearing_norm > 1e-9):
        return None
    return [distance * (x_bearing / bearing_norm), distance * (y_bearing / bearing_norm)]

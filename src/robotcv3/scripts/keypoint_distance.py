"""Range one person's high-confidence pose nodes using an aligned depth image."""
import math

import numpy as np

# Kept as a compatibility parameter so stale callers fail explicitly instead of
# silently running the retired anatomical preference.
SELECTION_POLICIES = ('all_valid',)
HEAD_KEYPOINT_IDS = frozenset(range(1, 6))  # COCO 头部点编号从 1 开始
HIP_KEYPOINT_IDS = (12, 13)
LEG_KEYPOINT_IDS = (14, 15, 16, 17)
UPPER_BODY_KEYPOINT_IDS = frozenset(range(6, 14))
# TurtleBot 4 仿真相机的默认安装位置，单位为米。
TURTLEBOT4_CAMERA_OFFSET_M = (-0.0596, 0.0, 0.24353)


class CameraMount:
    """相机相对底盘的安装位置和角度。"""

    def __init__(self, offset_m=TURTLEBOT4_CAMERA_OFFSET_M, rpy_deg=(0.0, 0.0, 0.0)):
        if not all(math.isfinite(value) for value in (*offset_m, *rpy_deg)):
            raise ValueError('camera mount offsets and angles must be finite')

        roll, pitch, yaw = map(math.radians, rpy_deg)
        sr, cr = math.sin(roll), math.cos(roll)
        sp, cp = math.sin(pitch), math.cos(pitch)
        sy, cy = math.sin(yaw), math.cos(yaw)
        rotate_x = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
        rotate_y = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
        rotate_z = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
        self.rotation = rotate_z @ rotate_y @ rotate_x
        self.offset_m = np.array(offset_m)

    def to_base(self, camera_point):
        return (self.rotation @ camera_point + self.offset_m).tolist()


DEFAULT_CAMERA_MOUNT = CameraMount()


def pixel_to_camera_point(u, v, depth, k):
    """用像素和光轴深度换算相机坐标，X 向前、Y 向左、Z 向上。"""
    fx, fy, cx, cy = k[0], k[4], k[2], k[5]
    return depth, (cx - u) * depth / fx, (cy - v) * depth / fy


def sample_keypoint_depths(depth_m, keypoints, k, threshold):
    if depth_m.ndim != 2:
        raise ValueError('invalid_depth_shape')
    fx, fy, cx, cy = k[0], k[4], k[2], k[5]
    if not all(math.isfinite(v) for v in (fx, fy, cx, cy)) or fx <= 0 or fy <= 0:
        raise ValueError('invalid_camera_intrinsics')
    height, width = depth_m.shape
    samples = []
    for node_id, u, v, confidence in keypoints:
        if not all(math.isfinite(value) for value in (u, v, confidence)):
            continue
        if not threshold <= confidence <= 1 or not (0 <= u < width and 0 <= v < height):
            continue
        pixel_u, pixel_v = min(width-1, int(u+.5)), min(height-1, int(v+.5))
        depth = float(depth_m[pixel_v, pixel_u])
        if not math.isfinite(depth) or depth <= 0:
            continue
        x, y, z = pixel_to_camera_point(pixel_u, pixel_v, depth, k)
        samples.append({'id': int(node_id), 'score': float(confidence),
                        'sample_pixel': {'u': pixel_u, 'v': pixel_v}, 'depth_m': depth,
                        'position_m': {'x': x, 'y': y, 'z': z},
                        'distance_m': math.sqrt(x*x+y*y+z*z),
                        'ground_distance_m': math.hypot(x, y)})
    return samples


def measure_head(depth_m, keypoints, k, threshold=.7, *, camera=DEFAULT_CAMERA_MOUNT):
    if not math.isfinite(threshold) or not 0 <= threshold <= 1:
        raise ValueError('invalid_keypoint_parameters')
    head_nodes = (point for point in keypoints if point[0] in HEAD_KEYPOINT_IDS)
    samples = sample_keypoint_depths(depth_m, head_nodes, k, threshold)
    if not samples:
        return {'valid': False, 'reason': 'no_valid_head_keypoint_depth'}

    head = max(samples, key=lambda sample: (sample['score'], -sample['id']))
    camera_point = head['position_m']
    x, y, z = camera.to_base((camera_point['x'], camera_point['y'], camera_point['z']))
    yaw = math.atan2(y, x)
    return {'valid': True, 'keypoint_id': head['id'], 'keypoint_score': head['score'],
            'sample_pixel': head['sample_pixel'], 'depth_m': head['depth_m'],
            'position_m': {'x': x, 'y': y, 'z': z},
            'distance_m': math.hypot(x, y, z), 'ground_distance_m': math.hypot(x, y),
            'turn_yaw_rad': yaw, 'turn_yaw_deg': math.degrees(yaw)}


def measure_leg_center(depth_m, keypoints, k, u, v, threshold=.7, min_points=3, tolerance_m=.5,
                       *, camera=DEFAULT_CAMERA_MOUNT):
    """用人体前景深度和检测框方向估算底盘坐标系下的平面中心。"""
    samples = {point['id']: point for point in sample_keypoint_depths(depth_m, keypoints, k, threshold)}
    height, width = depth_m.shape
    if not (0 <= u < width and 0 <= v < height):
        raise ValueError('box_center_outside_image')

    selected = []
    source = ''
    if all(node in samples for node in HIP_KEYPOINT_IDS):
        left, right = (samples[node]['depth_m'] for node in HIP_KEYPOINT_IDS)
        if abs(left - right) <= tolerance_m:
            anchor = (left + right) / 2
            foreground = {node: point for node, point in samples.items()
                          if abs(point['depth_m'] - anchor) <= tolerance_m}
            if all(node in foreground for node in LEG_KEYPOINT_IDS):
                selected = [foreground[node] for node in LEG_KEYPOINT_IDS]
                source = 'knee_ankle_foreground'
            elif len(foreground) >= min_points:
                selected = list(foreground.values())
                source = 'hip_anchored_body_range'

    if not selected:
        face = [point for node, point in samples.items() if node in HEAD_KEYPOINT_IDS]
        if face:
            head = max(face, key=lambda point: (point['score'], -point['id']))
            support = sum(abs(point['depth_m'] - head['depth_m']) <= tolerance_m
                          for node, point in samples.items() if node in UPPER_BODY_KEYPOINT_IDS)
            if support >= 2:
                selected = [head]
                source = 'head_depth_with_torso_support'

    if not selected:
        return {'valid': False, 'reason': 'insufficient_foreground_keypoint_depths'}

    depth = sum(point['depth_m'] for point in selected) / len(selected)
    camera_y = sum(point['position_m']['y'] for point in selected) / len(selected)
    camera_z = sum(point['position_m']['z'] for point in selected) / len(selected)
    center_x, center_y, _ = camera.to_base((depth, camera_y, camera_z))
    ground_distance = math.hypot(center_x, center_y)
    # 框中心只决定方向，不读取该像素的深度。
    box_x, box_y, _ = camera.to_base(pixel_to_camera_point(u, v, depth, k))
    box_range = math.hypot(box_x, box_y)
    if box_range == 0 or ground_distance == 0:
        return {'valid': False, 'reason': 'undefined_box_bearing'}

    yaw = math.atan2(box_y, box_x)
    x = ground_distance * (box_x / box_range)
    y = ground_distance * (box_y / box_range)
    return {'valid': True, 'range_source': source, 'keypoint_ids': [point['id'] for point in selected],
            'depth_m': depth, 'position_m': {'x': x, 'y': y, 'z': 0.0},
            'distance_m': ground_distance, 'ground_distance_m': ground_distance,
            'turn_yaw_rad': yaw, 'turn_yaw_deg': math.degrees(yaw)}


def measure_keypoints(depth_m, keypoints, k, threshold=.7, min_points=3,
                      outlier_tolerance_m=.5, outlier_mad_scale=3., selection_policy='all_valid'):
    """keypoints contains (id, u, v, confidence); average valid nodes equally.

    depth_m is optical Z in metres. distance_m is the mean of the nodes'
    Euclidean ranges, while position_m is their 3D centroid. They differ.
    All surviving nodes are averaged without anatomical preference.
    """
    if not math.isfinite(threshold) or not 0 <= threshold <= 1 or min_points < 1:
        raise ValueError('invalid_keypoint_parameters')
    if not all(math.isfinite(v) and v > 0 for v in (outlier_tolerance_m, outlier_mad_scale)):
        raise ValueError('invalid_depth_outlier_parameters')
    if selection_policy not in SELECTION_POLICIES:
        raise ValueError('invalid_selection_policy')
    samples = sample_keypoint_depths(depth_m, keypoints, k, threshold)
    candidates = samples
    rejected = []
    median = gate = None
    if candidates:
        depths = np.array([p['depth_m'] for p in candidates])
        median = float(np.median(depths))
        mad = float(np.median(np.abs(depths-median)))
        gate = max(outlier_tolerance_m, outlier_mad_scale * 1.4826 * mad)
        # Use optical Z so limb position within the image does not itself cause rejection.
        samples = [p for p in candidates if abs(p['depth_m']-median) <= gate]
        rejected = [dict(p, reason='depth_outlier') for p in candidates if abs(p['depth_m']-median) > gate]
    eligible = samples
    result = {'method': 'keypoint_mean', 'keypoint_threshold': threshold,
              'selection_policy': 'all_valid', 'selected_region': 'all_valid', 'selection_trace': [],
              'eligible_count': len(eligible), 'eligible_samples': eligible,
              'unused_count': 0, 'unused_samples': [],
              'candidate_count': len(candidates), 'rejected_count': len(rejected),
              'rejected_samples': rejected, 'median_depth_m': median, 'outlier_gate_m': gate,
              'outlier_tolerance_m': outlier_tolerance_m, 'outlier_mad_scale': outlier_mad_scale,
              'minimum_keypoints': min_points, 'sample_count': len(samples), 'samples': samples,
              'valid': len(samples) >= min_points}
    if not result['valid']:
        result['reason'] = 'insufficient_valid_keypoint_depths'
        return result
    position = {axis: float(np.mean([p['position_m'][axis] for p in samples])) for axis in ('x', 'y', 'z')}
    yaw = math.atan2(position['y'], position['x'])
    result.update({'position_m': position,
                   'depth_m': float(np.mean([p['depth_m'] for p in samples])),
                   'distance_m': float(np.mean([p['distance_m'] for p in samples])),
                   'ground_distance_m': float(np.mean([p['ground_distance_m'] for p in samples])),
                   'centroid_distance_m': math.sqrt(sum(v*v for v in position.values())),
                   'turn_yaw_rad': yaw, 'turn_yaw_deg': math.degrees(yaw)})
    return result

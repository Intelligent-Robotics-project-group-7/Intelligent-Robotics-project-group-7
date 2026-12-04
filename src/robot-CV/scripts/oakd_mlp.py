"""Native OAK-D MLP-B localisation using the exported float32 weights."""

import numpy as np


JOINT_COUNT = 17
FEATURE_COUNT = 7
DEPTH_LIMITS_M = (0.05, 15.0)
LAYER_WIDTHS = (119, 256, 128, 64, 32, 2)
# Indices in the training network, which also included activation and dropout layers.
LINEAR_INDICES = (0, 4, 8, 12, 14)
NORMALIZED_CHANNELS = (0, 1, 4, 5)


def _pose_features(keypoints, depth_m, intrinsics, rotation, offset):
    depth = np.asarray(depth_m)
    calibration = np.asarray(intrinsics, dtype=np.float64)
    rotation = np.asarray(rotation, dtype=np.float64)
    offset = np.asarray(offset, dtype=np.float64)
    if depth.ndim != 2 or not depth.size:
        raise ValueError('Expected a nonempty aligned depth image in metres')
    if calibration.shape != (4,) or not np.isfinite(calibration).all() or min(calibration[:2]) <= 0:
        raise ValueError('Expected valid camera intrinsics (fx, fy, cx, cy)')
    if rotation.shape != (3, 3) or offset.shape != (3,) or not np.isfinite(rotation).all() or not np.isfinite(offset).all():
        raise ValueError('Expected a finite optical-to-base rotation and translation')

    pose = np.zeros((JOINT_COUNT, 3), dtype=np.float64)
    seen = set()
    for joint_id, u, v, score in keypoints:
        if not isinstance(joint_id, (int, np.integer)) or not 1 <= joint_id <= JOINT_COUNT or joint_id in seen:
            raise ValueError('Expected unique one-based COCO joint IDs 1 through 17')
        pose[joint_id - 1] = (u, v, score)
        seen.add(joint_id)

    height, width = depth.shape
    image_size = (width, height)
    uv, confidence = pose[:, :2], pose[:, 2]
    visible = (np.isfinite(pose).all(axis=1) & (confidence > 0) & (confidence <= 1)
               & (uv >= 0).all(axis=1) & (uv < image_size).all(axis=1))
    if not visible.any():
        raise ValueError('No usable coordinates in the matched pose')

    nodes = np.zeros((JOINT_COUNT, FEATURE_COUNT), dtype=np.float32)
    nodes[visible, :3] = pose[visible] / (width, height, 1)
    indices = np.flatnonzero(visible)
    # Match training's float32 UV quantisation before nearest-pixel sampling.
    sampled_uv = nodes[indices, :2].astype(np.float64) * image_size
    pixels = np.minimum(np.floor(sampled_uv + 0.5).astype(np.intp), (width - 1, height - 1))
    z = depth[pixels[:, 1], pixels[:, 0]].astype(np.float64)
    low, high = DEPTH_LIMITS_M
    valid = np.isfinite(z) & (z >= low) & (z <= high)
    u, v = sampled_uv[valid].T
    z = z[valid]
    fx, fy, cx, cy = calibration
    optical = np.column_stack(((u - cx) * z / fx, (v - cy) * z / fy, z))
    base = optical @ rotation.T + offset
    nodes[indices[valid], 3:6] = np.column_stack((z, base[:, :2]))
    nodes[indices[valid], 6] = 1.0
    return nodes, visible


class OakdMlp:
    """Estimate base_link XY from one matched COCO-17 pose and aligned depth."""

    def __init__(self, weights_path):
        with np.load(weights_path, allow_pickle=False) as saved:
            def parameter(name, shape, dtype=np.float32):
                value = saved[name]
                if value.shape != shape or value.dtype != dtype or not np.isfinite(value).all():
                    raise ValueError(f'Invalid OAK-D MLP parameter {name}')
                return value

            self.layers = []
            self.norms = []
            for index, incoming, outgoing in zip(LINEAR_INDICES, LAYER_WIDTHS[:-1], LAYER_WIDTHS[1:], strict=True):
                self.layers.append((parameter(f'{index}.weight', (outgoing, incoming)),
                                    parameter(f'{index}.bias', (outgoing,))))
                # Training used LayerNorm after each of the first three linear layers.
                if index in LINEAR_INDICES[:3]:
                    self.norms.append((parameter(f'{index + 1}.weight', (outgoing,)),
                                       parameter(f'{index + 1}.bias', (outgoing,))))

            columns = (JOINT_COUNT, len(NORMALIZED_CHANNELS))
            self.mean = parameter('mean', columns)
            self.scale = parameter('scale', columns)
            self.available = parameter('available', columns, np.bool_)
            if np.any(self.scale <= 0):
                raise ValueError('OAK-D MLP normalization scales must be positive')

    def _forward(self, features):
        for index, (weight, bias) in enumerate(self.layers):
            features = np.einsum('ij,j->i', weight, features) + bias
            if index < len(self.norms):
                gain, shift = self.norms[index]
                centered = features - features.mean()
                features = centered / np.sqrt(np.mean(centered ** 2) + 1e-5) * gain + shift
            if index < len(self.layers) - 1:
                features = np.maximum(features, 0)
        return features

    def predict(self, keypoints, depth_m, intrinsics, optical_to_base_rotation, optical_to_base_offset):
        """Return (base_link XY in metres, valid depth count).

        Keypoints are one-based COCO (id, u, v, score) rows. Zero valid depths
        still allow a pose-only estimate; the caller can reject that result.
        """
        nodes, visible = _pose_features(keypoints, depth_m, intrinsics,
                                        optical_to_base_rotation, optical_to_base_offset)
        has_depth = nodes[:, 6] == 1
        valid = np.column_stack((visible, visible, has_depth, has_depth))
        coordinates = nodes[:, NORMALIZED_CHANNELS]
        # Depth stays in metres, with zero reserved for missing samples.
        nodes[:, NORMALIZED_CHANNELS] = np.where(valid & self.available, (coordinates - self.mean) / self.scale, 0)
        xy = self._forward(nodes.ravel())
        if not np.isfinite(xy).all():
            raise ValueError('OAK-D MLP returned a non-finite position')
        return xy, int(has_depth.sum())

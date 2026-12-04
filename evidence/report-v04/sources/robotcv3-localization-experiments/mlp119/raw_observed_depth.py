"""Sample measured stereo depth at YOLO landmarks without scoring or grouping them."""

import numpy as np

from prepare import CHANNELS, COCO

SHAPE = (len(COCO), len(CHANNELS))


def rebuild_features(vector, uv_valid, depth, intrinsics, camera, depth_limits):
    """Keep YOLO observations; insert depth and base XY wherever a sensor value exists."""
    if depth.ndim != 2 or np.shape(vector) != (np.prod(SHAPE),) or np.shape(uv_valid) != (len(COCO),):
        raise ValueError('Expected a 119-element feature vector, 17 flags and a depth image')
    height, width = depth.shape
    k = np.asarray(intrinsics).reshape(-1)
    fx, fy, cx, cy = k[0], k[4], k[2], k[5]
    if not np.isfinite([fx, fy, cx, cy]).all() or min(fx, fy) <= 0:
        raise ValueError('Invalid camera intrinsics')

    result = np.asarray(vector, dtype=np.float32).copy()
    nodes = result.reshape(SHAPE)
    nodes[:, 3:] = 0.
    indices = np.flatnonzero(uv_valid)
    uv = nodes[indices, :2].astype(np.float64) * (width, height)
    if not (np.isfinite(uv).all() and ((uv >= 0) & (uv < (width, height))).all()):
        raise ValueError('A valid YOLO joint falls outside the depth image')
    pixels = np.minimum(np.floor(uv + .5).astype(np.intp), (width - 1, height - 1))
    z = depth[pixels[:, 1], pixels[:, 0]].astype(np.float64)
    low, high = depth_limits
    valid = np.isfinite(z) & (z > 0) & (z >= low) & (z <= high)
    u, v = uv[valid].T
    z = z[valid]
    points = np.column_stack((z, (cx - u) * z / fx, (cy - v) * z / fy))
    positions = points @ camera.rotation.T + camera.offset_m
    nodes[indices[valid], 3:6] = np.column_stack((z, positions[:, :2]))
    nodes[indices[valid], 6] = 1.
    return result


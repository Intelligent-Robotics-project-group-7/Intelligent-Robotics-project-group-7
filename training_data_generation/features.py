"""Build the 119 localization features from YOLO keypoints and registered optical depth.

从 YOLO 关键点和配准后的光轴深度生成 119 维定位特征。"""

import numpy as np

COCO_JOINTS = (
    "nose", "left_eye", "right_eye", "left_ear", "right_ear",
    "left_shoulder", "right_shoulder", "left_elbow", "right_elbow",
    "left_wrist", "right_wrist", "left_hip", "right_hip",
    "left_knee", "right_knee", "left_ankle", "right_ankle",
)
CHANNELS = ("u", "v", "confidence", "depth_m", "robot_x_m", "robot_y_m", "depth_valid")


def extract_features(pose, depth, intrinsics, camera_to_base, pose_threshold=.70, depth_limits=(.05, 15.)):
    """Return (17, 7) features, image-coordinate validity and thresholded pose validity.

    Depth is in metres. The callback maps camera XYZ (forward, left, up) to base_link.
    Low-confidence 2D positions and confidence are retained. Depth requires a qualified joint.

    返回 (17, 7) 特征矩阵、图像坐标有效掩码和通过置信度阈值的关节掩码。
    深度以米为单位。回调将相机前、左、上坐标转换到 base_link。
    保留低置信度点的二维坐标和分数，只有通过阈值的关节才采样深度。
    """
    height, width = depth.shape
    if not np.isfinite(intrinsics).all() or min(intrinsics[0], intrinsics[4]) <= 0:
        raise ValueError("Invalid camera intrinsics. 相机内参无效。")
    values = np.zeros((len(COCO_JOINTS), len(CHANNELS)), dtype=np.float32)
    if pose is None:
        absent = np.zeros(len(COCO_JOINTS), dtype=bool)
        return values, absent, absent.copy()
    points = np.asarray(pose, dtype=float)
    if points.shape != (len(COCO_JOINTS), 3):
        raise ValueError("Expected 17 rows of (u, v, confidence). 需要 17 行 (u, v, 置信度)。")
    uv_valid = (np.isfinite(points).all(axis=1) & (points[:, 2] > 0) & (points[:, 2] <= 1)
                & (points[:, :2] >= 0).all(axis=1) & (points[:, :2] < (width, height)).all(axis=1))
    values[uv_valid, :3] = points[uv_valid] / (width, height, 1)
    pose_valid = uv_valid & (points[:, 2] >= pose_threshold)
    minimum, maximum = depth_limits
    fx, fy, cx, cy = intrinsics[0], intrinsics[4], intrinsics[2], intrinsics[5]

    for index in np.flatnonzero(pose_valid):
        u, v, _ = points[index]
        px, py = min(width - 1, int(u + .5)), min(height - 1, int(v + .5))
        center = depth[py, px]
        if not minimum <= center <= maximum:
            continue
        patch = depth[max(0, py-2):py+3, max(0, px-2):px+3]
        available = patch[np.isfinite(patch) & (patch >= minimum) & (patch <= maximum)]
        tolerance = max(.05, .04 * float(center))
        neighbors = available[abs(available - center) <= tolerance]
        if len(neighbors) < max(3, (len(available) + 1) // 2):
            continue
        z = float(np.median(neighbors))
        x, y, _ = camera_to_base((z, (cx-u)*z/fx, (cy-v)*z/fy))
        values[index, 3:] = z, x, y, 1
    return values, uv_valid, pose_valid

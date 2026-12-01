"""Geometry and pose sampling for the offline localization dataset.

离线定位数据集使用的坐标变换和位姿采样函数。"""

import numpy as np


def yaw_rotation(yaw_rad):
    c, s = np.cos(yaw_rad), np.sin(yaw_rad)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def mesh_center_xy(vertices, person_pose_world, base_pose_world):
    """Return the full mesh XY bounds center in base_link and its ground range.

    返回完整人体网格在 base_link 中的 XY 外包范围中心及地面距离。
    """
    vertices = np.asarray(vertices, dtype=float)
    if vertices.ndim != 2 or vertices.shape[1] != 3 or len(vertices) == 0:
        raise ValueError("Expected a nonempty array of mesh vertices with shape (N, 3). 需要形状为 (N, 3) 的非空网格顶点数组。")
    if not np.isfinite(vertices).all():
        raise ValueError("Mesh vertices must be finite. 网格顶点坐标必须为有限数值。")
    world = vertices @ yaw_rotation(person_pose_world[3]).T + person_pose_world[:3]
    base = (world - base_pose_world[:3]) @ yaw_rotation(base_pose_world[3])
    center = (base[:, :2].min(axis=0) + base[:, :2].max(axis=0)) * .5
    return center, float(np.linalg.norm(center))


def sample_camera_position(rng, forward_range=(2.15, 5.), bearing_limit_deg=36.,
                           mean=(3.575, 0.), standard_deviation=(.75, 1.15), attempts=200):
    """Draw a camera-relative ground position and reject points outside the sampling sector.

    采样相机前方的地面位置，排除采样扇区以外的点。
    """
    for _ in range(attempts):
        forward, lateral = rng.normal(mean, standard_deviation)
        bearing = np.rad2deg(np.arctan2(lateral, forward))
        if forward_range[0] <= forward < forward_range[1] and abs(bearing) < bearing_limit_deg:
            return np.array([forward, lateral]), float(bearing)
    raise ValueError("Could not sample a position inside the requested sector. 未能在指定扇区内采到位置。")


def person_pose_world(camera_xy, body_yaw_deg, camera_xy_base, base_pose_world):
    """Map a camera-relative point and body heading to a world pose for a level forward camera.

    对水平朝前的相机，将相对位置与人体朝向转换成世界位姿。
    """
    forward, lateral = camera_xy
    bx, by = np.asarray(camera_xy_base) + [forward, lateral]
    world = np.asarray([bx, by, 0.]) @ yaw_rotation(base_pose_world[3]).T + base_pose_world[:3]
    heading = base_pose_world[3] + np.arctan2(-lateral, -forward) + np.deg2rad(body_yaw_deg)
    return np.array([world[0], world[1], 0., heading])

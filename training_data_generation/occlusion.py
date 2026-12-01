"""Transfer a measured occluder to a new RGB-D image.

将已有遮挡物合成到另一张 RGB-D 图像中。"""

import cv2
import numpy as np


def ground_aligned_transform(scale, horizontal_offset_px, principal_y_px):
    """Build a pixel affine transform for a scaled foreground on a level-camera floor.

    为水平相机画面中贴地的前景物体生成缩放和平移变换。
    """
    if not np.isfinite(scale) or scale <= 0:
        raise ValueError("Scale must be positive and finite. 缩放比例必须为有限正数。")
    matrix = np.array([[scale, 0., horizontal_offset_px],
                       [0., scale, principal_y_px * (1. - scale)]])
    return matrix, 1. / scale


def composite_occluder(rgb, depth_m, labels, donor_rgb, donor_depth_m, donor_mask,
                       matrix, depth_scale, *, target_label, occluder_label,
                       depth_limits=(.05, 15.)):
    """Warp the donor mask, color and depth together, with an invalid-depth boundary.

    Returns the new RGB, depth and semantic arrays, the occluder footprint, and
    the fraction of target pixels left visible. Input depth arrays are in metres.

    同步变换供体的遮挡掩码、颜色和深度，将边界深度标为无效。
    返回合成后的 RGB、深度、语义标签、遮挡掩码以及目标剩余可见比例。
    输入深度以米为单位。
    """
    if rgb.shape[:2] != depth_m.shape or depth_m.shape != labels.shape:
        raise ValueError("Recipient RGB, depth and labels must be registered. 接收图的 RGB、深度和标签必须对齐。")
    if donor_rgb.shape[:2] != donor_depth_m.shape or donor_depth_m.shape != donor_mask.shape:
        raise ValueError("Donor RGB, depth and mask must be registered. 供体的 RGB、深度和掩码必须对齐。")
    if occluder_label == target_label:
        raise ValueError("The target and foreground labels must differ. 目标和遮挡物的标签必须不同。")
    target = labels == target_label
    if not target.any():
        raise ValueError("The recipient must contain visible target pixels. 接收图必须包含可见的目标像素。")

    height, width = labels.shape
    mask = cv2.warpAffine(donor_mask.astype(np.uint8), matrix, (width, height),
                          flags=cv2.INTER_NEAREST).astype(bool)
    result_rgb = rgb.copy()
    warped_rgb = cv2.warpAffine(donor_rgb, matrix, (width, height), flags=cv2.INTER_NEAREST)
    result_rgb[mask] = warped_rgb[mask]

    warped_depth = cv2.warpAffine(donor_depth_m.astype(np.float32), matrix, (width, height),
                                  flags=cv2.INTER_NEAREST) * depth_scale
    near, far = depth_limits
    warped_depth[~np.isfinite(warped_depth) | (warped_depth < near) | (warped_depth > far)] = np.nan
    result_depth = depth_m.astype(np.float32, copy=True)
    result_depth[mask] = warped_depth[mask]
    boundary = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_GRADIENT, np.ones((3, 3), np.uint8))
    result_depth[boundary != 0] = np.nan

    result_labels = labels.copy()
    result_labels[mask] = occluder_label
    visible_ratio = np.count_nonzero(target & ~mask) / np.count_nonzero(target)
    return result_rgb, result_depth, result_labels, mask, float(visible_ratio)

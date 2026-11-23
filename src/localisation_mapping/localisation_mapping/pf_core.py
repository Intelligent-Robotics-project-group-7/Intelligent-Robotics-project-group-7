#Particle-filter core maths: poses (x, y, theta) and weights

from __future__ import annotations

import math

import numpy as np


def wrap_angle(theta):
    #Wrap angle(s) into (-pi, pi].
    theta = np.asarray(theta, dtype=float)
    return np.arctan2(np.sin(theta), np.cos(theta))


def yaw_error(yaw_est, yaw_true):
    #Signed heading error in (-pi, pi]
    return wrap_angle(np.asarray(yaw_est, dtype=float) - np.asarray(yaw_true, dtype=float))


def create_particles(n, x=0.0, y=0.0, theta=0.0, std=(0.0, 0.0, 0.0), rng=None):
    #N particles around (x, y, theta); std is (sigma_x, sigma_y, sigma_theta).
    if n <= 0:
        raise ValueError('n must be positive')
    rng = np.random.default_rng(rng)
    std = np.asarray(std, dtype=float)
    if std.shape != (3,):
        raise ValueError('std must be a length-3 sequence')

    poses = np.empty((n, 3), dtype=float)
    poses[:, 0] = x + rng.normal(0.0, std[0], size=n)
    poses[:, 1] = y + rng.normal(0.0, std[1], size=n)
    poses[:, 2] = wrap_angle(theta + rng.normal(0.0, std[2], size=n))
    weights = np.full(n, 1.0 / n, dtype=float)
    return poses, weights


def create_uniform_particles(n, x_range, y_range, theta_range=(-math.pi, math.pi),
                             rng=None):
    #N particles spread uniformly over a pose rectangle (unknown start pose)
    if n <= 0:
        raise ValueError('n must be positive')
    rng = np.random.default_rng(rng)
    poses = np.empty((n, 3), dtype=float)
    poses[:, 0] = rng.uniform(x_range[0], x_range[1], size=n)
    poses[:, 1] = rng.uniform(y_range[0], y_range[1], size=n)
    poses[:, 2] = wrap_angle(rng.uniform(theta_range[0], theta_range[1], size=n))
    weights = np.full(n, 1.0 / n, dtype=float)
    return poses, weights


def normalize_weights(weights, eps=1e-300):
    #Scale weights to sum to 1
    weights = np.asarray(weights, dtype=float)
    total = float(np.sum(weights))
    if not math.isfinite(total) or total <= eps:
        return np.full(weights.shape, 1.0 / weights.size, dtype=float)
    return weights / total


def effective_sample_size(weights):
    #N_eff = 1 / sum(w_i^2); near N = diverse, near 1 = degenerate
    weights = normalize_weights(weights)
    return 1.0 / float(np.sum(weights * weights))


def weighted_mean_pose(poses, weights):
    #Weighted mean (x, y, theta); heading uses circular mean via atan2
    poses = np.asarray(poses, dtype=float)
    weights = normalize_weights(weights)
    if poses.ndim != 2 or poses.shape[1] != 3:
        raise ValueError('poses must have shape (N, 3)')
    if weights.shape[0] != poses.shape[0]:
        raise ValueError('weights length must match number of particles')

    x = float(np.sum(weights * poses[:, 0]))
    y = float(np.sum(weights * poses[:, 1]))
    cos_sum = float(np.sum(weights * np.cos(poses[:, 2])))
    sin_sum = float(np.sum(weights * np.sin(poses[:, 2])))
    theta = float(math.atan2(sin_sum, cos_sum))
    return np.array([x, y, theta], dtype=float)


def weighted_covariance(poses, weights, mean=None):
    #3x3 weighted covariance of the particle cloud about its mean
    poses = np.asarray(poses, dtype=float)
    weights = normalize_weights(weights)
    if poses.ndim != 2 or poses.shape[1] != 3:
        raise ValueError('poses must have shape (N, 3)')
    if weights.shape[0] != poses.shape[0]:
        raise ValueError('weights length must match number of particles')
    if mean is None:
        mean = weighted_mean_pose(poses, weights)
    else:
        mean = np.asarray(mean, dtype=float)

    delta = np.empty_like(poses)
    delta[:, 0] = poses[:, 0] - mean[0]
    delta[:, 1] = poses[:, 1] - mean[1]
    delta[:, 2] = yaw_error(poses[:, 2], mean[2])

    return (weights[:, None] * delta).T @ delta


def odometry_from_wheels(ds_left, ds_right, wheel_base):
    #ds = (ds_r + ds_l)/2, dtheta = (ds_r - ds_l)/b
    if wheel_base <= 0.0:
        raise ValueError('wheel_base must be positive')
    ds = 0.5 * (float(ds_right) + float(ds_left))
    dtheta = (float(ds_right) - float(ds_left)) / float(wheel_base)
    return ds, dtheta


def predict_odometry(poses, ds, dtheta, sigma_s=0.0, sigma_theta=0.0, rng=None):
    #Noisy (ds, dtheta), then midpoint-heading pose update
    poses = np.asarray(poses, dtype=float)
    if poses.ndim != 2 or poses.shape[1] != 3:
        raise ValueError('poses must have shape (N, 3)')
    if sigma_s < 0.0 or sigma_theta < 0.0:
        raise ValueError('noise std must be non-negative')

    n = poses.shape[0]
    rng = np.random.default_rng(rng)
    ds_i = float(ds) + rng.normal(0.0, sigma_s, size=n)
    dtheta_i = float(dtheta) + rng.normal(0.0, sigma_theta, size=n)

    mid_heading = poses[:, 2] + 0.5 * dtheta_i
    out = np.empty_like(poses)
    out[:, 0] = poses[:, 0] + ds_i * np.cos(mid_heading)
    out[:, 1] = poses[:, 1] + ds_i * np.sin(mid_heading)
    out[:, 2] = wrap_angle(poses[:, 2] + dtheta_i)
    return out


#Particle-filter core maths: poses (x, y, theta) and weights

from __future__ import annotations

import math

import numpy as np
from scipy.ndimage import distance_transform_edt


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


class LikelihoodField:
    #Map lookup: metres from each cell to the nearest occupied cell

    def __init__(self, occupancy, resolution, origin_x=0.0, origin_y=0.0,
                 occupied_threshold=50):
        occupancy = np.asarray(occupancy)
        if occupancy.ndim != 2:
            raise ValueError('occupancy must be a 2D grid')
        if resolution <= 0.0:
            raise ValueError('resolution must be positive')

        self.resolution = float(resolution)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.height, self.width = occupancy.shape

        obstacles = occupancy >= int(occupied_threshold)
        # EDT distance is to nearest 0, so obstacles are 0 and free/unknown are 1
        binary = np.where(obstacles, 0, 1).astype(np.uint8)
        self.distances = distance_transform_edt(binary).astype(float) * self.resolution

    def world_to_grid(self, x, y):
        gx = np.floor((np.asarray(x, dtype=float) - self.origin_x) / self.resolution).astype(int)
        gy = np.floor((np.asarray(y, dtype=float) - self.origin_y) / self.resolution).astype(int)
        return gx, gy

    def distance_at(self, x, y, out_of_bounds=1e6):
        #Nearest-obstacle distance (m); large value if outside the map
        gx, gy = self.world_to_grid(x, y)
        gx = np.asarray(gx)
        gy = np.asarray(gy)
        inside = (gx >= 0) & (gx < self.width) & (gy >= 0) & (gy < self.height)
        out = np.full(gx.shape, float(out_of_bounds), dtype=float)
        if np.any(inside):
            out[inside] = self.distances[gy[inside], gx[inside]]
        return out if out.shape else float(out)


def make_box_occupancy(width_m, height_m, resolution, wall_thickness_m=None):
    #Fake room: free inside, occupied border (for unit tests)
    if wall_thickness_m is None:
        wall_thickness_m = resolution
    cols = max(3, int(round(width_m / resolution)))
    rows = max(3, int(round(height_m / resolution)))
    grid = np.zeros((rows, cols), dtype=np.int8)
    border = max(1, int(round(wall_thickness_m / resolution)))
    grid[:border, :] = 100
    grid[-border:, :] = 100
    grid[:, :border] = 100
    grid[:, -border:] = 100
    return grid


def beam_endpoints(poses, ranges, angles, sensor_x=0.0, sensor_y=0.0,
                   sensor_yaw=0.0):
    #World (x, y) hit points; sensor_* is the LiDAR pose in base_link
    poses = np.asarray(poses, dtype=float)
    ranges = np.asarray(ranges, dtype=float)
    angles = np.asarray(angles, dtype=float)
    if poses.ndim != 2 or poses.shape[1] != 3:
        raise ValueError('poses must have shape (N, 3)')
    if ranges.shape != angles.shape:
        raise ValueError('ranges and angles must have the same shape')

    cos_yaw = np.cos(poses[:, 2])
    sin_yaw = np.sin(poses[:, 2])
    origin_x = (
        poses[:, 0]
        + float(sensor_x) * cos_yaw
        - float(sensor_y) * sin_yaw)
    origin_y = (
        poses[:, 1]
        + float(sensor_x) * sin_yaw
        + float(sensor_y) * cos_yaw)
    heading = poses[:, 2][:, None] + float(sensor_yaw) + angles[None, :]
    x = origin_x[:, None] + ranges[None, :] * np.cos(heading)
    y = origin_y[:, None] + ranges[None, :] * np.sin(heading)
    return x, y


def measurement_log_likelihood(
        poses, ranges, angles, field, sigma=0.2, z_hit=0.95, z_rand=0.05,
        max_range=12.0, beam_stride=1, sensor_x=0.0, sensor_y=0.0,
        sensor_yaw=0.0):
    #S4 weight step: log p(z|x) via likelihood-field beam endpoints
    poses = np.asarray(poses, dtype=float)
    ranges = np.asarray(ranges, dtype=float)
    angles = np.asarray(angles, dtype=float)
    if poses.ndim != 2 or poses.shape[1] != 3:
        raise ValueError('poses must have shape (N, 3)')
    if sigma <= 0.0:
        raise ValueError('sigma must be positive')
    if beam_stride < 1:
        raise ValueError('beam_stride must be >= 1')

    idx = np.arange(0, ranges.size, beam_stride)
    ranges = ranges[idx]
    angles = angles[idx]

    valid = np.isfinite(ranges) & (ranges >= 0.0) & (ranges <= max_range)
    if not np.any(valid):
        return None

    ranges = ranges[valid]
    angles = angles[valid]
    x_end, y_end = beam_endpoints(
        poses, ranges, angles,
        sensor_x=sensor_x, sensor_y=sensor_y, sensor_yaw=sensor_yaw)
    dist = field.distance_at(x_end, y_end)

    #Mixture: Gaussian hit on nearest obstacle + small uniform random term
    p_hit = np.exp(-(dist * dist) / (2.0 * sigma * sigma))
    p = z_hit * p_hit + z_rand / max_range
    p = np.clip(p, 1e-300, None)
    return np.sum(np.log(p), axis=1)


def weight_particles_from_scan(
        poses, ranges, angles, field, sigma=0.2, z_hit=0.95, z_rand=0.05,
        max_range=12.0, beam_stride=1, sensor_x=0.0, sensor_y=0.0,
        sensor_yaw=0.0):
    #Scan likelihoods, or None if no valid returns
    log_w = measurement_log_likelihood(
        poses, ranges, angles, field, sigma=sigma, z_hit=z_hit, z_rand=z_rand,
        max_range=max_range, beam_stride=beam_stride,
        sensor_x=sensor_x, sensor_y=sensor_y, sensor_yaw=sensor_yaw)
    if log_w is None:
        return None
    log_w = log_w - np.max(log_w)
    return np.exp(log_w)


def systematic_resample(poses, weights, rng=None, u0=None):
    #Lab systematic resampling; returns N particles with uniform weights
    poses = np.asarray(poses, dtype=float)
    weights = normalize_weights(weights)
    if poses.ndim != 2 or poses.shape[1] != 3:
        raise ValueError('poses must have shape (N, 3)')
    if weights.shape[0] != poses.shape[0]:
        raise ValueError('weights length must match number of particles')

    n = poses.shape[0]
    rng = np.random.default_rng(rng)
    if u0 is None:
        u0 = float(rng.uniform(0.0, 1.0 / n))
    else:
        u0 = float(u0)

    cumulative = np.cumsum(weights)
    #Guard floating-point drift so the last pointer always finds a particle
    cumulative[-1] = 1.0
    pointers = u0 + np.arange(n) / n

    indexes = np.empty(n, dtype=int)
    j = 0
    for i, u in enumerate(pointers):
        while u > cumulative[j]:
            j += 1
        indexes[i] = j

    new_poses = poses[indexes]
    new_weights = np.full(n, 1.0 / n, dtype=float)
    return new_poses, new_weights


class ParticleFilter:

    def __init__(
            self, poses, weights, field, sigma_s=0.02, sigma_theta=0.01,
            sigma_z=0.2, z_hit=0.95, z_rand=0.05, max_range=12.0,
            beam_stride=1, resample_ess_ratio=0.5, rng=None):
        poses = np.asarray(poses, dtype=float)
        if poses.ndim != 2 or poses.shape[1] != 3:
            raise ValueError('poses must have shape (N, 3)')
        self.poses = poses.copy()
        self.weights = normalize_weights(weights)
        if self.weights.shape[0] != self.poses.shape[0]:
            raise ValueError('weights length must match number of particles')
        self.field = field
        self.sigma_s = float(sigma_s)
        self.sigma_theta = float(sigma_theta)
        self.sigma_z = float(sigma_z)
        self.z_hit = float(z_hit)
        self.z_rand = float(z_rand)
        self.max_range = float(max_range)
        self.beam_stride = int(beam_stride)
        self.resample_ess_ratio = float(resample_ess_ratio)
        self.rng = np.random.default_rng(rng)
        self.last_resampled = False

    @property
    def n(self):
        return self.poses.shape[0]

    def predict(self, ds, dtheta):
        self.poses = predict_odometry(
            self.poses, ds, dtheta,
            sigma_s=self.sigma_s, sigma_theta=self.sigma_theta, rng=self.rng)
        self.last_resampled = False

    def update(self, ranges, angles, sensor_x=0.0, sensor_y=0.0, sensor_yaw=0.0):
        #No valid returns: keep prior weights. Otherwise: prior * likelihood
        #sensor_* = LiDAR pose in base_link (from TF)
        likelihood = weight_particles_from_scan(
            self.poses, ranges, angles, self.field, sigma=self.sigma_z,
            z_hit=self.z_hit, z_rand=self.z_rand, max_range=self.max_range,
            beam_stride=self.beam_stride,
            sensor_x=sensor_x, sensor_y=sensor_y, sensor_yaw=sensor_yaw)
        self.last_resampled = False
        if likelihood is None:
            return effective_sample_size(self.weights)

        self.weights = normalize_weights(self.weights * likelihood)
        ess = effective_sample_size(self.weights)
        if ess < self.resample_ess_ratio * self.n:
            self.poses, self.weights = systematic_resample(
                self.poses, self.weights, rng=self.rng)
            self.last_resampled = True
        return ess

    def estimate(self):
        mean = weighted_mean_pose(self.poses, self.weights)
        cov = weighted_covariance(self.poses, self.weights, mean=mean)
        return mean, cov


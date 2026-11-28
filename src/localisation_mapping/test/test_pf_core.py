#Unit tests for particle-filter pose

import math
import sys
from pathlib import Path

import numpy as np
import pytest

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))

from localisation_mapping.pf_core import (
    LikelihoodField,
    ParticleFilter,
    beam_endpoints,
    create_particles,
    create_uniform_particles,
    effective_sample_size,
    make_box_occupancy,
    measurement_log_likelihood,
    normalize_weights,
    odometry_from_wheels,
    predict_odometry,
    systematic_resample,
    weight_particles_from_scan,
    weighted_covariance,
    weighted_mean_pose,
    wrap_angle,
    yaw_error,
)


def _raycast_box_scan(x, y, theta, angles, width_m, height_m, resolution=0.1,
                      max_range=10.0):
    #Ranges to the inner face of border wall cells (avoids out-of-map endpoints)
    x_min = 0.5 * resolution
    y_min = 0.5 * resolution
    x_max = width_m - 0.5 * resolution
    y_max = height_m - 0.5 * resolution
    ranges = []
    for a in angles:
        bearing = theta + a
        dx = math.cos(bearing)
        dy = math.sin(bearing)
        hits = []
        if dx > 1e-9:
            hits.append((x_max - x) / dx)
        if dx < -1e-9:
            hits.append((x_min - x) / dx)
        if dy > 1e-9:
            hits.append((y_max - y) / dy)
        if dy < -1e-9:
            hits.append((y_min - y) / dy)
        positive = [h for h in hits if h > 0.0]
        ranges.append(min(min(positive), max_range) if positive else max_range)
    return np.asarray(ranges, dtype=float)


def test_wrap_angle_into_pi_range():
    assert wrap_angle(0.0) == pytest.approx(0.0)
    assert wrap_angle(math.pi) == pytest.approx(math.pi)
    assert abs(abs(float(wrap_angle(-math.pi))) - math.pi) < 1e-12
    assert wrap_angle(3.0 * math.pi / 2.0) == pytest.approx(-math.pi / 2.0)
    assert wrap_angle(-3.0 * math.pi / 2.0) == pytest.approx(math.pi / 2.0)


def test_yaw_error_matches_lab_metric():
    err = yaw_error(math.pi - 0.1, -math.pi + 0.1)
    assert err == pytest.approx(-0.2, abs=1e-9)


def test_create_particles_known_pose_zero_noise():
    poses, weights = create_particles(5, x=1.0, y=2.0, theta=0.5, std=(0.0, 0.0, 0.0))
    assert poses.shape == (5, 3)
    assert np.allclose(poses[:, 0], 1.0)
    assert np.allclose(poses[:, 1], 2.0)
    assert np.allclose(poses[:, 2], 0.5)
    assert weights == pytest.approx(np.full(5, 0.2))


def test_create_particles_with_noise_uses_seed():
    a, _ = create_particles(20, std=(0.1, 0.1, 0.05), rng=0)
    b, _ = create_particles(20, std=(0.1, 0.1, 0.05), rng=0)
    c, _ = create_particles(20, std=(0.1, 0.1, 0.05), rng=1)
    assert np.allclose(a, b)
    assert not np.allclose(a, c)


def test_create_uniform_particles_inside_bounds():
    poses, weights = create_uniform_particles(
        50, x_range=(-2.0, 2.0), y_range=(-1.0, 1.0), rng=0)
    assert poses[:, 0].min() >= -2.0
    assert poses[:, 0].max() <= 2.0
    assert poses[:, 1].min() >= -1.0
    assert poses[:, 1].max() <= 1.0
    assert weights.sum() == pytest.approx(1.0)


def test_normalize_weights_lab_example():
    # Lab: 0.05, 0.30, 0.10, 0.05 -> 0.10, 0.60, 0.20, 0.10
    likelihoods = np.array([0.05, 0.30, 0.10, 0.05])
    weights = normalize_weights(likelihoods)
    assert weights == pytest.approx(np.array([0.10, 0.60, 0.20, 0.10]))
    assert weights.sum() == pytest.approx(1.0)


def test_normalize_weights_all_zero_falls_back_to_uniform():
    weights = normalize_weights(np.zeros(4))
    assert weights == pytest.approx(np.full(4, 0.25))


def test_weighted_mean_matches_lab_example():
    # Lab: x=1,2,3,4 with weights 0.10,0.60,0.20,0.10 -> mean 2.30
    poses = np.array([
        [1.0, 0.0, 0.0],
        [2.0, 0.0, 0.0],
        [3.0, 0.0, 0.0],
        [4.0, 0.0, 0.0],
    ])
    weights = np.array([0.10, 0.60, 0.20, 0.10])
    mean = weighted_mean_pose(poses, weights)
    assert mean[0] == pytest.approx(2.30)
    assert mean[1] == pytest.approx(0.0)


def test_weighted_mean_heading_is_circular():
    poses = np.array([
        [0.0, 0.0, math.pi - 0.1],
        [0.0, 0.0, -math.pi + 0.1],
    ])
    weights = np.array([0.5, 0.5])
    mean = weighted_mean_pose(poses, weights)
    assert abs(abs(mean[2]) - math.pi) < 0.05


def test_effective_sample_size_uniform_and_degenerate():
    uniform = np.full(10, 0.1)
    assert effective_sample_size(uniform) == pytest.approx(10.0)

    peaked = np.array([1.0, 0.0, 0.0, 0.0])
    assert effective_sample_size(peaked) == pytest.approx(1.0)


def test_weighted_covariance_zero_for_identical_particles():
    poses = np.tile(np.array([1.0, 2.0, 0.3]), (8, 1))
    weights = np.full(8, 1.0 / 8.0)
    cov = weighted_covariance(poses, weights)
    assert cov.shape == (3, 3)
    assert np.allclose(cov, 0.0)


def test_weighted_covariance_positive_when_particles_spread():
    poses = np.array([
        [0.0, 0.0, 0.0],
        [2.0, 0.0, 0.0],
        [0.0, 2.0, 0.0],
        [0.0, 0.0, 0.5],
    ])
    weights = np.full(4, 0.25)
    cov = weighted_covariance(poses, weights)
    assert cov[0, 0] > 0.0
    assert cov[1, 1] > 0.0
    assert cov[2, 2] > 0.0


def test_mismatched_weights_raise():
    poses = np.zeros((3, 3))
    weights = np.full(2, 0.5)
    with pytest.raises(ValueError, match='weights length'):
        weighted_mean_pose(poses, weights)
    with pytest.raises(ValueError, match='weights length'):
        weighted_covariance(poses, weights)


def test_odometry_from_wheels_straight_and_turn():
    ds, dtheta = odometry_from_wheels(0.2, 0.2, wheel_base=0.25)
    assert ds == pytest.approx(0.2)
    assert dtheta == pytest.approx(0.0)

    ds, dtheta = odometry_from_wheels(0.1, 0.2, wheel_base=0.25)
    assert ds == pytest.approx(0.15)
    assert dtheta == pytest.approx((0.2 - 0.1) / 0.25)


def test_predict_zero_motion_keeps_particles_still():
    poses, _ = create_particles(10, x=1.0, y=2.0, theta=0.3, std=(0, 0, 0))
    out = predict_odometry(poses, ds=0.0, dtheta=0.0, sigma_s=0.0, sigma_theta=0.0)
    assert np.allclose(out, poses)


def test_predict_deterministic_forward_motion():
    poses = np.array([[0.0, 0.0, 0.0], [0.0, 0.0, math.pi / 2.0]])
    out = predict_odometry(poses, ds=1.0, dtheta=0.0, sigma_s=0.0, sigma_theta=0.0)
    assert out[0] == pytest.approx(np.array([1.0, 0.0, 0.0]))
    assert out[1] == pytest.approx(np.array([0.0, 1.0, math.pi / 2.0]))


def test_predict_noise_spreads_particles():
    poses, _ = create_particles(200, x=0.0, y=0.0, theta=0.0, std=(0, 0, 0))
    out = predict_odometry(
        poses, ds=1.0, dtheta=0.0, sigma_s=0.05, sigma_theta=0.02, rng=0)
    assert out[:, 0].std() > 0.01
    assert out[:, 1].std() > 0.0 or out[:, 2].std() > 0.0
    assert abs(out[:, 0].mean() - 1.0) < 0.05


def test_predict_noise_is_reproducible_with_seed():
    poses, _ = create_particles(30, std=(0, 0, 0))
    a = predict_odometry(poses, 0.5, 0.1, sigma_s=0.02, sigma_theta=0.01, rng=7)
    b = predict_odometry(poses, 0.5, 0.1, sigma_s=0.02, sigma_theta=0.01, rng=7)
    c = predict_odometry(poses, 0.5, 0.1, sigma_s=0.02, sigma_theta=0.01, rng=8)
    assert np.allclose(a, b)
    assert not np.allclose(a, c)


def test_likelihood_field_zero_on_wall_positive_inside():
    grid = make_box_occupancy(5.0, 5.0, resolution=0.1)
    field = LikelihoodField(grid, resolution=0.1, origin_x=0.0, origin_y=0.0)
    assert field.distance_at(0.05, 2.5) == pytest.approx(0.0, abs=1e-9)
    assert field.distance_at(2.5, 2.5) > 1.0


def test_beam_endpoints_include_sensor_yaw_and_translation():
    #TB4-style: LiDAR rotated 90 deg and offset in base_link
    poses = np.array([[1.0, 2.0, 0.0]])
    ranges = np.array([1.0])
    angles = np.array([0.0])
    x, y = beam_endpoints(
        poses, ranges, angles,
        sensor_x=0.1, sensor_y=-0.2, sensor_yaw=math.pi / 2)
    assert x[0, 0] == pytest.approx(1.1, abs=1e-9)
    assert y[0, 0] == pytest.approx(2.8, abs=1e-9)


def test_measurement_true_pose_beats_offset_pose():
    width_m, height_m, resolution = 5.0, 5.0, 0.1
    grid = make_box_occupancy(width_m, height_m, resolution)
    field = LikelihoodField(grid, resolution, origin_x=0.0, origin_y=0.0)

    true_pose = np.array([[2.5, 2.5, 0.0]])
    wrong_pose = np.array([[3.5, 2.5, 0.0]])
    angles = np.linspace(-math.pi, math.pi, 36, endpoint=False)
    ranges = _raycast_box_scan(
        2.5, 2.5, 0.0, angles, width_m, height_m, resolution=resolution)

    log_true = measurement_log_likelihood(true_pose, ranges, angles, field, sigma=0.15)
    log_wrong = measurement_log_likelihood(wrong_pose, ranges, angles, field, sigma=0.15)
    assert log_true[0] > log_wrong[0]


def test_weight_particles_from_scan_favours_true_pose():
    width_m, height_m, resolution = 5.0, 5.0, 0.1
    grid = make_box_occupancy(width_m, height_m, resolution)
    field = LikelihoodField(grid, resolution, origin_x=0.0, origin_y=0.0)

    poses = np.array([
        [2.5, 2.5, 0.0],
        [1.5, 2.5, 0.0],
        [2.5, 3.5, 0.5],
    ])
    angles = np.linspace(-math.pi, math.pi, 72, endpoint=False)
    ranges = _raycast_box_scan(
        2.5, 2.5, 0.0, angles, width_m, height_m, resolution=resolution)

    weights = weight_particles_from_scan(poses, ranges, angles, field, sigma=0.15)
    weights = normalize_weights(weights)
    assert weights[0] == pytest.approx(np.max(weights))
    assert weights[0] > weights[1]
    assert weights[0] > weights[2]


def test_systematic_resample_matches_lab_example():
    #Lab: weights 0.10,0.60,0.20,0.10 with u0=0.05 -> P1,P2,P2,P3
    poses = np.array([
        [1.0, 0.0, 0.0],
        [2.0, 0.0, 0.0],
        [3.0, 0.0, 0.0],
        [4.0, 0.0, 0.0],
    ])
    weights = np.array([0.10, 0.60, 0.20, 0.10])
    new_poses, new_weights = systematic_resample(poses, weights, u0=0.05)
    assert new_poses.shape == (4, 3)
    assert np.allclose(new_poses[:, 0], [1.0, 2.0, 2.0, 3.0])
    assert new_weights == pytest.approx(np.full(4, 0.25))
    assert new_poses[:, 0].mean() == pytest.approx(2.0)


def test_systematic_resample_preserves_count_and_favours_heavy_weights():
    poses = np.array([[float(i), 0.0, 0.0] for i in range(10)])
    weights = np.zeros(10)
    weights[7] = 1.0
    new_poses, new_weights = systematic_resample(poses, weights, u0=0.01)
    assert new_poses.shape[0] == 10
    assert np.allclose(new_poses[:, 0], 7.0)
    assert new_weights == pytest.approx(np.full(10, 0.1))


def test_update_keeps_weights_when_no_valid_returns():
    #Empty/invalid scan must not reset a peaked prior to uniform
    grid = make_box_occupancy(5.0, 5.0, 0.1)
    field = LikelihoodField(grid, 0.1, origin_x=0.0, origin_y=0.0)
    poses = np.array([
        [1.0, 2.5, 0.0],
        [1.8, 2.5, 0.0],
    ])
    weights = np.array([0.9, 0.1])
    pf = ParticleFilter(poses, weights, field, resample_ess_ratio=0.0, rng=0)

    mean_before, _ = pf.estimate()
    pf.update(
        np.array([np.nan, np.inf, -1.0, 99.0]),
        np.array([0.0, 0.5, 1.0, 1.5]),
    )

    assert pf.weights == pytest.approx(np.array([0.9, 0.1]))
    mean_after, _ = pf.estimate()
    assert mean_after == pytest.approx(mean_before)
    assert abs(mean_after[0] - mean_before[0]) < 0.01


def test_update_multiplies_prior_by_likelihood():
    #Equal likelihoods should leave a peaked prior unchanged after normalise
    grid = make_box_occupancy(5.0, 5.0, 0.1)
    field = LikelihoodField(grid, 0.1, origin_x=0.0, origin_y=0.0)
    poses = np.array([
        [2.5, 2.5, 0.0],
        [2.5, 2.5, 0.0],
    ])
    pf = ParticleFilter(
        poses, np.array([0.9, 0.1]), field, resample_ess_ratio=0.0, rng=0)
    #Identical poses = identical likelihoods; prior must be preserved
    angles = np.linspace(-math.pi, math.pi, 36, endpoint=False)
    ranges = _raycast_box_scan(
        2.5, 2.5, 0.0, angles, 5.0, 5.0, resolution=0.1)
    pf.update(ranges, angles)
    assert pf.weights == pytest.approx(np.array([0.9, 0.1]))


def test_particle_filter_converges_on_fake_room():
    width_m, height_m, resolution = 8.0, 8.0, 0.1
    grid = make_box_occupancy(width_m, height_m, resolution)
    field = LikelihoodField(grid, resolution, origin_x=0.0, origin_y=0.0)

    true = np.array([2.0, 2.0, 0.0])
    poses, weights = create_particles(
        300, x=true[0], y=true[1], theta=true[2],
        std=(0.4, 0.4, 0.15), rng=0)
    pf = ParticleFilter(
        poses, weights, field,
        sigma_s=0.02, sigma_theta=0.01, sigma_z=0.15,
        beam_stride=1, resample_ess_ratio=0.5, rng=1)

    angles = np.linspace(-math.pi, math.pi, 36, endpoint=False)
    path = [
        (0.4, 0.0),
        (0.4, 0.0),
        (0.0, math.pi / 2.0),
        (0.4, 0.0),
        (0.4, 0.0),
        (0.0, math.pi / 2.0),
        (0.4, 0.0),
        (0.4, 0.0),
    ]

    for ds, dtheta in path:
        #Move the simulated robot without process noise
        mid = true[2] + 0.5 * dtheta
        true[0] += ds * math.cos(mid)
        true[1] += ds * math.sin(mid)
        true[2] = float(wrap_angle(true[2] + dtheta))

        pf.predict(ds, dtheta)
        ranges = _raycast_box_scan(
            true[0], true[1], true[2], angles, width_m, height_m,
            resolution=resolution)
        pf.update(ranges, angles)

    mean, _ = pf.estimate()
    assert abs(mean[0] - true[0]) < 0.35
    assert abs(mean[1] - true[1]) < 0.35
    assert abs(float(yaw_error(mean[2], true[2]))) < 0.35

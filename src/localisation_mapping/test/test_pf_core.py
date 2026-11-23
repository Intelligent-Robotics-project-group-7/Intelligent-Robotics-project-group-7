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
    create_particles,
    create_uniform_particles,
    effective_sample_size,
    normalize_weights,
    odometry_from_wheels,
    predict_odometry,
    weighted_covariance,
    weighted_mean_pose,
    wrap_angle,
    yaw_error,
)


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

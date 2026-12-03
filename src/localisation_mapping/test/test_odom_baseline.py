import math

from localisation_mapping.odom_baseline import odom_to_start_frame
import pytest


def test_at_origin_returns_start():
    result = odom_to_start_frame((2.0, 3.0, 0.4), (5.0, -1.0, 1.2), (5.0, -1.0, 1.2))
    assert result == pytest.approx((2.0, 3.0, 0.4))


def test_forward_motion_on_zero_start():
    result = odom_to_start_frame((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0))
    assert result == pytest.approx((1.0, 0.0, 0.0))


def test_start_offset_translates_motion():
    result = odom_to_start_frame((2.0, 3.0, 0.0), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0))
    assert result == pytest.approx((3.0, 3.0, 0.0))


def test_start_yaw_rotates_motion():
    result = odom_to_start_frame((0.0, 0.0, math.pi / 2), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0))
    assert result == pytest.approx((0.0, 1.0, math.pi / 2))


def test_rotated_odometry_origin_is_undone():
    # Odometry started facing +90 deg; moving 1 m along its own x is 1 m along the start heading
    result = odom_to_start_frame(
        (0.0, 0.0, 0.0), (0.0, 0.0, math.pi / 2), (0.0, 1.0, math.pi / 2))
    assert result == pytest.approx((1.0, 0.0, 0.0))


def test_yaw_is_wrapped_into_range():
    result = odom_to_start_frame((0.0, 0.0, 3.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.5))
    assert -math.pi < result[2] <= math.pi
    assert result[2] == pytest.approx(3.5 - 2 * math.pi)

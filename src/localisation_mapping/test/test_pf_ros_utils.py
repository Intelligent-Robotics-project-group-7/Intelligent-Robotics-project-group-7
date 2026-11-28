import math
from types import SimpleNamespace

import numpy as np
import pytest

from localisation_mapping.pf_ros_utils import (
    accumulate_odometry,
    likelihood_field_from_grid_msg,
    motion_above_threshold,
    occupancy_from_grid_msg,
    odometry_delta,
    quaternion_from_yaw,
    scan_to_ranges_angles,
    yaw_from_quaternion,
)


def test_yaw_quaternion_roundtrip():
    for yaw in (-2.5, -1.2, 0.0, 0.7, 2.5):
        qx, qy, qz, qw = quaternion_from_yaw(yaw)
        recovered = yaw_from_quaternion(qx, qy, qz, qw)
        assert abs(recovered - yaw) < 1e-9


def test_odometry_delta_forward_and_turn():
    ds, dtheta = odometry_delta((0.0, 0.0, 0.0), (1.0, 0.0, 0.0))
    assert abs(ds - 1.0) < 1e-9
    assert abs(dtheta) < 1e-9

    ds, dtheta = odometry_delta((0.0, 0.0, 0.0), (0.0, 0.0, 0.5))
    assert abs(ds) < 1e-9
    assert abs(dtheta - 0.5) < 1e-9


def test_small_odometry_steps_accumulate_past_threshold():
    pending_ds = 0.0
    pending_dtheta = 0.0
    min_ds = 0.01
    for _ in range(40):
        pending_ds, pending_dtheta = accumulate_odometry(
            pending_ds, pending_dtheta, 0.005, 0.0)
        if motion_above_threshold(pending_ds, pending_dtheta, min_ds, 0.01):
            break
    assert pending_ds == pytest.approx(0.01, abs=1e-9)
    assert motion_above_threshold(pending_ds, pending_dtheta, min_ds, 0.01)


def test_occupancy_from_grid_msg_unknown_as_free():
    msg = SimpleNamespace(
        info=SimpleNamespace(
            resolution=0.1,
            width=3,
            height=2,
            origin=SimpleNamespace(
                position=SimpleNamespace(x=-0.5, y=-0.5),
            ),
        ),
        data=[0, 100, -1, 50, 0, -1],
    )

    grid, resolution, origin_x, origin_y = occupancy_from_grid_msg(msg)
    assert resolution == 0.1
    assert origin_x == -0.5
    assert origin_y == -0.5
    assert grid.shape == (2, 3)
    assert grid[0, 1] == 100
    assert grid[0, 2] == 0  # unknown -> free
    assert grid[1, 0] == 50

    field = likelihood_field_from_grid_msg(msg)
    assert field.width == 3
    assert field.height == 2
    assert field.distance_at(-0.45, -0.45) >= 0.0


def test_scan_to_ranges_angles_marks_invalid():
    msg = SimpleNamespace(
        angle_min=-math.pi / 2,
        angle_increment=math.pi / 2,
        range_min=0.1,
        range_max=10.0,
        ranges=[0.05, 1.0, float('inf'), 12.0],
    )

    ranges, angles = scan_to_ranges_angles(msg, max_range=10.0)
    assert ranges.shape == (4,)
    assert angles.shape == (4,)
    assert np.isnan(ranges[0])
    assert ranges[1] == 1.0
    assert np.isnan(ranges[2])
    assert np.isnan(ranges[3])
    assert abs(angles[0] - (-math.pi / 2)) < 1e-9


@pytest.mark.parametrize('max_range, effective_limit', [(None, 3.5), (12.0, 3.5), (2.0, 2.0)])
def test_scan_respects_sensor_and_configured_range_limits(max_range, effective_limit):
    msg = SimpleNamespace(
        angle_min=0.0,
        angle_increment=0.1,
        range_min=0.1,
        range_max=3.5,
        ranges=[0.05, 0.1, effective_limit, effective_limit + 0.1, 11.0],
    )

    ranges, _ = scan_to_ranges_angles(msg, max_range=max_range)

    np.testing.assert_array_equal(ranges, [np.nan, 0.1, effective_limit, np.nan, np.nan])

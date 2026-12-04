import math

from localisation_mapping.odom_baseline import map_to_odom, odom_to_start_frame
import pytest


def compose(a, b):
    # Pose b expressed in the frame of pose a, both as (x, y, yaw)
    c = math.cos(a[2])
    s = math.sin(a[2])
    return (
        a[0] + c * b[0] - s * b[1],
        a[1] + s * b[0] + c * b[1],
        a[2] + b[2],
    )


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


def test_map_to_odom_is_identity_when_frames_agree():
    result = map_to_odom((1.0, 2.0, 0.3), (1.0, 2.0, 0.3))
    assert result == pytest.approx((0.0, 0.0, 0.0))


def test_map_to_odom_pure_translation():
    # PF says the robot is at (4, 4), odometry says (1, 0), both facing +x
    result = map_to_odom((4.0, 4.0, 0.0), (1.0, 0.0, 0.0))
    assert result == pytest.approx((3.0, 4.0, 0.0))


def test_map_to_odom_pure_rotation():
    # Odom frame rotated +90 deg: a robot at (1, 0) in odom is at (0, 1) in map
    result = map_to_odom((0.0, 1.0, math.pi / 2), (1.0, 0.0, 0.0))
    assert result == pytest.approx((0.0, 0.0, math.pi / 2))


@pytest.mark.parametrize('map_base, odom_base', [
    ((4.0, 4.0, 0.0), (1.0, 0.0, 0.0)),
    ((-2.5, 1.2, 2.9), (0.7, -3.1, -2.8)),
    ((0.3, 0.1, -1.0), (5.0, 5.0, 3.0)),
])
def test_map_to_odom_composes_back_to_map_pose(map_base, odom_base):
    transform = map_to_odom(map_base, odom_base)
    x, y, yaw = compose(transform, odom_base)
    assert (x, y) == pytest.approx(map_base[:2])
    assert math.cos(yaw) == pytest.approx(math.cos(map_base[2]))
    assert math.sin(yaw) == pytest.approx(math.sin(map_base[2]))
    assert -math.pi < transform[2] <= math.pi


def test_static_map_to_odom_reproduces_odometry_baseline():
    # A fixed map -> odom from the start pose must give the same pose as the baseline node
    start = (2.0, 3.0, 0.4)
    origin = (5.0, -1.0, 1.2)
    odom = (6.5, -0.2, 1.9)
    transform = map_to_odom(start, origin)
    x, y, yaw = compose(transform, odom)
    expected = odom_to_start_frame(start, origin, odom)
    assert (x, y) == pytest.approx(expected[:2])
    assert math.cos(yaw) == pytest.approx(math.cos(expected[2]))
    assert math.sin(yaw) == pytest.approx(math.sin(expected[2]))

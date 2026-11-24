import math
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from person_tracking import observations_from_frame
from pose_planar import estimate_pose_planar, pose_position_xy


INTRINSICS = (100., 100., 50., 50.)
BOX = (35., 10., 55., 90.)


def pose_fixture():
    joints = [(12, 42., 45., .9), (13, 50., 45., .9), (14, 41., 62., .9),
              (15, 51., 62., .9), (16, 41., 84., .9), (17, 51., 84., .9)]
    depth = np.full((100, 100), np.nan)
    for _, u, v, _ in joints:
        depth[int(v), int(u)] = 2.
    return depth, joints


def test_knee_ankle_range_and_box_bearing_use_camera_mount():
    depth, joints = pose_fixture()
    candidate = estimate_pose_planar(depth, BOX, joints, INTRINSICS)
    assert candidate['source'] == 'knee_ankle_foreground'
    assert candidate['range_xyz_m'] == pytest.approx([-.08, .46, 2.])
    xy = pose_position_xy(candidate, lambda xyz: (xyz[2] - .0596, -xyz[0], .24353 - xyz[1]))
    assert math.hypot(*xy) == pytest.approx(math.hypot(1.9404, .08))
    assert math.atan2(xy[1], xy[0]) == pytest.approx(math.atan2(.1, 1.9404))


def test_background_leg_depth_falls_back_to_hip_supported_points():
    depth, joints = pose_fixture()
    depth[84, 41] = 4.
    candidate = estimate_pose_planar(depth, BOX, joints, INTRINSICS)
    assert candidate['source'] == 'hip_anchored_body_range'
    assert candidate['range_xyz_m'][2] == pytest.approx(2.)


def test_unsupported_head_produces_no_pose_candidate():
    depth, _ = pose_fixture()
    depth[15, 45] = 1.5
    assert estimate_pose_planar(depth, BOX, [(1, 45., 15., .95)], INTRINSICS) is None


def test_pose_candidate_does_not_replace_torso_depth_used_by_tracker():
    depth, joints = pose_fixture()
    candidate = estimate_pose_planar(depth, BOX, joints, INTRINSICS)
    boxes = [{'bbox': BOX, 'score': .9}, {'bbox': BOX, 'score': .6}]
    observations = observations_from_frame(boxes, {'status': 'paired', 'estimates': [
        {'detection_index': 1, 'status': 'insufficient_depth', 'pose_planar': candidate},
    ]})
    assert observations[0].pose_planar is None
    assert observations[1].pose_planar == candidate
    assert observations[1].optical_xyz is None


def test_low_support_torso_fallback_is_only_available_in_pose_mode():
    boxes = [{'bbox': BOX, 'score': .9}]
    estimate = {'detection_index': 0, 'status': 'valid', 'xyz_m': [0., 0., 1.], 'support_fraction': .35}
    old, = observations_from_frame(boxes, {'status': 'paired', 'estimates': [estimate]})
    pose, = observations_from_frame(boxes, {'status': 'paired', 'estimates': [dict(estimate, pose_planar=None)]})
    assert old.optical_xyz is None and old.torso_fallback is None
    assert pose.optical_xyz is None
    assert pose.torso_fallback == ((0., 0., 1.), .35)

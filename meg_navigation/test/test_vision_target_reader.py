import importlib.util
import json
from math import sqrt
from types import MethodType, SimpleNamespace
import unittest
from unittest.mock import Mock

if importlib.util.find_spec('rclpy') is None:
    raise unittest.SkipTest('Source the ROS 2 environment to run vision target tests')

from geometry_msgs.msg import TransformStamped
from rclpy.clock_type import ClockType
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import LookupException

from meg_navigation.vision_target_reader import (
    VisionTargetReader,
    base_target_from_tracks,
    target_in_map,
)


OBSERVATION_NS = 9_750_000_000
NOW = Time(nanoseconds=10_250_000_000, clock_type=ClockType.ROS_TIME)


def locked_tracks():
    return {
        'state': 'LOCKED',
        'session_id': 'tracker-1',
        'stamp_ns': OBSERVATION_NS,
        'target': {
            'track_id': 3,
            'base_frame_id': 'base_link',
            'base_xyz_m': [2.0, 1.0, 3.0],
        },
    }


class VisionTargetReaderTests(unittest.TestCase):
    def test_reads_locked_base_coordinates_and_source_stamp(self):
        tracks = locked_tracks()
        for nested_stamp in (False, True):
            with self.subTest(nested_stamp=nested_stamp):
                if nested_stamp:
                    tracks['target']['stamp_ns'] = tracks.pop('stamp_ns')

                point = base_target_from_tracks(json.dumps(tracks), NOW)

                self.assertIsNotNone(point)
                self.assertEqual(point.header.frame_id, 'base_link')
                self.assertEqual(Time.from_msg(point.header.stamp).nanoseconds, OBSERVATION_NS)
                self.assertEqual((point.point.x, point.point.y, point.point.z), (2.0, 1.0, 3.0))

    def test_ignores_unlocked_or_unusable_targets(self):
        cases = {
            'lost': {'state': 'LOST'},
            'cleared': {'target': None},
            'missing_base_position': {'target': {'base_frame_id': 'base_link'}},
            'camera_frame': {
                'target': {'base_frame_id': 'camera_optical_frame', 'base_xyz_m': [2, 1, 3]},
            },
            'invalid_coordinates': {
                'target': {'base_frame_id': 'base_link', 'base_xyz_m': [2, 1, float('nan')]},
            },
        }
        for case, fields in cases.items():
            with self.subTest(case=case):
                tracks = locked_tracks()
                tracks.update(fields)
                self.assertIsNone(base_target_from_tracks(json.dumps(tracks), NOW))

    def test_ignores_malformed_payloads(self):
        for payload in ('{', '[]', 'null', '{}'):
            with self.subTest(payload=payload):
                self.assertIsNone(base_target_from_tracks(payload, NOW))

    def test_ignores_invalid_or_stale_timestamps(self):
        for stamp_ns in (None, 0, '9750000000', 8_999_999_999, NOW.nanoseconds + 1):
            with self.subTest(stamp_ns=stamp_ns):
                tracks = locked_tracks()
                tracks['stamp_ns'] = stamp_ns
                self.assertIsNone(base_target_from_tracks(json.dumps(tracks), NOW))

    def test_expires_stale_tracker_observations_even_with_fresh_source_stamp(self):
        tracks = locked_tracks()
        tracks['observation_age_s'] = 1.25
        self.assertIsNotNone(base_target_from_tracks(json.dumps(tracks), NOW))
        tracks['observation_age_s'] = 1.26
        self.assertIsNone(base_target_from_tracks(json.dumps(tracks), NOW))

    def test_snapshot_matches_both_selected_session_and_track(self):
        snapshot = json.dumps(locked_tracks())
        self.assertIsNotNone(base_target_from_tracks(snapshot, NOW, selected_key=('tracker-1', 3)))
        for selected_key in (('tracker-2', 3), ('tracker-1', 4)):
            with self.subTest(selected_key=selected_key):
                self.assertIsNone(base_target_from_tracks(snapshot, NOW, selected_key=selected_key))

    def test_selection_change_discards_pending_snapshot_and_transform(self):
        previous_snapshot = Mock()
        reader = SimpleNamespace(
            selected_key=('tracker-1', 2),
            pending_point=object(),
            snapshot_future=previous_snapshot,
            snapshot_client=Mock(),
            request_snapshot=Mock(),
        )
        reader.clear_snapshot = MethodType(VisionTargetReader.clear_snapshot, reader)
        tracks = locked_tracks()
        del tracks['stamp_ns']

        VisionTargetReader.on_tracks(reader, String(data=json.dumps(tracks)))

        self.assertEqual(reader.selected_key, ('tracker-1', 3))
        self.assertIsNone(reader.pending_point)
        self.assertIsNone(reader.snapshot_future)
        reader.snapshot_client.remove_pending_request.assert_called_once_with(previous_snapshot)
        reader.request_snapshot.assert_called_once_with()

    def test_transforms_full_base_point_at_source_time(self):
        target = base_target_from_tracks(json.dumps(locked_tracks()), NOW)
        transform = TransformStamped()
        transform.header.frame_id = 'map'
        transform.header.stamp = NOW.to_msg()
        transform.child_frame_id = 'base_link'
        transform.transform.translation.x = 10.0
        transform.transform.translation.y = -4.0
        transform.transform.translation.z = 2.0
        transform.transform.rotation.y = sqrt(0.5)
        transform.transform.rotation.w = sqrt(0.5)
        buffer = Mock()
        buffer.lookup_transform.return_value = transform

        mapped = target_in_map(target, buffer)

        buffer.lookup_transform.assert_called_once()
        target_frame, base_frame, stamp = buffer.lookup_transform.call_args.args[:3]
        self.assertEqual((target_frame, base_frame), ('map', 'base_link'))
        self.assertEqual(stamp.nanoseconds, OBSERVATION_NS)
        self.assertEqual(stamp.clock_type, ClockType.ROS_TIME)
        self.assertEqual(mapped.header.frame_id, 'map')
        self.assertEqual(mapped.header.stamp, target.header.stamp)
        self.assertAlmostEqual(mapped.point.x, 13.0)
        self.assertAlmostEqual(mapped.point.y, -3.0)
        self.assertAlmostEqual(mapped.point.z, 0.0)

    def test_transform_lookup_failure_does_not_fall_back_to_latest(self):
        target = base_target_from_tracks(json.dumps(locked_tracks()), NOW)
        buffer = Mock()
        buffer.lookup_transform.side_effect = LookupException('Measurement transform unavailable')

        with self.assertRaises(LookupException):
            target_in_map(target, buffer)

        buffer.lookup_transform.assert_called_once()

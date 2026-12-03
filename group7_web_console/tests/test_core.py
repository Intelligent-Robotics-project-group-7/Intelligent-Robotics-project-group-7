"""ZH: 检查地图朝向、目标帧和时钟重置；不代替 ROS 联调。
EN: Check map orientation, target frames and clock resets, not live ROS integration.
"""
import math
from pathlib import Path
import struct
import sys
import unittest
from unittest.mock import patch
from types import SimpleNamespace as NS
import zlib

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from core import MonitorState, png_grid, yaw_of


class CoreTests(unittest.TestCase):
    def test_png_flips_rows_and_preserves_unknown_free_occupied(self):
        image = png_grid(2, 2, [0, 100, -1, 50])
        self.assertEqual(image[:8], b'\x89PNG\r\n\x1a\n')
        offset, compressed = 8, b''
        while offset < len(image):
            length = struct.unpack('!I', image[offset:offset+4])[0]
            kind, payload = image[offset+4:offset+8], image[offset+8:offset+8+length]
            crc = struct.unpack('!I', image[offset+8+length:offset+12+length])[0]
            self.assertEqual(crc, zlib.crc32(kind+payload))
            if kind == b'IDAT':
                compressed += payload
            offset += length+12
        self.assertEqual(zlib.decompress(compressed), bytes([0, 130, round(244-50*213/100), 0, 244, 31]))

    def test_reject_malformed_and_oversized_maps(self):
        for width, height, data in [(2, 2, [0]), (0, 1, []), (1, 1, [101]), (1, 1, [-2]), (4_000_001, 1, [])]:
            with self.assertRaises(ValueError):
                png_grid(width, height, data)

    def test_quaternion_normalization(self):
        q = NS(x=0, y=0, z=math.sqrt(2), w=math.sqrt(2))
        self.assertAlmostEqual(yaw_of(q), math.pi/2)
        with self.assertRaises(ValueError):
            yaw_of(NS(x=0, y=0, z=0, w=0))

    def test_target_requires_matching_frame_and_finite_xyz(self):
        state = MonitorState()
        target = {'frame_id': 'maze', 'x': 1, 'y': 2, 'z': .9, 'stamp': {'sec': 1, 'nanosec': 0}}
        self.assertFalse(state.set_target(target, 'test'))
        target['frame_id'] = 'map'
        self.assertTrue(state.set_target(target, 'test'))
        target['x'] = float('nan')
        self.assertFalse(state.set_target(target, 'test'))
        self.assertEqual(state.snapshot()['target']['x'], 1)

    def test_repeat_target_preserves_original_stamp_and_deduplicates(self):
        state = MonitorState()
        target = {'frame_id': 'map', 'x': 1, 'y': 2, 'z': .9, 'stamp': {'sec': 10, 'nanosec': 0}}
        state.tick(20)
        state.set_target(target, 'test')
        state.set_target(target, 'test')
        snap = state.snapshot()
        self.assertEqual(snap['target']['measurement_age_ros_s'], 10)
        self.assertEqual(len(snap['events']), 1)

    def test_clock_rewind_clears_old_map_target_and_alert(self):
        state = MonitorState()
        state.tick(100)
        state.map, state.target, state.alert, state.image = {}, {}, {}, b'old'
        state.tick(0)
        snap = state.snapshot()
        self.assertIsNone(snap['map'])
        self.assertIsNone(snap['target'])
        self.assertIsNone(snap['alert'])
        self.assertEqual(state.image, b'')
        self.assertEqual(snap['session'], 1)

    def test_same_tf_not_new_measurement_and_stale_pose_unavailable(self):
        state = MonitorState()
        pose = {'x': 1, 'y': 2, 'z': 0, 'yaw': 0, 'stamp': {'sec': 10, 'nanosec': 0}}
        state.tick(10)
        with patch('core.time.monotonic', return_value=100):
            state.update_robot(pose)
        with patch('core.time.monotonic', return_value=120):
            state.update_robot(pose)
            self.assertEqual(state.snapshot()['robot']['receipt_age_wall_s'], 20)
        state.tick(20)
        self.assertFalse(state.snapshot()['robot']['available'])


if __name__ == '__main__':
    unittest.main()

"""ZH: 离线验证启动顺序所需的数据条件。 EN: Offline checks of startup readiness conditions."""
from pathlib import Path
import tempfile
import unittest

from group7_bringup.policy import Readiness, boolean, fallback_needed, positive, workspace_path, world_path


class PolicyTests(unittest.TestCase):
    def ready(self, vision=True):
        state = Readiness()
        state.clock(9_000_000_000, 99.)
        state.clock(10_000_000_000, 100.)
        for name in ('odom', 'scan', 'rgb', 'depth', 'camera_info', 'tracks'):
            state.record(name, 10_000_000_000, 100.)
        state.has_map = state.pose_available = state.navigation_action_ready = True
        state.nav_active.update(('controller_server', 'planner_server', 'bt_navigator'))
        state.auto_target_connected = vision
        return state

    def test_mission_waits_for_vision_and_handoff(self):
        state = self.ready(False)
        self.assertIn('auto_rescue_target handoff', state.missing('mission', 100.))
        state.auto_target_connected = True
        self.assertEqual(state.missing('mission', 100.), [])

    def test_sim_gate_does_not_require_map_or_vision(self):
        state = self.ready(False)
        state.has_map = state.pose_available = False
        state.nav_active.clear()
        self.assertEqual(state.missing('sim', 100.), [])

    def test_stale_data_or_stalled_clock_blocks_startup(self):
        state = self.ready()
        self.assertTrue(state.missing('mission', 116.))
        state.clock(14_000_000_000, 100.)
        self.assertIn('/odom', state.missing('mission', 100.))

    def test_static_clock_message_is_not_clock_advancement(self):
        state = Readiness()
        state.clock(10, 100.)
        state.clock(10, 101.)
        self.assertIn('advancing /clock', state.missing('sim', 101.))

    def test_clock_reset_discards_prior_sensor_and_map_readiness(self):
        state = self.ready()
        state.clock(0, 101.)
        self.assertFalse(state.has_map)
        self.assertEqual(state.samples, {})
        self.assertIn('/scan', state.missing('sim', 101.))

    def test_future_sensor_stamp_is_not_fresh(self):
        state = self.ready()
        state.record('scan', 20_000_000_000, 100.)
        self.assertIn('/scan', state.missing('sim', 100.))

    def test_inactive_nav2_or_unavailable_action_blocks_mission(self):
        state = self.ready()
        state.nav_active.remove('controller_server')
        state.navigation_action_ready = False
        missing = state.missing('mission', 100.)
        self.assertIn('controller_server active', missing)
        self.assertIn('/navigate_to_pose action', missing)

    def test_no_fallback_bridge_when_ros_scan_publisher_already_exists(self):
        state = self.ready()
        self.assertFalse(fallback_needed(state, 100., 70., 1, True))
        self.assertTrue(fallback_needed(state, 100., 70., 0, True))

    def test_fallback_requires_gazebo_lidar_base_readiness_and_grace(self):
        state = self.ready()
        self.assertFalse(fallback_needed(state, 100., 99., 0, True))
        self.assertFalse(fallback_needed(state, 100., 70., 0, False))
        state.samples.pop('odom')
        self.assertFalse(fallback_needed(state, 100., 70., 0, True))

    def test_optional_nonvision_mission_ignores_vision_only_when_explicit(self):
        state = self.ready(False)
        for name in ('rgb', 'depth', 'camera_info', 'tracks'):
            state.samples.pop(name)
        self.assertEqual(state.missing('mission', 100., require_vision=False), [])

    def test_invalid_boolean_and_nonfinite_timeout_are_rejected(self):
        for number in ('nan', 'inf', '0', '-1'):
            with self.assertRaises(ValueError):
                positive(number)
        with self.assertRaises(ValueError):
            boolean('yes')

    def test_world_filename_and_world_name_are_distinct(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            (root / 'src').mkdir()
            (root / 'cyclonedds_group7.xml').write_text('<CycloneDDS/>')
            world = root / 'different_filename.sdf'
            world.write_text('<sdf version="1.8"><world name="group7_test"/></sdf>')
            path, name = world_path(workspace_path(root), str(world))
            self.assertEqual(name, 'group7_test')
            self.assertEqual(path.name, 'different_filename.sdf')


if __name__ == '__main__':
    unittest.main()

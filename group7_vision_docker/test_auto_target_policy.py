"""ZH: 离线验证自动确认策略，不启动 ROS 或仿真。
EN: Verify automatic confirmation offline without ROS or simulation.
"""

import unittest

from auto_target_policy import ConfirmationGate, observation_is_fresh, select_candidate


def frame(*tracks):
    return {"session_id": "test-session", "state": "IDLE", "selected_id": None,
            "tracks": list(tracks)}


def track(identifier=29, **changes):
    result = {"track_id": identifier, "confirmed": True,
              "score": 0.89, "optical_xyz_m": [-0.43, -0.67, 2.37]}
    result.update(changes)
    return result


class PolicyTests(unittest.TestCase):
    def test_idle_tracker_does_not_require_manual_selection(self):
        candidate, reason = select_candidate(frame(track()))
        self.assertEqual(candidate["key"], ("test-session", 29))
        self.assertEqual(reason, "candidate")

    def test_rejects_ambiguous_and_invalid_candidates(self):
        for message in (frame(), frame(track(1), track(2)),
                        frame(track(confirmed=False)), frame(track(score=0.3)),
                        frame(track(optical_xyz_m=None)),
                        frame(track(optical_xyz_m=[0, 0, -1])),
                        frame(track(optical_xyz_m=[float("nan"), 0, 1]))):
            self.assertIsNone(select_candidate(message)[0])

    def test_confirms_five_stable_frames_with_median(self):
        gate = ConfirmationGate()
        for index, x in enumerate((1.0, 1.1, 0.9, 1.05, 1.02)):
            result = gate.observe(("session", 1), 1_000_000_000 + index * 200_000_000,
                                  (x, 2.0, 0.9))
            if index < 4:
                self.assertIsNone(result)
        self.assertEqual(result.xyz, (1.02, 2.0, 0.9))
        self.assertEqual(result.stamp_ns, 1_800_000_000)

    def test_duplicate_and_out_of_order_frames_do_not_confirm(self):
        gate = ConfirmationGate()
        for stamp in (1_000_000_000, 1_000_000_000, 900_000_000, 1_000_000_000):
            self.assertIsNone(gate.observe(("s", 1), stamp, (1, 2, 0)))
        self.assertEqual(len(gate.samples), 1)

    def test_frame_count_alone_is_not_sufficient(self):
        gate = ConfirmationGate()
        for index in range(5):
            self.assertIsNone(gate.observe(("s", 1), 1_000_000_000 + index * 10_000_000,
                                           (1, 2, 0)))
        self.assertIsNotNone(gate.observe(("s", 1), 1_600_000_000, (1, 2, 0)))

    def test_position_jump_restarts_confirmation(self):
        gate = ConfirmationGate()
        gate.observe(("s", 1), 1_000_000_000, (1, 2, 0))
        gate.observe(("s", 1), 1_200_000_000, (1, 2, 0))
        self.assertIsNone(gate.observe(("s", 1), 1_400_000_000, (3, 2, 0)))
        self.assertEqual(len(gate.samples), 1)

    def test_identity_or_long_gap_restarts_confirmation(self):
        gate = ConfirmationGate()
        gate.observe(("s", 1), 1_000_000_000, (1, 2, 0))
        gate.observe(("s", 2), 1_200_000_000, (1, 2, 0))
        self.assertEqual(len(gate.samples), 1)
        gate.observe(("new-session", 2), 1_400_000_000, (1, 2, 0))
        self.assertEqual(len(gate.samples), 1)
        gate.observe(("new-session", 2), 3_000_000_000, (1, 2, 0))
        self.assertEqual(len(gate.samples), 1)

    def test_ros_time_freshness_rejects_stale_future_and_zero(self):
        self.assertTrue(observation_is_fresh(1_500_000_000, 2_000_000_000))
        self.assertFalse(observation_is_fresh(500_000_000, 2_000_000_000))
        self.assertFalse(observation_is_fresh(3_000_000_000, 2_000_000_000))
        self.assertFalse(observation_is_fresh(0, 2_000_000_000))

    def test_confirmed_stationary_record_keeps_original_time(self):
        gate = ConfirmationGate()
        for index in range(5):
            gate.observe(("s", 1), 1_000_000_000 + index * 200_000_000, (1, 2, 0.9))
        original = gate.target
        gate.reset()
        self.assertIs(gate.observe(("s", 99), 9_000_000_000, (8, 8, 0)), original)
        self.assertEqual(original.stamp_ns, 1_800_000_000)


if __name__ == "__main__":
    unittest.main()

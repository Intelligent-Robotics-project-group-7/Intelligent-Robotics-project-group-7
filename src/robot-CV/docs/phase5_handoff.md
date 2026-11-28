# Phase 5 Target Handoff Test

Tested revision: `robot-CV` at `930b8b08e562c28eaef5d32e3bce13e06d14dee3`. The tests ran in the existing ROS 2 Jazzy and Gazebo simulation container with isolated networking. The checkout remained unchanged.

## Results

| Test | Observed result |
| --- | --- |
| Existing perception tests | 13 passed. |
| Timestamped map transform | The probe selected the transform at the observation time. The same base point mapped to `(9.5, -1.0, 0.2)` at the earlier stamp and `(12.5, -1.0, 0.2)` at the later stamp. |
| Missing depth, occlusion, and missing transform | The probe cleared its local target and published no new `/rescue_target` message in each case. |
| Stale target and mock navigation | Duplicate and out-of-order observations left the deadline unchanged. The probe withdrew its target after 0.510 s, and the test driver obtained the mock action's canceled result 0.004 s later. |
| Live Gazebo handoff | The torso-occlusion run produced 60 frames. Tracking held the correct target for all 58 locked frames, with base coordinates available on 56. The mock navigation subscriber received the first 10 eligible `PointStamped` messages on `/rescue_target`. Each message matched the fixture transform and retained the source timestamp. |
| Tracker behavior after a source timestamp rollback | The current tracker discarded four lower timestamps and kept the last pre-reset stamp. Its watchdog cleared the lock. The input stream must exceed the old timestamp or the tracker must restart before new frames are accepted. |

The live case reused Gazebo for person detection, depth, and tracking. A known map transform in the test probe exercised the `base_link` to `map` handoff. Cancellation ran against a mock `NavigateToPose` action in a separate test. The graph recorded zero `cmd_vel` topics. Team SLAM-to-vision timing, the navigation mission node, and motion remain to be tested together.

## Reproduction

From `src/robot-CV` on the Linux simulation host, copy the probes to a temporary directory and export the tested revision. Set `installed_workspace` to the absolute path of an installed TurtleBot 4 workspace containing `research_ws` and `downloads/phase2` with the YOLO26s model.

```bash
installed_workspace=/path/to/installed/turtlebot4-workspace
test_dir=$(mktemp -d)
cp evidence/phase5_handoff/phase5_*_probe.py evidence/phase5_handoff/run_phase5_handoff.sh "$test_dir/"
git -C ../.. archive --format=tar 930b8b08e562c28eaef5d32e3bce13e06d14dee3 \
  scripts tests launch config worlds > "$test_dir/branch.tar"
(
  cd "$test_dir"
  bash run_phase5_handoff.sh "$installed_workspace" &&
    bash scripts/run_env.sh python3 phase5_tracker_clock_probe.py
)
```

[Mock probe log](../evidence/phase5_handoff/mock_probe.log) · [Gazebo case log](../evidence/phase5_handoff/gazebo_case.log) · [Gazebo frame records](../evidence/phase5_handoff/frames.json) · [Clock rollback log](../evidence/phase5_handoff/tracker_clock_probe.log)

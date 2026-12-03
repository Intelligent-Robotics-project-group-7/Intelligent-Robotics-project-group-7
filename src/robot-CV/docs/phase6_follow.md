# Phase 6 Low-Speed Following in Gazebo

The test runs YOLO26s, the existing RGB-D estimator and target tracker, and a live Nav2 planner and controller with a moving TurtleBot 4 in Gazebo Harmonic. The test starts with one virtual person 2 m ahead. It selects the confirmed track, explicitly arms following, advances the person along a straight line, and moves the person out of view while the robot is driving.

## Run the test

After installing the perception environment from `src/robot-CV`, run these commands from the root of the team checkout:

```bash
cd src/robot-CV
bash scripts/setup_person_models.sh yolo26s
bash scripts/run_phase6_follow.sh
```

The runner creates a network-isolated ROS 2 Jazzy container. It writes the run log, motion metrics, RGB-D observation trace, and MCAP bag under `downloads/phase6/`. The offline bag replay checks that the recorded velocity remained within its limits and stayed at zero after target loss.

## Control and stop behavior

- Use the selected track's valid 3D position and transform it from `base_link` to `map` at the observation timestamp. Send updates to Nav2's `GoalUpdater`. The Nav2 follow tree truncates the planned path 1.50 m from the person.
- Limit forward speed to 0.10 m/s and angular speed to 0.45 rad/s on the Gazebo command topic. Require a fresh LiDAR scan with at least 0.42 m radial clearance. Require explicit arming after a lost lock.
- A missing depth or TF result inhibits motion immediately. A short gap can recover while the same person remains locked. Velocity goes to zero after 1.25 wall-clock seconds without valid geometry, and the navigation goal is canceled after 2.25 s. A lost or changed lock cancels immediately. The follower allows at most 0.50 simulated seconds of image age when accepting a target. This launch uses the longer tracker timeout and depth pairing window needed by CPU rendering.
- The flat test world uses a fixed occupancy map and simulated wheel odometry. The robot model retains RGB-D and navigation LiDAR. Its auxiliary IR and cliff GPU sensors are omitted from this CPU test fixture. The simulated target has no collision geometry.

## Pass criteria

The robot travels at least 0.50 m while the target advances for at least 15 simulation seconds. The final following gap is within 0.35 m of the 1.50 m goal. The operator must see a canceled Nav2 goal, zero velocity commands within 0.20 s of the stop status, and less than 0.12 m of robot displacement after the loss injection.

## Observed results

Two runs on the standalone `robot-CV` branch and a run of the `main` integration passed on 30 November 2026 in the project's ROS 2 Jazzy and Gazebo Harmonic image with YOLO26s on CPU. The model pose published by Gazebo supplied robot displacement. Simulated odometry supplied the stop-velocity check.

| Measurement | First branch run | Repeat branch run | Main integration |
| --- | ---: | ---: | ---: |
| Virtual person's forward travel | 0.817 m | 0.817 m | 0.817 m |
| Robot travel before loss | 1.108 m | 1.104 m | 1.110 m |
| Following gap just before loss | 1.707 m | 1.724 m | 1.720 m |
| Following-gap RMSE against the 1.50 m setpoint | 0.290 m | 0.291 m | 0.291 m |
| Peak forward command | 0.100 m/s | 0.100 m/s | 0.100 m/s |
| Loss injection to odometry stop confirmation, including goal cancellation | 0.576 s wall clock | 0.597 s wall clock | 0.479 s wall clock |
| Stop status to first observed zero command | 0.003 s wall clock | 0.001 s wall clock | 0.005 s wall clock |
| Robot displacement after loss injection | 0.019 m | 0.010 m | 0.016 m |

Nav2 canceled the active goal in all three runs. Each offline bag replay found 73 distinct target updates and no nonzero command after the stop-status settling window. The standalone branch passed 24 regression tests in Jazzy, and the main integration passed its 19-test suite. The tests cover velocity clamping, expired commands, target silence, a missing depth frame, lost lock, and a simulated close LiDAR return.

The main integration probe moves the virtual person through the ROS–Gazebo pose service and measures robot travel on the bridged Gazebo pose topic.

See the [live test report](../evidence/phase6_follow/follow_report.json) and [bag replay report](../evidence/phase6_follow/replay_report.json).

The moving trial uses the controlled Phase 6 world. Mapping, navigation, and perception integration in the team's maze remain a separate test.

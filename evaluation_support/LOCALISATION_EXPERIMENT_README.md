# Known-Map Localisation Comparison: R1

This publication contains the completed R1 experiment and the ROS packages needed to inspect, score and manually reproduce its fixed-waypoint protocol. It is separate from the unknown-environment rescue application.

## Included records

`experiments/R1/results` contains 15 measured trials: five each for A (SLAM Toolbox localisation), B (custom LiDAR PF) and C (wheel odometry). All three configurations actually supplied the localisation transform used by Nav2. LiDAR remained available for obstacle avoidance in arm C.

The four ordered map-frame waypoints and final headings are in `experiments/R1/config/waypoints.yaml`. Each trial starts from a fresh simulation and known initial pose. A fixed preparation-time world-to-map registration is used without per-waypoint or post-undock realignment. Initial absolute registration error is excluded from these tracking results.

The occupancy grid and serialised SLAM graph were saved during the same mapping session. Their original manifests and hashes are included in `experiments/R1/assets`. The final graph, map and world resources are provided; intermediate mapping checkpoints are not part of this release.

## Results

Values below are means plus/minus sample standard deviations over five independent trials. RMSE rows average per-trial RMSE values.

| Metric | A: SLAM Toolbox | B: LiDAR PF | C: Odometry-only |
|---|---:|---:|---:|
| Position RMSE, m | 0.0103 +/- 0.0016 | 0.0302 +/- 0.0057 | 0.8894 +/- 0.0939 |
| Heading RMSE, degrees | 1.15 +/- 0.21 | 0.21 +/- 0.13 | 20.85 +/- 0.72 |
| Navigation simulation time, s | 388.01 +/- 7.17 | 414.88 +/- 48.83 | 497.45 +/- 146.34 |
| Navigation wall-clock time, s | 452.93 +/- 13.16 | 490.92 +/- 50.63 | 569.25 +/- 175.51 |
| Ground-truth distance, m | 10.261 +/- 0.035 | 10.320 +/- 0.137 | 10.839 +/- 0.796 |
| Final return position error, m | 0.0899 +/- 0.0042 | 0.1253 +/- 0.0307 | 0.8659 +/- 0.0192 |
| Final return heading error, degrees | 11.80 +/- 0.66 | 10.77 +/- 0.34 | 41.81 +/- 0.25 |
| Nav2-reported complete routes | 5/5 | 5/5 | 5/5 |
| Ground-truth-verified returns | 5/5 | 5/5 | 0/5 |

True-return limits are 0.20 m and 15 degrees. Reported Nav2 success and accurate physical return are distinct outcomes. No bumper-contact episodes were recorded in these trials; this is not exhaustive evidence about every possible body contact. Findings apply to this simulated route and known-initial-pose condition.

Start inspection with `results/report/per_trial_results.csv`, `summary.json`, `trajectories.png`, `position_errors.png` and `heading_errors.png`. Individual trial folders retain raw `poses.csv`, action events, timing, TF-source audits, metrics and configuration snapshots. Pilots are not included in the measured count.

Final coverage is based on the union of valid paired-sample support intervals. Earlier fixed-bin jitter flags were reviewed; raw pose and action records were not changed. `experiments/R1/provenance` retains R1-specific prior metrics and review information. All 15 trials pass the final validity checks.

## Source components

| Component | Purpose |
|---|---|
| `src/group7_localisation_eval` | PF-to-Nav2 TF authority, ROS logger, sequential waypoint experiment and offline scores |
| `src/group7_tf_audit` | Live TF publisher attribution |
| `experiments/R1/config` | Original frozen navigation, estimator and waypoint settings |
| `experiments/R1/assets` | Final map, graph, world, mesh and registration |
| `evaluation_support/patches` | Compatibility changes used on the original VM |

Interactive remote-control helpers, unattended campaign schedulers and autonomous map-driving utilities are intentionally not distributed. The retained waypoint runner is the experiment's standard ROS action client: it sends the fixed goals and waits for each result. It does not accept commands from a chat service or launch additional experimental campaigns.

## Inspect or rescore without driving a robot

Use a copied data directory for rescoring because the scoring program writes derived metrics. Keep the supplied raw records and original report unchanged.

```bash
source /opt/ros/jazzy/setup.bash
export RELEASE_ROOT=/absolute/path/to/this/checkout
export PYTHONPATH="$RELEASE_ROOT/src/group7_localisation_eval:$RELEASE_ROOT/src/localisation_mapping:$PYTHONPATH"

cp -a "$RELEASE_ROOT/experiments/R1" "$HOME/R1_analysis_copy"
python3 -m group7_localisation_eval.scoring --root "$HOME/R1_analysis_copy"
```

The original raw-trial manifests identify the recorded source revision and tool hashes. Some referenced preparation/orchestration tools are deliberately omitted from this publication; their historical names or hashes are provenance, not executable scripts included here.

## Manual live reproduction

Follow `DEPLOYMENT.md` first. Reproduction requires Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, TurtleBot4 Standard, Nav2, the matching saved map/graph and a clean experiment environment. Historical YAML paths must be rebased only in a new copy. Do not edit archived trial snapshots or regenerate the shared map and call it the original experiment.

Launch the simulator, native robot, clock/scan interfaces, selected localisation, TF audit, logger and Nav2 in separate terminals. Use the same environment in each terminal. Run only one estimator authority and one waypoint client. Do not run rescue, frontier exploration, teleoperation or another goal sender concurrently.

The selected estimator is started with:

```bash
ros2 launch group7_localisation_eval localisation.launch.py \
  root:="$REPRO_ROOT" mode:=A pf_seed:=2026120601
```

Use `mode:=B` or `mode:=C` for the other arms. Chassis `odom -> base_link` and sensor transforms remain native. The common map server is used for navigation in all arms.

Start TF auditing and the logger before undocking:

```bash
ros2 run group7_tf_audit tf_authority_audit --ros-args -p use_sim_time:=true
```

```bash
ros2 run group7_localisation_eval eval_logger \
  --config "$REPRO_ROOT/config/experiment.yaml" \
  --output "$RUN_DIR" --group A --trial "$TRIAL_ID"
```

Launch the common navigation stack:

```bash
ros2 launch group7_localisation_eval navigation_eval.launch.py \
  params_file:="$REPRO_ROOT/config/nav2.yaml"
```

It starts with automatic activation disabled. Configure its seven nodes sequentially, then ask the native lifecycle manager to activate and supervise them:

```bash
for node in controller_server smoother_server planner_server behavior_server \
            bt_navigator velocity_smoother collision_monitor; do
  ros2 lifecycle set "/$node" configure || break
done
ros2 service call /lifecycle_manager_navigation/manage_nodes \
  nav2_msgs/srv/ManageLifecycleNodes '{command: 2}'
```

Verify that all nodes are active, clock and sensor timestamps advance, the expected TF authority is valid, and initial alignment passes. Then start the fixed-waypoint program once:

```bash
ros2 run group7_localisation_eval fixed_waypoints \
  --config "$REPRO_ROOT/config/experiment.yaml" \
  --waypoints "$REPRO_ROOT/config/waypoints.yaml" \
  --output "$RUN_DIR" --group A --trial "$TRIAL_ID"
```

Use the matching group in both the logger and waypoint program. The runner performs the declared initial checks and common undock procedure, then waits for each `NavigateToPose` result. A rejected, aborted, cancelled or timed-out goal terminates the attempt; there are no waypoint retries or skipped points. PF seeds are fixed as `2026120600 + repetition number`.

Navigation timing begins with the first waypoint after undocking. Initialisation and undocking durations are separate. Failed-run elapsed time is not combined with successful-route completion time. Stop nodes normally after each attempt, retain failures, and reset all state before the next independent run. Manual reproduction on a new host requires its own successful pilot and runtime audit before the resulting data can be treated as comparable.

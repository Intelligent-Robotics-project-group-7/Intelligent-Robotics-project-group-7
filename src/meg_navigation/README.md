# TurtleBot 4 Search and Rescue Navigation

**Owner:** Ge Mei

**Deliverable:** [`meg_navigation/`](./) - ROS 2 Jazzy navigation package

This package selects exploration goals in an initially unknown, flat indoor environment, checks route reachability, and sends goals to Nav2. The integrated default is to cancel exploration when a valid person target arrives, verify that the robot has stopped, publish an alert, and hold for operator instructions. Optional approach and return behaviours are also available. Person detection, camera-coordinate calculation, SLAM, and the simulation world are supplied by other modules.

> **Integration guide:** Use the repository [README](../../README.md) and the [rescue experiment guide](../../evaluation_support/RESCUE_EXPERIMENT_README.md) for the integrated TurtleBot4 Standard setup, target handoff, timing and saved results. Section 6 retains the original module-level test history; those earlier checks are distinct from later integrated rescue trials and known-map localisation experiments.

## 1. Components and files

| File | Purpose |
| --- | --- |
| [`grid.py`](meg_navigation/grid.py) | A* reachability checks, frontier selection, and safe approach-pose selection on an occupancy grid. |
| [`mission.py`](meg_navigation/mission.py) | Manages mission state; receives map, target and recording acknowledgement; sends exploration, approach and return goals to Nav2. |
| [`nav2_tb4_astar.yaml`](config/nav2_tb4_astar.yaml) | TurtleBot 4 Nav2 parameters; sets `SmacPlanner2D` (A*) as the global planner. |
| [`navigation.launch.py`](launch/navigation.launch.py) | Starts TurtleBot 4 Nav2 and this package's mission node. |
| [`test_grid.py`](test/test_grid.py) | Unit tests for grid routes, frontiers, and approach poses. |

A* in `grid.py` filters candidate goals. Nav2's `SmacPlanner2D` computes the global path used by the robot; the Nav2 controller handles local obstacle response and velocity commands. The mission node does not publish `/cmd_vel` directly. The standalone DWA script is a separate component, not the MPPI controller selected by the integrated Nav2 configuration.

## 2. Mission workflow

1. Wait for a usable `/map`, active Nav2, and the robot pose in `map`; if `/dock_status` reports docking, call the undock action, then record the return pose.
2. With no person target, choose reachable frontiers between known free and unknown space, check reachability with A*, and pass goals to Nav2.
3. Accept the first finite `/rescue_target` in `map`, finish search timing, cancel the active navigation goal, and enter `TARGET_STOPPING`.
4. Confirm a stop using fresh `/odom` samples and the configured speed and settling thresholds. Enter `TARGET_HOLD`, publish the alert, and wait for an operator command. The default `target_response` is `hold`; detecting a target does not automatically initiate an approach or return.
5. On an accepted approach request, choose a safe reachable stopping pose near the target; the default stopping distance is `0.8 m`. Setting `target_response:=approach` starts this behaviour automatically after stop confirmation. If configured, successful approach waits for `/rescue_recorded=true` before returning.
6. An accepted return request navigates to the captured base pose. `DONE` means Nav2 reported return success; `FAILED` includes a terminal failure reason. A return status alone does not establish ground-truth return accuracy.

Each mission accepts only the first valid person target; later target updates are ignored. This package generates exploration goals, so perception does not need to send intermediate waypoints.

## 3. ROS 2 interface contract

| Direction | Name | Type | Provider and requirement |
| --- | --- | --- | --- |
| Input | `/map` | `nav_msgs/msg/OccupancyGrid` | Mapping publishes an updated 2D occupancy grid. |
| Input | TF `map → base_link` | TF transform | Localisation or SLAM provides the robot pose in the map frame. |
| Input | `/dock_status` | `irobot_create_msgs/msg/DockStatus` | TurtleBot 4 reports docking state; required by default. |
| Input | `/rescue_target` | `geometry_msgs/msg/PointStamped` | The perception integration publishes a person location; `header.frame_id` must be `map`, and `point.x/y` must be finite. |
| Input | `/rescue_recorded` | `std_msgs/msg/Bool` | A recorder publishes `true` after saving information. Used by the acknowledgement-gated approach/return workflow; acknowledgement alone does not release default operator hold. |
| Input | `/odom` | `nav_msgs/msg/Odometry` | Fresh body velocity samples are required for stop confirmation. |
| Output | `/meg_navigation/status` | `std_msgs/msg/String` | Status text; terminal states begin with `DONE:` or `FAILED:`. |
| Output | `/meg_navigation/alert` | `std_msgs/msg/String` | JSON target coordinates and stop, recording, approach and return flags. Reliable, transient-local, depth 1; the retained alert is available while the publisher is alive. |
| Service | `/meg_navigation/approach_target` | `std_srvs/srv/Trigger` | Requests a safe approach from a confirmed `TARGET_HOLD`. Acceptance is not completion. |
| Service | `/meg_navigation/return_to_base` | `std_srvs/srv/Trigger` | Requests return from an eligible hold or recording-wait state with a captured base pose. |
| Action client | `navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Sends exploration, approach, and return poses to Nav2. |
| Action client | `undock` | `irobot_create_msgs/action/Undock` | Requests undocking when the robot is docked. |

The integrated perception handoff is [`auto_rescue_target.py`](../../group7_vision_docker/auto_rescue_target.py). It selects a stable person estimate, transforms it through TF into `map`, and publishes `/perception/people/target_map`. Enable `publish_to_mission:=true` to also publish `/rescue_target`; the adapter defaults to monitoring only. A camera-frame estimate or an older `PoseArray` in an assumed frame cannot be substituted directly for a map-frame `PointStamped`. See the integration guide for starting the vision and handoff processes.

## 4. Environment and build

The original module checks used Ubuntu, ROS 2 Jazzy, Gazebo Harmonic, and a simulated TurtleBot 4 Lite. The integrated rescue setup uses TurtleBot4 Standard. Runtime also needs TurtleBot 4 Navigation, Nav2, the robot simulation or hardware stack, mapping/localisation, and the input interfaces above. Package dependencies are declared in [`package.xml`](package.xml).

From a fresh checkout of the team repository, build `src/meg_navigation/` from the repository root. Authenticate with a GitHub account that has repository access if required.

```bash
git clone --branch main --single-branch \
  https://github.com/Intelligent-Robotics-project-group-7/Intelligent-Robotics-project-group-7.git meg-nav
cd meg-nav
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src/meg_navigation --ignore-src --rosdistro jazzy -r -y
colcon build --symlink-install --base-paths src/meg_navigation --packages-select meg_navigation
source install/setup.bash
```

`rosdep` requires configured package sources and installation privileges. A successful build only establishes that the package can be installed; the complete mission also depends on simulation, map, TF, perception, and recording components.

## 5. Launch and checks

Start the robot simulation or hardware stack and mapping/localisation first; confirm `/map` and `map → base_link` are available. Then launch this package in a terminal where `install/setup.bash` has been sourced. This launch starts Nav2; avoid a second Nav2 stack or duplicate `map → odom` publishers.

```bash
ros2 launch meg_navigation navigation.launch.py
```

Defaults use simulation time and operator hold after target detection. `start_mission:=false` starts Nav2 only, allowing the mission to be started separately with explicit parameters. `use_sim_time:=false` is available for hardware, but hardware deployment has not been verified. `require_recording_ack:=false` bypasses acknowledgement in the approach/return workflow; it does not disable `TARGET_HOLD` or verify that data have been saved.

For the manual integrated launch sequence, first start Nav2 with `start_mission:=false`, start the vision handoff, then run the mission separately. Do not start a second mission instance:

```bash
ros2 run meg_navigation rescue_mission --ros-args \
  -p use_sim_time:=true \
  -p target_response:=hold \
  -p goal_timeout_s:=600.0 \
  -p mission_timeout_s:=3600.0 \
  -p require_recording_ack:=true
```

The example overrides the code defaults of `120.0` wall seconds per goal and `900.0` wall seconds per mission. Mission execution timeouts exclude operator hold. These timeout values are separate from the simulation-time search metric.

```bash
# Check in another ROS-sourced terminal
ros2 topic echo /meg_navigation/status
ros2 topic info /map
ros2 run tf2_ros tf2_echo map base_link
```

With map, TF, dock state and Nav2 available, status should advance into exploration. After a valid target, `TARGET_HOLD:` confirms the stop-and-alert stage; it does not mean that return has completed. `DONE:` appears only after a successful return action. If the mission remains in readiness, check the map, Nav2 lifecycle state, dock status and TF first.

Inspect the retained alert or request an operator action from another ROS-sourced terminal:

```bash
ros2 topic echo /meg_navigation/alert std_msgs/msg/String \
  --field data --once --full-length \
  --qos-durability transient_local --qos-reliability reliable --qos-depth 1

# Optional: approach after a confirmed stop.
ros2 service call /meg_navigation/approach_target std_srvs/srv/Trigger '{}'

# Optional alternative: return to the captured base pose.
ros2 service call /meg_navigation/return_to_base std_srvs/srv/Trigger '{}'
```

The two services request alternative operator actions; do not issue both as a startup sequence. Check their responses and follow `/meg_navigation/status` for completion.

On acceptance of the first valid target, `SEARCH_RESULT` reports `search_sim_s`, `search_wall_s`, `target_x` and `target_y`. Search timing starts on entering exploration and excludes initialisation and undocking. With `use_sim_time:=true`, simulation time comes from `/clock`; wall time is elapsed real time. Keep the mission log and the final alert as separate evidence of discovery and stop/recording outcomes. Follow the rescue experiment guide for per-run result directories and data-saving commands. Known-map waypoint completion time is a different metric.

## 6. Original module-level verification

| Scenario | Observed result | Boundary |
| --- | --- | --- |
| Grid algorithm unit tests | 7 tests passed. | Checks A*, frontier and approach selection; does not drive a robot. |
| Unknown 2D doorway and detour scenes | Exploration, simulated-target approach, and return reached `DONE`. | Target came from a test fixture; recording acknowledgement was disabled; stereo detection was not tested. |
| 2D two-partition scene | In one run, approach succeeded and return failed. | Return reliability in harder maps still needs work. |
| Simple 3D Gazebo room | TurtleBot 4 Lite undocked, SLAM built a map, the first autonomous frontier was reached, and a second goal was selected. | The trial ended before exploration completed; detection, approach and return were not tested end to end. |

The 3D scene used stationary person-shaped placeholders, not integrated person recognition. Run logs remain in Ge Mei's local test workspace and are not part of this handoff. The 3D Gazebo trial used `LIBGL_ALWAYS_SOFTWARE=1` for VM rendering; it is not part of the navigation algorithm.

Run the grid unit tests independently from the repository root:

```bash
PYTHONPATH=src/meg_navigation python3 -m unittest discover -s src/meg_navigation/test -v
```

## 7. Integration checks and limitations

- **Vision coordinates:** Use the integrated map-frame handoff and verify fresh, correctly transformed targets. The mission node does not itself run the detector or calibrate the camera.
- **Recording acknowledgement:** The recorder must publish `/rescue_recorded=true` only after saving the required information. A target alert is not proof of image saving or operator acknowledgement.
- **Validation scope:** The historical tests in section 6 do not establish reliability for every integrated scene. Preserve failed runs and distinguish target discovery, stop confirmation, optional approach and return. Consult the separate rescue and localisation experiment records for their measured scope.
- **Operating scope:** The current planner uses a 2D occupancy grid and handles one target per run; moving-person tracking, stairs and uneven terrain are outside the verified scope.

The Nav2 parameters are adapted from the TurtleBot 4 Jazzy configuration; see [`meg_navigation/LICENSE`](LICENSE).

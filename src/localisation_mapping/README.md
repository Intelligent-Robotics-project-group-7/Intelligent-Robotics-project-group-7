# Localisation Mapping – SLAM Toolbox

## Overview

This package implements 2D occupancy-grid mapping for the Group 7
autonomous search-and-rescue robotics project using ROS 2 Jazzy,
Gazebo and SLAM Toolbox.

The TurtleBot4 uses LiDAR scans, odometry and scan matching to build
a map of an initially unknown indoor environment.

The generated occupancy grid supports autonomous navigation,
frontier-based exploration and subsequent particle filter
localisation.

## Features

- SLAM Toolbox integration using asynchronous online mapping.
- Real-time 2D occupancy-grid map generation.
- LiDAR-based environmental mapping.
- Odometry and scan matching.
- Simulation time support.
- Configurable SLAM parameters.
- Integration with autonomous frontier-based exploration.
- Optional RViz visualisation.
- Saved occupancy grid for localisation and navigation testing.
- Custom occupancy-grid mapper for experimental comparison.

## Simulation Environment

The Gazebo environment is defined in:

`src/turtlebot4_scene/group7_test.sdf`

The environment represents a 20 m × 20 m indoor search-and-rescue
scenario containing:

- Multiple rooms and interconnected corridors.
- Internal walls and partitions.
- Furniture and structural obstacles.
- Debris, pillars and barrels.
- A stationary red rescue marker.

Obstacle positions and corridor layouts have been refined to
improve robot accessibility and autonomous navigation.

The environment is initially unknown to the robot during SLAM
mapping.

## Requirements

- ROS 2 Jazzy
- Gazebo simulation
- TurtleBot4 simulation
- SLAM Toolbox
- ROS-Gazebo bridge
- Nav2
- Nav2 map server
- Team navigation package (`meg_navigation`)
- RViz2 (optional)

## Package Structure

```text
localisation_mapping/
├── config/
│   └── slam_params.yaml
├── launch/
│   └── slam_mapping.launch.py
├── localisation_mapping/
│   ├── __init__.py
│   ├── occupancy_grid_mapper.py
│   ├── particle_filter_node.py
│   ├── pf_core.py
│   ├── pf_ros_utils.py
│   ├── localisation_logger.py
│   ├── pose_odom_node.py
│   ├── odom_baseline.py
│   ├── match_logs.py
│   ├── start_check.py
│   └── metrics.py
├── maps/
│   ├── group7_final.pgm
│   └── group7_final.yaml
├── resource/
├── test/
├── package.xml
├── setup.cfg
├── setup.py
└── README.md
```

## Building the Package

From the ROS 2 workspace:

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash

colcon build --symlink-install \
  --packages-select localisation_mapping

source install/setup.bash
```

Source the ROS 2 workspace in each new terminal before running
ROS 2 commands.

## Running the Simulation

### 1. Launch the Gazebo Environment

In Terminal 1:

```bash
cd ~/ros2_ws/src/Intelligent-Robotics-project-group-7/src/turtlebot4_scene

export GZ_SIM_RESOURCE_PATH="$PWD:$GZ_SIM_RESOURCE_PATH"

LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=xcb \
gz sim -r --render-engine ogre -v 4 "$PWD/group7_test.sdf"
```

Software rendering is used for compatibility with virtual
machine environments.

### 2. Spawn the TurtleBot4

In Terminal 2:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash

LIBGL_ALWAYS_SOFTWARE=1 \
ros2 launch turtlebot4_gz_bringup turtlebot4_spawn.launch.py \
  world:=group7_test \
  model:=standard \
  robot_name:=turtlebot4 \
  x:=0.0 \
  y:=0.0 \
  z:=0.0 \
  yaw:=0.0 \
  gazebo:=ignition \
  visualize_rays:=false \
  rviz:=false \
  slam:=false \
  nav2:=false \
  localization:=false
```

The robot is spawned at the centre of the environment.

SLAM and Nav2 are launched separately to avoid duplicate
instances.

### 3. Configure Simulation Time

Check whether the ROS 2 simulation clock is available:

```bash
ros2 topic info /clock
```

If no publisher is available, start the clock bridge in
Terminal 3:

```bash
source /opt/ros/jazzy/setup.bash

ros2 run ros_gz_bridge parameter_bridge \
  '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
```

Keep the bridge running throughout the simulation.

## Launching SLAM Mapping

In Terminal 4:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash

ros2 launch localisation_mapping slam_mapping.launch.py \
  rviz:=false
```

SLAM Toolbox receives LiDAR scans and odometry to incrementally
construct the occupancy grid.

RViz is disabled in the recommended launch command to reduce
computational overhead, particularly when running Gazebo inside
a virtual machine.

Optional visualisation can be enabled using:

```bash
ros2 launch localisation_mapping slam_mapping.launch.py \
  rviz:=true
```

Only one SLAM Toolbox instance should be running at a time.

## Autonomous Exploration

The mapping package integrates with the team's `meg_navigation`
package for autonomous frontier-based exploration.

Build the navigation package if required:

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash

colcon build --symlink-install \
  --packages-select meg_navigation

source install/setup.bash
```

In Terminal 5:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash

ros2 launch meg_navigation navigation.launch.py \
  use_sim_time:=true \
  start_mission:=true \
  require_recording_ack:=false
```

The navigation package selects exploration goals using the
generated occupancy grid and sends navigation requests to Nav2.

As the robot explores new areas, SLAM Toolbox continuously
updates the map.

The recording acknowledgement requirement is disabled here
for mapping-only testing. Full search-and-rescue mission
testing should use the appropriate recording configuration.

### Slow Simulation Environments

When running inside a virtual machine, the simulation may
operate significantly slower than real time.

The following optional runtime adjustments extend navigation
timeouts to accommodate slower simulation:

```bash
ros2 param set /meg_rescue_mission goal_timeout_s 1200.0

ros2 param set /meg_rescue_mission mission_timeout_s 7200.0

ros2 param set /meg_rescue_mission frontier_wait_s 600.0
```

These adjustments are intended for slow simulation environments
rather than standard mission performance evaluation.

## Manual Mapping

Manual exploration can also be performed using keyboard
teleoperation instead of autonomous navigation.

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash

ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args \
  -p stamped:=true \
  -p use_sim_time:=true
```

The robot can be manually driven through the rooms and corridors
while SLAM Toolbox generates the occupancy grid.

Manual teleoperation and autonomous navigation should not
control the robot simultaneously.

## ROS 2 Interfaces

| Interface | Type | Purpose |
|---|---|---|
| `/scan` | LaserScan | LiDAR input |
| `/odom` | Odometry | Robot odometry |
| `/map` | OccupancyGrid | Generated 2D map |
| `/tf` | TFMessage | Dynamic coordinate transforms |
| `/tf_static` | TFMessage | Static coordinate transforms |
| `/clock` | Clock | Simulation time |
| `/cmd_vel` | TwistStamped | Robot velocity commands |

### Coordinate Frames

The mapping pipeline uses the following TF hierarchy:

```text
map
 └── odom
      └── base_link
           └── Robot sensor frames
```

SLAM Toolbox publishes the `map → odom` transform to account
for corrections to the robot's estimated pose during mapping.

Robot odometry provides the `odom → base_link` transform.

## SLAM Configuration

The mapping parameters are defined in:

`config/slam_params.yaml`

| Parameter | Value |
|---|---|
| `use_sim_time` | `true` |
| `mode` | `mapping` |
| `map_frame` | `map` |
| `odom_frame` | `odom` |
| `base_frame` | `base_link` |
| `scan_topic` | `/scan` |
| `resolution` | `0.05` |
| `map_update_interval` | `2.0` |
| `minimum_travel_distance` | `0.1` |
| `minimum_travel_heading` | `0.1` |
| `minimum_time_interval` | `0.2` |
| `max_laser_range` | `12.0` |
| `use_scan_matching` | `true` |
| `scan_buffer_size` | `10` |
| `do_loop_closing` | `false` |
| `min_pass_through` | `1` |
| `occupancy_threshold` | `0.1` |

The occupancy grid uses a spatial resolution of 0.05 m per cell.

Scan matching is enabled to improve alignment between successive
LiDAR observations.

Loop closure is disabled in the current configuration to reduce
the risk of incorrect loop associations observed during earlier
mapping experiments. This may allow accumulated pose drift to
remain in the generated map.

The occupancy parameters were adjusted experimentally to improve
wall representation and reduce sparse obstacle observations.

## Saving the Map

Once a satisfactory map has been generated, create a directory
for the map files:

```bash
mkdir -p ~/ros2_ws/maps
```

Save the occupancy grid:

```bash
ros2 run nav2_map_server map_saver_cli \
  -f ~/ros2_ws/maps/group7_final \
  --ros-args \
  -p use_sim_time:=true \
  -p save_map_timeout:=60.0 \
  -p map_subscribe_transient_local:=true
```

The increased timeout accommodates slower simulation environments.

This generates:

```text
group7_final.pgm
group7_final.yaml
```

The PGM file contains the occupancy-grid image, while the YAML
file contains its metadata.

Also save the SLAM Toolbox pose graph while SLAM is still
running. The `slam_localisation` trial arm needs this; the PF and
odometry arms only need the PGM and YAML above.

```bash
ros2 service call /slam_toolbox/serialize_map \
  slam_toolbox/srv/SerializePoseGraph \
  "{filename: '/abs/path/trial_graph'}"
```

This writes `trial_graph.posegraph` and `trial_graph.data`. Keep
them with the grid map from the **same** mapping run. Later pass
the path without an extension as `pose_graph:=/abs/path/trial_graph`.

The saved map can be viewed without running RViz:

```bash
xdg-open ~/ros2_ws/maps/group7_final.pgm
```

## Final Generated Map

The final occupancy grid is included in the repository:

```text
src/localisation_mapping/maps/group7_final.pgm
src/localisation_mapping/maps/group7_final.yaml
```

![Final Occupancy Grid](maps/group7_final.pgm)

### Map Metadata

| Property | Value |
|---|---|
| Environment size | 20 m × 20 m |
| Map resolution | 0.05 m/pixel |
| Origin X | -10.208 m |
| Origin Y | -10.163 m |
| Origin yaw | 0 rad |
| Map mode | Trinary |
| Occupied threshold | 0.65 |
| Free threshold | 0.196 |

The occupancy grid represents three categories:

- White: observed free space.
- Black: occupied space.
- Grey: unknown or unobserved space.

The final map was generated using LiDAR-based SLAM and
autonomous frontier-based exploration.

The major rooms, corridors and structural obstacles are
represented in the generated occupancy grid.

Some unknown regions remain behind obstacles and in occluded
areas due to LiDAR visibility limitations.

The map is retained as a common reference for subsequent
localisation experiments.

## Custom Occupancy-Grid Mapper

The package also includes:

`localisation_mapping/occupancy_grid_mapper.py`

This experimental mapper implements occupancy-grid updates
using LiDAR measurements, ray tracing and log-odds occupancy
updates.

It publishes a separate occupancy grid on `/custom_map`.

The custom mapper is not used as the primary SLAM mapping
component. SLAM Toolbox is responsible for generating the
main `/map` used during autonomous exploration.

## Particle Filter Localisation Integration

The saved occupancy grid provides a reference map for the
team's particle filter localisation implementation.

The particle filter is intended to estimate the robot's pose
using:

- Odometry-based motion updates.
- LiDAR measurements.
- Occupancy-grid information.
- Particle weighting and resampling.

Subsequent experiments will compare particle filter localisation
against odometry-only localisation.

The same reference map should be used across comparable
localisation experiments.

SLAM-based pose corrections should not interfere with controlled
odometry-only and particle filter comparisons.

Only one component should publish the `map → odom` transform
during each localisation experiment.

## Localisation Evaluation Tools

These tools compare the particle filter (PF) and an odometry-only
baseline against the simulator's ground truth.

| Tool | Input | Output |
|---|---|---|
| `pose_odom_node` | `/odom` | `/pose_odom`, the odometry-only pose in the `map` frame |
| `localisation_logger` | `/pose_pf`, `/pose_odom`, `/sim_ground_truth_pose` | Raw CSV in `~/group7_logs/` |
| `start_check` | Raw CSV | Pass or fail report on the starting pose |
| `match_logs` | Raw CSV | Matched CSV, one row per PF estimate |
| `metrics` | Matched CSV | Position and heading error tables |

### Terminal Setup

In each new terminal:

```bash
source /opt/ros/jazzy/setup.bash
source <your group environment script>   # group7_env.sh
export PYTHONPATH=~/ros2_ws/src/Intelligent-Robotics-project-group-7/src/localisation_mapping:$PYTHONPATH
```

`PYTHONPATH` must point to the folder that contains `setup.py`.

### Live Run Order

Keep the robot at the spawn point until the logger and the
baseline are both running.

1. Start the simulator and spawn the robot, as above.
2. Start the saved map with the Nav2 map server, using
   `maps/group7_final.yaml`. The PF needs `/map` to start.
3. Start the particle filter:

   ```bash
   ros2 launch localisation_mapping particle_filter.launch.py
   ```

4. Start the odometry baseline:

   ```bash
   python3 -m localisation_mapping.pose_odom_node
   ```

   Its log should report the odometry origin once the first
   odometry message arrives.

5. Start the logger:

   ```bash
   python3 -m localisation_mapping.localisation_logger
   ```

   It writes to `~/group7_logs/` by default. Stop it with Ctrl+C.
   If it warns that it can't find the ground-truth entry, restart
   it with the name listed in the warning:

   ```bash
   python3 -m localisation_mapping.localisation_logger \
     --ros-args -p ground_truth_child_frame:=<name>
   ```

6. Check the start, match and score the run:

   ```bash
   python3 -m localisation_mapping.start_check ~/group7_logs/<file>.csv
   python3 -m localisation_mapping.match_logs ~/group7_logs/<file>.csv matched.csv --tolerance 0.05
   python3 -m localisation_mapping.metrics matched.csv --align-start
   ```

`start_check` must pass before the other results are used. Its
exit codes are 0 for pass, 1 for a start offset over the limits,
and 2 for missing data or no ground truth.

## Closed-Loop Navigation Mode

By default the particle filter only publishes `/pose_pf`, so
Nav2 navigates on whatever pose SLAM Toolbox provides. For
closed-loop runs the PF can instead supply the `map → odom`
transform, so Nav2 drives the robot on the PF's pose.

Exactly one node may publish `map → odom` in a run:

| Run | Publisher of `map → odom` | How |
|---|---|---|
| Mapping / SLAM-driven | SLAM Toolbox | default, nothing to set |
| PF-driven | `particle_filter_node` | `publish_map_to_odom:=true`, SLAM Toolbox **off** |
| Odometry-only | `pose_odom_node` | `publish_map_to_odom:=true`, SLAM Toolbox and the PF's option **off** |

PF-driven run, with the saved map served on `/map`:

```bash
ros2 launch localisation_mapping particle_filter.launch.py \
  publish_map_to_odom:=true
```

Set `initial_pose_x/y/yaw` in `config/pf_params.yaml` (or in a
copy passed with `params_file:=<path>`) to the robot's real spawn
pose in the map. The PF can only correct drift from a start it
roughly knows.

Odometry-only run (a fixed `map → odom` at the start pose):

```bash
python3 -m localisation_mapping.pose_odom_node --ros-args \
  -p publish_map_to_odom:=true \
  -p initial_pose_x:=<x> -p initial_pose_y:=<y> -p initial_pose_yaw:=<yaw>
```

The PF-driven transform is republished at `map_to_odom_rate_hz`
(default 20 Hz) so Nav2 always has a recent transform between
PF updates. The odometry-only transform is static. Check which
publisher is active with:

```bash
ros2 run tf2_ros tf2_echo map odom
```

If the transform jumps or flickers, a second publisher (usually
SLAM Toolbox) is still running.

## Saved-Map Trials

`launch/trial_localisation.launch.py` starts one localisation "arm"
on a saved map, so Nav2 can be driven by each estimator in turn.
Exactly one node publishes `map → odom` per arm (checked by
`test/test_trial_launch.py`).

| `arm` | Publisher of `map → odom` | Also started |
|---|---|---|
| `pf` | `particle_filter_node` | map server, `pose_odom_node` as passive observer |
| `odom` | `pose_odom_node` (static) | map server, PF as passive observer |
| `slam_localisation` | SLAM Toolbox (`mode: localization`) | passive PF and odometry observers (SLAM Toolbox serves `/map`) |

The observers only publish `/pose_pf` / `/pose_odom` for logging.
Set `observers:=false` to start the driving estimator alone.

Standalone:

```bash
ros2 launch localisation_mapping trial_localisation.launch.py arm:=pf \
  initial_pose_x:=0.0 initial_pose_y:=0.0 initial_pose_yaw:=0.0
```

Through the platform launch (spawn pose is passed on as the
initial pose):

```bash
ros2 launch group7_bringup platform.launch.py localisation:=pf
ros2 launch group7_bringup platform.launch.py localisation:=odom
ros2 launch group7_bringup platform.launch.py localisation:=slam_localisation \
  pose_graph:=/abs/path/trial_graph
```

`localisation:=slam` (the default) keeps the normal SLAM mapping
run. `trial_map:=<yaml>` overrides the installed
`maps/group7_final.yaml`.

The `slam_localisation` arm needs a serialised pose graph from a
mapping run. At the end of that run, with SLAM Toolbox still up:

```bash
ros2 service call /slam_toolbox/serialize_map \
  slam_toolbox/srv/SerializePoseGraph "{filename: '/abs/path/trial_graph'}"
```

This writes `trial_graph.posegraph` and `trial_graph.data`. Pass the
path without extension as `pose_graph:=`.

Assumptions to confirm before using results:

- Spawn at `(x, y, z) = (0, 0, 0)` with `yaw:=0.0` for mapping and
  for every trial (agreed with the group). The launch uses that
  spawn pose as the start pose in the map.
- The map frame is the world frame only if mapping used that same
  spawn.
- The saved map matches the world being simulated.
- The pose graph and the occupancy grid come from the same mapping
  run (see [Saving the Map](#saving-the-map)).

### Running a trial, step by step

**Status:** the launch wiring is unit-tested and was checked with a
fake robot. It has not yet run in Gazebo with Nav2. Do one short
real run per arm before using any results.

**Goals:** use a fixed list of waypoints sent to Nav2 as
`NavigateToPose` goals (not `FollowPath`, and not the frontier
mission node — that node has no fixed-goal mode). Exact
coordinates are still TBD; record the goals YAML used in each
run's notes. A small waypoint driver script (undock, then goals,
with a CSV of timestamps) is planned; until it exists, send goals
manually and note times by hand.

**Before you start**

- Use one mapping run for everything. The map, and the pose graph
  for the `slam_localisation` arm, must come from the same run.
- Spawn at `(0, 0, 0)`, `yaw:=0.0`, matching the map build.
- Run one arm at a time. Stop the previous arm before starting the
  next.
- Start the estimators and the logger while the robot is still
  docked at the spawn pose. Undock only after `map → odom` is
  publishing, so the start pose stays correct.

**Steps**

1. Start the simulator and spawn the robot at
   `x:=0.0 y:=0.0 z:=0.0 yaw:=0.0`, as in
   [Running the Simulation](#running-the-simulation).
2. Start one arm (the standard bringup, which passes the spawn pose
   through automatically):

   ```bash
   ros2 launch group7_bringup platform.launch.py localisation:=pf
   # or
   ros2 launch group7_bringup platform.launch.py localisation:=odom
   # or
   ros2 launch group7_bringup platform.launch.py localisation:=slam_localisation \
     pose_graph:=/abs/path/trial_graph
   ```

   Wait until the terminal shows no errors and no nodes restarting.
   To use a different saved map, add `trial_map:=<abs path to yaml>`.

3. Check that only one node publishes `map → odom`:

   ```bash
   ros2 run tf2_ros tf2_echo map odom
   ros2 node list
   ```

   The transform should stay steady. If it jumps between values, a
   second publisher is running: stop the run and find it with
   `ros2 node list`. `slam_toolbox` should appear only in the
   `slam_localisation` arm.

4. Start the logger in a new terminal (same setup as
   [Live Run Order](#localisation-evaluation-tools)), while the
   robot is still docked:

   ```bash
   python3 -m localisation_mapping.localisation_logger
   ```

   It records `/pose_pf`, `/pose_odom` and ground truth into
   `~/group7_logs/`. Both estimators are logged in every arm, because
   the one that is not driving runs as a passive observer.

5. Undock, then send the fixed waypoints in order via Nav2
   `NavigateToPose` (coordinates TBD / goals YAML). Log each goal's
   start time and result. Do not use the frontier mission node for
   these trials.

6. Stop the logger with Ctrl+C, then score the run:

   ```bash
   python3 -m localisation_mapping.start_check ~/group7_logs/<file>.csv
   python3 -m localisation_mapping.match_logs ~/group7_logs/<file>.csv matched.csv --tolerance 0.05
   python3 -m localisation_mapping.metrics matched.csv --align-start
   ```

   Do not use the results unless `start_check` passes.

7. Stop the launch with Ctrl+C. Check `ros2 node list` shows no
   leftover nodes before starting the next arm.

**Comparison rules**

- Use the same map, spawn pose `(0, 0, 0)` yaw `0`, and goals for
  all three arms.
- Vary the arm order between runs so that run order does not
  favour one arm.
- The standalone launch takes `observers:=false` to turn off the
  passive estimators. The platform launch does not expose this, and
  turning observers off removes their columns from the logs.

## Troubleshooting

### Package Not Found

Ensure the ROS 2 workspace has been built and sourced:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
```

### Map Not Updating

Check the LiDAR and simulation clock:

```bash
ros2 topic hz /scan
ros2 topic info /clock
```

Check that SLAM Toolbox is active:

```bash
ros2 lifecycle get /slam_toolbox
```

### Duplicate SLAM Instances

Check the number of map publishers:

```bash
ros2 topic info /map
```

During SLAM mapping, there should be one active map publisher.

Multiple SLAM instances may produce conflicting maps and
coordinate transforms.

### Map Saving Timeout

Use the extended map-saving timeout:

```bash
-p save_map_timeout:=60.0
```

### Slow Simulation

When running inside a virtual machine:

- Disable RViz when visualisation is unnecessary.
- Avoid launching duplicate ROS 2 nodes.
- Allow additional time for autonomous exploration.
- Increase navigation timeouts where appropriate.

## Implementation Status

- [x] Gazebo indoor environment refinement.
- [x] Rescue marker integration into the environment.
- [x] TurtleBot4 simulation setup.
- [x] LiDAR and odometry integration.
- [x] SLAM Toolbox configuration.
- [x] Manual mapping testing.
- [x] Autonomous exploration integration.
- [x] Final occupancy-grid generation.
- [x] Saving and storing the final map.
- [ ] Integration of the final map with particle filter localisation.
- [x] Localisation evaluation tools (logger, matching, start check, metrics).
- [ ] Live start-pose alignment check on the simulator.
- [ ] Quantitative localisation performance evaluation.
- [ ] Full autonomous search-and-rescue mission evaluation.

# Deployment and Reproduction Notes

This branch publishes the team program, the core R1 evaluation packages, final map assets and completed R1 records. It does not publish interactive remote-control helpers, automatic campaign schedulers or automated mapping drives. Existing team READMEs retain their fetched GitHub contents; their provenance is recorded in `upstream_readme_sources.json`.

The historical VM used ROS 2 Jazzy and Gazebo Harmonic with CycloneDDS, ROS domain 43, localhost discovery and the Gazebo partition `group7_localisation_eval_20261206`. Use an isolated environment and confirm that no other experiment or rescue task shares it. The VMware session used software rendering and did not force `QT_QPA_PLATFORM=xcb`.

## Build the program

From a fresh checkout with the system ROS/TurtleBot4/Nav2 dependencies installed:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select localisation_mapping group7_tf_audit group7_localisation_eval \
  --symlink-install --executor sequential
source install/local_setup.bash
```

The original VM also used an isolated TF callback-lock fix and a robot-description overlay changing four cliff sensors from one ray to three rays while retaining their field of view. The patches and version record are in this directory. These compatibility changes are not silently applied to a teammate's system. Restore compatible isolated overlays or verify that the host already contains the required fix before a live reproduction. Keep the robot body, main LiDAR and TF geometry unchanged.

## Prepare a new reproduction directory

Keep the archived `experiments/R1` records unchanged. Copy its `assets` and `config` into a separate `REPRO_ROOT`; create a new `RUN_DIR` and unique `TRIAL_ID` for each attempt. For example:

```bash
export RELEASE_ROOT=/absolute/path/to/this/checkout
export REPRO_ROOT="$HOME/group7_R1_reproduction"
mkdir -p "$REPRO_ROOT"
cp -a "$RELEASE_ROOT/experiments/R1/assets" "$REPRO_ROOT/assets"
cp -a "$RELEASE_ROOT/experiments/R1/config" "$REPRO_ROOT/config"
export TRIAL_ID=R1_A_reproduction_01
export RUN_DIR="$REPRO_ROOT/results/$TRIAL_ID"
mkdir -p "$RUN_DIR"
```

Use an empty reproduction directory; do not overwrite an earlier attempt. The reference YAML contains original absolute paths. In the reproduction copy, update `map_server.yaml` to point to the copied `common_map.yaml`, and `slam_localisation.yaml` to use the copied `common_map` graph basename without an extension. Preserve all numeric controls, fixed registration and waypoint values. Verify map hashes against the archived manifest and retain a separate manifest for any rebased copy.

## Start simulation manually

Use the same ROS and Gazebo communication environment in every terminal. Ensure the copied world is named `group7_localisation_eval` and supply the copied assets directory as a Gazebo resource path.

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=43
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=group7_localisation_eval_20261206
export GZ_SIM_RESOURCE_PATH="$REPRO_ROOT/assets:/opt/ros/jazzy/share:$GZ_SIM_RESOURCE_PATH"
export LIBGL_ALWAYS_SOFTWARE=1
unset QT_QPA_PLATFORM
```

The original study's CycloneDDS XML is provided in `experiments/R1/config`; adapt any host-specific settings deliberately and record them. Start Gazebo, the clock bridge and the native robot in separate terminals:

```bash
ros2 launch ros_gz_sim gz_sim.launch.py \
  gz_args:="-r -s -v 3 $REPRO_ROOT/assets/world.sdf"
```

```bash
ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
```

```bash
ros2 launch turtlebot4_gz_bringup turtlebot4_spawn.launch.py \
  world:=group7_localisation_eval model:=standard \
  x:=0.0 y:=0.0 z:=0.0 yaw:=0.0 \
  use_sim_time:=true slam:=false localization:=false nav2:=false rviz:=false
```

Confirm fresh odometry, main LiDAR and the actual `nav_msgs/msg/Odometry` truth topic `/sim_ground_truth_pose` before starting localisation. Match the common sensor settings in `common_sensor_rates.yaml`; verify actual rates and robot-description compatibility. The source/data release does not automatically reproduce these runtime settings on a different host.

Use the localisation guide for estimator selection, logging, Nav2 and waypoint execution. The declared initialisation and timeout gates remain active. No person-search or frontier task belongs in a fixed-route trial.

## Analysis without ROS driving

Offline scoring uses the supplied raw trajectories and does not command a robot. Copy the R1 directory before regenerating derived files. Keep original data and any rescored output distinguishable. A new machine's unverified live run must not be presented as a reproduction of the archived measurement.

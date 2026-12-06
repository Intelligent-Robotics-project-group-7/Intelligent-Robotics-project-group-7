# TurtleBot4 DWA Local Trajectory Evaluation

This guide describes the current learning version of `DWA.py`. The ROS node is named `dwa_node`. It uses Python, ROS 2 Jazzy, and TurtleBot4 simulation to evaluate candidate trajectories under a planar-motion assumption.

## 1. Current functionality

The program reads LiDAR, odometry, a global path, and TF. It samples linear and angular velocities, predicts trajectories, rejects collisions at sampled poses, and selects the remaining candidate with the lowest cost.

The selected result is stored in `self.best_candidate`, printed in the terminal, and published as `geometry_msgs/msg/TwistStamped`. The default output is `/dwa/cmd_vel_debug`; set the ROS parameter `cmd_vel_topic` to select another topic. Messages use the current ROS timestamp and the `base_link` frame.

This standalone DWA implementation is separate from the integrated Nav2 MPPI controller. Its debug output does not command the base unless it is connected to the base command interface. Use a single controller on that interface when testing DWA with the robot.

## 2. Input interfaces

The defaults use an empty ROS namespace. Check actual names with `ros2 topic list -t`.

| Interface | Type | Fields and purpose |
| --- | --- | --- |
| `/scan` | `sensor_msgs/msg/LaserScan` | Ranges and angles describe measured rays; the header identifies the frame and sample time. |
| `/odom` | `nav_msgs/msg/Odometry` | Current forward speed and yaw rate. |
| `/plan` | `nav_msgs/msg/Path` | Ordered path poses; the implementation requires the path frame to be `map`. |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | Automatically subscribed to and buffered by `TransformListener`. |
| `/clock` | `rosgraph_msgs/msg/Clock` | Drives the ROS clock when `use_sim_time` is enabled. |

`/scan` and `/odom` use `qos_profile_sensor_data`. The path subscription uses the default QoS with a depth of 10; check compatibility with the actual path publisher.

The node obtains the robot's map pose through TF. SLAM/localisation runs separately. Base odometry, SLAM/localisation, and sensor mounting transforms must form this chain, potentially through additional intermediate frames.

```text
map → odom → base_link → ... → scan.header.frame_id
```

`get_map_pose()` queries the latest available `map → base_link` pose. `scan_translation()` queries `map → laser frame` at `scan.header.stamp` and transforms the obstacle points. Both results are expressed in `map`, using horizontal position and yaw.

[LaserScan message definition](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/LaserScan.msg) and [Path message definition](https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/Path.msg)

## 3. Startup

### Prepare the environment

Use an Ubuntu 24.04, ROS 2 Jazzy, and Gazebo Harmonic environment that already runs TurtleBot4. The script depends on `rclpy`, `tf2_ros`, ROS message packages, and NumPy. Check the imports in a new terminal.

Publish selected velocities to the default debug topic:
```bash
source /opt/ros/jazzy/setup.bash
python3 "/home/lucas/Documents/Group7/Rescued_vehicle/Intelligent-Robotics-project-group-7/src/Dynamic_Window/DWA.py" \
  --ros-args -p use_sim_time:=true

```
For an isolated DWA driving test, select the chassis command topic. Stop any other controller publishing to this interface first:
```bash
python3 "/home/lucas/Documents/Group7/Rescued_vehicle/Intelligent-Robotics-project-group-7/src/Dynamic_Window/DWA.py" \
  --ros-args \
  -p use_sim_time:=true \
  -p cmd_vel_topic:=/cmd_vel
```

### Run the external modules first

1. Start TurtleBot4 simulation and its bridges, and keep Gazebo playing.
2. Start SLAM or localisation so that `map → base_link` is available.
3. Start the global planner and request a plan so that it publishes a non-empty path.

For the team's `localisation_mapping` package, run the following from the built workspace root. Check the package and launch names against your team's current version.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch localisation_mapping slam_mapping.launch.py
```

Use the global-planning module's launch and goal interface. Nav2 publishes paths after planning requests; starting the planner alone may not immediately produce a path.

### Run the DWA script

Enter the directory containing `DWA.py`. The following command starts it directly with Python.

```bash
source /opt/ros/jazzy/setup.bash
python3 -m py_compile DWA.py
python3 DWA.py --ros-args -p use_sim_time:=true
```

If the path publisher uses another name, such as `/global_path`, remap the subscription at startup:

```bash
python3 DWA.py --ros-args -p use_sim_time:=true -r /plan:=/global_path
```

Press Ctrl+C to exit.

## 4. Verify inputs and results

Keep the programs running and check the interfaces from another terminal:

```bash
source /opt/ros/jazzy/setup.bash
ros2 node info /dwa_node
ros2 topic echo /scan --field header --once --qos-reliability best_effort
ros2 topic echo /odom --field twist.twist --once --qos-reliability best_effort
ros2 topic info /dwa/cmd_vel_debug -v
ros2 topic echo /dwa/cmd_vel_debug --once
ros2 run tf2_ros tf2_echo map base_link --ros-args -p use_sim_time:=true
```

`tf2_echo` runs continuously; press Ctrl+C to return. Then discover path topics and inspect their publishers:

```bash
ros2 topic list -t | grep 'nav_msgs/msg/Path'
ros2 topic info /plan -v
ros2 topic echo /plan --once
```

Start the path `echo` before requesting a new plan. Confirm that the frame is `map` and `poses` is non-empty.

After scoring, the node prints the local goal, candidate counts, selected velocity pair, and total cost. The following illustrates the fields; actual values depend on the input data.

```text
local_goal=(...), candidates=100, passed_collision_check=...,
best_v=..., best_w=..., score=...
```

## 5. Output data

| Data | Format | Purpose |
| --- | --- | --- |
| `predict_group` | List of candidate dictionaries | Predicted trajectories |
| `scan_group` | `{"number": i, "x": x_map, "y": y_map}` list | Valid returns in map |
| `safe_group` | List of candidate dictionaries | Candidates passing sampled collision checks |
| `self.best_candidate` | Candidate dictionary or `None` | Selected result, cleared at the start of each cycle |
| `cmd_vel_topic` | `geometry_msgs/msg/TwistStamped` | Selected forward speed and yaw rate; defaults to `/dwa/cmd_vel_debug` |
| Terminal log | Text | Interface and scoring diagnostics |

Candidates have the following structure. Positions are in metres, angles in radians, linear velocity in m/s, and angular velocity in rad/s.

```python
{
    "v": v,
    "w": w,
    "trajectory": [[x0, y0, yaw0], [x1, y1, yaw1]],
}
```

Only two poses are shown above. The current 1.5 s horizon and 0.05 s timestep produce 31 poses including the start. The window uses ten linear and ten angular samples, adding a zero-yaw-rate sample when it lies inside the window and is not already present. This produces up to 110 candidates; the terminal reports the actual count.

There is currently no ROS topic publishing the selected trajectory. `safe_group` contains candidates that passed the existing geometric filter; full braking/stopping admissibility is not implemented. The node publishes selected velocities, but several early-return conditions and shutdown do not explicitly publish a zero command. Missing-input checks do not establish freshness enforcement. Verify downstream command timeouts before direct base control; reaching the final position is not itself a verified physical stop.

## 6. Algorithm settings

The table describes the code in this directory. `use_sim_time` and `cmd_vel_topic` are ROS parameters; the algorithm settings below are Python attributes or function-local constants, edited in `__init__()` or the relevant method.

| Setting | Value | Meaning |
| --- | --- | --- |
| Control timer | 0.1 s | Targets 10 Hz, subject to execution time |
| `v_max` | 0.31 m/s | Forward-speed limit |
| `w_min, w_max` | -1.90, 1.90 rad/s | Yaw-rate limits |
| `v_a_min, v_a_max` | -2.5, 2.5 m/s² | Signed linear-acceleration bounds |
| `w_a_min, w_a_max` | -3.2, 2.5 rad/s² | Signed angular-acceleration bounds |
| Horizon, timestep | 1.5 s, 0.05 s | Candidate rollout length |
| `car_radius` | 0.20 m | Circular footprint radius about the robot reference point |
| `safety_margin` | 0.05 m | Additional geometric clearance beyond the circular footprint |
| `lookahead_distance` | 0.8 m | Local-goal lookahead along the global path |
| `clearance_reference` | 0.8 m | Obstacle-clearance reference |
| Weights | 3.0, 1.0, 2.0, 0.5 | Goal, heading, obstacle, speed |
| Final-position check | 0.10 m | Current path-endpoint position tolerance; does not verify a physical stop |

Acceleration bounds and scoring weights are experiment settings that require validation against base response and task behaviour. The current window allows forward motion only; positive yaw rate turns left.

Lower scores are better. The terms evaluate endpoint distance, endpoint heading error, minimum footprint clearance, and forward speed.

```text
J = 3.0 × goal_cost
  + 1.0 × heading_cost
  + 2.0 × obstacle_cost
  + 0.5 × speed_cost
```

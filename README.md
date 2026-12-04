# Group 7 Merge Demo 1 — Integration and Run Guide

The `integration/merge-demo1` branch provides the first integrated search-and-rescue workflow. TurtleBot4 Standard autonomously explores the `group7_test` world while SLAM builds a map. Person perception runs in Docker for detection, ranging and tracking. A single-target handoff node publishes the person’s position in the `map` frame. Once the mission manager receives a confirmed target, it cancels exploration, verifies that the robot has stopped, publishes an alert and waits for an operator command.

This version uses separate terminals and staged startup. Run the existing launch files and programs in the order described below.

## 1. Capabilities and completion status

|Feature |This version |
|---|---|
|Simulation |Official TurtleBot4 Standard and dock, with the team maze and human target |
|Mapping |Online SLAM Toolbox mapping; publishes `/map` and `map → odom` |
|Exploration and navigation |`meg_navigation` selects exploration goals; Nav2 handles planning, local control and obstacle avoidance |
|Perception |Only `src/robot-CV`: CPU YOLO26n detection, depth ranging and target tracking |
|Target handoff |Automatically confirms one stationary person and transforms into `map` using TF at the source image time |
|Stop alert |Enters `TARGET_STOPPING`, then `TARGET_HOLD` after verifying the stop |
|Subsequent actions |Approach and return-to-base services are available; each requires separate runtime verification |
|Web monitoring |`group7_web_console` displays the map, robot pose, target map coordinates, status and alerts; read-only, with JSON snapshot export |
|Search timing |`mission.py` logs simulation search time `search_sim_s` and wall-clock waiting time `search_wall_s` |
|Experiment records |Save mission logs, commit, source and configuration per run; export CSV from logs, with separate web reports and optional rosbag |
|Pending work |Automatic actual-image/position recording with acknowledgement, full approach-record-return validation, PF-versus-odom experiments, and reproduction on other members’ systems and networks |

The maintainer has reported successful Ubuntu/VMware validation of multi-terminal exploration, person detection/ranging, target handoff, stop alerts, web display and `SEARCH_RESULT` timing. A working web display does not establish connectivity from every Windows or other computer; clean-environment reproduction and cross-device access still require local checks. The new CSV-export instructions were checked offline with sample logs, not through a new live robot experiment.

`TARGET_HOLD` means that a target has been found and the robot has stopped to raise an alert. It does not mean that all approach, recording and return requirements in the proposal have been completed. Nav2 controls velocity in this workflow. Do not run the custom DWA, another vision variant, another SLAM/AMCL instance or another exploration mission alongside it.

## 2. Environment requirements

- Ubuntu 24.04, x86_64 / amd64.
- ROS 2 Jazzy, Gazebo Harmonic / Gazebo Sim 8, and the TurtleBot4 simulator packages.
- Docker must be available to the current normal user.
- Network access is required for the initial installation; vision models and dependencies use the versions pinned by the repository.
- Allow enough disk space for Docker images, models and build outputs; inspect it with `df -h /` and `docker system df`. The container’s 2g runtime memory limit does not mean the entire system needs only 2 GB of RAM.

Members without ROS should first configure the repositories and install ROS using the [ROS 2 Jazzy Ubuntu installation guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html). For robot simulation, follow the [official TurtleBot4 Jazzy installation guide](https://turtlebot.github.io/turtlebot4-user-manual/software/turtlebot4_simulator.html#installation), which also covers Harmonic installation.

After configuring the ROS apt repositories, install the native dependencies required by this version:

```bash
sudo apt update
sudo apt install \
  git unzip ca-certificates \
  python3-colcon-common-extensions python3-numpy python3-scipy python3-yaml \
  ros-jazzy-turtlebot4-simulator ros-jazzy-irobot-create-nodes \
  ros-jazzy-slam-toolbox \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-smac-planner ros-jazzy-nav2-map-server \
  ros-jazzy-rmw-cyclonedds-cpp \
  ros-jazzy-ros-gz-bridge ros-jazzy-tf2-geometry-msgs \
  ros-jazzy-std-srvs ros-jazzy-vision-msgs ros-jazzy-rviz2
```

Check the installation:

```bash
source /opt/ros/jazzy/setup.bash
ros2 pkg prefix --share turtlebot4_gz_bringup
ros2 pkg prefix --share slam_toolbox
ros2 pkg prefix --share turtlebot4_navigation
gz sim --help
```

## 3. Get the correct version

The commands below use a common example directory without the maintainer’s username. Members with an existing clone may retain its location, but must adjust every subsequent `cd` accordingly.

```bash
mkdir -p ~/group7_demo1
cd ~/group7_demo1
git clone --branch integration/merge-demo1 --single-branch \
  git@github.com:Intelligent-Robotics-project-group-7/Intelligent-Robotics-project-group-7.git
cd Intelligent-Robotics-project-group-7
git branch --show-current
git rev-parse HEAD
```

SSH cloning requires repository access for your GitHub account and a configured SSH key. Alternatively, select `integration/merge-demo1` on GitHub and download that branch as a ZIP. Use the actual extracted directory, and avoid downloading an older `main` by mistake.

After the first successful reproduction, record the commit returned by `git rev-parse HEAD` in the experiment log so that members do not unknowingly use different revisions of the same branch.

### Required release layout

```text
Intelligent-Robotics-project-group-7/
├── README.md
├── group7_env.sh
├── cyclonedds_group7.xml
├── group7_vision_docker/
│   ├── .dockerignore
│   ├── Dockerfile.group7_vision
│   ├── group7_vision_docker.sh
│   ├── perception_only.launch.py
│   ├── prepare_live_assets.py
│   ├── auto_rescue_target.py
│   ├── auto_target_policy.py
│   ├── onnxruntime-linux-x64-1.20.0-group7.tgz
│   └── sdk_provenance.json
├── group7_web_console/
│   ├── server.py
│   ├── core.py
│   ├── ros_bridge.py
│   ├── demo.py
│   ├── static/
│   ├── tests/
│   └── README.md
└── src/
    ├── turtlebot4_scene/
    │   ├── group7_test.sdf
    │   └── people_assets/stand.dae
    ├── localisation_mapping/
    ├── meg_navigation/
    │   ├── config/nav2_tb4_astar.yaml
    │   └── meg_navigation/mission.py
    └── robot-CV/
        ├── config/
        ├── scripts/
        └── research_ws_docker/       # Generated by the Docker build.
```

Other research directories may remain in the repository, but this version runs only the workflow listed above. A fresh download normally has no `build/`, `install/`, `log/`, Docker workspace or downloaded models; these are generated locally. The SDK `.tgz` is a required input to the vision build and must be supplied with the release.

## 4. First-time build

### 4.1 Build the native SLAM and navigation packages

Run these commands at the project root. Before the first build, source only the system ROS installation. Source `group7_env.sh` after the root `install/` directory has been generated.

Use a terminal that does not automatically source other ROS workspaces for the first build. If `.bashrc` still sources an older project, disable the corresponding old environment lines and open a new terminal so the new workspace does not inherit invalid installation paths.

```bash
cd ~/group7_demo1/Intelligent-Robotics-project-group-7
source /opt/ros/jazzy/setup.bash

colcon build --symlink-install \
  --base-paths src/localisation_mapping src/meg_navigation \
  --packages-select localisation_mapping meg_navigation

source ./group7_env.sh
ros2 pkg prefix --share localisation_mapping
ros2 pkg prefix --share meg_navigation
```

The build is explicitly limited to these two packages; vision is compiled separately inside Docker. Do not indiscriminately build the vision vendor packages across the entire host `src/` tree, or copy another person’s `build/`, `install/` or `log/` as if they were portable programs.

`group7_env.sh` should print:

```text
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ROS_DOMAIN_ID=42
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
CYCLONEDDS_URI=file:///<absolute-project-path>/cyclonedds_group7.xml
```

The shared XML should use `ParticipantIndex=auto` and `MaxAutoParticipantIndex=99`. Nodes in this version communicate within the same Ubuntu system. `LOCALHOST` does not connect to ROS nodes on other members’ computers.

Confirm that the installed configuration uses this version’s BT timeout:

```bash
python3 - <<'PY'
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
path = Path(get_package_share_directory('meg_navigation')) / 'config/nav2_tb4_astar.yaml'
config = yaml.safe_load(path.read_text(encoding='utf-8'))
value = config['bt_navigator']['ros__parameters']['default_server_timeout']
print(path)
print('default_server_timeout_ms =', value)
assert value == 2000, 'Expected the merge-demo1 value 2000 ms; check source and rebuild meg_navigation'
PY
```

This version uses `default_server_timeout: 2000`, in milliseconds. This differs from the mission manager parameters `goal_timeout_s: 600.0` and `mission_timeout_s: 3600.0` below, which are measured in wall-clock seconds.

### 4.2 Install Docker and check normal-user permissions

Members who already have Docker installed and a working `docker info` may skip the installation step.

```bash
cd ~/group7_demo1/Intelligent-Robotics-project-group-7/src/robot-CV
sudo bash scripts/bootstrap_host.sh
```

After joining the Docker group for the first time, log out of Ubuntu and log back in, then check:

```bash
docker info
```

Run the remaining vision commands as a normal user rather than using `sudo docker`, so that build outputs in mounted directories are not owned by root.

### 4.3 Build the vision image and container workspace

Stop any running simulation, SLAM, navigation and vision processes to leave resources for compilation. The first build needs network access for the base image, apt dependencies, pinned source and YOLO26n model.

```bash
cd ~/group7_demo1/Intelligent-Robotics-project-group-7
bash group7_vision_docker/group7_vision_docker.sh build
```

A successful build should end with:

```text
Python imports OK
/workspace/downloads/phase2/models/yolo26n.onnx
Docker perception build succeeded.
```

This step creates the `group7-vision-lite:jazzy` image and `src/robot-CV/research_ws_docker/`. The script uses the bundled Linux x64 ONNX Runtime 1.20.0 SDK to bypass the previously unavailable GitHub Release download. The SDK file’s SHA-256 is:

```text
36383b7bda5c68dee3a5ccef8ed37a5ae8e7015b2b1fe2c49046354bd43a1a2a
```

The image and build outputs survive an Ubuntu restart, so they do not need rebuilding each time. On the host, source only the root ROS workspace; do not source Docker-internal paths such as `/workspace/...` on the host.

## 5. Common rules for every run

At the start of every native ROS terminal, run:

```bash
cd ~/group7_demo1/Intelligent-Robotics-project-group-7
source ./group7_env.sh
```

Do not mix the old domain 84, another RMW implementation or another workspace environment into this run. Run only one simulation, one SLAM instance, one vision stack and one mission manager.

Use the previously working spawn pose `(0,0,0)` with `yaw=0`; do not reuse the boundary spawn position from older scene instructions. The world file is not the full robot runtime: the official simulation launch spawns the model and starts its base software.

## 6. Multi-terminal startup order

|Terminal |Program |Keep running? |
|---|---|---|
| 1 |Gazebo and TurtleBot4 |Yes |
|Check terminal |Verify sensors; add a lidar bridge only if missing |Only when running the extra bridge |
| 2 | SLAM Toolbox |Yes |
| 3 |Nav2 without starting the mission yet |Yes |
| 4 |Docker detection, depth estimation and tracking |Yes |
| 5 |Automatic target handoff inside Docker |Yes |
| 6 |Stop-and-alert mission manager |Yes |
|7, optional | RViz |Keep open when visualisation is needed |
|8, optional |Ubuntu web server and browser access |Keep running for the web monitor; see 6.9 |

### 6.1 Terminal 1: Gazebo and the robot

```bash
cd ~/group7_demo1/Intelligent-Robotics-project-group-7
source ./group7_env.sh
cd "$GROUP7_WS/src/turtlebot4_scene"
export GZ_SIM_RESOURCE_PATH="$PWD:${GZ_SIM_RESOURCE_PATH:-}"

LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=xcb \
ros2 launch turtlebot4_gz_bringup turtlebot4_gz.launch.py \
  world:=group7_test model:=standard \
  x:=0.0 y:=0.0 z:=0.0 yaw:=0.0 \
  slam:=false localization:=false nav2:=false rviz:=false
```

Wait for the world, person and robot to load, and ensure the simulation is playing. Software rendering was used in the maintainer’s tested VMware environment; retain that setting for this reproduction.

### 6.2 Check terminal: sensors and time

```bash
cd ~/group7_demo1/Intelligent-Robotics-project-group-7
source ./group7_env.sh

timeout 30s ros2 topic echo /clock --once
timeout 30s ros2 topic echo /odom --field header --once --qos-reliability best_effort
timeout 30s ros2 topic echo /scan --field header --once --qos-reliability best_effort
timeout 30s ros2 topic echo /oakd/rgb/preview/image_raw --field header --once --qos-reliability best_effort
timeout 30s ros2 topic echo /oakd/rgb/preview/depth --field header --once --qos-reliability best_effort
```

Messages should arrive and the clock should keep advancing. If loading is particularly slow, first confirm Gazebo is playing, then repeat the checks. If `/odom` is missing, check that the robot base spawned successfully; do not replace odometry with Gazebo ground truth.

If only `/scan` has no data, first check:

```bash
ros2 topic info /scan -v
gz topic -l | grep -F '/world/group7_test/model/turtlebot4/link/rplidar_link/sensor/rplidar/scan'
```

If an upstream `/scan` publisher already exists, inspect that bridge and the Gazebo sensor rather than adding a duplicate. Run the following in this terminal only when there is no ROS publisher and the corresponding Gazebo lidar topic exists:

```bash
ros2 run ros_gz_bridge parameter_bridge \
  '/world/group7_test/model/turtlebot4/link/rplidar_link/sensor/rplidar/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan' \
  --ros-args \
  -r __node:=group7_lidar_bridge \
  -r /world/group7_test/model/turtlebot4/link/rplidar_link/sensor/rplidar/scan:=/scan \
  -p use_sim_time:=true
```

Keep this terminal running after adding the bridge, and verify `/scan` in another terminal. The world name for this scene must be `group7_test`; if you use a different world name, update the Gazebo-side topic path accordingly.

### 6.3 Terminal 2: SLAM

```bash
cd ~/group7_demo1/Intelligent-Robotics-project-group-7
source ./group7_env.sh
ros2 launch localisation_mapping slam_mapping.launch.py use_sim_time:=true rviz:=false
```

Verify in the check terminal:

```bash
timeout 20s ros2 lifecycle get /slam_toolbox
timeout 30s ros2 topic echo /map nav_msgs/msg/OccupancyGrid \
  --field info --once \
  --qos-durability transient_local --qos-reliability reliable
ros2 run tf2_ros tf2_echo map base_link --ros-args -p use_sim_time:=true
```

The lifecycle state should be active, map width and height should be greater than zero, and TF lookup should work. A short initial wait followed by output from `tf2_echo` is usually the process of receiving TF. End this query with `Ctrl+C` after checking.

Do not simultaneously start AMCL or let the PF also publish `map → odom`.

### 6.4 Terminal 3: Nav2

```bash
cd ~/group7_demo1/Intelligent-Robotics-project-group-7
source ./group7_env.sh
ros2 launch meg_navigation navigation.launch.py \
  use_sim_time:=true start_mission:=false
```

Keep `start_mission:=false`: the mission manager will be started separately below with this version’s parameters. Verify in the check terminal:

```bash
timeout 20s ros2 lifecycle get /controller_server
timeout 20s ros2 lifecycle get /planner_server
timeout 20s ros2 lifecycle get /bt_navigator
ros2 param get /bt_navigator default_server_timeout
```

All three nodes should be active, and the BT timeout should be `2000`. If startup keeps waiting for a `get_state` service, check whether the corresponding node exists or has exited before starting another Nav2 instance.

### 6.5 Terminal 4: Docker perception

```bash
cd ~/group7_demo1/Intelligent-Robotics-project-group-7
source ./group7_env.sh
bash group7_vision_docker/group7_vision_docker.sh \
  run tracking:=true max_fps:=3 threads:=2
```

Wait for the model to load and report `Activated`. This command uses the existing camera, the default `group7-vision-lite:jazzy` image, the `group7-vision` container and CPU inference; it does not start another simulation. At runtime, Docker shares domain 42, CycloneDDS and the XML configuration with the host, using host networking.

`perception_only.launch.py` provides detection, depth estimation and tracking. Automatic `map`-frame target handoff is started separately in the next terminal.

For mode 2, append `vision_mode:=mlp` to the `run` command above. It estimates the person's `base_link` XY position from YOLO26x-Pose keypoints and OAK-D depth. Both MLP weight files are in [model_weights](src/robot-CV/model_weights). See the [MLP setup notes](src/robot-CV/docs/oakd_mlp_mode.md) for the pose model and launch options.

### 6.6 Terminal 5: automatic target handoff inside the container

First run on the Ubuntu host:

```bash
cd ~/group7_demo1/Intelligent-Robotics-project-group-7
bash group7_vision_docker/group7_vision_docker.sh shell
```

After entering the container, run at the container prompt:

```bash
python3 /group7_vision_tools/auto_rescue_target.py \
  --ros-args \
  -p use_sim_time:=true \
  -p publish_to_mission:=true
```

`/group7_vision_tools` is a mount path inside Docker; do not execute that same Python path directly on the host. Waiting for stable person observations is normal. Manual track_id selection is not required.

The default confirmation conditions include exactly one eligible confirmed track, a confidence score of at least 0.6, valid depth, at least 5 distinct observation timestamps spanning at least 0.5 simulation seconds, and a stable position in the map plane. No rescue target is published when no person is present.

### 6.7 Terminal 6: start the search mission

Start the mission only after confirming that every preceding stage is working:

The command below starts the mission and saves its log, replacing the old command without `tee`. Run one version only, not two mission managers. `RUN_DIR` prints the current data directory. Other terminals do not automatically inherit this variable; copy the complete path when needed later.

```bash
cd ~/group7_demo1/Intelligent-Robotics-project-group-7
source ./group7_env.sh

# Use a separate directory per run; retain output and configuration.
mkdir -p "$GROUP7_WS/experiment_data"
export RUN_DIR
RUN_DIR=$(mktemp -d "$GROUP7_WS/experiment_data/search_$(date +%Y%m%d_%H%M%S)_XXXXXX")
mkdir -p "$RUN_DIR/config"
printf 'RUN_DIR=%s\n' "$RUN_DIR"

if git rev-parse --is-inside-work-tree >/dev/null 2>&1; then
  git rev-parse HEAD > "$RUN_DIR/git_commit.txt"
  git status --short > "$RUN_DIR/git_status.txt"
  git diff HEAD -- > "$RUN_DIR/working_tree.patch"
else
  printf '%s\n' 'unknown_zip_or_no_git' > "$RUN_DIR/git_commit.txt"
fi
cp src/meg_navigation/meg_navigation/mission.py "$RUN_DIR/mission_source.py"
cp src/meg_navigation/config/nav2_tb4_astar.yaml "$RUN_DIR/config/"
cp src/localisation_mapping/config/slam_params.yaml "$RUN_DIR/config/"
cp src/turtlebot4_scene/group7_test.sdf "$RUN_DIR/config/"

set -o pipefail
RCUTILS_COLORIZED_OUTPUT=0 ros2 run meg_navigation rescue_mission --ros-args \
  -p use_sim_time:=true \
  -p target_response:=hold \
  -p goal_timeout_s:=600.0 \
  -p mission_timeout_s:=3600.0 \
  -p require_recording_ack:=true \
  2>&1 | tee "$RUN_DIR/mission.log"
```

The mission first waits for a map and Nav2, undocks if necessary, records the base for this run and begins exploration. Several exploration goals have returned `Nav2 status 4` in the maintainer’s environment, indicating successful completion of those navigation goals.

Start the mission manager in the intended starting area. If you first drive the robot close to the person and then start a new mission, that location will be recorded as its base rather than the original spawn point.

### 6.8 Terminal 7: optional RViz

```bash
cd ~/group7_demo1/Intelligent-Robotics-project-group-7
source ./group7_env.sh
rviz2 --ros-args -p use_sim_time:=true
```

Set Fixed Frame to `map` and add the displays you need:

|Display |Topic / settings |
|---|---|
| Map |`/map`; use Transient Local / Reliable if needed |
| LaserScan |`/scan`; set Reliability to Best Effort |
| TF |Inspect robot and sensor frame relationships |
| Image |`/oakd/rgb/preview/image_raw`; use Best Effort if needed |

Do not send a second set of navigation goals through RViz during autonomous exploration.

### 6.9 Terminal 8: optional web monitor

Place the complete `group7_web_console/` folder at the repository root beside `group7_env.sh`. This additional read-only monitor needs no extra `colcon build`. Prefer opening it before the mission, although joining during a mission is also supported. See the [web tool README](group7_web_console/README.md) for details.

Start it in a native Ubuntu ROS terminal, not in the perception Docker shell:

```bash
cd ~/group7_demo1/Intelligent-Robotics-project-group-7
source ./group7_env.sh
python3 group7_web_console/server.py --host 0.0.0.0 --port 8080
```

First open this in a browser on the same Ubuntu system:

```text
http://127.0.0.1:8080
```

Windows needs no ROS installation, only network access to Ubuntu. Use `hostname -I` or `ip -4 addr` on Ubuntu to find the actual adapter address, then open `http://<Ubuntu-IP>:8080` on Windows, replacing the placeholder. `0.0.0.0` is the listening address, not the browser destination, and Docker bridge addresses may not be reachable from Windows.

With VMware NAT, reachability from the host and from other LAN computers differs; cross-device access may require bridging or port forwarding. Verify the local Ubuntu page first, then networking separately. ROS remains on Ubuntu with CycloneDDS, domain 42 and LOCALHOST. Windows uses HTTP, so cross-machine DDS is unnecessary. Use a trusted LAN only: this version has no login authentication and should not be exposed publicly.

|Display |Source |Interpretation |
|---|---|---|
|Map | `/map` |SLAM occupancy grid |
|Robot position and heading | TF `map ← base_link` |Odometry is not treated directly as map pose |
|Person XYZ |Target topic; latched alert can recover it for late viewers |Map frame, with Z at the visual measurement region |
|Mission, stop and recording state | `/meg_navigation/status`、`/meg_navigation/alert` |Display existing messages, not a substitute for stop/recording verification |
|Measured speed | `/odom` |Linear m/s and angular rad/s |
|Optional planned path | `/plan` |Map and target displays still work if absent |

The page supports panning, zooming, fitting, following the robot, Chinese/English switching, coordinate copying and JSON export. It publishes no velocity, sends no goal, invokes no approach/return service and sends no `/rescue_recorded` acknowledgement. Closing the page or web server does not stop the robot.

All overlaid positions are interpreted in `map`, not as Gazebo world ground truth. Mission status is change-driven, so a late viewer may initially see UNKNOWN. Increasing target confirmation age reflects the retained original timestamp, not necessarily loss of a stationary target. Disconnected pages label cached data; an old view does not establish the robot's current state.

“Export current report JSON” downloads to the computer running the browser, not automatically into Ubuntu's experiment directory. It contains current target, mission/alert and bounded events, not camera photos, a complete map file, a full trajectory or `SEARCH_RESULT` timing. See Section 10 for experiment storage; use mission logs as the search-time source.

For an offline Windows interface preview, run `start_demo_windows.bat` with Python 3.10 or newer. Its map, positions and alerts are explicitly labelled synthetic and are not experimental evidence. Live monitoring only needs a browser visiting Ubuntu; do not run that demo script for real data.

## 7. Verify successful handoff

After sourcing the shared environment in the check terminal, run:

```bash
ros2 topic info /rescue_target -v
```

You should see `auto_rescue_target` as the publisher and `meg_rescue_mission` as a subscriber. Endpoints alone confirm connectivity; also verify that a visible person produces actual coordinates and a stop state.

When the camera cannot see a person, `detections: []`, empty tracks or the automatic node waiting are normal. Once a person has been stably confirmed, run:

```bash
ros2 topic echo /rescue_target geometry_msgs/msg/PointStamped --once
```

The message should contain:

```text
header:
  stamp: <source observation simulation time>
  frame_id: map
point:
  x: <finite value>
  y: <finite value>
  z: <finite value>
```

Expected mission logs:

```text
SEARCH_RESULT: search_sim_s=<simulation seconds>, search_wall_s=<wall seconds>, target_x=..., target_y=...
Rescue target received at (...)
TARGET_STOPPING: Target confirmed; cancelling exploration and checking stop
TARGET_HOLD: Target reported; robot stopped; waiting for operator command
```

Read the complete alert:

```bash
ros2 topic echo /meg_navigation/alert std_msgs/msg/String \
  --field data --once --full-length \
  --qos-durability transient_local --qos-reliability reliable
```

Look for `state=TARGET_HOLD`, `stop_confirmed=true`, the target’s `map` coordinates and its observation time. Observe for another ten or more seconds to confirm the robot is physically stationary in Gazebo and no new exploration goals are being sent.

The alert is a JSON string. Reliable + Transient Local retains the latest state while the node remains alive so that later subscribers can read it. It is not a rescue record already saved to disk.

## 8. ROS interface contract

|Topic / service |Type |Frame and purpose |
|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` |Shared simulation time for all algorithm nodes |
| `/scan` | `sensor_msgs/msg/LaserScan` |Lidar frame is specified in the message header; ranges are in m |
| `/odom` | `nav_msgs/msg/Odometry` |Base odometry and velocity, in m/s and rad/s |
| `/map` | `nav_msgs/msg/OccupancyGrid` |SLAM map in the `map` frame |
| `/tf`、`/tf_static` | `tf2_msgs/msg/TFMessage` |Includes `map → odom → base_link → sensors` |
| `/oakd/rgb/preview/image_raw` | `sensor_msgs/msg/Image` |RGB images |
| `/oakd/rgb/preview/depth` | `sensor_msgs/msg/Image` |Depth images; inspect the actual message encoding |
| `/oakd/rgb/preview/camera_info` | `sensor_msgs/msg/CameraInfo` |Camera calibration parameters |
| `/perception/people/detections2d` | `vision_msgs/msg/Detection2DArray` |Person detection bounding boxes |
| `/perception/people/depth_estimates` | `std_msgs/msg/String` |JSON with depth and camera optical coordinates |
| `/perception/people/tracks` | `std_msgs/msg/String` |JSON with tracks and valid 3D observations |
| `/perception/people/target_map` | `geometry_msgs/msg/PointStamped` |Automatically confirmed target position in `map` |
| `/rescue_target` | `geometry_msgs/msg/PointStamped` |Target handed from vision to the mission manager; must use `map` |
| `/meg_navigation/status` | `std_msgs/msg/String` |Mission state |
| `/meg_navigation/alert` | `std_msgs/msg/String` |JSON alert containing target and mission state |
| `/cmd_vel` | `geometry_msgs/msg/TwistStamped` |Base velocity interface in this version, produced by the Nav2 control chain |
| `/meg_navigation/approach_target` | `std_srvs/srv/Trigger` |Request a safe approach after alert hold |
| `/meg_navigation/return_to_base` | `std_srvs/srv/Trigger` |Request return to the base recorded for this run |
| `/rescue_recorded` | `std_msgs/msg/Bool` |External confirmation that an actual image and position have been saved |

The manual `select_target/get_target` interface remains available, but this version’s automatic single-target search does not depend on it. `selected_id=null` or `state=IDLE` in the tracking interface does not imply that no person was detected: the automatic handoff node reads valid confirmed tracks directly.

Interpret every position in the frame declared by its message. `map` coordinates are not Gazebo world ground truth, and camera optical coordinates are not `base_link` coordinates. The automatic target retains its source observation time and periodically repeats the same stationary-target record without presenting the repeat time as a new observation. Target z normally represents the height of the measured body region; 2D navigation uses x/y.

## 9. Mission search timing

### 9.1 Metric definition

This adds a separate search-timing log while retaining existing wall-clock mission/navigation timeout protections. Timing starts at the first `EXPLORING: Starting frontier exploration`, after readiness, undocking and base capture. It ends when `on_target()` first accepts a valid, finite, map-frame `/rescue_target`. This measures exploration start to the mission manager receiving a confirmed target, including exploration, visual confirmation and handoff waiting.

```text
WAIT_READY → UNDOCKING (if needed)→ CAPTURE_BASE
    → EXPLORING [start]
    → first accepted /rescue_target [end]
    → TARGET_STOPPING → TARGET_HOLD
```

|Field |Unit |Meaning |
|---|---|---|
| `search_sim_s` |simulation seconds |Difference between start/end ROS clock nanoseconds, divided by 1e9; requires simulation time |
| `search_wall_s` |wall-clock seconds |Monotonic wall-clock duration over the same interval |
| `target_x`、`target_y` | m |Accepted target coordinates in map |
| `search_sim_s / search_wall_s` |dimensionless |Average simulation advancement over that interval, for positive wall duration |

The metric excludes pre-exploration preparation, undocking, post-detection stop confirmation, approach and return. It is not the raw image time when YOLO first sees a person. `/rescue_target.header.stamp` marks source-observation confirmation, not mission receipt; this version consistently uses the receipt endpoint.

With varying RTF, use the ROS clock difference directly rather than multiplying total wall time by an instantaneous RTF. Pausing Gazebo stops simulation-time advancement while wall time continues; record pauses and manual interventions. If time rewinds or the world resets, end and flag that run, then restart the full experiment as in Section 12 rather than combining data across the reset.

### 9.2 Observed output and interpretation

One actual run supplied by the maintainer contained:

```text
SEARCH_RESULT: search_sim_s=134.300, search_wall_s=470.588, target_x=7.891, target_y=5.850
```

This run took 134.300 simulation seconds, or 2 minutes 14.3 seconds, and 470.588 wall seconds, approximately 7 minutes 50.6 seconds. The interval-average ratio was about 0.285. This is one observation, not a multi-run mean, performance guarantee or full rescue-completion time.

`Nav2 status 5` after detection can be the expected cancellation of exploration. Still verify `TARGET_HOLD` and an actual stop. Report target discovery, stopping, approach, recording and return separately; one `SEARCH_RESULT` does not prove full mission success.

### 9.3 Verify the running and uploaded timing version

The source should contain the timing markers. After changing Python, rebuild and source the correct workspace:

If grep finds nothing, the maintainer must supply and commit the timing implementation before rebuilding. Replacing this README alone does not add timing to an older `mission.py`.

```bash
cd ~/group7_demo1/Intelligent-Robotics-project-group-7
grep -nE 'SEARCH_RESULT|search_start_sim_ns|search_start_wall_s' \
  src/meg_navigation/meg_navigation/mission.py

source /opt/ros/jazzy/setup.bash
colcon build --symlink-install \
  --base-paths src/localisation_mapping src/meg_navigation \
  --packages-select meg_navigation
source ./group7_env.sh
```

Check the module actually loaded by Python, not only the file open in the editor:

```bash
python3 - <<'PY'
# Check the module resolved by this environment and its timing marker.
import inspect
from meg_navigation import mission
print('mission_module =', inspect.getsourcefile(mission))
assert 'SEARCH_RESULT:' in inspect.getsource(mission), 'Timing code missing'
PY
```

The module should resolve to this workspace or its symlink installation. If it comes from an older project, correct the sourced environment and rebuild before collecting mixed-version data.

While the mission is running, confirm the simulation-time parameter is True and /clock works. Run one mission manager only. Restart both it and the automatic target handoff for each trial; full controlled trials also reset the start, SLAM and simulation, preventing a previously locked target from appearing as a new discovery.

```bash
ros2 param get /meg_rescue_mission use_sim_time
ros2 topic echo /clock --once
```

Before publishing, inspect the committed content rather than only the working file:

```bash
git status --short
git show HEAD:src/meg_navigation/meg_navigation/mission.py |
  grep -nE 'SEARCH_RESULT|search_start_sim_ns|search_start_wall_s'
```

No result can mean the target is not found yet, a target arrived before exploration, timing is invalid or old code is running. Missing timing is not zero. The current code logs results; it does not automatically create CSV or a new timing topic. Section 10 derives CSV from logs. Leave missing values empty and separately record timeout, heartbeat failure, manual stop or other actual outcomes.

## 10. Save and organise experiment data

### 10.1 Separate run directory and raw log

The Section 6.7 command creates a unique directory, saves the mission log and copies the mission source, navigation/SLAM configuration and world file used in the run. `tee` retains both terminal output and a disk log, independently of the web page. Use it before exploration starts rather than beginning mission logging after the target is found.

```text
experiment_data/
└── search_YYYYMMDD_HHMMSS_XXXXXX/
    ├── mission.log
    ├── git_commit.txt
    ├── git_status.txt             # Saved for a Git clone.
    ├── working_tree.patch        # Uncommitted tracked-file changes.
    ├── mission_source.py
    ├── config/
    │   ├── nav2_tb4_astar.yaml
    │   ├── slam_params.yaml
    │   └── group7_test.sdf
    ├── result.csv                # Generated by post-processing.
    ├── notes.txt                 # Manually completed.
    ├── web_report.json           # Manually archive a browser export; optional.
    └── rosbag/                   # Optional raw messages.
```

A commit ID does not capture uncommitted changes, so retain source/configuration and a tracked-file diff too. Untracked files are absent from that diff; commit or separately retain newly added runtime code. For ZIP downloads without Git history, the commit file records `unknown_zip_or_no_git`; manually record the release commit or preferably use a Git clone for formal trials.

### 10.2 Runtime parameters, alert and simulation settings

`RUN_DIR` exists only in the shell that created it and its children. While the mission runs, use `read` below in another Ubuntu check terminal with the shared environment loaded, and paste the complete directory printed in Section 6.7. Correct any `ls` error before continuing. Do not create a different directory for the same run or start another mission manager to obtain parameters.

```bash
cd ~/group7_demo1/Intelligent-Robotics-project-group-7
source ./group7_env.sh
read -r -p 'Paste current RUN_DIR: ' RUN_DIR
export RUN_DIR
ls -ld "$RUN_DIR"
```

CLI overrides or `ros2 param set` can change runtime parameters, so YAML copies alone are insufficient. During healthy operation, run:

```bash
timeout 20s ros2 param dump /meg_rescue_mission > "$RUN_DIR/mission_parameters.yaml"
timeout 20s ros2 param dump /controller_server > "$RUN_DIR/controller_parameters.yaml"
timeout 20s ros2 param dump /slam_toolbox > "$RUN_DIR/slam_parameters.yaml"
timeout 30s gz topic -e -t /world/group7_test/stats -n 5 > "$RUN_DIR/gazebo_stats.txt"
```

Check that the generated files are non-empty. Record timeouts/unresponsive services rather than treating an empty file as a successful parameter dump. The stats file contains sampled RTF values and the physics step, not the whole-search interval average.

After a target is found and HOLD is reached, while the mission node is still alive, save the alert text:

```bash
timeout 30s ros2 topic echo /meg_navigation/alert std_msgs/msg/String \
  --field data --once --full-length \
  --qos-durability transient_local --qos-reliability reliable \
  > "$RUN_DIR/alert_message.txt"
```

After exporting the web report, manually copy/move the browser download into that same run directory as `web_report.json`. A Windows browser downloads to Windows, not automatically to Ubuntu. This is a current-state snapshot without the new search-timing fields; it does not establish that a photo was saved or a recording acknowledgement sent.

### 10.3 Generate CSV from the mission log

The post-processing script below reads the saved `mission.log` and changes neither the robot nor `mission.py`. Run it in the check terminal after discovery, or after normally stopping the mission. If exported before discovery, regenerate it at the end. Ensure this shell's `RUN_DIR` points to the correct run.

```bash
python3 - <<'PY'
# Export one run as one CSV row, leaving absent timing empty.
import csv
import math
import os
from pathlib import Path
import re

run = Path(os.environ['RUN_DIR']).expanduser().resolve()
log = (run / 'mission.log').read_text(encoding='utf-8', errors='replace')
log = re.sub(r'\x1b\[[0-?]*[ -/]*[@-~]', '', log)
number = r'([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)'
pattern = (r'SEARCH_RESULT:\s*search_sim_s=' + number +
           r',\s*search_wall_s=' + number +
           r',\s*target_x=' + number + r',\s*target_y=' + number)
records = re.findall(pattern, log)
if len(records) > 1:
    raise SystemExit('Multiple SEARCH_RESULT records: split trials first')

commit_file = run / 'git_commit.txt'
row = {
    'run_id': run.name,
    'git_commit': commit_file.read_text(encoding='utf-8').strip() if commit_file.exists() else 'unknown',
    'search_record': 'target_received' if records else 'not_recorded',
    'search_sim_s': '', 'search_wall_s': '', 'average_rtf': '',
    'target_x_map_m': '', 'target_y_map_m': '',
    'target_hold_recorded': 'yes' if 'TARGET_HOLD:' in log else 'not_recorded',
    'mission_failed_recorded': 'yes' if 'FAILED:' in log else 'not_recorded',
}
if records:
    sim, wall, x, y = map(float, records[0])
    if not all(math.isfinite(v) for v in (sim, wall, x, y)) or sim < 0 or wall <= 0:
        raise SystemExit('Invalid timing')
    row.update(search_sim_s=f'{sim:.3f}', search_wall_s=f'{wall:.3f}',
               average_rtf=f'{sim / wall:.6f}',
               target_x_map_m=f'{x:.3f}', target_y_map_m=f'{y:.3f}')

temporary = run / 'result.csv.tmp'
with temporary.open('w', encoding='utf-8-sig', newline='') as stream:
    writer = csv.DictWriter(stream, fieldnames=list(row))
    writer.writeheader()
    writer.writerow(row)
temporary.replace(run / 'result.csv')
print(run / 'result.csv')
print(row)
PY
```

The CSV uses UTF-8 BOM for Excel. Target XY retains the log's three-decimal precision; save the raw target message or web JSON for higher-precision XYZ. The HOLD/FAILED columns report whether those states appeared in the log, not automated trial acceptance. `not_recorded` can mean not yet occurred, not captured or a node fault.

Create `notes.txt` per run with at least the final outcome (found-and-held, no-target timeout, navigation fault, manual termination or still running), mission parameters, spawn pose, world version/physics step, machine resources, perception FPS/threads, web/RViz/rosbag settings, pauses/manual motion and any approach/return test. Retain fault runs rather than silently removing them from success-rate denominators; predefine success, failure and exclusion rules.

### 10.4 Optional map and raw ROS messages

Mission logs and CSV suffice for the search-time table. For localisation, trajectory and handoff diagnostics, optionally record rosbag. With limited resources, do not record all topics or default to RGB/depth/point clouds. Use consistent recording settings across compared runs so overhead is not mistaken for an algorithm difference.

To capture the whole search, start recording before the first EXPLORING transition. Run Section 6.7's directory-preparation commands in Terminal 6 first, postponing its final mission command. In another terminal, load the same RUN_DIR and start the recorder, then return to Terminal 6 and run that mission command once. Do not repeat directory preparation and accidentally create a different directory.

Check for recording support, installing it only if absent:

```bash
ros2 bag record --help
# Install only if recording support is missing.
# sudo apt install ros-jazzy-rosbag2 ros-jazzy-rosbag2-storage-default-plugins
```

Run in a native terminal with the shared environment and correct RUN_DIR:

```bash
ros2 bag record --use-sim-time --max-cache-size 10000000 \
  -o "$RUN_DIR/rosbag" --topics \
  /clock /map /tf /tf_static /odom /plan \
  /rescue_target /meg_navigation/status /meg_navigation/alert
```

Simulation-time recording starts after the first /clock message. Use a new bag directory, stop normally with Ctrl+C, and inspect actual topics/counts/duration using `ros2 bag info "$RUN_DIR/rosbag"`. For PF/odom evaluation, add `/scan`, `/sim_ground_truth_pose` and other inputs under a separate protocol with aligned frames/times. This recording alone is not a fair PF comparison. Replay separately from a running simulation to avoid conflicting clock sources.

Keep SLAM and the simulation clock running while saving a map:

```bash
ros2 run nav2_map_server map_saver_cli \
  -f "$RUN_DIR/map" --ros-args -p use_sim_time:=true
```

Check that the resulting map YAML and image exist and are non-empty. These are 2D occupancy-grid files, not camera images or proof of full rescue completion.

### 10.5 Experiment data and Git

Keep large raw data locally or in agreed team storage. To exclude complete run directories, append `experiment_data/` as a separate root `.gitignore` entry without replacing existing rules; this does not untrack data already committed. Share small reviewed CSV tables and experiment notes through an agreed separate directory such as `experiment_results/`, identifying the runtime commit and metric definitions.

Publish runtime code and README updates. Keep build/install/log outputs, Python caches, rosbag and temporary browser downloads out of feature commits. Decide separately whether to retain custom DWA or the old one-command-start research files; do not describe an unused module as the controller used in a recorded trial.

Recording options follow the [Jazzy rosbag2 record implementation](https://github.com/ros2/rosbag2/blob/jazzy/ros2bag/ros2bag/verb/record.py). The remaining original launch steps are unchanged.

## 11. Actions after a stop alert

To keep waiting, send no command. `TARGET_HOLD` leaves the camera, SLAM, perception and communications running. Operator waiting time is excluded from the mission execution timeout.

After sourcing the shared environment in a native check terminal, you may request a safe approach:

```bash
ros2 service call /meg_navigation/approach_target std_srvs/srv/Trigger '{}'
```

Alternatively, return directly to the base recorded for this run:

```bash
ros2 service call /meg_navigation/return_to_base std_srvs/srv/Trigger '{}'
```

Choose one action rather than sending both at once. A service response of `success=true` means the request was accepted, not that the robot has arrived. In the default hold mode, the robot remains waiting if no safe approach route exists, rather than automatically resuming exploration.

With `require_recording_ack=true`, a successful approach enters `WAIT_RECORDING` and waits for an external recorder to save the image and position, then publish `/rescue_recorded=true`. The default recording wait limit is 60 wall-clock seconds. Until a recorder is integrated, explicitly request return before the wait expires, or start a dedicated skip-recording test with `require_recording_ack:=false`. The latter does not create an image and does not count as actual recording.

Returning directly can test the return capability. Skipping approach or recording must not be reported as fulfilling every requirement in the proposal.

## 12. Stop and start the next run

### Temporarily stop exploration while retaining simulation and vision

First press `Ctrl+C` in the mission-manager terminal to prevent further goals, then cancel any remaining navigation goal from the native check terminal:

```bash
ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal '{}'
```

Confirm the robot has stopped. Closing the mission manager alone does not guarantee cancellation of a goal already accepted by Nav2.

### End the complete run

1. If needed, save the web JSON, alert, parameters and map from Section 10 while their nodes are still alive. Stop rosbag normally with `Ctrl+C` and verify its files exist.
2. Stop the mission and cancel its goal as above, verifying a stop; this also ends the Section 6.7 tee log.
3. In Terminal 5, press `Ctrl+C` to stop the automatic target node, then type `exit` to leave the container shell.
4. Press `Ctrl+C` in the main vision terminal, or run the stop command below on the host.
5. Stop the web server (Terminal 8), Nav2, SLAM and RViz, then Gazebo and any extra lidar bridge. Stopping only the web server does not stop the robot.

```bash
bash group7_vision_docker/group7_vision_docker.sh stop
```

Wait for old processes to exit before the next run. For a fresh full experiment, restart the simulation, SLAM, automatic target node and mission manager to clear the previous map state, selected person and base record. Restarting only the mission while retaining the old automatic target node may deliver the previous locked position again.

## 13. Troubleshooting

|Symptom |First checks |
|---|---|
| `Package not found` |Did the build succeed? Is the correct environment sourced in this terminal? Where does `ros2 pkg prefix --share ...` point? |
|Old `yolo_onnxruntime_vendor/local_setup.bash` missing |A failed native vision build may have left stale environment entries. This guide runs vision only in Docker. Reproduce from a new clone and build only the two native packages; existing data need not be deleted first |
| `permission denied ... docker.sock` |After bootstrap, did you log out and back in? Does `docker info` work as the normal user? |
| `Missing bundled SDK` |Was `group7_vision_docker/onnxruntime-linux-x64-1.20.0-group7.tgz` actually committed to this branch? |
| `Missing perception launch` |Is `perception_only.launch.py` inside `group7_vision_docker/`, rather than only at the repository root? |
|Python cannot find `/group7_vision_tools/...` |Was a container-internal path mistakenly executed in the Ubuntu host terminal? |
|A vision container with the same name already exists |Check the previous run using `docker ps -a`; stop the old vision instance before starting another with the same name |
|No `/scan` messages |Is Gazebo playing? Does its lidar topic exist? Is the ROS bridge running? Do not blindly add duplicate bridges |
|No `/map` messages |Is SLAM active? Are `/clock`, `/scan`, `/odom` and TF working? |
|Lifecycle service remains unavailable |Is the node alive, using the same DDS environment, and free of startup errors? Avoid repeatedly starting duplicate nodes |
| `Subscription count: 0` |Is the new `meg_rescue_mission` running with the same domain and DDS settings as the container? |
|No rescue target appears |Can the camera see a person? Are tracks confirmed with valid depth? Is TF available at the observation time? Is `publish_to_mission` enabled? |
|Person detected but `selected_id=null` |Automatic single-target handoff does not require manual selection; inspect the automatic output rather than only the manual-lock fields |
|Exploration is slow |Inspect real_time_factor using the stats command below to distinguish slow simulation from low robot velocity |
|Mission remains in `TARGET_HOLD` |Expected behaviour: it is waiting for the operator to request approach or return |
|Web page works locally but not on Windows |Check Ubuntu adapter IP, `0.0.0.0` binding, VMware networking and firewall; verify locally first without changing ROS LOCALHOST settings |
|No `SEARCH_RESULT` |The target may not yet be received, exploration may not have started, or an old installation may be running; see Section 9. Do not replace missing timing with zero |
|`collision_monitor` heartbeat timeout |This is a navigation infrastructure fault; retain logs and classify the abnormal run, checking process and lifecycle responses rather than treating it as a normal no-target ending |

Check simulation speed:

```bash
gz topic -e -t /world/group7_test/stats -n 3
```

For example, a real_time_factor of 0.3 means approximately 0.3 simulation seconds advance per wall-clock second. Do not arbitrarily increase the physics step until control is affected merely to gain speed. Record and standardise physics and sensor settings for formal comparisons.

## 14. Integration Acceptance Checklist

- [ ]Use `integration/merge-demo1` and record the exact commit.
- [ ]Both native packages and the Docker vision workspace build successfully.
- [ ]Exactly one robot is present and `/clock` advances.
- [ ]`/odom`, `/scan`, RGB and depth data are available.
- [ ]SLAM is active; `/map` and `map → base_link` are available.
- [ ]Nav2 is active with this version’s BT timeout of 2000 ms.
- [ ]The Docker model is Activated; a visible person produces detections, valid depth and confirmed tracks.
- [ ]Automatic handoff publishes `/rescue_target` with frame_id=map.
- [ ]`meg_rescue_mission` subscribes to the target topic.
- [ ]Finding a person leads to `TARGET_HOLD`, the robot actually stops, and no further exploration goals are sent.
- [ ]The web page displays the map, robot pose and found target; note whether access was local Ubuntu or cross-device.
- [ ]Mission log, commit, source and configuration are saved; a found-target run contains one valid `SEARCH_RESULT`.
- [ ]Export CSV as needed, distinguishing simulation/wall seconds, target receipt and stop confirmation; abnormal runs are retained and not recorded as zero seconds.
- [ ]Record approach/return results separately if tested; do not confuse them with recording functionality that is not yet implemented.

This version supports functional integration and peer reproduction first. PF comparisons, localisation error statistics and formal mission success rates require a later experiment version with explicit localisation sources and consistent maps and noise settings, followed by separate data collection.

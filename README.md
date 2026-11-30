# Group 7 Merge Demo 1 整合运行说明 / Integration and Run Guide

本分支 `integration/merge-demo1` 提供小组第一版搜救整合流程：TurtleBot4 Standard 在 `group7_test` 世界中自主探索并使用 SLAM 建图；Docker 中的人体视觉同时检测、测距和跟踪；单目标交接节点输出人物的 `map` 坐标；任务管理器收到确认目标后取消探索，检查停车并发布告警，等待操作指令。

The `integration/merge-demo1` branch provides the first integrated search-and-rescue workflow. TurtleBot4 Standard autonomously explores the `group7_test` world while SLAM builds a map. Person perception runs in Docker for detection, ranging and tracking. A single-target handoff node publishes the person’s position in the `map` frame. Once the mission manager receives a confirmed target, it cancels exploration, verifies that the robot has stopped, publishes an alert and waits for an operator command.

本版按多终端、分步骤方式启动。请按本文顺序运行已有 launch 和程序。

This version uses separate terminals and staged startup. Run the existing launch files and programs in the order described below.

## 1. 本版能力与完成范围 / Capabilities and completion status

| 功能<br>Feature | 本版说明<br>This version |
|---|---|
| 仿真<br>Simulation | 官方 TurtleBot4 Standard、充电座，以及小组迷宫与人形目标<br>Official TurtleBot4 Standard and dock, with the team maze and human target |
| 建图<br>Mapping | SLAM Toolbox 在线建图，发布 `/map` 和 `map → odom`<br>Online SLAM Toolbox mapping; publishes `/map` and `map → odom` |
| 探索与导航<br>Exploration and navigation | `meg_navigation` 选择探索目标，Nav2 负责规划、局部控制和避障<br>`meg_navigation` selects exploration goals; Nav2 handles planning, local control and obstacle avoidance |
| 视觉<br>Perception | 仅使用 `src/robot-CV` 版本，CPU YOLO26n 检测、深度测距和目标跟踪<br>Only `src/robot-CV`: CPU YOLO26n detection, depth ranging and target tracking |
| 目标交接<br>Target handoff | 自动确认单个静止人物，以源图像时间的 TF 转换到 `map`<br>Automatically confirms one stationary person and transforms into `map` using TF at the source image time |
| 停车告警<br>Stop alert | 进入 `TARGET_STOPPING`，确认停车后进入 `TARGET_HOLD`<br>Enters `TARGET_STOPPING`, then `TARGET_HOLD` after verifying the stop |
| 后续操作<br>Subsequent actions | 提供接近目标、返回基地的服务接口，需分别实测<br>Approach and return-to-base services are available; each requires separate runtime verification |
| 尚待完成<br>Pending work | 自动保存照片和位置的记录程序、面向搜救团队的界面、完整接近记录返航验证、PF 与 odom 对照实验<br>Automatic image/position recording, rescue-team interface, full approach-record-return validation, and PF-versus-odom experiments |

本版已经在维护者的 Ubuntu/VMware 环境中验证过多终端探索、人物检测测距、目标坐标交接和停车告警。尚未完成其他成员干净环境的复现验收；第一次使用应执行本文的全部检查步骤。

Multi-terminal exploration, person detection and ranging, target-coordinate handoff, and stop-and-alert behaviour have been verified in the maintainer’s Ubuntu/VMware environment. Reproduction in another member’s clean environment has not yet been accepted; first-time users should complete every check in this guide.

`TARGET_HOLD` 表示发现并停车告警，不表示已经完成 proposal 中全部接近、记录和返航要求。当前闭环由 Nav2 负责速度控制；自写 DWA、其他视觉版本、另一套 SLAM/AMCL 或另一个探索任务不与本流程同时启动。

`TARGET_HOLD` means that a target has been found and the robot has stopped to raise an alert. It does not mean that all approach, recording and return requirements in the proposal have been completed. Nav2 controls velocity in this workflow. Do not run the custom DWA, another vision variant, another SLAM/AMCL instance or another exploration mission alongside it.

## 2. 环境要求 / Environment requirements

- Ubuntu 24.04，x86_64 / amd64。<br>Ubuntu 24.04, x86_64 / amd64.
- ROS 2 Jazzy、Gazebo Harmonic / Gazebo Sim 8、TurtleBot4 仿真包。<br>ROS 2 Jazzy, Gazebo Harmonic / Gazebo Sim 8, and the TurtleBot4 simulator packages.
- Docker 可用，当前普通用户有 Docker 权限。<br>Docker must be available to the current normal user.
- 首次安装需要联网；视觉模型和依赖按仓库锁定版本准备。<br>Network access is required for the initial installation; vision models and dependencies use the versions pinned by the repository.
- 预留足够磁盘用于 Docker 镜像、模型和编译产物；用 `df -h /`、`docker system df` 查看。Docker 的 2g 运行内存上限不等于整套系统只需要 2 GB 内存。<br>Allow enough disk space for Docker images, models and build outputs; inspect it with `df -h /` and `docker system df`. The container’s 2g runtime memory limit does not mean the entire system needs only 2 GB of RAM.

尚未安装 ROS 的成员先按 [ROS 2 Jazzy Ubuntu 安装文档](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) 完成系统源与 ROS 安装。机器人仿真安装参考 [TurtleBot4 官方 Jazzy 指南](https://turtlebot.github.io/turtlebot4-user-manual/software/turtlebot4_simulator.html#installation)，其中包含 Harmonic 的安装说明。

Members without ROS should first configure the repositories and install ROS using the [ROS 2 Jazzy Ubuntu installation guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html). For robot simulation, follow the [official TurtleBot4 Jazzy installation guide](https://turtlebot.github.io/turtlebot4-user-manual/software/turtlebot4_simulator.html#installation), which also covers Harmonic installation.

已具备 ROS apt 软件源后，安装本版需要的原生依赖：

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

检查安装：

Check the installation:

```bash
source /opt/ros/jazzy/setup.bash
ros2 pkg prefix --share turtlebot4_gz_bringup
ros2 pkg prefix --share slam_toolbox
ros2 pkg prefix --share turtlebot4_navigation
gz sim --help
```

## 3. 获取正确版本 / Get the correct version

下面采用固定示例路径，不包含维护者用户名。已有仓库的成员可以继续使用原路径，但需要相应替换后文每个 `cd`。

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

SSH 克隆需要当前 GitHub 账号有仓库权限并配置 SSH key。也可从 GitHub 选择 `integration/merge-demo1` 后下载该分支 ZIP；解压后使用其实际目录，不能误下载旧版 `main`。

SSH cloning requires repository access for your GitHub account and a configured SSH key. Alternatively, select `integration/merge-demo1` on GitHub and download that branch as a ZIP. Use the actual extracted directory, and avoid downloading an older `main` by mistake.

首次成功复现后，在实验记录里保存 `git rev-parse HEAD` 的提交号，避免不同成员使用同名分支的不同更新。

After the first successful reproduction, record the commit returned by `git rev-parse HEAD` in the experiment log so that members do not unknowingly use different revisions of the same branch.

### 发布内容应包含的目录 / Required release layout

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
        └── research_ws_docker/       # ZH: 首次构建生成。 EN: Generated by the Docker build.
```

其他研究目录可以保留，但本版只启动上面列出的功能链。下载后没有 `build/`、`install/`、`log/`、Docker 工作区和已下载模型是正常的：它们在本机生成。SDK `.tgz` 则是视觉构建的必要输入，必须随版本提供。

Other research directories may remain in the repository, but this version runs only the workflow listed above. A fresh download normally has no `build/`, `install/`, `log/`, Docker workspace or downloaded models; these are generated locally. The SDK `.tgz` is a required input to the vision build and must be supplied with the release.

## 4. 首次构建 / First-time build

### 4.1 构建原生 SLAM 和导航包 / Build the native SLAM and navigation packages

在项目根目录执行。首次构建前只加载系统 ROS；`group7_env.sh` 要等根目录 `install/` 生成后再加载。

Run these commands at the project root. Before the first build, source only the system ROS installation. Source `group7_env.sh` after the root `install/` directory has been generated.

首次构建使用没有自动加载其他 ROS 工作区的终端。如果 `.bashrc` 中还自动 source 旧工程，先停用对应旧环境行，再打开新终端；不要让新工作区继承另一工程的失效安装路径。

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

构建范围显式限定为这两个包，视觉在 Docker 内单独编译。不要在宿主机对整个 `src/` 盲目执行视觉 vendor 构建，也不要把别人的 `build/`、`install/` 或 `log/` 当成可移植程序复制过来。

The build is explicitly limited to these two packages; vision is compiled separately inside Docker. Do not indiscriminately build the vision vendor packages across the entire host `src/` tree, or copy another person’s `build/`, `install/` or `log/` as if they were portable programs.

`group7_env.sh` 应打印：

`group7_env.sh` should print:

```text
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ROS_DOMAIN_ID=42
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
CYCLONEDDS_URI=file:///<项目绝对路径 / absolute-project-path>/cyclonedds_group7.xml
```

公共 XML 应使用 `ParticipantIndex=auto` 与 `MaxAutoParticipantIndex=99`。本版节点在同一个 Ubuntu 内通信；`LOCALHOST` 不用于连接其他成员电脑上的 ROS 节点。

The shared XML should use `ParticipantIndex=auto` and `MaxAutoParticipantIndex=99`. Nodes in this version communicate within the same Ubuntu system. `LOCALHOST` does not connect to ROS nodes on other members’ computers.

确认安装配置为本版已使用的 BT 超时：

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

本版使用 `default_server_timeout: 2000`，单位毫秒。它与后文任务管理器的 `goal_timeout_s: 600.0`、`mission_timeout_s: 3600.0` 是不同参数，后两者单位为真实秒。

This version uses `default_server_timeout: 2000`, in milliseconds. This differs from the mission manager parameters `goal_timeout_s: 600.0` and `mission_timeout_s: 3600.0` below, which are measured in wall-clock seconds.

### 4.2 安装 Docker 并确认普通用户权限 / Install Docker and check normal-user permissions

Docker 已安装且 `docker info` 正常的成员可跳过安装步骤。

Members who already have Docker installed and a working `docker info` may skip the installation step.

```bash
cd ~/group7_demo1/Intelligent-Robotics-project-group-7/src/robot-CV
sudo bash scripts/bootstrap_host.sh
```

首次加入 Docker 用户组后退出 Ubuntu 登录并重新登录，然后检查：

After joining the Docker group for the first time, log out of Ubuntu and log back in, then check:

```bash
docker info
```

后面的视觉命令用普通用户运行，不使用 `sudo docker`，避免挂载目录中的构建产物归 root 所有。

Run the remaining vision commands as a normal user rather than using `sudo docker`, so that build outputs in mounted directories are not owned by root.

### 4.3 构建视觉镜像和容器工作区 / Build the vision image and container workspace

先关闭正在运行的仿真、SLAM、导航和视觉，给编译留出资源。首次构建需要联网获取基础镜像、apt 依赖、固定源码和 YOLO26n 模型。

Stop any running simulation, SLAM, navigation and vision processes to leave resources for compilation. The first build needs network access for the base image, apt dependencies, pinned source and YOLO26n model.

```bash
cd ~/group7_demo1/Intelligent-Robotics-project-group-7
bash group7_vision_docker/group7_vision_docker.sh build
```

成功时应看到：

A successful build should end with:

```text
Python imports OK
/workspace/downloads/phase2/models/yolo26n.onnx
Docker perception build succeeded.
```

此步骤生成 `group7-vision-lite:jazzy` 镜像和 `src/robot-CV/research_ws_docker/`。脚本使用随附的 Linux x64 ONNX Runtime 1.20.0 SDK，避免此前失效的 GitHub Release 下载地址。SDK 文件 SHA-256 为：

This step creates the `group7-vision-lite:jazzy` image and `src/robot-CV/research_ws_docker/`. The script uses the bundled Linux x64 ONNX Runtime 1.20.0 SDK to bypass the previously unavailable GitHub Release download. The SDK file’s SHA-256 is:

```text
36383b7bda5c68dee3a5ccef8ed37a5ae8e7015b2b1fe2c49046354bd43a1a2a
```

Ubuntu 重启后镜像和构建产物仍在，不需要每次 build。宿主机只加载根目录的 ROS 工作区；不要在宿主机加载 Docker 内的 `/workspace/...` 路径。

The image and build outputs survive an Ubuntu restart, so they do not need rebuilding each time. On the host, source only the root ROS workspace; do not source Docker-internal paths such as `/workspace/...` on the host.

## 5. 每次运行的共同规则 / Common rules for every run

每个原生 ROS 终端开始时先执行：

At the start of every native ROS terminal, run:

```bash
cd ~/group7_demo1/Intelligent-Robotics-project-group-7
source ./group7_env.sh
```

不要混用旧的 domain 84、另一种 RMW 或其他工作区的环境。只运行一套仿真、一套 SLAM、一套视觉和一个任务管理器。

Do not mix the old domain 84, another RMW implementation or another workspace environment into this run. Run only one simulation, one SLAM instance, one vision stack and one mission manager.

默认出生点使用已经跑通的 `(0,0,0)`、`yaw=0`，不要沿用旧场景说明中的边缘出生点。场景文件不包含完整机器人运行环境，模型和底盘程序由官方仿真 launch 生成。

Use the previously working spawn pose `(0,0,0)` with `yaw=0`; do not reuse the boundary spawn position from older scene instructions. The world file is not the full robot runtime: the official simulation launch spawns the model and starts its base software.

## 6. 多终端启动顺序 / Multi-terminal startup order

| 终端<br>Terminal | 程序<br>Program | 是否保持运行<br>Keep running? |
|---|---|---|
| 1 | Gazebo 和 TurtleBot4<br>Gazebo and TurtleBot4 | 是<br>Yes |
| 检查终端<br>Check terminal | 验证传感器；缺失时补雷达桥<br>Verify sensors; add a lidar bridge only if missing | 只有补桥时需保持<br>Only when running the extra bridge |
| 2 | SLAM Toolbox | 是<br>Yes |
| 3 | Nav2，暂不启动任务<br>Nav2 without starting the mission yet | 是<br>Yes |
| 4 | Docker 检测、深度和跟踪<br>Docker detection, depth estimation and tracking | 是<br>Yes |
| 5 | Docker 内自动目标交接<br>Automatic target handoff inside Docker | 是<br>Yes |
| 6 | 停车告警任务管理器<br>Stop-and-alert mission manager | 是<br>Yes |
| 7，可选<br>7, optional | RViz | 需要可视化时保持<br>Keep open when visualisation is needed |

### 6.1 终端 1：Gazebo 与机器人 / Terminal 1: Gazebo and the robot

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

等待世界、人物和机器人加载，确认仿真正在播放。软件渲染用于维护者已测试的 VMware 环境；本版先保持该方式复现。

Wait for the world, person and robot to load, and ensure the simulation is playing. Software rendering was used in the maintainer’s tested VMware environment; retain that setting for this reproduction.

### 6.2 检查终端：确认传感器和时间 / Check terminal: sensors and time

```bash
cd ~/group7_demo1/Intelligent-Robotics-project-group-7
source ./group7_env.sh

timeout 30s ros2 topic echo /clock --once
timeout 30s ros2 topic echo /odom --field header --once --qos-reliability best_effort
timeout 30s ros2 topic echo /scan --field header --once --qos-reliability best_effort
timeout 30s ros2 topic echo /oakd/rgb/preview/image_raw --field header --once --qos-reliability best_effort
timeout 30s ros2 topic echo /oakd/rgb/preview/depth --field header --once --qos-reliability best_effort
```

应收到消息；时钟应持续推进。若加载特别慢，先确认 Gazebo 已经播放，再重新检查。没有 `/odom` 时先检查底盘是否成功生成，不用 Gazebo 真值代替它。

Messages should arrive and the clock should keep advancing. If loading is particularly slow, first confirm Gazebo is playing, then repeat the checks. If `/odom` is missing, check that the robot base spawned successfully; do not replace odometry with Gazebo ground truth.

只有 `/scan` 无数据时，先检查：

If only `/scan` has no data, first check:

```bash
ros2 topic info /scan -v
gz topic -l | grep -F '/world/group7_test/model/turtlebot4/link/rplidar_link/sensor/rplidar/scan'
```

如果官方 `/scan` 已有发布者，不重复补桥，先查该桥和 Gazebo 传感器；只有确认没有 ROS 发布者，而 Gazebo 有对应雷达话题时，才在此终端运行：

If an upstream `/scan` publisher already exists, inspect that bridge and the Gazebo sensor rather than adding a duplicate. Run the following in this terminal only when there is no ROS publisher and the corresponding Gazebo lidar topic exists:

```bash
ros2 run ros_gz_bridge parameter_bridge \
  '/world/group7_test/model/turtlebot4/link/rplidar_link/sensor/rplidar/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan' \
  --ros-args \
  -r __node:=group7_lidar_bridge \
  -r /world/group7_test/model/turtlebot4/link/rplidar_link/sensor/rplidar/scan:=/scan \
  -p use_sim_time:=true
```

补桥后保持该终端运行，并另开终端确认 `/scan`。本场景 world 名称必须为 `group7_test`；自定义另一名称时须相应调整 Gazebo 侧路径。

Keep this terminal running after adding the bridge, and verify `/scan` in another terminal. The world name for this scene must be `group7_test`; if you use a different world name, update the Gazebo-side topic path accordingly.

### 6.3 终端 2：SLAM / Terminal 2: SLAM

```bash
cd ~/group7_demo1/Intelligent-Robotics-project-group-7
source ./group7_env.sh
ros2 launch localisation_mapping slam_mapping.launch.py use_sim_time:=true rviz:=false
```

在检查终端确认：

Verify in the check terminal:

```bash
timeout 20s ros2 lifecycle get /slam_toolbox
timeout 30s ros2 topic echo /map nav_msgs/msg/OccupancyGrid \
  --field info --once \
  --qos-durability transient_local --qos-reliability reliable
ros2 run tf2_ros tf2_echo map base_link --ros-args -p use_sim_time:=true
```

生命周期应为 active，地图宽高应大于零，并能查询 TF。`tf2_echo` 最初短暂等待后开始输出通常是接收 TF 的过程；检查完用 `Ctrl+C` 结束这个查询命令。

The lifecycle state should be active, map width and height should be greater than zero, and TF lookup should work. A short initial wait followed by output from `tf2_echo` is usually the process of receiving TF. End this query with `Ctrl+C` after checking.

不要同时启动 AMCL 或让 PF 也发布 `map → odom`。

Do not simultaneously start AMCL or let the PF also publish `map → odom`.

### 6.4 终端 3：Nav2 / Terminal 3: Nav2

```bash
cd ~/group7_demo1/Intelligent-Robotics-project-group-7
source ./group7_env.sh
ros2 launch meg_navigation navigation.launch.py \
  use_sim_time:=true start_mission:=false
```

`start_mission:=false` 必须保留，后面将单独启动带本版参数的任务管理器。检查终端确认：

Keep `start_mission:=false`: the mission manager will be started separately below with this version’s parameters. Verify in the check terminal:

```bash
timeout 20s ros2 lifecycle get /controller_server
timeout 20s ros2 lifecycle get /planner_server
timeout 20s ros2 lifecycle get /bt_navigator
ros2 param get /bt_navigator default_server_timeout
```

三个节点应为 active，BT 超时应为 `2000`。如果一直等待某个 `get_state` 服务，先排查对应节点是否存在和是否退出，不重复开第二套 Nav2。

All three nodes should be active, and the BT timeout should be `2000`. If startup keeps waiting for a `get_state` service, check whether the corresponding node exists or has exited before starting another Nav2 instance.

### 6.5 终端 4：Docker 视觉 / Terminal 4: Docker perception

```bash
cd ~/group7_demo1/Intelligent-Robotics-project-group-7
source ./group7_env.sh
bash group7_vision_docker/group7_vision_docker.sh \
  run tracking:=true max_fps:=3 threads:=2
```

等待模型加载并看到 `Activated`。本命令使用现有相机，默认使用 `group7-vision-lite:jazzy` 镜像、`group7-vision` 容器、CPU 推理，不另开仿真。Docker 运行时与宿主机使用同一域号 42、CycloneDDS 和公共 XML，使用 host 网络。

Wait for the model to load and report `Activated`. This command uses the existing camera, the default `group7-vision-lite:jazzy` image, the `group7-vision` container and CPU inference; it does not start another simulation. At runtime, Docker shares domain 42, CycloneDDS and the XML configuration with the host, using host networking.

`perception_only.launch.py` 提供检测、深度和跟踪；自动 `map` 坐标交接在下一终端单独启动。

`perception_only.launch.py` provides detection, depth estimation and tracking. Automatic `map`-frame target handoff is started separately in the next terminal.

### 6.6 终端 5：自动目标交接，在容器内执行 / Terminal 5: automatic target handoff inside the container

先在 Ubuntu 主机执行：

First run on the Ubuntu host:

```bash
cd ~/group7_demo1/Intelligent-Robotics-project-group-7
bash group7_vision_docker/group7_vision_docker.sh shell
```

进入容器后，在容器提示符下执行：

After entering the container, run at the container prompt:

```bash
python3 /group7_vision_tools/auto_rescue_target.py \
  --ros-args \
  -p use_sim_time:=true \
  -p publish_to_mission:=true
```

`/group7_vision_tools` 是 Docker 内挂载路径，不能直接在宿主机执行同一条 Python 路径。程序等待稳定人物观测属于正常现象；不需要手动选择 track_id。

`/group7_vision_tools` is a mount path inside Docker; do not execute that same Python path directly on the host. Waiting for stable person observations is normal. Manual track_id selection is not required.

默认确认条件包括：只有一个符合条件的 confirmed 轨迹、置信度至少 0.6、有效深度、至少 5 个不同观测时间戳、时间跨度至少 0.5 个仿真秒，以及 map 平面位置稳定。没有人物时不会发布救援目标。

The default confirmation conditions include exactly one eligible confirmed track, a confidence score of at least 0.6, valid depth, at least 5 distinct observation timestamps spanning at least 0.5 simulation seconds, and a stable position in the map plane. No rescue target is published when no person is present.

### 6.7 终端 6：开始搜寻任务 / Terminal 6: start the search mission

先确认前面所有环节正常，再启动任务：

Start the mission only after confirming that every preceding stage is working:

```bash
cd ~/group7_demo1/Intelligent-Robotics-project-group-7
source ./group7_env.sh
ros2 run meg_navigation rescue_mission --ros-args \
  -p use_sim_time:=true \
  -p target_response:=hold \
  -p goal_timeout_s:=600.0 \
  -p mission_timeout_s:=3600.0 \
  -p require_recording_ack:=true
```

任务先等待地图和 Nav2，需要时脱离充电座，然后记录本轮基地并开始探索。维护者环境中已观测到多个探索目标返回 `Nav2 status 4`，表示这些导航目标成功。

The mission first waits for a map and Nav2, undocks if necessary, records the base for this run and begins exploration. Several exploration goals have returned `Nav2 status 4` in the maintainer’s environment, indicating successful completion of those navigation goals.

任务管理器必须从期望的起始区域开始运行。如果先把小车开到人物附近再新启动任务，那里会成为它记录的基地，而不是最初出生点。

Start the mission manager in the intended starting area. If you first drive the robot close to the person and then start a new mission, that location will be recorded as its base rather than the original spawn point.

### 6.8 终端 7：可选 RViz / Terminal 7: optional RViz

```bash
cd ~/group7_demo1/Intelligent-Robotics-project-group-7
source ./group7_env.sh
rviz2 --ros-args -p use_sim_time:=true
```

设置 Fixed Frame 为 `map`，按需 Add：

Set Fixed Frame to `map` and add the displays you need:

| 显示项<br>Display | Topic / 设置<br>Topic / settings |
|---|---|
| Map | `/map`；需要时设置 Transient Local / Reliable<br>`/map`; use Transient Local / Reliable if needed |
| LaserScan | `/scan`；Reliability 设为 Best Effort<br>`/scan`; set Reliability to Best Effort |
| TF | 检查机器人和传感器坐标关系<br>Inspect robot and sensor frame relationships |
| Image | `/oakd/rgb/preview/image_raw`；需要时使用 Best Effort<br>`/oakd/rgb/preview/image_raw`; use Best Effort if needed |

自主探索时不要同时通过 RViz 发送另一组导航目标。

Do not send a second set of navigation goals through RViz during autonomous exploration.

## 7. 交接成功的验证 / Verify successful handoff

在检查终端加载公共环境后：

After sourcing the shared environment in the check terminal, run:

```bash
ros2 topic info /rescue_target -v
```

应看到 `auto_rescue_target` 发布，以及 `meg_rescue_mission` 订阅。发布者和订阅者存在只表示接口已连接；还要验证人物出现时能收到实际坐标和停车状态。

You should see `auto_rescue_target` as the publisher and `meg_rescue_mission` as a subscriber. Endpoints alone confirm connectivity; also verify that a visible person produces actual coordinates and a stop state.

相机看不到人时，`detections: []`、空的 tracks 或自动节点等待属于正常情况。人物被稳定确认后：

When the camera cannot see a person, `detections: []`, empty tracks or the automatic node waiting are normal. Once a person has been stably confirmed, run:

```bash
ros2 topic echo /rescue_target geometry_msgs/msg/PointStamped --once
```

消息应包含：

The message should contain:

```text
header:
  stamp: <原始观测的仿真时间 / source observation simulation time>
  frame_id: map
point:
  x: <有限数值 / finite value>
  y: <有限数值 / finite value>
  z: <有限数值 / finite value>
```

任务预期日志：

Expected mission logs:

```text
Rescue target received at (...)
TARGET_STOPPING: Target confirmed; cancelling exploration and checking stop
TARGET_HOLD: Target reported; robot stopped; waiting for operator command
```

查看完整告警：

Read the complete alert:

```bash
ros2 topic echo /meg_navigation/alert std_msgs/msg/String \
  --field data --once --full-length \
  --qos-durability transient_local --qos-reliability reliable
```

应看到 `state=TARGET_HOLD`、`stop_confirmed=true`，以及目标 `map` 坐标与观测时间。继续观察十几秒，确认 Gazebo 中小车确实停住，日志不再发新的探索目标。

Look for `state=TARGET_HOLD`, `stop_confirmed=true`, the target’s `map` coordinates and its observation time. Observe for another ten or more seconds to confirm the robot is physically stationary in Gazebo and no new exploration goals are being sent.

告警是 JSON 字符串，使用 Reliable + Transient Local 保存节点存活期间的最新状态，便于后打开的订阅者读取；它不是已经写入磁盘的救援档案。

The alert is a JSON string. Reliable + Transient Local retains the latest state while the node remains alive so that later subscribers can read it. It is not a rescue record already saved to disk.

## 8. ROS 接口约定 / ROS interface contract

| Topic / 服务<br>Topic / service | 类型<br>Type | 坐标与用途<br>Frame and purpose |
|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | 所有算法节点共用的仿真时间<br>Shared simulation time for all algorithm nodes |
| `/scan` | `sensor_msgs/msg/LaserScan` | 雷达帧见消息 header，距离单位 m<br>Lidar frame is specified in the message header; ranges are in m |
| `/odom` | `nav_msgs/msg/Odometry` | 底盘里程计及速度，m/s、rad/s<br>Base odometry and velocity, in m/s and rad/s |
| `/map` | `nav_msgs/msg/OccupancyGrid` | SLAM 地图，frame 为 `map`<br>SLAM map in the `map` frame |
| `/tf`、`/tf_static` | `tf2_msgs/msg/TFMessage` | 含 `map → odom → base_link → sensors`<br>Includes `map → odom → base_link → sensors` |
| `/oakd/rgb/preview/image_raw` | `sensor_msgs/msg/Image` | RGB 图像<br>RGB images |
| `/oakd/rgb/preview/depth` | `sensor_msgs/msg/Image` | 深度图；encoding 以实际消息为准<br>Depth images; inspect the actual message encoding |
| `/oakd/rgb/preview/camera_info` | `sensor_msgs/msg/CameraInfo` | 相机标定参数<br>Camera calibration parameters |
| `/perception/people/detections2d` | `vision_msgs/msg/Detection2DArray` | 人体检测框<br>Person detection bounding boxes |
| `/perception/people/depth_estimates` | `std_msgs/msg/String` | 深度与相机 optical 坐标的 JSON<br>JSON with depth and camera optical coordinates |
| `/perception/people/tracks` | `std_msgs/msg/String` | 跟踪轨迹与有效三维观测的 JSON<br>JSON with tracks and valid 3D observations |
| `/perception/people/target_map` | `geometry_msgs/msg/PointStamped` | 自动确认的目标 map 坐标<br>Automatically confirmed target position in `map` |
| `/rescue_target` | `geometry_msgs/msg/PointStamped` | 视觉交给任务管理器的目标，必须为 `map`<br>Target handed from vision to the mission manager; must use `map` |
| `/meg_navigation/status` | `std_msgs/msg/String` | 任务状态<br>Mission state |
| `/meg_navigation/alert` | `std_msgs/msg/String` | 目标与任务状态的 JSON 告警<br>JSON alert containing target and mission state |
| `/cmd_vel` | `geometry_msgs/msg/TwistStamped` | 本版底盘速度接口，由 Nav2 控制链输出<br>Base velocity interface in this version, produced by the Nav2 control chain |
| `/meg_navigation/approach_target` | `std_srvs/srv/Trigger` | 停车等待后请求安全接近<br>Request a safe approach after alert hold |
| `/meg_navigation/return_to_base` | `std_srvs/srv/Trigger` | 请求返回本轮记录的基地<br>Request return to the base recorded for this run |
| `/rescue_recorded` | `std_msgs/msg/Bool` | 外部程序确认已保存真实照片与位置<br>External confirmation that an actual image and position have been saved |

手动的 `select_target/get_target` 功能仍保留，但本版单目标自动搜寻不依赖它。跟踪接口里的 `selected_id=null`、`state=IDLE` 不代表没有检测到人物；自动交接节点直接读取有效 confirmed tracks。

The manual `select_target/get_target` interface remains available, but this version’s automatic single-target search does not depend on it. `selected_id=null` or `state=IDLE` in the tracking interface does not imply that no person was detected: the automatic handoff node reads valid confirmed tracks directly.

所有位置使用消息声明的坐标系。`map` 坐标不是 Gazebo 世界真值；相机 optical 坐标也不是 `base_link`。自动目标保留源观测时间，并在后续周期重发同一条静止目标记录，不把重发时间伪装成新观测。目标 z 通常对应被测人体区域的高度，二维导航使用 x/y。

Interpret every position in the frame declared by its message. `map` coordinates are not Gazebo world ground truth, and camera optical coordinates are not `base_link` coordinates. The automatic target retains its source observation time and periodically repeats the same stationary-target record without presenting the repeat time as a new observation. Target z normally represents the height of the measured body region; 2D navigation uses x/y.

## 9. 停车告警后的操作 / Actions after a stop alert

保持等待：不发送指令即可。`TARGET_HOLD` 不关闭相机、SLAM、视觉和通信，人工等待时间不计入任务执行超时。

To keep waiting, send no command. `TARGET_HOLD` leaves the camera, SLAM, perception and communications running. Operator waiting time is excluded from the mission execution timeout.

在原生检查终端加载公共环境后，可选择请求安全接近：

After sourcing the shared environment in a native check terminal, you may request a safe approach:

```bash
ros2 service call /meg_navigation/approach_target std_srvs/srv/Trigger '{}'
```

或者直接返回本轮基地：

Alternatively, return directly to the base recorded for this run:

```bash
ros2 service call /meg_navigation/return_to_base std_srvs/srv/Trigger '{}'
```

两者选择一个，不要同时发。服务返回 `success=true` 表示已接受请求，不表示已经到达。默认 hold 模式没有安全接近路线时会留在等待状态，不擅自恢复探索。

Choose one action rather than sending both at once. A service response of `success=true` means the request was accepted, not that the robot has arrived. In the default hold mode, the robot remains waiting if no safe approach route exists, rather than automatically resuming exploration.

`require_recording_ack=true` 时，接近成功后进入 `WAIT_RECORDING`，等待外部记录程序保存照片与位置后发布 `/rescue_recorded=true`；默认记录等待上限是 60 个真实秒。记录模块尚未接入时，应在等待超时前明确请求返航，或在专门的“跳过记录”测试中启动任务时设 `require_recording_ack:=false`。后者不会自动生成照片，不计作已完成真实记录。

With `require_recording_ack=true`, a successful approach enters `WAIT_RECORDING` and waits for an external recorder to save the image and position, then publish `/rescue_recorded=true`. The default recording wait limit is 60 wall-clock seconds. Until a recorder is integrated, explicitly request return before the wait expires, or start a dedicated skip-recording test with `require_recording_ack:=false`. The latter does not create an image and does not count as actual recording.

直接返航可以验证返回能力，但跳过接近或记录时，不应据此宣称完成 proposal 的全部任务。

Returning directly can test the return capability. Skipping approach or recording must not be reported as fulfilling every requirement in the proposal.

## 10. 停止与开始下一轮 / Stop and start the next run

### 临时停止探索，保留仿真和视觉 / Temporarily stop exploration while retaining simulation and vision

先在任务管理器终端按 `Ctrl+C`，阻止它继续发送目标，再在原生检查终端取消残留导航目标：

First press `Ctrl+C` in the mission-manager terminal to prevent further goals, then cancel any remaining navigation goal from the native check terminal:

```bash
ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal '{}'
```

确认小车停车。只关闭任务管理器不保证 Nav2 中已接受的目标自动取消。

Confirm the robot has stopped. Closing the mission manager alone does not guarantee cancellation of a goal already accepted by Nav2.

### 完整结束本轮 / End the complete run

1. 按上一小节停止任务并取消目标。<br>Stop the mission and cancel its goal as described above.
2. 在终端 5 按 `Ctrl+C` 停止自动目标节点，输入 `exit` 退出容器 shell。<br>In Terminal 5, press `Ctrl+C` to stop the automatic target node, then type `exit` to leave the container shell.
3. 在视觉主终端按 `Ctrl+C`；也可在宿主机执行下面的 stop 命令。<br>Press `Ctrl+C` in the main vision terminal, or run the stop command below on the host.
4. 停止 Nav2、SLAM、RViz，最后停止 Gazebo 和补充雷达桥。<br>Stop Nav2, SLAM and RViz, then Gazebo and any extra lidar bridge.

```bash
bash group7_vision_docker/group7_vision_docker.sh stop
```

等待旧进程退出再开始下一轮。重新开始完整实验时，重启仿真、SLAM、自动目标和任务管理器，清除上一轮地图状态、锁定人物和基地记录。只重启任务而保留旧自动目标节点，可能重新收到上一轮锁定位置。

Wait for old processes to exit before the next run. For a fresh full experiment, restart the simulation, SLAM, automatic target node and mission manager to clear the previous map state, selected person and base record. Restarting only the mission while retaining the old automatic target node may deliver the previous locked position again.

## 11. 常见问题 / Troubleshooting

| 现象<br>Symptom | 首先检查<br>First checks |
|---|---|
| `Package not found` | 是否构建成功；是否在当前终端 source 正确环境；`ros2 pkg prefix --share ...` 指向哪里<br>Did the build succeed? Is the correct environment sourced in this terminal? Where does `ros2 pkg prefix --share ...` point? |
| 旧的 `yolo_onnxruntime_vendor/local_setup.bash` 缺失<br>Old `yolo_onnxruntime_vendor/local_setup.bash` missing | 可能加载了原生视觉失败构建的残留环境；本文视觉只在 Docker 中运行。可用新克隆目录、仅构建两个原生包来复现，不需要先删除旧数据<br>A failed native vision build may have left stale environment entries. This guide runs vision only in Docker. Reproduce from a new clone and build only the two native packages; existing data need not be deleted first |
| `permission denied ... docker.sock` | 执行 bootstrap 后是否退出登录并重新登录；普通用户的 `docker info` 是否成功<br>After bootstrap, did you log out and back in? Does `docker info` work as the normal user? |
| `Missing bundled SDK` | 本分支是否真的提交了 `group7_vision_docker/onnxruntime-linux-x64-1.20.0-group7.tgz`<br>Was `group7_vision_docker/onnxruntime-linux-x64-1.20.0-group7.tgz` actually committed to this branch? |
| `Missing perception launch` | `perception_only.launch.py` 是否位于 `group7_vision_docker/`，而不是仅在仓库根目录<br>Is `perception_only.launch.py` inside `group7_vision_docker/`, rather than only at the repository root? |
| Python 找不到 `/group7_vision_tools/...`<br>Python cannot find `/group7_vision_tools/...` | 是否把容器内路径误写在 Ubuntu 宿主机终端中执行<br>Was a container-internal path mistakenly executed in the Ubuntu host terminal? |
| 已有同名视觉容器<br>A vision container with the same name already exists | `docker ps -a` 检查上一轮是否仍在；先停止旧视觉，不并行启动同名容器<br>Check the previous run using `docker ps -a`; stop the old vision instance before starting another with the same name |
| `/scan` 无消息<br>No `/scan` messages | Gazebo 是否播放、雷达 Gazebo 话题是否存在、ROS 桥是否已启动；不要盲目叠加桥<br>Is Gazebo playing? Does its lidar topic exist? Is the ROS bridge running? Do not blindly add duplicate bridges |
| `/map` 无消息<br>No `/map` messages | SLAM 是否 active；`/clock`、`/scan`、`/odom` 和 TF 是否都正常<br>Is SLAM active? Are `/clock`, `/scan`, `/odom` and TF working? |
| 生命周期服务一直等不到<br>Lifecycle service remains unavailable | 节点是否存活、是否有相同 DDS 环境、是否存在启动错误；不要反复开重复节点<br>Is the node alive, using the same DDS environment, and free of startup errors? Avoid repeatedly starting duplicate nodes |
| `Subscription count: 0` | 是否已经启动新的 `meg_rescue_mission`，并与容器使用同一域号和 DDS 配置<br>Is the new `meg_rescue_mission` running with the same domain and DDS settings as the container? |
| 不出现救援目标<br>No rescue target appears | 相机是否能看到人物；tracks 是否 confirmed 且深度有效；精确观测时间 TF 是否可用；自动节点是否开启 `publish_to_mission`<br>Can the camera see a person? Are tracks confirmed with valid depth? Is TF available at the observation time? Is `publish_to_mission` enabled? |
| 人物已检测但 `selected_id=null`<br>Person detected but `selected_id=null` | 自动单目标流程不需要人工选择；检查自动交接输出，而不是仅看手动锁定字段<br>Automatic single-target handoff does not require manual selection; inspect the automatic output rather than only the manual-lock fields |
| 探索很慢<br>Exploration is slow | 用下方 stats 查看 real_time_factor，区分仿真慢与机器人速度低<br>Inspect real_time_factor using the stats command below to distinguish slow simulation from low robot velocity |
| 任务一直 `TARGET_HOLD`<br>Mission remains in `TARGET_HOLD` | 本版预期行为，等待操作者决定接近或返航<br>Expected behaviour: it is waiting for the operator to request approach or return |

查看仿真速度：

Check simulation speed:

```bash
gz topic -e -t /world/group7_test/stats -n 3
```

例如 real_time_factor 为 0.3，意味着约 1 个真实秒推进 0.3 个仿真秒。不要为了提速随意把物理步长增大到影响控制的程度；正式对比实验应记录并统一物理与传感器设置。

For example, a real_time_factor of 0.3 means approximately 0.3 simulation seconds advance per wall-clock second. Do not arbitrarily increase the physics step until control is affected merely to gain speed. Record and standardise physics and sensor settings for formal comparisons.

## 12. 本版复现验收 / Reproduction acceptance checklist

- [ ] 使用 `integration/merge-demo1`，保存了具体提交号。<br>Use `integration/merge-demo1` and record the exact commit.
- [ ] 原生两个包构建成功，Docker 视觉构建成功。<br>Both native packages and the Docker vision workspace build successfully.
- [ ] 仿真只有一辆机器人，`/clock` 推进。<br>Exactly one robot is present and `/clock` advances.
- [ ] `/odom`、`/scan`、RGB、深度均有数据。<br>`/odom`, `/scan`, RGB and depth data are available.
- [ ] SLAM active，`/map` 与 `map → base_link` 可用。<br>SLAM is active; `/map` and `map → base_link` are available.
- [ ] Nav2 active，BT 超时为本版的 2000 ms。<br>Nav2 is active with this version’s BT timeout of 2000 ms.
- [ ] Docker 模型 Activated；人物出现时有检测、有效深度和 confirmed 轨迹。<br>The Docker model is Activated; a visible person produces detections, valid depth and confirmed tracks.
- [ ] 自动交接节点输出 frame_id=map 的 `/rescue_target`。<br>Automatic handoff publishes `/rescue_target` with frame_id=map.
- [ ] `meg_rescue_mission` 是目标话题的订阅者。<br>`meg_rescue_mission` subscribes to the target topic.
- [ ] 发现人物后进入 `TARGET_HOLD`，实际小车停车，后续没有新探索目标。<br>Finding a person leads to `TARGET_HOLD`, the robot actually stops, and no further exploration goals are sent.
- [ ] 若测试了接近或返航，单独记录其是否成功，不与尚未实现的记录功能混为一谈。<br>Record approach/return results separately if tested; do not confuse them with recording functionality that is not yet implemented.

本版先用于功能整合与同伴复现。PF 对照实验、定位误差统计和正式任务成功率，应在后续实验版本中明确定位来源、统一地图与噪声配置，再单独采集结果。

This version supports functional integration and peer reproduction first. PF comparisons, localisation error statistics and formal mission success rates require a later experiment version with explicit localisation sources and consistent maps and noise settings, followed by separate data collection.

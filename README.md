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
| 网页监控<br>Web monitoring | `group7_web_console` 展示地图、小车位姿、目标 map 坐标、状态和告警；只读，可导出 JSON 快照<br>`group7_web_console` displays the map, robot pose, target map coordinates, status and alerts; read-only, with JSON snapshot export |
| 搜索计时<br>Search timing | `mission.py` 输出仿真搜索时间 `search_sim_s` 和真实等待时间 `search_wall_s`<br>`mission.py` logs simulation search time `search_sim_s` and wall-clock waiting time `search_wall_s` |
| 实验保存<br>Experiment records | 每轮保存任务日志、提交号、源文件和配置；可从日志导出 CSV，另存网页报告与可选 rosbag<br>Save mission logs, commit, source and configuration per run; export CSV from logs, with separate web reports and optional rosbag |
| 尚待完成<br>Pending work | 自动保存真实照片与位置并确认的记录程序、完整接近记录返航验证、PF 与 odom 对照实验；其他成员与跨设备网络的复现验收<br>Automatic actual-image/position recording with acknowledgement, full approach-record-return validation, PF-versus-odom experiments, and reproduction on other members’ systems and networks |

维护者已报告在 Ubuntu/VMware 环境中验证通过多终端探索、人物检测测距、目标坐标交接、停车告警、网页展示以及 `SEARCH_RESULT` 搜索计时。网页展示通过不代表所有 Windows/其他电脑的网络连接均已验收；其他成员干净环境的复现与跨设备访问仍需各自检查。本文新增的 CSV 导出步骤做过离线样例核对，不替代真实机器人实验。

The maintainer has reported successful Ubuntu/VMware validation of multi-terminal exploration, person detection/ranging, target handoff, stop alerts, web display and `SEARCH_RESULT` timing. A working web display does not establish connectivity from every Windows or other computer; clean-environment reproduction and cross-device access still require local checks. The new CSV-export instructions were checked offline with sample logs, not through a new live robot experiment.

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
| 8，可选<br>8, optional | Ubuntu 网页服务，浏览器访问<br>Ubuntu web server and browser access | 需要网页时保持；详见 6.9<br>Keep running for the web monitor; see 6.9 |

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

需要用模式 2 时，在上面的 `run` 命令末尾加 `vision_mode:=mlp`。它用 YOLO26x-Pose 和 OAK-D 深度估计人物在 `base_link` 下的 XY。MLP 原始权重和运行权重都在 [model_weights](src/robot-CV/model_weights)，姿态模型准备和独立启动方式见 [MLP 使用说明](src/robot-CV/docs/oakd_mlp_mode.md)。

For mode 2, append `vision_mode:=mlp` to the `run` command above. It estimates the person's `base_link` XY position from YOLO26x-Pose keypoints and OAK-D depth. Both MLP weight files are in [model_weights](src/robot-CV/model_weights). See the [MLP setup notes](src/robot-CV/docs/oakd_mlp_mode.md) for the pose model and launch options.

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

下面命令同时启动任务和保存日志，替代旧的不带 `tee` 的启动命令；只执行其中一种，不要启动两个任务管理器。`RUN_DIR` 会打印本轮数据目录。其他终端不会自动继承这个变量，后续需要时复制这一完整路径。

The command below starts the mission and saves its log, replacing the old command without `tee`. Run one version only, not two mission managers. `RUN_DIR` prints the current data directory. Other terminals do not automatically inherit this variable; copy the complete path when needed later.

```bash
cd ~/group7_demo1/Intelligent-Robotics-project-group-7
source ./group7_env.sh

# ZH: 每轮使用独立目录；保留终端输出和实验所用配置。
# EN: Use a separate directory per run; retain output and configuration.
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

### 6.9 终端 8：网页监控，可选 / Terminal 8: optional web monitor

将完整的 `group7_web_console/` 放在仓库根目录，与 `group7_env.sh` 同级。网页是额外的只读监控程序，不需要再执行 `colcon build`。建议在启动任务前打开，任务运行中再打开也可以。详细说明见 [网页工具 README](group7_web_console/README.md)。

Place the complete `group7_web_console/` folder at the repository root beside `group7_env.sh`. This additional read-only monitor needs no extra `colcon build`. Prefer opening it before the mission, although joining during a mission is also supported. See the [web tool README](group7_web_console/README.md) for details.

在 Ubuntu 原生 ROS 终端中启动，不要在视觉 Docker shell 中执行：

Start it in a native Ubuntu ROS terminal, not in the perception Docker shell:

```bash
cd ~/group7_demo1/Intelligent-Robotics-project-group-7
source ./group7_env.sh
python3 group7_web_console/server.py --host 0.0.0.0 --port 8080
```

在同一 Ubuntu 的浏览器先打开：

First open this in a browser on the same Ubuntu system:

```text
http://127.0.0.1:8080
```

Windows 不需要安装 ROS，只需能通过网络访问这台 Ubuntu。Ubuntu 用 `hostname -I` 或 `ip -4 addr` 查询实际网卡地址，再在 Windows 浏览器打开 `http://<Ubuntu-IP>:8080`，其中 `<Ubuntu-IP>` 必须替换为实际地址。`0.0.0.0` 是监听地址，不是浏览器目的地址；Docker 网桥地址也不一定可从 Windows 访问。

Windows needs no ROS installation, only network access to Ubuntu. Use `hostname -I` or `ip -4 addr` on Ubuntu to find the actual adapter address, then open `http://<Ubuntu-IP>:8080` on Windows, replacing the placeholder. `0.0.0.0` is the listening address, not the browser destination, and Docker bridge addresses may not be reachable from Windows.

VMware NAT 下宿主机和其他局域网电脑的可达性不同；跨电脑访问可能需要桥接或端口转发。先完成 Ubuntu 本机页面验收，再单独验证网络。ROS 节点仍在 Ubuntu 内使用原来的 CycloneDDS、域号 42 和 LOCALHOST 设置；Windows 连接 HTTP，不需要因此开启跨机器 DDS。服务仅用于可信局域网，此版本没有登录认证，不开放到公网。

With VMware NAT, reachability from the host and from other LAN computers differs; cross-device access may require bridging or port forwarding. Verify the local Ubuntu page first, then networking separately. ROS remains on Ubuntu with CycloneDDS, domain 42 and LOCALHOST. Windows uses HTTP, so cross-machine DDS is unnecessary. Use a trusted LAN only: this version has no login authentication and should not be exposed publicly.

| 网页显示 / Display | 数据来源 / Source | 解释 / Interpretation |
|---|---|---|
| 地图 / Map | `/map` | SLAM 栅格地图 / SLAM occupancy grid |
| 小车位置、朝向 / Robot position and heading | TF `map ← base_link` | 不是直接把 `/odom` 当 map 位姿 / Odometry is not treated directly as map pose |
| 人物 XYZ / Person XYZ | `/rescue_target`；晚加入可由 `/meg_navigation/alert` 恢复 / Target topic; latched alert can recover it for late viewers | `frame_id=map`，Z 为视觉测量区域高度 / Map frame, with Z at the visual measurement region |
| 任务、停车与记录状态 / Mission, stop and recording state | `/meg_navigation/status`、`/meg_navigation/alert` | 展示现有消息，不代替真实停车和记录验证 / Display existing messages, not a substitute for stop/recording verification |
| 实测速度 / Measured speed | `/odom` | 线速度 m/s、角速度 rad/s / Linear m/s and angular rad/s |
| 可选规划路径 / Optional planned path | `/plan` | 缺失不影响地图与目标展示 / Map and target displays still work if absent |

网页支持平移、缩放、适配地图、跟随小车、中英文切换、复制目标坐标和导出 JSON。网页不发布速度、不发送目标、不调用靠近/返航服务，也不发送 `/rescue_recorded`。关闭网页或停止网页服务器不会让机器人停车。

The page supports panning, zooming, fitting, following the robot, Chinese/English switching, coordinate copying and JSON export. It publishes no velocity, sends no goal, invokes no approach/return service and sends no `/rescue_recorded` acknowledgement. Closing the page or web server does not stop the robot.

网页所有叠加位置按 `map` 解释，不冒充 Gazebo 世界真值。任务状态主题只在变化时发布，晚加入可能短暂显示 UNKNOWN。目标的“确认距今”增长是因为保留原确认时间，并不自动表示静止目标丢失。断线时页面标注缓存状态；不能仅凭旧画面判断机器人当前状态。

All overlaid positions are interpreted in `map`, not as Gazebo world ground truth. Mission status is change-driven, so a late viewer may initially see UNKNOWN. Increasing target confirmation age reflects the retained original timestamp, not necessarily loss of a stationary target. Disconnected pages label cached data; an old view does not establish the robot's current state.

“导出当前报告 JSON”保存到运行浏览器的电脑下载目录，不会自动保存到 Ubuntu 的实验目录。报告包含当前目标、任务/告警和有限事件，不包含相机照片、完整地图文件、完整轨迹或 `SEARCH_RESULT` 搜索耗时。实验保存见第 10 节；真实搜索时间以任务日志为准。

“Export current report JSON” downloads to the computer running the browser, not automatically into Ubuntu's experiment directory. It contains current target, mission/alert and bounded events, not camera photos, a complete map file, a full trajectory or `SEARCH_RESULT` timing. See Section 10 for experiment storage; use mission logs as the search-time source.

只想在 Windows 预览界面时，可双击工具目录的 `start_demo_windows.bat`，需要 Python 3.10 或更新版本。这个模式的地图、位置和告警均为明确标记的合成数据，不能作为真实实验记录。正式监控无需在 Windows 运行此脚本，只需访问 Ubuntu 的网址。

For an offline Windows interface preview, run `start_demo_windows.bat` with Python 3.10 or newer. Its map, positions and alerts are explicitly labelled synthetic and are not experimental evidence. Live monitoring only needs a browser visiting Ubuntu; do not run that demo script for real data.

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
SEARCH_RESULT: search_sim_s=<仿真秒 / simulation seconds>, search_wall_s=<真实秒 / wall seconds>, target_x=..., target_y=...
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

## 9. mission 搜索计时 / Mission search timing

### 9.1 指标定义 / Metric definition

本版新增的是独立的搜索计时日志，原来的任务与导航超时保护继续使用其既有的真实时间逻辑。搜索起点是完成等待、离座和基地记录后，第一次进入 `EXPLORING: Starting frontier exploration`；终点是 `on_target()` 第一次接受合法、有限、`frame_id=map` 的 `/rescue_target`。它衡量“开始探索到任务管理器获知确认目标”，包括探索、视觉确认与消息交接等待。

This adds a separate search-timing log while retaining existing wall-clock mission/navigation timeout protections. Timing starts at the first `EXPLORING: Starting frontier exploration`, after readiness, undocking and base capture. It ends when `on_target()` first accepts a valid, finite, map-frame `/rescue_target`. This measures exploration start to the mission manager receiving a confirmed target, including exploration, visual confirmation and handoff waiting.

```text
WAIT_READY → UNDOCKING（如需要 / if needed）→ CAPTURE_BASE
    → EXPLORING [start / 开始]
    → first accepted /rescue_target [end / 结束]
    → TARGET_STOPPING → TARGET_HOLD
```

| 字段 / Field | 单位 / Unit | 含义 / Meaning |
|---|---|---|
| `search_sim_s` | 仿真秒 / simulation seconds | 起终点 `self.get_clock().now().nanoseconds` 差值除以 1e9；必须开启 `use_sim_time=true` / Difference between start/end ROS clock nanoseconds, divided by 1e9; requires simulation time |
| `search_wall_s` | 真实秒 / wall-clock seconds | 同一区间的 `time.monotonic()` 差值 / Monotonic wall-clock duration over the same interval |
| `target_x`、`target_y` | m | 本轮接受目标的 map 坐标 / Accepted target coordinates in map |
| `search_sim_s / search_wall_s` | 无量纲 / dimensionless | 该搜索区间的平均仿真推进比例，仅在真实耗时大于 0 时计算 / Average simulation advancement over that interval, for positive wall duration |

该指标不包含任务启动前准备、离座、发现后的停车确认、靠近或返航，也不是“YOLO 第一次看到人”的原始图像时间。`/rescue_target.header.stamp` 是源观测确认时间，不等于任务管理器接收时刻；本版明确采用接收终点，实验之间保持同一口径。

The metric excludes pre-exploration preparation, undocking, post-detection stop confirmation, approach and return. It is not the raw image time when YOLO first sees a person. `/rescue_target.header.stamp` marks source-observation confirmation, not mission receipt; this version consistently uses the receipt endpoint.

RTF 变化时直接读取 `/clock` 的起终点差值，不拿一个瞬时 RTF 去乘整个真实耗时。Gazebo 暂停时仿真时间不推进，真实时间仍增长；实验中如有暂停或人工操作，应记录在备注中。仿真时钟回退或世界重置时，终止并标记本轮，按第 12 节重启完整实验，不跨时钟重置拼接数据。

With varying RTF, use the ROS clock difference directly rather than multiplying total wall time by an instantaneous RTF. Pausing Gazebo stops simulation-time advancement while wall time continues; record pauses and manual interventions. If time rewinds or the world resets, end and flag that run, then restart the full experiment as in Section 12 rather than combining data across the reset.

### 9.2 已观测输出与解释 / Observed output and interpretation

维护者提供的一轮实际日志包含：

One actual run supplied by the maintainer contained:

```text
SEARCH_RESULT: search_sim_s=134.300, search_wall_s=470.588, target_x=7.891, target_y=5.850
```

这轮仿真搜索耗时为 134.300 秒，即 2 分 14.3 秒；实际等待 470.588 秒，即约 7 分 50.6 秒；区间平均比例约为 0.285。它是一轮观测，不是多轮平均、算法性能保证或整项搜救任务完成时间。

This run took 134.300 simulation seconds, or 2 minutes 14.3 seconds, and 470.588 wall seconds, approximately 7 minutes 50.6 seconds. The interval-average ratio was about 0.285. This is one observation, not a multi-run mean, performance guarantee or full rescue-completion time.

发现目标后主动取消探索时出现 `Nav2 status 5` 可以是预期取消；后续仍需确认进入 `TARGET_HOLD` 且小车实际停住。搜索成功与停车、靠近、记录、返航结果分别统计，不能只凭一条 `SEARCH_RESULT` 声称整个任务成功。

`Nav2 status 5` after detection can be the expected cancellation of exploration. Still verify `TARGET_HOLD` and an actual stop. Report target discovery, stopping, approach, recording and return separately; one `SEARCH_RESULT` does not prove full mission success.

### 9.3 确保运行和上传的是计时版本 / Verify the running and uploaded timing version

在源文件中应能找到计时标记，修改 Python 后重新构建并 source 正确工作区：

The source should contain the timing markers. After changing Python, rebuild and source the correct workspace:

如果下面 grep 没有结果，先由维护者补齐并提交计时版本，再重新构建；只替换 README 不会自动给旧 `mission.py` 添加计时功能。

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

确认 Python 实际加载的计时模块位置，而不只检查编辑器中的文件：

Check the module actually loaded by Python, not only the file open in the editor:

```bash
python3 - <<'PY'
# ZH: 检查当前环境解析出的模块和计时标记。
# EN: Check the module resolved by this environment and its timing marker.
import inspect
from meg_navigation import mission
print('mission_module =', inspect.getsourcefile(mission))
assert 'SEARCH_RESULT:' in inspect.getsource(mission), 'Timing code missing / 当前模块缺少计时代码'
PY
```

模块应指向本工作区或其 symlink 安装路径。若实际加载的是旧工程，先修正 source 的环境并重建，不继续采集混合版本的数据。

The module should resolve to this workspace or its symlink installation. If it comes from an older project, correct the sourced environment and rebuild before collecting mixed-version data.

任务运行期间在检查终端确认仿真时间参数为 True，并确认 /clock 正常。只运行一套任务管理器；每轮重启任务管理器与自动目标交接节点，完整对照实验还需重置起点、SLAM 与仿真，避免上一轮锁定目标被当成本轮新发现。

While the mission is running, confirm the simulation-time parameter is True and /clock works. Run one mission manager only. Restart both it and the automatic target handoff for each trial; full controlled trials also reset the start, SLAM and simulation, preventing a previously locked target from appearing as a new discovery.

```bash
ros2 param get /meg_rescue_mission use_sim_time
ros2 topic echo /clock --once
```

发布前检查提交里的内容，而不只看本地工作文件：

Before publishing, inspect the committed content rather than only the working file:

```bash
git status --short
git show HEAD:src/meg_navigation/meg_navigation/mission.py |
  grep -nE 'SEARCH_RESULT|search_start_sim_ns|search_start_wall_s'
```

没有 `SEARCH_RESULT` 可能是还没找到目标、初始化时已收到目标、计时无效或使用了旧版本。没有结果不能填 0 秒。当前代码输出日志，不自动创建 CSV 或新增计时话题；第 10 节从日志生成 CSV。CSV 缺失值留空，并另记超时、心跳故障、人工停止等实际结果。

No result can mean the target is not found yet, a target arrived before exploration, timing is invalid or old code is running. Missing timing is not zero. The current code logs results; it does not automatically create CSV or a new timing topic. Section 10 derives CSV from logs. Leave missing values empty and separately record timeout, heartbeat failure, manual stop or other actual outcomes.

## 10. 保存与整理实验数据 / Save and organise experiment data

### 10.1 每轮独立目录与原始日志 / Separate run directory and raw log

第 6.7 节的启动命令会创建唯一目录、保存任务日志，并复制本轮使用的任务源文件、导航/SLAM 配置和世界文件。`tee` 同时保留终端显示和磁盘日志；这些记录不会因网页关闭而丢失。建议从首次探索前就使用该命令，不要找到目标之后才开始录任务日志。

The Section 6.7 command creates a unique directory, saves the mission log and copies the mission source, navigation/SLAM configuration and world file used in the run. `tee` retains both terminal output and a disk log, independently of the web page. Use it before exploration starts rather than beginning mission logging after the target is found.

```text
experiment_data/
└── search_YYYYMMDD_HHMMSS_XXXXXX/
    ├── mission.log
    ├── git_commit.txt
    ├── git_status.txt             # ZH: Git 克隆时保存。 EN: Saved for a Git clone.
    ├── working_tree.patch        # ZH: 已跟踪文件的未提交改动。 EN: Uncommitted tracked-file changes.
    ├── mission_source.py
    ├── config/
    │   ├── nav2_tb4_astar.yaml
    │   ├── slam_params.yaml
    │   └── group7_test.sdf
    ├── result.csv                # ZH: 后处理生成。 EN: Generated by post-processing.
    ├── notes.txt                 # ZH: 人工填写。 EN: Manually completed.
    ├── web_report.json           # ZH: 浏览器导出后手动归档，可选。 EN: Manually archive a browser export; optional.
    └── rosbag/                   # ZH: 可选原始消息。 EN: Optional raw messages.
```

Git 提交号不能完整代表未提交改动，因此同时保存源文件、配置和 tracked-file diff。未跟踪文件不包含在 diff 中，新增运行代码也要提交或另存。ZIP 下载没有 Git 历史时，`git_commit.txt` 会标记 `unknown_zip_or_no_git`；正式实验应手工记录对应发布提交号，或优先使用 Git 克隆。

A commit ID does not capture uncommitted changes, so retain source/configuration and a tracked-file diff too. Untracked files are absent from that diff; commit or separately retain newly added runtime code. For ZIP downloads without Git history, the commit file records `unknown_zip_or_no_git`; manually record the release commit or preferably use a Git clone for formal trials.

### 10.2 运行时参数、告警与仿真设置 / Runtime parameters, alert and simulation settings

`RUN_DIR` 只在创建它的终端及其子进程中有效。任务正运行时，在另一个已加载公共环境的 Ubuntu 检查终端执行下面的 `read`，粘贴第 6.7 节打印的完整目录路径。`ls` 报错时先改正路径，不继续保存。不要重新创建另一个“本轮”目录，也不要通过另开任务管理器来获取参数。

`RUN_DIR` exists only in the shell that created it and its children. While the mission runs, use `read` below in another Ubuntu check terminal with the shared environment loaded, and paste the complete directory printed in Section 6.7. Correct any `ls` error before continuing. Do not create a different directory for the same run or start another mission manager to obtain parameters.

```bash
cd ~/group7_demo1/Intelligent-Robotics-project-group-7
source ./group7_env.sh
read -r -p 'Paste current RUN_DIR: ' RUN_DIR
export RUN_DIR
ls -ld "$RUN_DIR"
```

运行时参数可能被命令行或 `ros2 param set` 覆盖，所以仅复制 YAML 还不够。健康运行时执行：

CLI overrides or `ros2 param set` can change runtime parameters, so YAML copies alone are insufficient. During healthy operation, run:

```bash
timeout 20s ros2 param dump /meg_rescue_mission > "$RUN_DIR/mission_parameters.yaml"
timeout 20s ros2 param dump /controller_server > "$RUN_DIR/controller_parameters.yaml"
timeout 20s ros2 param dump /slam_toolbox > "$RUN_DIR/slam_parameters.yaml"
timeout 30s gz topic -e -t /world/group7_test/stats -n 5 > "$RUN_DIR/gazebo_stats.txt"
```

检查生成文件非空；超时或服务无响应时记录异常，不把空文件当作参数已保存。stats 保存的是若干 RTF 样本和物理步长，不等同于搜索全区间平均值。

Check that the generated files are non-empty. Record timeouts/unresponsive services rather than treating an empty file as a successful parameter dump. The stats file contains sampled RTF values and the physics step, not the whole-search interval average.

找到目标并进入 HOLD 后、任务节点还活着时，可保存原始告警文本：

After a target is found and HOLD is reached, while the mission node is still alive, save the alert text:

```bash
timeout 30s ros2 topic echo /meg_navigation/alert std_msgs/msg/String \
  --field data --once --full-length \
  --qos-durability transient_local --qos-reliability reliable \
  > "$RUN_DIR/alert_message.txt"
```

网页点击“导出当前报告 JSON”后，将浏览器下载的文件手动复制/移动到同一轮目录，命名为 `web_report.json`。若浏览器在 Windows，文件最初保存在 Windows，不会自动出现在 Ubuntu。JSON 是当前状态快照，不包含本版新增搜索耗时，也不代表已拍照或已发送记录确认。

After exporting the web report, manually copy/move the browser download into that same run directory as `web_report.json`. A Windows browser downloads to Windows, not automatically to Ubuntu. This is a current-state snapshot without the new search-timing fields; it does not establish that a photo was saved or a recording acknowledgement sent.

### 10.3 从任务日志生成 CSV / Generate CSV from the mission log

下面的后处理脚本读取已保存的 `mission.log`，不修改机器人或 `mission.py`。可以在找到目标后用检查终端运行，也可以正常停止任务后运行；若任务尚未找到目标就导出，应在结束时重新生成。确保本终端 `RUN_DIR` 指向正确目录。

The post-processing script below reads the saved `mission.log` and changes neither the robot nor `mission.py`. Run it in the check terminal after discovery, or after normally stopping the mission. If exported before discovery, regenerate it at the end. Ensure this shell's `RUN_DIR` points to the correct run.

```bash
python3 - <<'PY'
# ZH: 将单轮任务日志导出为一行 CSV，缺失耗时留空。
# EN: Export one run as one CSV row, leaving absent timing empty.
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
    raise SystemExit('Multiple SEARCH_RESULT records: split trials first / 多条结果，请先拆分实验')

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
        raise SystemExit('Invalid timing / 无效计时，请核查日志')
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

CSV 使用 UTF-8 BOM，便于 Excel 打开。`target_x/y_map_m` 保留日志里的三位小数；需要更高精度 XYZ 时另存原始目标消息或网页 JSON。`target_hold_recorded` 与 `mission_failed_recorded` 只表示日志中是否出现对应状态，不是自动完成实验验收；`not_recorded` 可能是尚未发生、未捕获或节点异常。

The CSV uses UTF-8 BOM for Excel. Target XY retains the log's three-decimal precision; save the raw target message or web JSON for higher-precision XYZ. The HOLD/FAILED columns report whether those states appeared in the log, not automated trial acceptance. `not_recorded` can mean not yet occurred, not captured or a node fault.

每轮另建 `notes.txt`，至少记录：最终结果（发现并停车、未发现超时、导航故障、人工终止或仍在运行）、任务参数、出生点、世界版本/物理步长、机器资源、视觉帧率/线程数、是否启用网页/RViz/rosbag、人工暂停或移动、是否做了靠近/返航。地图或导航故障轮次要保留，不能从成功率分母中悄悄移除；正式统计先约定成功、失败和排除规则。

Create `notes.txt` per run with at least the final outcome (found-and-held, no-target timeout, navigation fault, manual termination or still running), mission parameters, spawn pose, world version/physics step, machine resources, perception FPS/threads, web/RViz/rosbag settings, pauses/manual motion and any approach/return test. Retain fault runs rather than silently removing them from success-rate denominators; predefine success, failure and exclusion rules.

### 10.4 可选：保存地图与 ROS 原始消息 / Optional map and raw ROS messages

只需要搜索耗时表时，任务日志与 CSV 已足够；调试定位、轨迹和目标交接时可额外录 rosbag。现有机器资源有限，不默认录 RGB/深度/点云，也不使用 `-a` 全量录制。相同实验组保持相同记录设置，避免将额外记录负担误当算法差异。

Mission logs and CSV suffice for the search-time table. For localisation, trajectory and handoff diagnostics, optionally record rosbag. With limited resources, do not record all topics or default to RGB/depth/point clouds. Use consistent recording settings across compared runs so overhead is not mistaken for an algorithm difference.

如需完整搜索消息，应在首次进入 EXPLORING 前开始录制。可以先在终端 6 执行第 6.7 节的目录准备命令，暂缓执行末尾任务启动命令；在新终端读入同一 RUN_DIR 并启动 recorder，再回终端 6 执行那一条任务命令。不要重新执行目录准备段，以免创建不同目录。

To capture the whole search, start recording before the first EXPLORING transition. Run Section 6.7's directory-preparation commands in Terminal 6 first, postponing its final mission command. In another terminal, load the same RUN_DIR and start the recorder, then return to Terminal 6 and run that mission command once. Do not repeat directory preparation and accidentally create a different directory.

检查已安装录制工具；缺少时才安装：

Check for recording support, installing it only if absent:

```bash
ros2 bag record --help
# ZH: 只有上一条提示缺少工具时执行安装。
# EN: Install only if recording support is missing.
# sudo apt install ros-jazzy-rosbag2 ros-jazzy-rosbag2-storage-default-plugins
```

在已加载公共环境且 RUN_DIR 正确的原生终端中运行：

Run in a native terminal with the shared environment and correct RUN_DIR:

```bash
ros2 bag record --use-sim-time --max-cache-size 10000000 \
  -o "$RUN_DIR/rosbag" --topics \
  /clock /map /tf /tf_static /odom /plan \
  /rescue_target /meg_navigation/status /meg_navigation/alert
```

首次收到 /clock 后才写入仿真时间记录。每个输出 bag 目录必须是新目录，结束时用 Ctrl+C 正常收尾，并用 `ros2 bag info "$RUN_DIR/rosbag"` 检查实际记录的话题、数量和时长。若需 PF/odom 定位评估，再按独立实验方案增加 `/scan`、`/sim_ground_truth_pose` 等并统一坐标和时间；本节记录不自动构成公平的 PF 对照实验。离线回放与正在运行的仿真分开进行，避免两个时钟源互相干扰。

Simulation-time recording starts after the first /clock message. Use a new bag directory, stop normally with Ctrl+C, and inspect actual topics/counts/duration using `ros2 bag info "$RUN_DIR/rosbag"`. For PF/odom evaluation, add `/scan`, `/sim_ground_truth_pose` and other inputs under a separate protocol with aligned frames/times. This recording alone is not a fair PF comparison. Replay separately from a running simulation to avoid conflicting clock sources.

保存地图时，保持 SLAM 和仿真时钟运行：

Keep SLAM and the simulation clock running while saving a map:

```bash
ros2 run nav2_map_server map_saver_cli \
  -f "$RUN_DIR/map" --ros-args -p use_sim_time:=true
```

检查生成的地图 YAML 和图像文件是否存在且非空。地图文件是二维占据栅格，不包含相机照片，也不证明救援任务全部完成。

Check that the resulting map YAML and image exist and are non-empty. These are 2D occupancy-grid files, not camera images or proof of full rescue completion.

### 10.5 实验数据与 Git / Experiment data and Git

默认把大体积原始数据留在本机或小组约定的数据存储处。需要忽略整轮数据目录时，在根 `.gitignore` 中追加独立一行 `experiment_data/`；不要覆盖原有规则。`.gitignore` 不会自动移除已经跟踪的数据。要随 Git 分享小型结果表时，可将审核过的 CSV 和实验说明复制到另一个约定目录，例如 `experiment_results/`，并注明运行提交号和结果口径。

Keep large raw data locally or in agreed team storage. To exclude complete run directories, append `experiment_data/` as a separate root `.gitignore` entry without replacing existing rules; this does not untrack data already committed. Share small reviewed CSV tables and experiment notes through an agreed separate directory such as `experiment_results/`, identifying the runtime commit and metric definitions.

运行代码和 README 应上传；`build/`、`install/`、`log/`、Python 缓存、rosbag 与浏览器临时下载不应因为 `git add .` 而混入功能提交。当前自写 DWA 或旧一键启动研究文件是否保留应另行明确，不把未启用模块描述成本轮实际导航控制器。

Publish runtime code and README updates. Keep build/install/log outputs, Python caches, rosbag and temporary browser downloads out of feature commits. Decide separately whether to retain custom DWA or the old one-command-start research files; do not describe an unused module as the controller used in a recorded trial.

ROS 录制参数参考 [Jazzy rosbag2 record 实现](https://github.com/ros2/rosbag2/blob/jazzy/ros2bag/ros2bag/verb/record.py)。其他原启动步骤保持不变。

Recording options follow the [Jazzy rosbag2 record implementation](https://github.com/ros2/rosbag2/blob/jazzy/ros2bag/ros2bag/verb/record.py). The remaining original launch steps are unchanged.

## 11. 停车告警后的操作 / Actions after a stop alert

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

## 12. 停止与开始下一轮 / Stop and start the next run

### 临时停止探索，保留仿真和视觉 / Temporarily stop exploration while retaining simulation and vision

先在任务管理器终端按 `Ctrl+C`，阻止它继续发送目标，再在原生检查终端取消残留导航目标：

First press `Ctrl+C` in the mission-manager terminal to prevent further goals, then cancel any remaining navigation goal from the native check terminal:

```bash
ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal '{}'
```

确认小车停车。只关闭任务管理器不保证 Nav2 中已接受的目标自动取消。

Confirm the robot has stopped. Closing the mission manager alone does not guarantee cancellation of a goal already accepted by Nav2.

### 完整结束本轮 / End the complete run

1. 若需要，先在相关节点仍存活时按第 10 节保存网页 JSON、告警、参数与地图；rosbag 用 `Ctrl+C` 正常结束，确认数据文件存在。<br>If needed, save the web JSON, alert, parameters and map from Section 10 while their nodes are still alive. Stop rosbag normally with `Ctrl+C` and verify its files exist.
2. 按上一小节停止任务并取消目标，确认小车停车；这也会结束第 6.7 节的 `tee` 日志。<br>Stop the mission and cancel its goal as above, verifying a stop; this also ends the Section 6.7 tee log.
3. 在终端 5 按 `Ctrl+C` 停止自动目标节点，输入 `exit` 退出容器 shell。<br>In Terminal 5, press `Ctrl+C` to stop the automatic target node, then type `exit` to leave the container shell.
4. 在视觉主终端按 `Ctrl+C`；也可在宿主机执行下面的 stop 命令。<br>Press `Ctrl+C` in the main vision terminal, or run the stop command below on the host.
5. 停止网页服务（终端 8）、Nav2、SLAM、RViz，最后停止 Gazebo 和补充雷达桥。仅停止网页不会停止机器人。<br>Stop the web server (Terminal 8), Nav2, SLAM and RViz, then Gazebo and any extra lidar bridge. Stopping only the web server does not stop the robot.

```bash
bash group7_vision_docker/group7_vision_docker.sh stop
```

等待旧进程退出再开始下一轮。重新开始完整实验时，重启仿真、SLAM、自动目标和任务管理器，清除上一轮地图状态、锁定人物和基地记录。只重启任务而保留旧自动目标节点，可能重新收到上一轮锁定位置。

Wait for old processes to exit before the next run. For a fresh full experiment, restart the simulation, SLAM, automatic target node and mission manager to clear the previous map state, selected person and base record. Restarting only the mission while retaining the old automatic target node may deliver the previous locked position again.

## 13. 常见问题 / Troubleshooting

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
| 网页本机能开，Windows 无法访问<br>Web page works locally but not on Windows | 检查 Ubuntu 网卡 IP、服务监听 `0.0.0.0`、VMware 网络与防火墙；先在 Ubuntu 验证，不改变 ROS 的 LOCALHOST 设置<br>Check Ubuntu adapter IP, `0.0.0.0` binding, VMware networking and firewall; verify locally first without changing ROS LOCALHOST settings |
| 没有 `SEARCH_RESULT`<br>No `SEARCH_RESULT` | 可能还未收到目标、尚未进入探索，或运行了旧安装版本；检查第 9 节。不要把缺失值填成 0<br>The target may not yet be received, exploration may not have started, or an old installation may be running; see Section 9. Do not replace missing timing with zero |
| `collision_monitor` 心跳超时<br>`collision_monitor` heartbeat timeout | 属于导航基础设施故障；保留日志并记录为异常轮次，检查进程与生命周期响应，不当作“未找到目标”的正常结束<br>This is a navigation infrastructure fault; retain logs and classify the abnormal run, checking process and lifecycle responses rather than treating it as a normal no-target ending |

查看仿真速度：

Check simulation speed:

```bash
gz topic -e -t /world/group7_test/stats -n 3
```

例如 real_time_factor 为 0.3，意味着约 1 个真实秒推进 0.3 个仿真秒。不要为了提速随意把物理步长增大到影响控制的程度；正式对比实验应记录并统一物理与传感器设置。

For example, a real_time_factor of 0.3 means approximately 0.3 simulation seconds advance per wall-clock second. Do not arbitrarily increase the physics step until control is affected merely to gain speed. Record and standardise physics and sensor settings for formal comparisons.

## 14. 本版复现验收 / Reproduction acceptance checklist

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
- [ ] 网页可显示地图、机器人位姿和发现后的目标；记录使用的是 Ubuntu 本机还是跨设备浏览器。<br>The web page displays the map, robot pose and found target; note whether access was local Ubuntu or cross-device.
- [ ] 本轮 `mission.log`、提交号、源文件和配置已保存；成功找到时存在一条有效 `SEARCH_RESULT`。<br>Mission log, commit, source and configuration are saved; a found-target run contains one valid `SEARCH_RESULT`.
- [ ] 已按需要导出 CSV，区分仿真秒、真实秒、目标接收与停车确认；异常轮次未被删除或记为 0 秒。<br>Export CSV as needed, distinguishing simulation/wall seconds, target receipt and stop confirmation; abnormal runs are retained and not recorded as zero seconds.
- [ ] 若测试了接近或返航，单独记录其是否成功，不与尚未实现的记录功能混为一谈。<br>Record approach/return results separately if tested; do not confuse them with recording functionality that is not yet implemented.

本版先用于功能整合与同伴复现。PF 对照实验、定位误差统计和正式任务成功率，应在后续实验版本中明确定位来源、统一地图与噪声配置，再单独采集结果。

This version supports functional integration and peer reproduction first. PF comparisons, localisation error statistics and formal mission success rates require a later experiment version with explicit localisation sources and consistent maps and noise settings, followed by separate data collection.

# Group 7 统一启动入口

本包把已验证的 TurtleBot4 仿真、SLAM、Nav2、Docker 人体视觉、自动目标交接和停车告警任务组合到一个入口。它复用已经安装的机器人包和已经构建的 `group7-vision-lite:jazzy` 镜像，不重新下载模型或构建镜像。

默认行为是从 `(0,0,0)` 出生，启动软件渲染和 Gazebo GUI，边探索建图边寻找人物；发现已确认目标后停车告警，等待明确指令。代码和文档新增注释为中英双语。

## 一次安装

前提是之前的手动启动流程已经跑通，而且已经安装并构建新版 `TARGET_HOLD` 任务管理器。先停止原来的手动任务、导航、SLAM、Gazebo、自动目标和视觉进程，防止同一组话题/导航目标出现两套发布者。

将更新 ZIP 放到 Ubuntu `~/Downloads/`，执行：

```bash
cd ~/Documents/Group7/Rescued_vehicle/Intelligent-Robotics-project-group-7
unzip -o ~/Downloads/group7_bringup_update.zip -d "$PWD"
source ./group7_env.sh
colcon build --packages-select group7_bringup --symlink-install
source ./group7_env.sh
```

更新包只增加 `src/group7_bringup/`、根目录的 `group7_start.sh` 和使用说明；不会覆盖已有导航 YAML、地图、视觉脚本、任务管理器或 Docker 构建文件。只需第一次构建新包，Ubuntu 重启后不用重新编译。

## 日常使用：一个终端

```bash
cd ~/Documents/Group7/Rescued_vehicle/Intelligent-Robotics-project-group-7
bash group7_start.sh
```

脚本自动加载 `group7_env.sh`，然后执行总 launch。也可以自己加载环境后直接启动：

```bash
source ./group7_env.sh
ros2 launch group7_bringup rescue.launch.py
```

`workspace` 默认读取 `GROUP7_WS`，与启动命令当前目录无关；也可显式指定 `workspace:=/home/lucas/.../Intelligent-Robotics-project-group-7`。

## 启动顺序

1. 启动 Gazebo 和官方 TurtleBot4 Standard 生成、底盘、TF、相机及雷达桥，同时启动 Docker 视觉和自动目标节点。
2. 检查 `/clock` 确实推进、`/odom` 和 `/scan` 有新数据，再启动小组 SLAM 和 Nav2。Nav2 始终使用 `start_mission:=false`，避免重复启动任务。
3. 等待 `/map` 已有可用空闲区域、`map → base_link` TF、Nav2 三个关键服务器处于 active、导航 Action 可用，以及 RGB、深度、标定、视觉跟踪帧和自动目标交接端点均可用。
4. 只启动一个新版 `meg_rescue_mission`。没有人物时，空的跟踪帧也能通过就绪检查，不要求先检测到人才能开始探索。

这些条件以实际消息和生命周期服务响应为准，不是固定睡几秒就开始运动。初始化阶段每隔约五个真实秒打印当前缺少的输入；默认单个检查等待上限为 600 真实秒。

世界文件的绝对路径用于加载 Gazebo；SDF 内部的 world 名称单独用于桥接传感器和时钟。这样即使文件名与 world 名称不同，也不会拿文件路径拼接传感器话题。

本包直接复用官方 `turtlebot4_spawn.launch.py`，并显式关闭官方 SLAM、AMCL 和 Nav2 子入口，再使用小组自己的 SLAM 与导航入口，保持单一 `map → odom` 来源。

## 两个终端排错

终端一启动仿真、传感器、SLAM、Nav2，暂不探索：

```bash
bash group7_start.sh platform
```

终端二启动视觉和受就绪检查约束的任务：

```bash
bash group7_start.sh start_platform:=false
```

第二条命令不会再次生成机器人，也不会再次启动 SLAM/Nav2。第二个终端退出时不会关闭第一个终端持有的仿真。

需要完全拆分时也可使用：

```bash
bash group7_start.sh vision
bash group7_start.sh mission
```

每条长时间运行的命令分别占用一个终端；不要同时使用“总入口”和重复的拆分入口。

## 常用选项

| 选项 | 默认值 | 用途 |
|---|---|---|
| `gui` | `true` | 是否显示 Gazebo 三维界面 |
| `rviz` | `false` | 是否附带启动 RViz，减少默认负载 |
| `software_render` | `true` | 保留目前 VMware 已跑通的软件渲染 |
| `world_file` | 项目 `src/turtlebot4_scene/group7_test.sdf` | 世界绝对路径，world 名称从 SDF 读取 |
| `x/y/z/yaw` | 均为 `0.0` | 机器人出生位置和方向 |
| `start_platform` | `true` | 启动仿真、SLAM、Nav2 |
| `start_vision` | `true` | 启动 Docker 视觉和自动目标交接 |
| `start_mission` | `true` | 数据就绪后启动任务管理器 |
| `require_vision` | `true` | 任务开始前要求视觉流程已就绪 |
| `max_fps/threads` | `3/2` | 沿用已测试的视觉推理频率和线程数 |
| `target_response` | `hold` | 发现目标后停车等待；`approach` 使用原自动接近流程 |
| `require_recording_ack` | `true` | 保留真实图片和位置保存确认接口 |
| `goal_timeout_s` | `600.0` | 沿用已验证的单个导航目标超时，真实秒 |
| `mission_timeout_s` | `3600.0` | 沿用已验证的任务执行超时，人工停车等待不计入 |
| `startup_timeout_s` | `600.0` | 就绪检查等待上限，真实秒 |
| `lidar_fallback` | `auto` | 仅缺失 ROS 雷达发布者时尝试补桥；`off` 关闭补桥 |

示例：一个入口同时显示 Gazebo 和 RViz：

```bash
bash group7_start.sh rviz:=true
```

只关闭 Gazebo GUI、保留相机渲染与全部功能：

```bash
bash group7_start.sh gui:=false
```

仅启动平台与视觉，暂不让小车探索：

```bash
bash group7_start.sh start_mission:=false
```

手动将机器人放到人物前检查视觉时，可使用上一条命令。之后如果在该位置新启动任务，它会把该位置记录为本轮基地；完整实验应重新从起始位置启动。

## Docker、桥接与参数保留

视觉容器仍默认叫 `group7-vision`。镜像、源码、模型、容器内工作区和自动目标脚本均使用现有位置，不需要修改 `group7_vision_docker.sh`。如果同名容器已存在，启动会报错退出，防止再开一套视觉。

可继续用已有入口进入容器检查消息：

```bash
bash group7_vision_docker/group7_vision_docker.sh shell
```

容器使用与主机相同的 ROS_DOMAIN_ID、CycloneDDS 和 LOCALHOST 发现范围，共用现有 XML；CPU/内存限制仍默认 2 核和 2g。已有 `GROUP7_VISION_IMAGE`、`GROUP7_CV_DIR`、`GROUP7_VISION_CPUS`、`GROUP7_VISION_MEMORY` 等环境变量可继续使用。若改了容器名，旧 shell 入口也须使用相同的 `GROUP7_VISION_CONTAINER`。

先等待官方 `/scan` 消息；在底盘已经产生新数据后，额外留出约 20 个真实秒。如果此时没有 ROS `/scan` 发布者，并且 Gazebo 确实存在该世界的小车雷达话题，才启动补充桥。已有发布者但没有扫描数据时，不盲目叠加第二个桥，而是等待并最终报告故障。

启动时只读检查安装目录中的 `nav2_tb4_astar.yaml`。如果 `bt_navigator.default_server_timeout` 仍小于 1000 ms，会提示检查此前已经跑通的 2000 ms 配置并停止启动；本包不会自动改写该 YAML。

## 停止与发现目标后的操作

在总启动终端按一次 `Ctrl+C`，让 launch 和视觉容器完成退出。Docker 监管程序会校验本次启动的唯一标签，只尝试停止自己创建的容器，随后删除运行时容器；镜像和模型仍保留。等待日志结束后再开始下一轮，避免旧进程和旧世界还在退出。

Ctrl+C 是结束整套仿真；保持 `TARGET_HOLD` 等待时不需要按它。`TARGET_HOLD` 下接近或返航接口仍与之前一致，在新终端加载环境后选择一个：

```bash
source ./group7_env.sh
ros2 service call /meg_navigation/approach_target std_srvs/srv/Trigger '{}'
```

或者：

```bash
source ./group7_env.sh
ros2 service call /meg_navigation/return_to_base std_srvs/srv/Trigger '{}'
```

告警仍发布到 `/meg_navigation/alert`。本包不会生成照片或替你发布 `/rescue_recorded=true`；默认停车告警也不代表整套搜救已经完成。

## 排错与检查范围

若长时间打印 `Waiting for`，对应名称就是尚未就绪的环节。检查超时、视觉退出或必要自有进程退出时，会停止本次启动，而不是跳过缺失输入开始探索。

若出现同名容器，请先检查 `docker ps -a`，并停止上一轮的视觉。若提示找不到新包，检查是否完成 `colcon build --packages-select group7_bringup --symlink-install` 并重新加载环境。若提示缺少 `TARGET_HOLD` 管理器，应重新构建 `meg_navigation`。

本地检查覆盖参数、启动组合、任务门控、空检测帧、缺失/过期消息、补桥条件和 Docker 清理范围，并检查 Python、XML 与 Bash 语法。它们使用 ROS/launch 测试替身，不替代真实 Ubuntu、Docker、Gazebo 和 DDS 联调。首次运行请确认只有一辆机器人、一套 SLAM、一个任务节点，能够探索并在发现人物后再次进入 `TARGET_HOLD`。

当前通过 25 项离线检查。也可在 Ubuntu 项目根目录运行：

```bash
cd src/group7_bringup
python3 -m unittest discover -s test -v
```

接口核对参考：[TurtleBot4 Jazzy 模型生成入口](https://github.com/turtlebot/turtlebot4_simulator/blob/jazzy/turtlebot4_gz_bringup/launch/turtlebot4_spawn.launch.py)、[官方桥接入口](https://github.com/turtlebot/turtlebot4_simulator/blob/jazzy/turtlebot4_gz_bringup/launch/ros_gz_bridge.launch.py)、[ros_gz Jazzy Gazebo 启动接口](https://github.com/gazebosim/ros_gz/blob/jazzy/ros_gz_sim/launch/gz_sim.launch.py.in)。

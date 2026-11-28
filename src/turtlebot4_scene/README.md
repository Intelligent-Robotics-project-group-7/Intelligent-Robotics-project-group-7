# Group 7 · TurtleBot4 人形目标测试场景 / Human-Target Test Scene

本目录提供 Group 7 的 Gazebo 迷宫 `group7_test` 和一个站立人形救援目标，供组员使用 TurtleBot4 Standard 的 RGB、深度和雷达数据开展检测、测距与导航测试。本文对应单个人形目标版本，世界文件需同步采用下面约定的目标配置。

This directory provides the Group 7 Gazebo maze `group7_test` and one standing human rescue target for detection, ranging and navigation tests using TurtleBot4 Standard RGB, depth and LiDAR data. This guide describes the single-human-target version; the world file must use the target configuration below.

| 文件 / File | 用途 / Purpose |
| --- | --- |
| `group7_test.sdf` | 墙体、障碍物及一个人形救援目标 / Walls, obstacles and one human rescue target |
| `people_assets/stand.dae` | 站立人形的本地网格与动画资源 / Local standing-human mesh and animation resource |

## 场景布局与入口约定 / Scene layout and entrance convention

| 项目 / Item | 配置 / Configuration |
| --- | --- |
| 世界名称 / World name | `group7_test` |
| 场地范围 / Arena extent | 约 20 m × 20 m / Approximately 20 m × 20 m |
| 初始位置 / Initial position | 世界坐标 `(x, y, z) = (-9.0, 0.0, 0.0)` / World coordinates |
| 初始朝向 / Initial heading | `yaw = pi` rad，即面向世界 `-x`，朝室内 / Facing world `-x`, into the arena |
| 可见人形实体 / Visible human entity | `rescue_person`，世界位姿 `8 6 0 0 0 3.14159` / World pose |
| 原目标碰撞体 / Retained target collider | `rescue_marker`，世界位姿 `8 6 0.425 0 0 0` / World pose |
| 碰撞体尺寸 / Collider size | `0.4 × 0.4 × 0.85` m，仅保留原来的简化碰撞框 / Original simplified collision box |

起点位于东侧边界内侧正中，表示机器人已经从入口进入室内。当前约定保留封闭外墙，未添加实际可通行的门洞或开门动画。这样不会把外部大面积空地引入探索范围。若需要真实穿门演示，可另加封闭入口前室后再调整出生点。

The robot starts just inside the middle of the east boundary, representing a robot that has already entered the building. This convention retains the closed outer wall; it does not add a traversable doorway or door-opening animation. This keeps the external open ground out of the exploration area. A later doorway demonstration can add an enclosed entrance vestibule and adjust the spawn point.

`rescue_person` 使用 `people_assets/stand.dae` 显示人形；`rescue_marker` 只保留碰撞定义，不应再包含红色方块的 `<visual>`。Actor 本身不参与物理碰撞，因此两个实体共同组成视觉目标和简化物理占位。碰撞框并不表示完整的人体轮廓。[Gazebo actor 说明](https://gazebosim.org/docs/harmonic/actors/)

`rescue_person` uses `people_assets/stand.dae` for its visible appearance. `rescue_marker` retains collision geometry only and must not retain the red block's `<visual>`. Actors do not participate in physical collisions, so these two entities provide the visual target and its simplified physical occupancy. The box does not represent the full human outline. [Gazebo actor documentation](https://gazebosim.org/docs/harmonic/actors/)

所有上述位置均属于 Gazebo 世界坐标，不能直接当作 SLAM 的 `map` 坐标。改变出生位置和朝向后，建图坐标原点和方向可能与世界不同。视觉组应通过带测量时间戳的 TF 将相机测量转换到 `map`，表中的世界真值仅用于场景摆放和评估。

All positions above are Gazebo world coordinates, not automatically SLAM `map` coordinates. Changing the spawn pose can change the relationship between world and mapping frames. The perception pipeline should transform camera measurements into `map` using TF at the measurement timestamp. World ground truth in this table is for scene placement and evaluation.

世界文件与人形资源保持同级关系：

Keep the world file beside the human asset directory:

```text
turtlebot4_scene/
├── README.md
├── group7_test.sdf
└── people_assets/
    └── stand.dae
```

## 1. 安装 / Install

使用 Ubuntu 24.04、ROS 2 Jazzy 和 Gazebo Harmonic。官方 TurtleBot4 仿真包提供小车模型、充电座及 ROS–Gazebo 桥接。已经安装仿真包的组员可直接跳到第 2 步。

Use Ubuntu 24.04, ROS 2 Jazzy, and Gazebo Harmonic. The upstream TurtleBot4 simulator package provides the robot model, dock, and ROS–Gazebo bridges. If you already have the simulator installed, skip to step 2.

```bash
sudo apt update
sudo apt install ros-jazzy-turtlebot4-simulator ros-jazzy-irobot-create-nodes
source /opt/ros/jazzy/setup.bash
ros2 pkg prefix --share turtlebot4_gz_bringup
```

[官方安装指南，包括 Gazebo Harmonic / Official installation guide, including Gazebo Harmonic](https://turtlebot.github.io/turtlebot4-user-manual/software/turtlebot4_simulator.html#installation)

## 2. 启动场景 / Launch the world

在小组仓库根目录运行以下命令。如果你把场景放在仓库中的其他位置，把第一行换成进入实际场景目录的命令。启动时所在的目录应包含 `group7_test.sdf` 和同级的 `people_assets/`。官方 SLAM、定位、Nav2 和 RViz 在这次启动中关闭。

Run these commands from the team repository root. If you keep the world elsewhere in the repository, change the first line to enter that directory. Launch from the directory containing both `group7_test.sdf` and `people_assets/`. This launch leaves upstream SLAM, localisation, Nav2, and RViz off.

```bash
cd src/turtlebot4_scene
source /opt/ros/jazzy/setup.bash
LIBGL_ALWAYS_SOFTWARE=1 ros2 launch turtlebot4_gz_bringup turtlebot4_gz.launch.py \
  world:=group7_test model:=standard \
  x:=0.0 y:=-9.0 z:=0.0 yaw:=3.141592653589793 \
  slam:=false localization:=false nav2:=false rviz:=false
```

`LIBGL_ALWAYS_SOFTWARE=1` 沿用当前 VMware 测试环境的软件渲染设置。该环境在取消软件渲染后出现过闪屏或卡死，先使用已知可启动的配置；其他机器可在验证图形渲染稳定后选择是否保留前缀。软件渲染可能明显降低仿真速度。场景改名时，请同步修改 SDF 内的 `<world name="...">` 和 `world:=...`。

`LIBGL_ALWAYS_SOFTWARE=1` retains software rendering for the current VMware test setup. Flickering or freezing was observed without it, so use the configuration known to launch in that environment. Other machines may omit it after checking rendering stability. Software rendering can substantially slow simulation. If you rename the scene, update the SDF's `<world name="...">` and `world:=...` together.


`x`、`y`、`z` 和 `yaw` 是官方启动文件提供的世界出生位姿参数。本世界文件本身不生成 TurtleBot4；机器人由官方启动文件另行生成。默认充电座也会随出生位置和朝向一起放置，机器人最初仍处于充电座上。运动测试前先离座；若运行组内任务节点，则由其离座流程处理。

`x`, `y`, `z` and `yaw` are world-frame spawn arguments provided by the upstream launch file. The world itself does not spawn TurtleBot4; the upstream launcher creates it separately. The default dock follows the spawn position and heading, and the robot initially starts docked. Undock before motion tests, or use the team mission node's undocking workflow.

修改世界或出生位置后，先结束上一轮仿真及相关 SLAM、定位和导航节点，再一起重新启动，以免仿真时钟重置后沿用旧 TF 或地图状态。

After changing the world or spawn pose, stop the previous simulation and associated SLAM, localisation and navigation nodes, then restart them together so old TF and map state are not reused after a simulation-clock reset.

[TurtleBot4 Jazzy 仿真启动文件 / TurtleBot4 Jazzy simulation launch](https://github.com/turtlebot/turtlebot4_simulator/blob/jazzy/turtlebot4_gz_bringup/launch/sim.launch.py)

## 3. 验证传感器 / Verify sensor streams

等待小车出现并确认仿真正在播放。在另一个终端读取一帧 RGB 图像的元数据。

Wait for the robot to appear and make sure the simulation is playing. In a second terminal, read the metadata for one RGB frame.

### RGB 图像 / RGB image

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic echo /oakd/rgb/preview/image_raw --once --no-arr --qos-reliability best_effort
```

看到 `header`、`width`、`height` 和 `encoding` 表示 ROS 收到了图像。安装了 `rqt_image_view` 的组员可以运行 `ros2 run rqt_image_view rqt_image_view`，选择同一个话题。让机器人到达能观察目标的室内位置并面向人形，检查图像中的目标外观与检测结果。目标位于世界坐标 `(8, 6)`，不再是起点前方约 2 m 的检查点；收到图像消息本身不代表检测算法已识别出人形。

Seeing `header`, `width`, `height`, and `encoding` confirms ROS received an image. If `rqt_image_view` is installed, run `ros2 run rqt_image_view rqt_image_view` and select the same topic. Navigate to an indoor viewpoint facing the actor and inspect its appearance and detection results. The target is at world coordinates `(8, 6)`, rather than a checkpoint about 2 m in front of the spawn point. Receiving an image does not by itself verify person detection.

### 深度图、标定和点云 / Depth image, calibration, and point cloud

```bash
ros2 topic echo /oakd/rgb/preview/depth --once --no-arr --qos-reliability best_effort
ros2 topic echo /oakd/rgb/preview/camera_info --once --qos-reliability best_effort
ros2 topic echo /oakd/rgb/preview/depth/points --field fields --once --qos-reliability best_effort
```

第一条看深度图尺寸、`encoding` 和坐标系。第二条看内参矩阵 `k` 和投影矩阵 `p`。第三条检查点云是否有 `x`、`y`、`z` 字段。测距前按深度图编码读取像素，并用已知距离的物体核对读数。

The first command checks the depth image dimensions, encoding, and frame. The second shows the intrinsic matrix `k` and projection matrix `p`. The third checks for the point cloud's `x`, `y`, and `z` fields. For ranging, decode pixels according to the depth encoding and check the reading against an object at a known distance.

### LiDAR、里程计和仿真时间 / LiDAR, odometry, and simulation clock

```bash
ros2 topic echo /scan --once --no-arr --qos-reliability best_effort
ros2 topic echo /scan --field ranges --once --qos-reliability best_effort
ros2 topic echo /odom --once --no-arr --qos-reliability best_effort
ros2 topic echo /clock --once
```

- `/scan` 先看时间戳、`frame_id` 和量程，再看 `ranges`。对着墙时，量程内的有限数值表示测得的距离，单位是米。 / Check the timestamp, frame, and range limits, then read `ranges`. Finite readings within the limits represent distances in metres.
- `/odom` 看父坐标系 `header.frame_id`、车体坐标系 `child_frame_id`、位姿和速度。小车移动时，重新读取一帧，检查位置或朝向是否变化。 / Check the parent and child frames, pose, and velocity. Read another sample after moving the robot and look for a change in position or heading.
- `/clock` 在仿真播放时应持续前进。想看连续输出，可去掉 `--once`，用 Ctrl+C 退出。 / The clock should advance while the simulation runs. Omit `--once` to watch it continuously and press Ctrl+C to exit.

### 底盘红外、轮速和可选 IMU / Base IR, wheel speeds, and optional IMU

```bash
ros2 topic list -t
ros2 topic echo /ir_intensity --once --qos-reliability best_effort
ros2 topic echo /wheel_vels --once --qos-reliability best_effort
ros2 topic list -t | grep 'sensor_msgs/msg/Imu'
```

`/ir_intensity` 用于检查红外传感器读数。对比小车静止和运动时的 `/wheel_vels`。IMU 以最后一条命令显示的实际话题为准。如果列出 IMU 话题，执行 `ros2 topic echo <实际话题名> --once --qos-reliability best_effort`，查看 `angular_velocity` 和 `linear_acceleration`。如果 ROS 侧没有列出 IMU，可用 `gz topic -l | grep -i imu` 检查 Gazebo 侧。

Use `/ir_intensity` to check IR readings and compare `/wheel_vels` while stopped and moving. For IMU, use the topic reported by the last command. If an IMU topic appears, run `ros2 topic echo <actual-topic-name> --once --qos-reliability best_effort` and check `angular_velocity` and `linear_acceleration`. If ROS lists no IMU topic, check Gazebo with `gz topic -l | grep -i imu`.

如果某个 `echo` 持续等待，按 Ctrl+C，再用 `ros2 topic info /scan -v --no-daemon --spin-time 3` 检查发布者。把 `/scan` 换成正在排查的话题。如果使用了 ROS 命名空间，按 `ros2 topic list -t` 显示的完整名称订阅。

If an `echo` command keeps waiting, press Ctrl+C and run `ros2 topic info /scan -v --no-daemon --spin-time 3` to check the publisher. Replace `/scan` with the topic you are investigating. If you use a ROS namespace, subscribe to the full name shown by `ros2 topic list -t`.

| ROS 话题 / ROS topic | 消息类型 / Message type | 用途 / Use |
| --- | --- | --- |
| `/oakd/rgb/preview/image_raw` | `sensor_msgs/msg/Image` | RGB 目标检测 / RGB target detection |
| `/oakd/rgb/preview/depth` | `sensor_msgs/msg/Image` | 可选深度测距，先检查 `encoding` / Optional depth ranging; check `encoding` first |
| `/oakd/rgb/preview/camera_info` | `sensor_msgs/msg/CameraInfo` | 相机标定和投影矩阵 / Camera calibration and projection matrix |
| `/oakd/rgb/preview/depth/points` | `sensor_msgs/msg/PointCloud2` | 三维点云 / 3D point cloud |
| `/scan` | `sensor_msgs/msg/LaserScan` | 雷达扫描 / LiDAR scan |
| `/odom` | `nav_msgs/msg/Odometry` | 底盘里程计 / Base odometry |
| `/clock` | `rosgraph_msgs/msg/Clock` | 仿真时间；使用 TF 或传感器时间戳的节点设为 `use_sim_time:=true` / Simulation time; set `use_sim_time:=true` on nodes using TF or sensor timestamps |

[TurtleBot4 Jazzy 传感器桥接 / TurtleBot4 Jazzy sensor bridges](https://github.com/turtlebot/turtlebot4_simulator/blob/jazzy/turtlebot4_gz_bringup/launch/ros_gz_bridge.launch.py) · [Create 3 底盘桥接 / Create 3 base bridges](https://github.com/iRobotEducation/create3_sim/blob/jazzy/irobot_create_gz/irobot_create_gz_bringup/launch/create3_ros_gz_bridge.launch.py)

## 人形资源来源 / Actor credit

`stand.dae` 是 Mingfei 的 `actor_stand` v1 原始网格，采用 CC BY 4.0 许可。本场景复用一个站立人形实例，保留原资源来源与许可说明。

`stand.dae` is the unmodified mesh from Mingfei's `actor_stand` v1, licensed under CC BY 4.0. This scene reuses one standing actor instance and retains the original attribution and licence information.

[Gazebo Fuel 模型 / Gazebo Fuel asset](https://app.gazebosim.org/Mingfei/fuel/models/actor_stand) · [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)

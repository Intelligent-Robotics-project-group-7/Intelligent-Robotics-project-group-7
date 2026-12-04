# Group 7 · 局域网搜救监控网页 / LAN Rescue Monitor

本工具适配 `integration/merge-demo1` 的多终端整合流程。Ubuntu 中的一个只读 ROS 节点订阅现有数据，并通过 HTTP 提供网页。Windows 不需要安装 ROS、Docker 或 Node.js，直接使用 Edge、Chrome 或 Firefox 访问即可。原来的 Gazebo、SLAM、Nav2、视觉和任务管理器继续按根目录 README 启动。

This tool works alongside the multi-terminal `integration/merge-demo1` workflow. A read-only ROS node on Ubuntu subscribes to the existing data and serves a web page over HTTP. Windows needs only Edge, Chrome or Firefox, with no ROS, Docker or Node.js installation. Keep launching Gazebo, SLAM, Nav2, perception and the mission manager as described in the repository's root README.

## 1. 功能与坐标约定 / Features and coordinate conventions

- 展示 SLAM 栅格地图、机器人位置及朝向、救援目标 XYZ、任务状态和停车/记录确认。支持地图平移、缩放、适配、跟随小车、可选规划路径、中英文切换、复制坐标和导出 JSON 快照。
- Display the SLAM occupancy grid, robot position/heading, rescue-target XYZ, mission status and stop/recording acknowledgements. Pan, zoom, fit, follow the robot, optionally show the planned path, switch Chinese/English, copy coordinates and export a JSON snapshot.
- 当前所有可比较的位置都使用 `map` 坐标系。**这不是 Gazebo 的世界真值坐标。** `/rescue_target` 的 Z 通常是人体视觉测量区域的高度，不是人的脚底位置；地图只用 XY 绘制目标。
- All comparable positions use the `map` frame. **This is not Gazebo world ground truth.** Target Z usually describes the visual measurement region on the body, not its feet; the map marker uses XY.
- 网页只读，不发布 `/cmd_vel`、不发送导航目标、不调用靠近/返航服务、不自动发送 `/rescue_recorded`。网页导出报告不等于任务管理器已确认记录图片。
- The page is read-only: it publishes no `/cmd_vel`, sends no navigation goals, invokes no approach/return service and sends no `/rescue_recorded` acknowledgement. Exporting a report does not tell the mission manager that an image has been recorded.
- 本工具提供 RViz 中与本任务相关的二维监控功能，不是完整的 RViz 替代品；没有三维显示、相机视频或点击地图导航。
- This provides task-specific 2D monitoring similar to the relevant RViz displays, not a full RViz replacement. It does not include 3D rendering, camera video or click-to-navigate.

## 2. 放在哪里 / Where to put it

将完整 `group7_web_console/` 文件夹放到仓库根目录，与 `group7_env.sh` 同级。保留文件夹内部结构，不要只复制 HTML。它是额外工具，不修改原来的 ROS 包，也不需要额外执行 `colcon build`。

Place the complete `group7_web_console/` folder at the repository root beside `group7_env.sh`. Keep its internal structure; copying only the HTML file is insufficient. This is an additional tool, does not modify existing ROS packages and needs no additional `colcon build`.

```text
Intelligent-Robotics-project-group-7/
├── group7_env.sh
├── cyclonedds_group7.xml
├── group7_vision_docker/
├── group7_web_console/
│   ├── server.py
│   ├── core.py
│   ├── ros_bridge.py
│   ├── demo.py
│   ├── static/
│   ├── tests/
│   └── README.md
└── src/
```

## 3. 在 Ubuntu 启动真实监控 / Start live monitoring on Ubuntu

先按项目根目录 README 启动原来的仿真和搜救程序。网页服务在 Ubuntu 宿主 ROS 环境启动，**不要在视觉 Docker 的 shell 中运行**。同一台 Ubuntu 内的 DDS 保持原来的 `ROS_DOMAIN_ID=42`、CycloneDDS 和 `LOCALHOST` 设置；Windows 访问的是 HTTP，不需要改成跨机器 DDS。

First start the existing simulation and rescue processes using the project's root README. Start the web server in the native Ubuntu ROS environment, **not inside the perception Docker shell**. Keep the existing local DDS domain 42, CycloneDDS and `LOCALHOST` settings. Windows connects over HTTP, so cross-machine DDS discovery is unnecessary.

在新终端中执行：

Run in a new terminal:

```bash
cd ~/Documents/Group7/Rescued_vehicle/Intelligent-Robotics-project-group-7
source ./group7_env.sh

python3 group7_web_console/server.py --host 0.0.0.0 --port 8080
```

默认 `use_sim_time=true`。不必安装 rosbridge、roslibjs、Flask、FastAPI、Pillow 或 npm 包。服务器用现有 ROS 2 Python 包和 Python 标准库，地图只在 ROS 更新后编码，网页大约每 0.5 秒拉取一次小型状态快照，地图仅在版本变化时下载。

Simulation time is enabled by default. No rosbridge, roslibjs, Flask, FastAPI, Pillow or npm packages are needed. The server uses existing ROS Python packages and Python's standard library. It encodes maps on ROS updates; the browser polls a small state snapshot about every 0.5 seconds and fetches an image only when the map revision changes.

现有整合环境应已有以下包；只有提示缺依赖时才安装，然后重新 source：

The integration environment should already contain these packages. Install them only if dependencies are missing, then source the environment again:

```bash
sudo apt update
sudo apt install ros-jazzy-rclpy ros-jazzy-nav-msgs ros-jazzy-geometry-msgs \
  ros-jazzy-std-msgs ros-jazzy-tf2-ros-py ros-jazzy-rmw-cyclonedds-cpp
```

网页可以在任务前或任务进行中启动。地图和告警使用持久化订阅，晚加入通常也能收到当前地图与最后一条告警。任务状态 `/meg_navigation/status` 本身只在状态变化时发布，晚加入且尚无告警时，可能先显示 `UNKNOWN`，等待下一条任务消息。

The monitor may start before or during a mission. Durable map/alert subscriptions normally receive the existing map and last alert when joining late. `/meg_navigation/status` itself publishes on changes; a late viewer with no alert yet may initially see `UNKNOWN` until the next mission message.

## 4. Windows / 局域网访问 / Windows and LAN access

Ubuntu 中先验证本机页面：

First check the page locally on Ubuntu:

```text
http://127.0.0.1:8080
```

在 Ubuntu 查询 IP：

Find the Ubuntu IP address:

```bash
hostname -I
ip -4 addr
```

选择 Ubuntu 网卡如 `ens33` 上的 IPv4 地址；不要选择 `127.0.0.1`，也不要把 Docker 的 `172.17.x.x` 地址当作局域网网卡地址。例如 Ubuntu 地址是 `192.168.1.50`，则在 Windows 浏览器打开：

Select the IPv4 address of Ubuntu's network adapter, such as `ens33`; do not choose loopback or Docker's `172.17.x.x` address. If Ubuntu's address is `192.168.1.50`, open this in the Windows browser:

```text
http://192.168.1.50:8080
```

这里的地址只是示例，必须换成你自己 Ubuntu 的地址。`0.0.0.0` 是服务监听地址，不是需要输入浏览器的地址。真实监控时，不要在 Windows 打开 `localhost:8080`，除非自己设置了转发。

This is an example; replace it with your Ubuntu address. `0.0.0.0` is a listening address, not the browser destination. For live monitoring, Windows `localhost:8080` will not reach Ubuntu unless you explicitly configure forwarding.

### VMware 网络 / VMware networking

- **Windows 是这台虚拟机的宿主机：**通常能通过 VMware 的虚拟网络访问 NAT 虚拟机地址，先直接测试。网络具体设置不同，仍以实际连通性为准。
- **Windows hosts this VM:** the VMware virtual network usually allows access to the NAT guest IP. Try it first; actual connectivity depends on the adapter configuration.
- **其他队友的电脑也要访问：**推荐将 VMware 网络适配器设为“桥接”，让 Ubuntu 获得与队友电脑同一可互访局域网的地址。NAT 下的虚拟机地址通常不会直接暴露给其他电脑；也可另行设置 NAT 端口转发。校园/访客 Wi-Fi 的设备隔离可能阻止互访。
- **Other team computers need access:** bridged networking is usually the simplest option, giving Ubuntu an address on a mutually reachable LAN. A NAT guest IP is normally not directly reachable by other computers; NAT port forwarding is an alternative. Campus/guest Wi-Fi client isolation may prevent access.
- 只在可信局域网使用。此版本没有登录认证，不要将端口转发到公网；HTTP 上任何能访问端口的设备都能读取地图和目标。
- Use a trusted LAN. This version has no login authentication; do not forward it to the public Internet. Any device able to reach the HTTP port can read the map and target.

如果 Windows 无法打开，在 PowerShell 检查端口：

If Windows cannot open the page, check connectivity in PowerShell:

```powershell
Test-NetConnection 192.168.1.50 -Port 8080
```

如果 Ubuntu 本机能打开，但外部端口不通，检查桥接/NAT 与防火墙。只有 UFW 已启用且确实拦截时，才按你的实际网段开放端口。例如下列命令中的 `192.168.1.0/24` 不是通用值：

If local Ubuntu access works but external access fails, check bridging/NAT and firewalls. If UFW is enabled and blocking access, permit only your actual LAN subnet. The subnet below is an example, not a universal value:

```bash
sudo ufw status
sudo ufw allow from 192.168.1.0/24 to any port 8080 proto tcp
```

## 5. 实际订阅接口 / Actual subscriptions

| 数据 / Data | 接口 / Interface | 消息类型 / Message type | 说明 / Notes |
|---|---|---|---|
| 地图 / Map | `/map` | `nav_msgs/msg/OccupancyGrid` | 保留分辨率、原点位置及原点旋转；未知灰色、空闲浅色、占用深色。 / Preserve resolution, origin position and origin rotation; unknown grey, free light, occupied dark. |
| 小车位姿 / Robot pose | TF `map ← base_link` | `/tf`、`/tf_static` | TF Buffer 查询最新可用转换，避免把 `/odom` 误当地图坐标。 / Query latest available TF, rather than treating odometry as map coordinates. |
| 目标 / Target | `/rescue_target` | `geometry_msgs/msg/PointStamped` | 使用自动交接节点已确认的 map 坐标；保留原始确认时间。 / Confirmed map position from the automatic handoff node; retain its original timestamp. |
| 告警 / Alert | `/meg_navigation/alert` | `std_msgs/msg/String`，JSON | 读取任务状态、目标、停车确认与记录确认；晚加入可恢复目标。 / Mission state, target and acknowledgements; recover the target for late viewers. |
| 状态 / Status | `/meg_navigation/status` | `std_msgs/msg/String` | 任务事件文本。 / Mission event text. |
| 实测速度 / Measured speed | `/odom` | `nav_msgs/msg/Odometry` | 显示实际线速度与角速度，不作为 map 位姿。 / Display measured speeds, not map pose. |
| 规划路径，可选 / Planned path, optional | `/plan` | `nav_msgs/msg/Path` | 缺失时地图与目标仍可用；旧路径不持续冒充当前路径。 / Map/target still work without it; stale paths are hidden. |
| 仿真时间 / Simulation time | `/clock` | `rosgraph_msgs/msg/Clock` | 由 `use_sim_time` 时钟订阅使用。 / Used by the node's simulation clock. |

目标发布者应是原来的 `auto_rescue_target.py`，且 `publish_to_mission:=true`。只启动 YOLO 不会自动创建 `/rescue_target`。如果只想显示视觉地图目标、暂不交给任务管理器，可以指定 `--target-topic /perception/people/target_map`。

The normal target publisher is the existing `auto_rescue_target.py` with `publish_to_mission:=true`. YOLO alone does not create `/rescue_target`. To display the visual map target without handing it to the mission manager, use `--target-topic /perception/people/target_map`.

```bash
python3 group7_web_console/server.py --target-topic /perception/people/target_map
```

坐标系、话题和地图 QoS 均可调整。正常 demo1 不需要修改。若 TF 树实际使用其他 base frame，按真实名称指定；不同 frame 的地图、目标或路径不会被直接叠加，避免显示错误位置。

Topics, frames and map QoS are configurable; normal demo1 needs no changes. If the TF tree uses another base frame, specify its actual name. Maps/targets/paths in mismatched frames are not silently overlaid.

```bash
python3 group7_web_console/server.py --help
python3 group7_web_console/server.py --base-frame base_link --map-frame map --path-topic /plan
```

## 6. 验证顺序 / Verification sequence

在 Ubuntu 的同一个公共环境中检查以下数据。三个显示前提分别是：地图有消息；TF 有机器人位置；视觉交接节点有目标。未发现目标时网页显示“未报告”是正常的，不需要手工填写假坐标。

Check these data sources in the same shared Ubuntu environment. Map display needs map messages; robot display needs TF; target display needs the perception handoff output. “Not reported” is normal before a target is found; do not enter fabricated coordinates.

```bash
source ./group7_env.sh
ros2 topic echo /map nav_msgs/msg/OccupancyGrid --field info --once \
  --qos-durability transient_local --qos-reliability reliable
ros2 run tf2_ros tf2_echo map base_link --ros-args -p use_sim_time:=true
```

上面的 TF 命令会持续运行，用 Ctrl+C 结束后检查目标和告警：

The TF command runs continuously. Stop it with Ctrl+C, then check target and alert:

```bash
ros2 topic echo /rescue_target geometry_msgs/msg/PointStamped --once
ros2 topic echo /meg_navigation/alert std_msgs/msg/String --field data --once --full-length \
  --qos-durability transient_local --qos-reliability reliable
```

目标确认时间不会因为节点周期重发而更新。“确认距今”增长并不表示静止目标丢失，它是历史确认记录。机器人 TF 超过 2 ROS 秒或转换失败时标为不可用；HTTP 断线会显示缓存提示，时钟不推进会单独提示。仿真重置时清除旧显示，并按原流程重启 SLAM、视觉交接和任务节点，避免跨实验沿用旧目标。

Periodic target retransmission does not change its confirmation timestamp. Increasing confirmation age is not loss of a stationary target; it is a historical record. Robot TF older than 2 ROS seconds, or a failed lookup, is marked unavailable. HTTP disconnection and a non-advancing clock get separate notices. A clock rewind clears the display; restart SLAM, perception handoff and mission nodes for a new experiment to avoid reusing an old target.

报告 JSON 保存服务器快照、目标及原始时间、任务告警、当前有限事件和导出时间。它不含地图 PNG、相机照片、完整轨迹或 rosbag；报告导出只是浏览器本地文件，不会写回 Ubuntu 或向机器人发送确认。

The exported JSON contains a server snapshot, target/timestamps, mission alert, bounded current events and export time. It does not contain the map PNG, camera images, a complete trajectory or rosbag. Export writes a local browser download only, with no writeback or robot acknowledgement.

## 7. Windows 离线预览 / Offline Windows preview

想先看界面，可在安装了 Python 3.10 或更高版本的 Windows 中双击 `start_demo_windows.bat`，或执行以下命令。然后访问 `http://127.0.0.1:8080`。此模式无需 ROS 和第三方 Python 包，所有地图与数据都是合成示例，页面会醒目标记“合成演示”。**它不连接 Ubuntu 的真实机器人。**

To preview the interface, use Windows with Python 3.10 or newer and run `start_demo_windows.bat`, or the command below. Open `http://127.0.0.1:8080`. This needs no ROS or third-party Python packages. All maps and data are synthetic and clearly labelled. **This mode does not connect to the actual Ubuntu robot.**

```powershell
cd <实际解压位置>\group7_web_console
py -3 server.py --demo --host 127.0.0.1 --port 8080
```

Python 安装没有 `py` 启动器时，改用对应的 `python` 命令，确保版本至少为 3.10。真实运行时，推荐将服务留在 Ubuntu，而不是尝试在 Windows 原生安装整套 ROS。

If Python was installed without the `py` launcher, use the corresponding `python` command and verify version 3.10 or newer. For live use, keep the server on Ubuntu instead of installing a complete ROS stack natively on Windows.

## 8. 常见问题 / Troubleshooting

| 现象 / Symptom | 检查 / Check |
|---|---|
| Ubuntu 打不开网页 / Ubuntu cannot open the page | 服务进程是否仍在运行，端口是否被占用；可换 `--port 8081`。 / Check the process and port; try `--port 8081`. |
| Ubuntu 能打开，Windows 不能 / Works on Ubuntu only | IP、`--host 0.0.0.0`、VMware 网络、防火墙和设备隔离。 / Check IP, bind address, VMware networking, firewall and client isolation. |
| 网页打开但无地图 / Page loads, no map | 在网页服务同一终端环境中 echo `/map`；检查 DDS 公共环境及 SLAM。特殊 volatile 地图发布者可用 `--map-durability volatile`，此时需等下一条地图消息。 / Echo `/map` in the server environment and check DDS/SLAM. For a volatile map publisher use `--map-durability volatile` and wait for a new message. |
| 有地图但没有机器人 / Map but no robot | 用 `tf2_echo map base_link` 检查完整 TF；`/odom` 有消息不等于 map TF 可用。 / Check the full TF chain; odometry messages alone do not establish map TF. |
| 目标没有出现 / No target | `/rescue_target` 是否在发布、frame 是否为 `map`、自动交接节点是否已启动。 / Check publication, frame and handoff node. |
| 浏览器不能一键复制 / Clipboard blocked | 普通局域网 HTTP 可能不提供 Clipboard API，工具会弹出可手动复制文本；仍可导出 JSON。 / LAN HTTP may disable Clipboard API; copy from the fallback prompt or export JSON. |
| 任务还在探索但页面 UNKNOWN / Mission exploring but UNKNOWN | `/status` 是变化时发布的非持久化消息；等下一条状态或在开始任务前启动网页服务。 / Status messages are volatile and change-driven; wait for the next update or start monitoring before the mission. |
| 想显示 Gazebo world 坐标 / Need Gazebo world coordinates | 先定义并验证 world 与 map 的转换；此工具不假定两者相同，也不硬编码人形真值。 / First define and validate world-to-map alignment; no assumed equality or hardcoded target ground truth. |

## 9. 检查与发布 / Checks and sharing

离线检查可在 Ubuntu 或 Windows 运行。Node.js 仅用于开发者坐标测试，正常监控无需安装。

Offline checks run on Ubuntu or Windows. Node.js is only for the developer coordinate test, not required for normal monitoring.

```bash
cd group7_web_console
python3 -B -m unittest discover -s tests -p 'test_*.py'
node --test tests/geometry.test.mjs
```

分享时上传完整 `group7_web_console/`，不上传 Python 缓存。可在原根目录 README 增加本文件链接作为可选“网页监控”步骤。停止服务器用 Ctrl+C；这不会取消 Nav2 任务，也不会让机器人停车，机器人任务仍由原任务管理器负责。

Share the complete folder, excluding Python caches. Add a link to this README as an optional web-monitoring step in the root README. Ctrl+C stops this web server; it neither cancels a Nav2 mission nor stops the robot. The existing mission manager remains responsible for robot actions.

实现依据：ROS 2 Jazzy 的 [OccupancyGrid 消息](https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/OccupancyGrid.msg)、[TF Buffer 查询](https://github.com/ros2/geometry2/blob/jazzy/tf2_ros_py/tf2_ros/buffer.py)与 [rclpy QoS](https://github.com/ros2/rclpy/blob/jazzy/rclpy/rclpy/qos.py)，以及此次提供的项目源代码。离线 HTTP、坐标和模拟 ROS 测试不等于用户机器上的真实 Gazebo/ROS 联调验证。

Implementation references: the ROS 2 Jazzy [OccupancyGrid message](https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/OccupancyGrid.msg), [TF Buffer API](https://github.com/ros2/geometry2/blob/jazzy/tf2_ros_py/tf2_ros/buffer.py), [rclpy QoS](https://github.com/ros2/rclpy/blob/jazzy/rclpy/rclpy/qos.py), and the supplied project source. Offline HTTP, geometry and mocked ROS tests do not constitute live Gazebo/ROS integration verification on the user's machine.

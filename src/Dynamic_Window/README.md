# TurtleBot4 DWA 局部轨迹评价 / Local Trajectory Evaluation

本说明对应当前学习版 `DWA.py`。节点名为 `dwa_node`，使用 Python、ROS 2 Jazzy 和 TurtleBot4 仿真，按二维平面运动计算候选轨迹。

This guide describes the current learning version of `DWA.py`. The ROS node is named `dwa_node`. It uses Python, ROS 2 Jazzy, and TurtleBot4 simulation to evaluate candidate trajectories under a planar-motion assumption.

## 1. 当前功能 / Current functionality

程序读取雷达、里程计、全局路径和 TF，生成线速度与角速度候选，预测轨迹，筛除离散位置处的碰撞，并从剩余候选中选出评分最低的一条。

The program reads LiDAR, odometry, a global path, and TF. It samples linear and angular velocities, predicts trajectories, rejects collisions at sampled poses, and selects the remaining candidate with the lowest cost.

当前结果保存在 `self.best_candidate`，并输出终端日志。当前上传版本尚未创建速度发布者。运行这个脚本本身不会让小车按选定速度行驶。

The selected result is stored in `self.best_candidate` and printed in the terminal. The supplied version has no velocity publisher. Running this script alone does not drive the robot with the selected velocity.

## 2. 输入接口 / Input interfaces

默认使用空 ROS 命名空间。实际名称可用 `ros2 topic list -t` 查询。

The defaults use an empty ROS namespace. Check actual names with `ros2 topic list -t`.

| 接口 / Interface | 类型 / Type | 使用字段和用途 / Fields and purpose |
| --- | --- | --- |
| `/scan` | `sensor_msgs/msg/LaserScan` | `ranges` 为距离，`angle_min` 和 `angle_increment` 确定射线方向；`header` 给出坐标系和采样时间。/ Ranges and angles describe measured rays; the header identifies the frame and sample time. |
| `/odom` | `nav_msgs/msg/Odometry` | `twist.twist.linear.x` 为当前前进速度，`twist.twist.angular.z` 为当前偏航角速度。/ Current forward speed and yaw rate. |
| `/plan` | `nav_msgs/msg/Path` | `poses` 为有序路径点，当前实现要求 `header.frame_id == "map"`。/ Ordered path poses; the implementation requires the path frame to be `map`. |
| `/tf`、`/tf_static` | `tf2_msgs/msg/TFMessage` | 由 `TransformListener` 自动订阅并缓存。/ Automatically subscribed to and buffered by `TransformListener`. |
| `/clock` | `rosgraph_msgs/msg/Clock` | 启用 `use_sim_time` 后，ROS 时钟使用此仿真时间。/ Drives the ROS clock when `use_sim_time` is enabled. |

`/scan` 和 `/odom` 使用 `qos_profile_sensor_data`。当前 `/plan` 订阅使用队列深度 10 的默认 QoS；应与实际路径发布者的 QoS 匹配。

`/scan` and `/odom` use `qos_profile_sensor_data`. The path subscription uses the default QoS with a depth of 10; check compatibility with the actual path publisher.

当前节点通过 TF 获取车体地图位姿，地图由外部 SLAM/定位模块提供。底盘 TF、SLAM/定位 TF 和雷达安装 TF 应能组成下面的链路，安装变换之间可以包含其他中间坐标系。

The node obtains the robot's map pose through TF. SLAM/localisation runs separately. Base odometry, SLAM/localisation, and sensor mounting transforms must form this chain, potentially through additional intermediate frames.

```text
map → odom → base_link → ... → scan.header.frame_id
```

`get_map_pose()` 查询最新可用的 `map → base_link`，得到 `(x, y, yaw)`。`scan_translation()` 按 `scan.header.stamp` 查询 `map → 雷达坐标系`，转换障碍点。两类结果均以 `map` 表达。当前实现使用水平位置和偏航角。

`get_map_pose()` queries the latest available `map → base_link` pose. `scan_translation()` queries `map → laser frame` at `scan.header.stamp` and transforms the obstacle points. Both results are expressed in `map`, using horizontal position and yaw.

[LaserScan 消息定义 / Message definition](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/LaserScan.msg) · [Path 消息定义 / Message definition](https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/Path.msg)

## 3. 启动步骤 / Startup

### 准备环境 / Prepare the environment

使用已能运行 TurtleBot4 的 Ubuntu 24.04、ROS 2 Jazzy 和 Gazebo Harmonic 环境。脚本依赖 `rclpy`、`tf2_ros`、ROS 消息包和 NumPy。在新终端检查导入。

Use an Ubuntu 24.04, ROS 2 Jazzy, and Gazebo Harmonic environment that already runs TurtleBot4. The script depends on `rclpy`, `tf2_ros`, ROS message packages, and NumPy. Check the imports in a new terminal.

发布测试topic / Publish the test topic
```bash
source /opt/ros/jazzy/setup.bash
python3 "/home/lucas/Documents/Group7/Rescued_vehicle/Intelligent-Robotics-project-group-7/src/Dynamic_Window/DWA.py" \
  --ros-args -p use_sim_time:=true

```
发布底盘topic / Publish chassis topic
```bash
python3 "/home/lucas/Documents/Group7/Rescued_vehicle/Intelligent-Robotics-project-group-7/src/Dynamic_Window/DWA.py" \
  --ros-args \
  -p use_sim_time:=true \
  -p cmd_vel_topic:=/cmd_vel
```

### 先运行外部模块 / Run the external modules first

1. 启动 TurtleBot4 仿真和官方桥接，保持 Gazebo 播放。/ Start TurtleBot4 simulation and its bridges, and keep Gazebo playing.
2. 启动队友的 SLAM 或定位模块，让 `map → base_link` 可查询。/ Start SLAM or localisation so that `map → base_link` is available.
3. 启动全局规划模块，并触发一次规划，使路径话题发布非空路径。/ Start the global planner and request a plan so that it publishes a non-empty path.

对于组内 `localisation_mapping` 包，可以在已构建工作区根目录打开终端，运行以下命令。包名和启动文件以组内实际版本为准。

For the team's `localisation_mapping` package, run the following from the built workspace root. Check the package and launch names against your team's current version.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch localisation_mapping slam_mapping.launch.py
```

全局规划的启动和目标设置由对应模块提供。Nav2 路径通常在规划请求后发布；仅启动规划节点未必立即有路径数据。

Use the global-planning module's launch and goal interface. Nav2 publishes paths after planning requests; starting the planner alone may not immediately produce a path.

### 运行 DWA 脚本 / Run the DWA script

进入包含 `DWA.py` 的目录。下面通过 Python 直接启动，所以文件可以保持为独立脚本。

Enter the directory containing `DWA.py`. The following command starts it directly with Python.

```bash
source /opt/ros/jazzy/setup.bash
python3 -m py_compile DWA.py
python3 DWA.py --ros-args -p use_sim_time:=true
```

如果路径发布者使用其他话题名，例如 `/global_path`，可以在启动时重映射：

If the path publisher uses another name, such as `/global_path`, remap the subscription at startup:

```bash
python3 DWA.py --ros-args -p use_sim_time:=true -r /plan:=/global_path
```

按 Ctrl+C 退出。/ Press Ctrl+C to exit.

## 4. 验证输入与运行结果 / Verify inputs and results

保持上述程序运行，在另一个终端检查：

Keep the programs running and check the interfaces from another terminal:

```bash
source /opt/ros/jazzy/setup.bash
ros2 node info /dwa_node
ros2 topic echo /scan --field header --once --qos-reliability best_effort
ros2 topic echo /odom --field twist.twist --once --qos-reliability best_effort
ros2 run tf2_ros tf2_echo map base_link --ros-args -p use_sim_time:=true
```

`tf2_echo` 会连续输出，按 Ctrl+C 返回。随后查找路径并查看发布者：

`tf2_echo` runs continuously; press Ctrl+C to return. Then discover path topics and inspect their publishers:

```bash
ros2 topic list -t | grep 'nav_msgs/msg/Path'
ros2 topic info /plan -v
ros2 topic echo /plan --once
```

先启动路径 `echo`，再触发一次规划，以便接收到新路径。确认 `header.frame_id` 为 `map`，且 `poses` 非空。

Start the path `echo` before requesting a new plan. Confirm that the frame is `map` and `poses` is non-empty.

程序评分成功时，会打印局部目标、候选数量、通过碰撞筛选的数量、最佳线速度、最佳角速度和总分。以下为字段示意，数值取决于现场数据。

After scoring, the node prints the local goal, candidate counts, selected velocity pair, and total cost. The following illustrates the fields; actual values depend on the input data.

```text
local_goal=(...), candidates=100, passed_collision_check=...,
best_v=..., best_w=..., score=...
```

## 5. 输出数据 / Output data

| 数据 / Data | 形式 / Format | 用途 / Purpose |
| --- | --- | --- |
| `predict_group` | 候选字典列表 / List of candidate dictionaries | 预测轨迹集合 / Predicted trajectories |
| `scan_group` | `{"number": i, "x": x_map, "y": y_map}` 列表 | 地图中的有效回波点 / Valid returns in map |
| `safe_group` | 候选字典列表 / List of candidate dictionaries | 通过离散碰撞检查的轨迹 / Candidates passing sampled collision checks |
| `self.best_candidate` | 候选字典或 `None` / Candidate dictionary or `None` | 当前选中结果；每轮开始时清空 / Selected result, cleared at the start of each cycle |
| 终端日志 / Terminal log | 文本 / Text | 接口和评分调试 / Interface and scoring diagnostics |

候选字典使用以下结构。坐标单位为米，角度为弧度，线速度为 m/s，角速度为 rad/s。

Candidates have the following structure. Positions are in metres, angles in radians, linear velocity in m/s, and angular velocity in rad/s.

```python
{
    "v": v,
    "w": w,
    "trajectory": [[x0, y0, yaw0], [x1, y1, yaw1]],
}
```

上面只示意两个轨迹点。当前 1.5 s 预测时长、0.05 s 步长会产生包含起点的 31 个位姿。10 个线速度与 10 个角速度采样组合为 100 条轨迹。

Only two poses are shown above. The current 1.5 s horizon and 0.05 s timestep produce 31 poses including the start. Ten linear and ten angular samples produce 100 candidates.

当前没有公开的“最佳轨迹”ROS 话题。`safe_group` 的名称表示已经通过现有几何筛选，完整的停车可行性检查仍需补充。后续接底盘时，按实际接口类型使用选中速度，例如已确认的 TurtleBot4 Jazzy `/cmd_vel` 接口使用 `geometry_msgs/msg/TwistStamped`。

There is currently no ROS topic publishing the selected trajectory. `safe_group` contains candidates that passed the existing geometric filter; stopping admissibility still needs to be implemented. A future base-command integration should use the actual command type; the previously verified TurtleBot4 Jazzy `/cmd_vel` interface uses `geometry_msgs/msg/TwistStamped`.

## 6. 算法参数 / Algorithm settings

以下为最近上传代码中的值。除 `use_sim_time` 外，这些设置目前是 Python 成员变量，需在 `__init__()` 或对应函数中修改。

These are values from the latest supplied code. Apart from `use_sim_time`, they are Python attributes or function-local constants, edited in `__init__()` or the relevant method.

| 设置 / Setting | 值 / Value | 含义 / Meaning |
| --- | --- | --- |
| 控制定时器 / Control timer | 0.1 s | 目标 10 Hz，实际受计算耗时影响 / Targets 10 Hz, subject to execution time |
| `v_max` | 0.31 m/s | 前进速度上限 / Forward-speed limit |
| `w_min, w_max` | -1.90, 1.90 rad/s | 角速度范围 / Yaw-rate limits |
| `v_a_min, v_a_max` | -2.5, 2.5 m/s² | 动态窗口的线加速度下限和上限 / Signed linear-acceleration bounds |
| `w_a_min, w_a_max` | -3.2, 2.5 rad/s² | 动态窗口的角加速度下限和上限 / Signed angular-acceleration bounds |
| 预测时长、步长 / Horizon, timestep | 1.5 s, 0.05 s | 每个候选的推演长度 / Candidate rollout length |
| `car_radius` | 0.20 m | 以车体参考点为圆心的近似半径 / Circular footprint radius about the robot reference point |
| `safety_margin` | 当前生效 0.20 m / Currently effective 0.20 m | 最近代码后一次赋值覆盖前面的 0.05 m，应合并为一个明确值 / The later assignment overrides an earlier 0.05 m; keep one intended value |
| `lookahead_distance` | 0.8 m | 沿全局路径选择局部目标 / Local-goal lookahead along the global path |
| `clearance_reference` | 0.8 m | 障碍净空代价的参考值 / Obstacle-clearance reference |
| 权重 / Weights | 3.0, 1.0, 2.0, 0.5 | 目标、朝向、障碍、速度 / Goal, heading, obstacle, speed |

加速度参数和评分权重是当前实验配置，其数值需要通过底盘响应和任务测试验证。动态窗口中不允许倒车，正角速度表示左转。

Acceleration bounds and scoring weights are experiment settings that require validation against base response and task behaviour. The current window allows forward motion only; positive yaw rate turns left.

评分越小越好。目标项使用终点距离，朝向项使用终点车头与目标方向的夹角，障碍项使用轨迹的最小车身净空，速度项鼓励前进。

Lower scores are better. The terms evaluate endpoint distance, endpoint heading error, minimum footprint clearance, and forward speed.

```text
J = 3.0 × goal_cost
  + 1.0 × heading_cost
  + 2.0 × obstacle_cost
  + 0.5 × speed_cost
```

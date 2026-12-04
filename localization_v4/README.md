# CV3 localisation v4 / CV3 人体定位 v4

The original stereo CV4 estimates the horizontal centre of a matched person in the robot's `base_link` frame. It feeds the model the original COCO-17 YOLO Pose coordinates and confidence scores, plus measured stereo depth at each joint pixel and the corresponding robot-relative XY. The 119-feature MLP was trained on a mixture of clear and physically occluded Gazebo observations. It performs inference without conditional joint masking.

原版双目 CV4 估计已匹配人体的几何中心在机器人 `base_link` 平面内的位置。输入包括 COCO-17 原始坐标、YOLO 置信度、各关节像素的实测双目深度及其底盘 XY。119 维 MLP 使用无遮挡和实体遮挡 Gazebo 观测混合训练，推理时无需条件删点。

| Folder / 目录 | Contents / 内容 |
| --- | --- |
| [training_data_generation](../training_data_generation/) | Original stereo generation and [native OAK-D generation](../training_data_generation/oakd_640/) / 原双目生成脚本及原生 OAK-D 生成脚本 |
| [training_data](../training_data/) | Original stereo exports and [native OAK-D archives](../training_data/oakd_640/) / 原双目归档及原生 OAK-D 数据 |
| [localization_v4](./) | Model code, a recorded inference sample and this integration guide / 模型代码、归档推理样例和接入说明 |
| [model_weights/v4](../model_weights/v4/) | v4 checkpoints with their matching normalisation / v4 权重及对应的归一化参数 |

`learned_42.pt` is the default checkpoint and was used for the original box-crossing example. The original-platform unoccluded evaluation uses `learned_44.pt`. The three training exports use the earlier feature-extraction policy. The v4 experiment rebuilt its inputs from the raw RGB-D observations before training. [Training data and experiments](../training_data_generation/README.md)

默认权重 `learned_42.pt` 用于原来的箱子横穿示例。原平台的无遮挡实验使用 `learned_44.pt`。三份训练归档沿用原始特征提取规则。v4 实验在训练前从原始 RGB-D 观测重新构造了输入。 [训练数据与实验](../training_data_generation/README.md)

## Native RGB-D on the team TurtleBot 4 / 小组 TurtleBot 4 原生 RGB-D 适配

The CV4 adaptation uses the TurtleBot 4 Standard and simulated OAK-D Pro from the team's **main** configuration. It reads the camera's registered RGB and float32 depth in metres at the same timestamp. CameraInfo supplies the intrinsics, and the camera transform puts joint locations in `base_link`. The Gazebo sensor renders natively at **640 × 480** for training and evaluation. This keeps the camera mounting and field of view of main's 320 × 240 configuration. The localization target is the centre of the complete human mesh bounds projected into the horizontal plane.

这次 CV4 适配使用小组 **main** 的 TurtleBot 4 Standard 和 Gazebo 中的 OAK-D Pro。输入是相同时间戳的 RGB 与配准深度，深度为 float32、单位为米。程序读取 CameraInfo 内参，并根据相机外参把关节坐标转换到 `base_link`。训练和评估都由 Gazebo 相机原生渲染 **640 × 480**，保留 main 中 320 × 240 配置的视场角和相机安装位姿。预测目标是完整人体网格包围盒中心在底盘平面上的位置。

### Why I retrained and changed the sampling / 重新训练与调整采样的原因

The move from the Lucas stereo setup to the team TurtleBot 4 OAK-D changed the camera mounting, intrinsics and depth observations. I first tried the existing stereo checkpoint on the native OAK-D frames. Its transfer error made it impractical to reuse as the localiser for this platform, so I collected synchronized RGB-D on the new platform and retrained the 119-input MLP with the corresponding calibration and ground truth.

从 Lucas 双目方案迁移到小组 TurtleBot 4 的 OAK-D 后，相机安装位姿、内参与深度观测都发生了变化。我先在原生 OAK-D 帧上测试已有双目权重。实测迁移误差较大，难以作为新平台的定位模型，因此我用新平台采集同步 RGB-D，并使用对应的标定和参考坐标重新训练 119 维 MLP。

In an earlier collection I chose a Gaussian distribution for person placement while balancing the integer headings. That choice concentrated observations around the mean and gave less consistent coverage of distances and image edges. It made it harder to distinguish a model weakness from a region with too little training data. For the new experiment I assigned positions to a **0.125 m Cartesian grid** within the sampled field of view. The full plan has **960 positions and 23,040 views**, with **24 headings per position** and **64 views per integer heading**. The grid gives each planned position equal representation so that rare locations depend less on chance during collection.

在早期采集中，我平衡了整数朝向，但把人物位置按高斯分布抽样。这个选择使观测集中在均值附近，各距离和画面边缘的覆盖不够一致，也使我较难判断误差来自模型本身，还是某些区域训练样本太少。新实验在相机可见范围内使用 **0.125 米间距的平面网格**。完整计划包含 **960 个位置、23,040 组观测**，每个位置分配 **24 种朝向**，每个整数朝向有 **64 组观测**。这种采样让网格上的各个位置获得同等的计划采集量，减少随机抽样造成的覆盖缺口。

The balanced collection comprises 22,784 new captures and 256 reuses of exact earlier grid poses. Spatial neighbourhoods were assigned to train, validation or test before fitting. Detection misses were retained in the archives and can reduce the usable count within a group. The later near-range supplement is an additional training set with an explicit distance limit for CV4-N01 and CV4-N02.

均衡采集中有 22,784 组新采观测，另有 256 组复用了位置与朝向完全相同的既有网格观测。训练前按空间邻域划分训练、验证和测试。归档保留漏检等失败记录，因此各组实际可用量会有差异。后续近距补采作为带明确距离上限的独立训练补充，用于 CV4-N01 和 CV4-N02。

| Native OAK-D archive / 原生 OAK-D 归档 | Recorded / 归档观测 | Usable / 可用 |
| --- | ---: | ---: |
| Balanced grid training / 均衡网格训练 | 17,664 | 17,621 |
| Balanced grid validation / 均衡网格验证 | 2,496 | 2,488 |
| Near-range training supplement / 近距训练补充 | 973 | 837 |

The NumPy archives contain measured pose and depth features, labels, split metadata and failure flags. The generation directory describes scene planning, Gazebo capture and YOLO26x-Pose feature extraction. The 2,880 held-out grid observations are reserved for evaluation. [Training and validation archives](../training_data/oakd_640/) · [Data generation scripts](../training_data_generation/oakd_640/)

NumPy 归档包含实采骨架和深度构造的特征、监督坐标、分组信息及失败标记。脚本目录提供场景计划、Gazebo 采集与 YOLO26x-Pose 特征提取说明。2,880 组网格留出观测用于评估。 [训练与验证数据](../training_data/oakd_640/) · [数据生成脚本](../training_data_generation/oakd_640/)

### Close-range training and checkpoint selection / 近距离补采与权重选择

I kept the robot fixed and collected **973** additional unobstructed scenes with the measured body centre **0.597–1.288 m** from the base. The poses cover every integer heading from 0° to 359°. A rear wall varied the background depth without blocking the person. YOLO26x-Pose returned one usable skeleton in **837** scenes. The remaining **104** multi-box cases and **32** misses were logged. The usable near-range training pool grew from 222 to 1,059 observations. Gazebo supplies the centre label, and the 119 inputs come from the archived OAK-D observations and YOLO outputs.

我固定了小车，在人体几何中心距底盘 **0.597–1.288 m** 的范围内实际补采 **973 组**无遮挡场景，覆盖 0° 到 359° 的每一个整数朝向。人体后方的墙随机改变背景深度。YOLO26x-Pose 在 **837 组**中提取到唯一可用骨架，另有 **104 组**多框和 **32 组**漏检，均有记录。近距有效训练观测由 222 帧增至 1,059 帧。Gazebo 提供人体中心监督标签，119 维输入由 OAK-D 实采观测和 YOLO 输出构造。

**CV4-N01 is the selected checkpoint for the close-range experiment.** Both N01 and N02 were trained from scratch with the 119-input MLP, the same 18,458 usable training observations and the same 2,488 validation frames. N01 retained the previous distance sampling proportions, while N02 allocated more draws to frames below 1.3 m. N01 had the lower validation Huber loss and the lower mean XY error below 1.3 m on both holdouts among the two new checkpoints.

**CV4-N01 是本次近距实验选定的权重。** N01 和 N02 均从头训练同一款 119 维 MLP，共用 18,458 帧有效训练观测和 2,488 帧验证观测。N01 沿用上一版的距离抽样比例，N02 提高了 1.3 米以内的抽样量。两版新权重中，N01 的验证 Huber 损失更低，两批留出集 1.3 米以内的平均 XY 误差也都更低。

| Frozen test subset / 冻结测试子组 | Paired frames / 同帧数 | Earlier grid weighted / 上一版网格加权 | CV4-N01 | CV4-N02 |
| --- | ---: | ---: | ---: | ---: |
| Original, < 1.3 m / 原留出集近距 | 38 | **6.32** | 6.49 | 7.02 |
| Expanded, < 1.3 m / 扩展留出集近距 | 228 | 7.28 | **6.69** | 6.95 |
| Expanded, 0.65–0.80 m / 扩展留出集极近距 | 17 | 13.77 | 10.62 | **10.06** |
| Expanded, all / 扩展留出集整体 | 2,843 | **4.75** | 5.97 | 5.86 |

The table reports mean XY error in centimetres. Subsets use optical forward distance. The 17 usable frames in the closest subset come from one held-out position. The earlier grid model remains the strongest of these three over the full distance range of the expanded holdout.

表中为平均 XY 误差，单位为厘米。距离子组按相机前向距离划分。极近距离的 17 个有效帧来自同一个留出站位。按扩展留出集的全距离总体误差，上一版网格加权模型仍在这三版中表现最好。

### Direct transfer of the previous stereo checkpoint / 旧双目权重直接迁移

I evaluated the published stereo checkpoint `learned_44.pt` with its original normalization on the same OAK-D observations. On the expanded holdout its mean XY error was **31.13 cm**, compared with **5.97 cm** for CV4-N01 on the same 2,843 frames. Below 1.3 m the errors were **51.97 cm** and **6.69 cm** on 228 common frames. The earlier stereo results further down describe that checkpoint on its original platform. The measured transfer gap motivated retraining with the new robot's camera and depth observations.

我保留已发布的双目权重 `learned_44.pt` 的原有归一化参数，直接用同一批 OAK-D 观测测试。在扩展留出集共同有效的 2,843 帧上，旧双目模型的平均 XY 误差为 **31.13 cm**，CV4-N01 为 **5.97 cm**。在 1.3 米以内共同有效的 228 帧上，两者分别为 **51.97 cm** 和 **6.69 cm**。下文的旧双目实验对应原平台。实测的迁移误差是我用新小车的相机和深度观测重训模型的依据。

### Same-frame comparison with main / 与 main 默认测距同帧对比

I replayed the 144 original and 2,880 expanded Gazebo frames using main's pinned YOLO26n detector and its torso-region depth estimator. Main selects a supported depth cluster in the detected torso region and back-projects a visible surface point. I transformed that point into `base_link` and compared both methods with the same full-body centre label. The table scores the intersection of frames with a position from both methods. Each method uses the same archived 640 × 480 RGB-D input, with its own detector.

我用 main 锁定的 YOLO26n 权重和躯干深度估计器，逐帧回放原 144 帧和扩展 2,880 帧 Gazebo 留出图。main 从人框躯干区域选择有足够像素支持的深度簇，再反投影出可见体表点。我把该点变换到 `base_link`，和 N01 一起用同一份完整人体几何中心真值计分。表内误差只使用两种方法都输出位置的帧。两边读取同一份归档的 640 × 480 RGB-D，各自运行自己的检测器。

| Test set / 测试组 | Method / 方法 | Paired frames / 同帧数 | X MAE (cm) | Y MAE (cm) | Mean XY (cm) | XY P95 (cm) |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Original / 原留出集 | main YOLO26n + torso depth / 躯干深度 | 129 | 12.36 | 5.20 | 14.05 | 20.95 |
| Original / 原留出集 | **CV4-N01** | 129 | **4.12** | **3.41** | **5.80** | **12.86** |
| Expanded / 扩展留出集 | main YOLO26n + torso depth / 躯干深度 | 2,757 | 12.98 | 4.87 | 14.16 | 20.61 |
| Expanded / 扩展留出集 | **CV4-N01** | 2,757 | **3.99** | **3.79** | **5.97** | **11.64** |
| Expanded, < 1.3 m / 扩展留出集近距 | main YOLO26n + torso depth / 躯干深度 | 151 | 15.36 | 6.18 | 17.69 | 23.10 |
| Expanded, < 1.3 m / 扩展留出集近距 | **CV4-N01** | 151 | **5.76** | **2.99** | **6.95** | **15.95** |

**Body thickness.** A point on the surface facing the camera is commonly closer than the full-body centre. Main's mean signed X error on the 2,757 common expanded frames was **−12.90 cm**. CV4-N01 learns the centre from the pose and measured joint depths, reducing that bias to **+0.49 cm**. The X MAE fell by **69%**, and mean XY error fell by **58%**. In a second replay with main's depth estimator fed the same YOLO26x-Pose boxes as CV4, mean XY error was **14.15 cm** for the torso estimator and **5.96 cm** for N01 on 2,759 common frames.

**人体厚度。** 朝向相机的可见表面通常比人体几何中心离相机更近。在扩展留出集共同有效的 2,757 帧里，main 的平均带符号 X 误差是 **−12.90 cm**。CV4-N01 从骨架和关节处的实测深度学习几何中心，将平均偏差减小到 **+0.49 cm**，X MAE 降低 **69%**，平均 XY 误差降低 **58%**。我再让 main 的躯干深度估计器与 CV4 共用 YOLO26x-Pose 人框。在共同有效的 2,759 帧上，躯干估计器为 **14.15 cm**，N01 为 **5.96 cm**，同样呈现出人体中心定位的差距。

Main returned a unique estimate on **2,784/2,880** expanded frames and CV4-N01 on **2,843/2,880**. Below 1.3 m the counts were **177/264** and **228/264**. The two estimates target different points by design, and the reported error uses the full-body centre for both. These are single-frame, externally unobstructed Gazebo results with the tested human asset. The scene replay measures localization before tracking and mission handoff.

扩展留出集中，main 有 **2,784/2,880** 帧输出唯一坐标，CV4-N01 有 **2,843/2,880** 帧。1.3 米以内分别为 **177/264** 和 **228/264**。两种方法原本估计的参照点不同，这里的误差统一按完整人体中心计算。结果来自指定人体模型和无外部遮挡的 Gazebo 单帧评估，对应跟踪和任务交接之前的定位输出。

## Mode 2 on the original Gazebo actor / 原版 Gazebo 人物的模式 2 联调

The team `main` launch can run the 119-input OAK-D MLP with `vision_mode:=mlp`. It uses the grid-trained checkpoint `balanced119_near_weighted.pt` described above as the earlier grid-weighted model. The launch loads its NumPy inference export, `oakd_mlp_119.npz`. Mode 2 estimates the person's `base_link` XY from YOLO26x-Pose and registered OAK-D depth, then passes the result through the existing ROS 2 tracker and target handoff.

小组 `main` 通过 `vision_mode:=mlp` 启用模式 2。它部署的是上文的网格近距加权模型 `balanced119_near_weighted.pt`，运行时加载对应的 NumPy 推理权重 `oakd_mlp_119.npz`。模式 2 使用 YOLO26x-Pose 和 OAK-D 配准深度估计人体在 `base_link` 下的 XY，再接入原有的 ROS 2 跟踪和目标交接。

From the prepared team `main` checkout, run / 在已完成环境配置的小组 `main` 工作区运行

```bash
source ./group7_env.sh
ros2 launch group7_bringup rescue.launch.py vision_mode:=mlp
```

[Team main launch and weights / 小组 main 启动与权重说明](https://github.com/Intelligent-Robotics-project-group-7/Intelligent-Robotics-project-group-7/blob/e97789b5e3b8ba923b0f05088591c6bfd9d4e566/src/robot-CV/docs/oakd_mlp_mode.md)

### Original asset and ROS 2 replay / 原人物资产和 ROS 2 回放

I used the original green-shirt `rescue_person` and its Gazebo animation. The replay used `ros2 launch group7_bringup vision.launch.py vision_mode:=mlp` and republished a newly captured 320 × 240 frame through the Mode 2 ROS 2 pipeline. It produced 14 matched localization and tracking outputs. The estimate was **`base_link` (X, Y) = (2.966, +0.537) m**. The maximum per-axis difference from the original PyTorch checkpoint was **2.4 × 10⁻⁷ m**. The run also published a `/rescue_target` in `map` using a fixed test transform.

我使用原来穿绿衣服的 `rescue_person` 及其 Gazebo 动画，通过 `ros2 launch group7_bringup vision.launch.py vision_mode:=mlp` 启动回放，将一张新采的原生 320 × 240 画面重复发布给模式 2 的 ROS 2 流水线。回放得到 14 次定位与跟踪匹配输出，预测的 **`base_link` (X, Y) = (2.966, +0.537) m**，与原 PyTorch 权重结果的单轴最大差为 **2.4 × 10⁻⁷ m**。这次回放还通过固定的测试坐标变换，成功在 `map` 下发布 `/rescue_target`。

### Planar XY accuracy at the original stand position / 原站位的 XY 平面精度

I separately scored 12 synchronized native RGB-D pairs at the same roughly 3 m stand position. Both streams used the same MLP. The reference XY was reconstructed at each frame from the animated mesh bounds of the original actor, using the recorded simulator pose of the robot. Position error is the Euclidean distance between predicted and reference XY in `base_link`.

我另外用同一个约 3 米站位的 12 对同步原生 RGB-D 画面评分。两路使用同一份 MLP 权重。参考 XY 根据原人物每帧动画网格包围盒的中心重建，并用仿真记录的机器人位姿转换到底盘坐标。误差为 `base_link` 下预测 XY 与参考 XY 的欧氏距离。

| Camera / 相机 | Valid estimates / 有效定位 | Mean XY error / 平均 XY 误差 | XY P95 |
| --- | ---: | ---: | ---: |
| Stock OAK-D, 320 × 240 / 原版相机 | 12/12 | **1.17 cm** | 1.47 cm |
| Simulated OAK-D, 640 × 480 / 高分辨率仿真相机 | 12/12 | **1.25 cm** | 1.57 cm |

![Original Gazebo actor on the synchronized 320 and 640 streams. The cross marks the mesh reference and the diamond marks the MLP estimate.](../docs/images/occlusion_mlp/main_mode2_original_actor_rgb.png)

### Standing comparison at four positions / 四个站位的站姿定位对比

A separate standing benchmark captured 24 synchronized observations per position, with four positions spanning approximately 2.69–4.49 m. All three methods produced XY for all 96 paired observations. These frames measure repeatability at four positions. The default torso-depth method had an average signed X error of **−11.69 cm** relative to the animated mesh centre. The largest improvement in the MLP comparison was in forward X.

另一组站姿实验覆盖约 2.69–4.49 米的四个站位，每个站位采集 24 对同步观测。三种方法均在 **96/96** 对观测上输出有效 XY。这些是四个站位上的重复观测。相对于动画网格中心，默认躯干深度方案的平均带符号 X 误差为 **−11.69 cm**。MLP 的改善主要来自前向 X。

| Method / 方法 | Common observations / 同帧观测 | X MAE (cm) | Y MAE (cm) | Mean XY (cm) | XY P95 (cm) |
| --- | ---: | ---: | ---: | ---: | ---: |
| main torso depth, 320 × 240 / 原躯干深度 | 96 | 11.69 | 1.67 | 11.90 | 14.26 |
| Mode 2 MLP, 320 × 240 / 模式 2 | 96 | **2.96** | 1.39 | 3.39 | 10.20 |
| Mode 2 MLP, 640 × 480 / 模式 2 | 96 | 3.02 | **1.12** | **3.30** | **8.48** |

![Gazebo overhead render of the original actor and TurtleBot 4. The cross marks the mesh reference, the orange circle marks main depth, and the cyan square and purple diamond mark Mode 2 at each resolution.](../docs/images/occlusion_mlp/main_mode2_original_actor_topview.png)

*The overhead image shows one frame from the four-position benchmark. Its labels give world XY coordinates and the errors for that frame.*

### Sensitivity to the bent-arm pose / 弯肘姿势下的定位变化

In a further run, I used three fixed positions and compared the original standing animation with a right elbow bend of about 40°. Each position and pose had 16 paired frames. All three methods localized all 96 observations. The elbow bend shifted the mesh bounds centre laterally by about **11–12 cm** across the three positions. The MLP estimate shifted by about **1 cm**, which explains much of the increase in Y error against that reference.

在另一组复测中，我固定三个站位，对比原站姿和右肘约 40° 弯曲的姿势。每个站位和姿势各有 16 对画面，三种方法在 96 对画面上都给出了定位。弯肘使评分用的人体网格包围盒中心横向移动约 **11–12 cm**，而 MLP 的横向估计仅移动约 **1 cm**，所以相对于该参考中心的 Y 误差明显增大。

| Distance / 距离 | main depth / 原深度 | Mode 2 MLP 320 | Mode 2 MLP 640 |
| --- | ---: | ---: | ---: |
| 2.69 m | 11.66 → 10.89 cm | 2.83 → 11.91 cm | 3.04 → 12.02 cm |
| 3.04 m | 10.54 → 7.42 cm | 1.18 → 10.71 cm | 1.27 → 10.60 cm |
| 4.49 m | 11.79 → 10.52 cm | 8.55 → 16.06 cm | 7.81 → 15.41 cm |

The arrows show mean XY error from standing to bent elbow at the same position. This pose test bounds the conclusions from the standing benchmarks.

箭头表示同一站位从站姿到弯肘姿势的平均 XY 误差变化。这组测试说明站姿实验的优势受人体姿势和网格中心定义影响。

### CPU replay throughput / CPU 回放吞吐量

I replayed the same twelve 320 × 240 source images through both ROS 2 modes with two CPU cores of container quota and two inference threads. Each run supplied 144 messages over 12 wall-clock seconds. The table reports valid tracked XY outputs per wall-clock second. In separate stage timings, the YOLO26x-Pose detector took about 844 ms per frame at the median and the MLP estimator took about 0.26 ms.

我让两种 ROS 2 模式在相同的 320 × 240 画面上回放，容器限额为两个 CPU 核，推理使用两个线程。每档 12 秒内输入 144 条消息，循环使用同一批 12 张原始图像。下表按墙钟时间统计每秒实际输出的有效 XY 轨迹。在分段计时中，YOLO26x-Pose 的中位耗时约为 844 ms，MLP 定位计算约为 0.26 ms。

| Detector cap / 检测帧率上限 | main depth / 原深度 | Mode 2 MLP / 模式 2 |
| ---: | ---: | ---: |
| 1 FPS | 1.00 | 0.83 |
| 3 FPS | 2.58 | 0.83 |
| 5 FPS | 4.00 | 1.00 |

## Unoccluded Gazebo evaluation / 无遮挡 Gazebo 实验

The mixed-training checkpoint [`learned_44.pt`](../model_weights/v4/learned_44.pt), `leg_center` and `keypoint_mean` used the same YOLO26x-Pose detections and aligned stereo depth for each frame. The target was the midpoint of the full-body mesh bounds in the robot's `base_link` plane. X is forward and Y is left. X and Y are reported as mean absolute errors. XY is the mean Euclidean position error.

混训权重 [`learned_44.pt`](../model_weights/v4/learned_44.pt)、`leg_center` 和 `keypoint_mean` 在每一帧共用同一份 YOLO26x-Pose 检测结果和配准双目深度。真值取完整人体网格包围范围在底盘 `base_link` 平面上的中心。X 向前，Y 向左。X 和 Y 分别统计平均绝对误差，XY 统计平面欧氏误差的平均值。

| Evaluation set / 实验组 | Method / 方法 | Common frames / 同帧样本 | X MAE (cm) | Y MAE (cm) | Mean XY error / 平均 XY 误差 (cm) |
| --- | --- | ---: | ---: | ---: | ---: |
| Existing holdout / 原留出集 | **CV4 mixed seed 44 / CV4 混训 44** | 2,895 | **2.53** | 3.08 | **4.39** |
| Existing holdout / 原留出集 | `leg_center` | 2,895 | 6.35 | **1.51** | 6.77 |
| Existing holdout / 原留出集 | `keypoint_mean` | 2,895 | 6.93 | 2.27 | 7.56 |
| New pose grid / 新采位姿网格 | **CV4 mixed seed 44 / CV4 混训 44** | 36 | **2.09** | 2.02 | **3.24** |
| New pose grid / 新采位姿网格 | `leg_center` | 36 | 6.83 | 1.84 | 7.22 |
| New pose grid / 新采位姿网格 | `keypoint_mean` | 36 | 5.97 | **1.64** | 6.37 |

![X, Y and XY errors on the two unoccluded Gazebo sets](../docs/images/occlusion_mlp/clear_accuracy_comparison.png)

The existing set had 2,898 unoccluded frames in 90 spatial groups and was used in the checkpoint comparison. CV4 and `keypoint_mean` both returned 2,898 positions. `leg_center` returned 2,895, giving 2,895 common frames. In the follow-up experiment, the Lucas robot stayed fixed while the person was placed at three camera-forward distances of 2.4, 3.5 and 4.8 m, three bearings of −25°, 0° and +25°, and four body headings of 0°, 90°, 180° and 270°. All 36 grid poses were fully in view and produced estimates with all three methods.

原留出集包含 90 个空间组的 2,898 张无遮挡图像，曾用于比较不同权重。CV4 和 `keypoint_mean` 均输出 2,898 个位置，`leg_center` 输出 2,895 个，三者共同有效的 2,895 帧用于对比。后续新实验固定 Lucas 小车，交叉设置 2.4、3.5、4.8 m 三档相机前向距离，−25°、0°、+25° 三个方位，以及 0°、90°、180°、270° 四个人体朝向。36 组位姿的全身均入镜，三种方法在每组都成功输出。

**Forward distance and body thickness / 前向距离与人体厚度**

At pixels on the person, registered stereo depth locates the visible body surface in camera coordinates. The geometric baselines derive position from those surface observations. CV4 learns to predict the labelled full-body mesh centre from the observed pose and depth samples. This gives the model a way to account for the separation between the visible surface and the centre of a body with front-to-back thickness. On the existing holdout, the average signed X error was −5.30 cm for `leg_center`, −6.59 cm for `keypoint_mean`, and +0.56 cm for CV4. The gains are concentrated in X. CV4 lowered mean XY error by **35% and 42%** relative to the two baselines in the original set, and by **55% and 49%** on the new grid. The reported errors measure the accuracy of the predicted centre.

当像素落在人体上时，配准双目深度给出可见体表在相机坐标系中的位置。两个几何基线由这些体表观测推算位置。CV4 学习用观测到的骨架和深度样本预测带标签的完整人体网格中心，让模型可以补偿有前后厚度的人体从可见表面到中心的一部分偏移。在原留出集上，`leg_center` 和 `keypoint_mean` 的平均带符号 X 误差分别为 −5.30 cm 和 −6.59 cm，CV4 为 +0.56 cm。精度改善主要体现在 X 轴。相对这两个基线，CV4 的平均 XY 误差在原留出集上分别降低 **35% 和 42%**，在新网格上分别降低 **55% 和 49%**。表中误差衡量的是几何中心定位精度。

**Lateral accuracy and the 4.8 m subset / 横向精度与 4.8 m 子组**

The geometric baselines had lower mean Y error on both datasets. At the 4.8 m camera-forward setting, the 12 common grid poses gave mean XY errors of 5.43 cm for CV4, 5.78 cm for `leg_center` and 3.40 cm for `keypoint_mean`. In that subset, `keypoint_mean` also had the lowest Y error, 1.26 cm compared with CV4's 3.52 cm. These results describe the tested standing human asset, camera and poses in Gazebo.

两组实验中，几何基线的平均 Y 误差都更低。在相机前向距离 4.8 m 的 12 组网格位姿上，CV4、`leg_center` 和 `keypoint_mean` 的平均 XY 误差分别为 5.43、5.78 和 3.40 cm。该子组中，`keypoint_mean` 的 Y 误差也最低，为 1.26 cm，CV4 为 3.52 cm。这些数据反映本次 Gazebo 实验使用的站立人体资产、相机和位姿条件。

## Run the model / 运行模型

From the repository root, run the included sample with Python, NumPy and CPU PyTorch. The inference entry point was tested with Python 3.12.

在仓库根目录运行下面这条命令即可复现随包附带的样例。Python 环境需有 NumPy 和 CPU 版 PyTorch。推理入口已在 Python 3.12 验证。

```bash
python localization_v4/predict_rgbd.py --input localization_v4/sample_box_frame16.npz
```

To run the same sample with mixed-training seed 44, add `--weights model_weights/v4/learned_44.pt`. / 使用混训 44 运行同一样例时，追加 `--weights model_weights/v4/learned_44.pt`。

The sample contains the matched YOLO landmarks, rectified stereo depth and camera calibration from frame 16 of the held-out Gazebo box crossing. It requires only the bundled v4 checkpoint and the Python dependencies above. With the default seed 42, the expected output is `(3.901, 1.902) m` in `base_link`, with a ground range of `4.340 m` and 17 valid depth samples. For another recorded frame, pass your own NPZ in the format below. [Recorded sample](sample_box_frame16.npz)

样例来自留出的 Gazebo 箱子横穿序列的第 16 帧，包含已匹配的 YOLO 关节、校正后的双目深度和相机标定。运行只需随包附带的 v4 权重和上述 Python 依赖。使用默认权重 42 时，预期输出为 `base_link` 中约 `(3.901, 1.902) m` 的平面坐标、`4.340 m` 的地面距离和 17 个有效深度样本。要复现其他帧，可按下表格式提供自己的 NPZ。 [归档样例](sample_box_frame16.npz)

| NPZ field / 字段 | Format / 格式 |
| --- | --- |
| `keypoints_uvc` | `(17, 3)` COCO-17 array of pixel u, pixel v and original confidence / 按固定顺序提供像素 u、v 和原始分数 |
| `depth_m` | Two-dimensional depth map aligned to the YOLO input image, in metres / 与 YOLO 输入画面对齐的二维深度图，单位为米 |
| `k` | Rectified camera intrinsic matrix, `3 × 3` or 9 row-major entries / 校正相机内参，矩阵或按行展平的 9 个值 |
| `camera_rotation`, `camera_offset_m` | Rotation and translation from camera forward-left-up axes to `base_link` / 相机前、左、上坐标到车体坐标的旋转和平移 |
| `depth_limits_m` | The depth sensor's valid range in metres / 深度传感器有效范围，单位为米 |

## ROS 2 operation / ROS 2 运行

The tested ROS 2 integration in the team's `main` checkout uses the `vision_mode:=mlp` command above. It uses the published balanced grid-weighted checkpoint and its NumPy inference export. The CV4-N01 results in this README come from offline replay using the native training checkpoint. A separate compatibility export matched that checkpoint's XY on 36 archived RGB-D frames, including 18 with missing joint depth, within 0.000001 m. Use an exporter or loader that preserves metre-scale optical depth when deploying N01.

已验证的小组 `main` ROS 2 接入见上文模式 2。它使用已发布的网格近距加权权重及对应的 NumPy 推理导出。本文的 CV4-N01 数据来自原生训练权重的离线回放。独立推理里验证了兼容导出，在 36 帧归档 RGB-D 上与原权重的 XY 差异小于 0.000001 米，其中 18 帧有关节深度缺失。部署 N01 时，导出或加载流程需要保留原始米制光轴深度的预处理。

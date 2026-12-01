# Human localisation v4: training data and Gazebo experiments / 人体定位 v4：训练数据与 Gazebo 实验

## Data / 数据

The sibling directory `training_data/` contains the training partition in three NumPy archives.

同级目录 `training_data/` 内的三份 NumPy 文件存放训练分区数据。

| File / 文件 | Rows / 样本数 | Usable pose rows / 可用骨架样本数 |
| --- | ---: | ---: |
| `clear.npz` | 13,926 | 13,926 |
| `synthetic_occlusion.npz` | 13,926 | 10,913 |
| `gazebo_occlusion.npz` | 656 | 520 |

Read the archives with `numpy.load(path, allow_pickle=False)`. Select rows with `usable` for pose regression. Each row has 119 features ordered by COCO-17 joint. Each joint contributes normalized image coordinates, confidence, optical depth, joint XY in `base_link` and a depth-valid flag. `ground_truth_xy` is the center of the full mesh's horizontal bounds in `base_link`, in metres. Keep `split_group` with each row so a source frame and its derivatives stay in the same partition.

用 `numpy.load(path, allow_pickle=False)` 读取文件，按 `usable` 选择可用于回归的样本。119 维特征按 COCO-17 关节顺序排列，每个关节包含归一化图像坐标、置信度、光轴深度、`base_link` 中的 XY 和深度有效标记。`ground_truth_xy` 是完整人体网格在 `base_link` 中的水平外包范围中心，单位为米。按 `split_group` 分组，让原图和它的派生样本始终留在同一个数据分区。

The Gazebo training export excludes the pose groups used by the moving-occluder evaluation, including static observations from those groups. The export includes both usable and failed observations. The training experiment below additionally selects usable physical-occlusion frames.

Gazebo 训练归档按位姿组排除了动态遮挡评估使用的样本及同组静态观测。导出保留可用于回归的观测与失败记录。后文的遮挡训练试验进一步筛选有可用姿态的实体遮挡帧。

## Generation scripts / 数据生成脚本

- `generate_pose_plan.py` writes a JSONL scene plan covering every integer heading from a mesh NPZ with `vertices`. / 从含有 `vertices` 的网格 NPZ 生成覆盖每个整数朝向的 JSONL 场景计划。
- `geometry.py` samples camera-relative positions and computes mesh-center labels. / 采样相机前方的位置并计算人体网格中心标签。
- `occlusion.py` composites RGB, depth and masks and measures the remaining visible fraction. Run YOLO26x-Pose on the composite to obtain pose observations. / 合成 RGB、深度和掩码并计算剩余可见比例，再对合成图运行 YOLO26x-Pose 获取姿态观测。
- `features.py` extracts 119 features from pose and registered depth. Pass `pose=None` for a missing pose. / 从姿态和配准深度提取 119 维特征，漏检时传入 `pose=None`。
- `export_training_data.py` exports the training partitions from the three feature archives. / 从三份特征归档中导出训练分区。

The scripts use NumPy and the RGB-D compositor also uses OpenCV. Run the scene-plan or export script with `--help` to see its arguments.

脚本依赖 NumPy，RGB-D 合成还依赖 OpenCV。场景计划和导出脚本可用 `--help` 查看参数。

## Occlusion-aware MLP-B v4

Version v4 is the offline MLP-B trained directly on unoccluded and physically occluded observations. It uses the original YOLO keypoint coordinates, confidence scores and measured stereo depth. The conditional-masking approach is kept as a baseline. This package contains feature-generation scripts, training exports and selected Gazebo figures. The training exports use the feature representation described above. The raw-depth replay and the fitted checkpoints are retained in the local experiment archive.

v4 是直接用无遮挡与实体遮挡观测训练的离线 MLP-B，输入为 YOLO 原始关键点坐标、置信度和实测双目深度。条件屏蔽版保留为对照。本包包含特征生成脚本、训练归档和代表性 Gazebo 结果图。训练归档采用前文的特征定义。原始深度回放数据及已训练权重保存在本地实验工作区。

### Objective and design rationale / 定位目标与设计理由

The conditional-masking baseline uses the original MLP-B from before the 1,440-pose spatial supplement. YOLO26x-Pose supplies the image coordinates and confidence of 17 COCO landmarks. Registered stereo depth and the camera calibration supply the robot-relative coordinates of landmarks with usable depth. The MLP predicts the horizontal center of the full human mesh in `base_link`, in metres. X points forward and Y points left. In Gazebo, the reference center is the midpoint of the mesh bounds along the X and Y axes after transforming the full mesh into `base_link`.

条件屏蔽基线采用新增 1,440 组位置样本之前的原版 MLP-B。YOLO26x-Pose 提供 COCO-17 关节的图像坐标和置信度，配准后的双目深度和相机标定提供有效关节在小车坐标系下的位置。MLP 直接预测完整人体网格在 `base_link` 中的水平几何中心，单位为米，X 向前、Y 向左。Gazebo 参考值通过将完整网格变换到 `base_link` 后分别取 X、Y 外包范围的中点得到。

![Same Gazebo frame with the original input and conditional masking. The green prediction moves closer to the yellow mesh-centre reference when only four depth-supported joints are retained.](../docs/images/occlusion_mlp/conditional_mask_comparison.png)

*Frame 16 in the box crossing. The render uses the same RGB-D sample and MLP-B checkpoint in both panels. Markers and laser lines are projected onto the captured Gazebo image. / 箱子横穿第 16 帧。左右共用同一 RGB-D 帧和 MLP-B 权重，在原始 Gazebo 图像上投影关键点和激光线。*

YOLO can return image coordinates for a joint hidden behind an object. A misplaced coordinate can affect the MLP even when the depth fields for that joint are already empty. Conversely, a joint's 2D observation can still help on a clear frame when stereo depth is missing locally. Conditional masking preserves that information while geometry supports the hips or legs. It restricts the MLP to depth-supported evidence when geometry falls back to the upper body.

人物被挡住时，YOLO 仍可能给出遮挡部位的二维位置。即便该点的深度字段已经置零，这个不可靠的二维位置仍可能影响 MLP。画面清楚时，某些点即使局部双目深度缺失，二维位置仍可能有用。因此，当几何方法能从髋部或腿部获得深度时，保留原输入。当几何方法只能依赖有躯干支持的头部深度时，将送入 MLP 的观测限制在有可靠深度的节点。

### Input and output / 输入与输出

The input has **119 features** in the fixed COCO-17 order, with seven values per joint. MLP-B uses the architecture **119 → 256 → 128 → 64 → 32 → 2**. It returns absolute `(X, Y)` in `base_link`. The Euclidean norm of that pair gives ground distance from the robot.

输入按固定 COCO-17 顺序排列，每点 7 个值，共 **119 维**。MLP-B 结构为 **119 → 256 → 128 → 64 → 32 → 2**，输出 `base_link` 中的绝对 `(X, Y)`，取二维范数即可得到人物几何中心到小车原点的地面距离。

| Joint fields / 单关节字段 | Meaning / 含义 |
| --- | --- |
| `u, v` | Image coordinates normalized by width and height / 按图像宽、高归一化的二维坐标 |
| `confidence` | YOLO's original joint confidence / YOLO 原始关节置信度 |
| `depth_m` | Optical-axis depth, in metres / 相机光轴深度，单位为米 |
| `robot_x_m, robot_y_m` | Joint position after back-projection and transformation to `base_link` / 深度反投影并变换至 `base_link` 后的关节 XY |
| `depth_valid` | Validity of the depth and its derived XY / 深度及其派生 XY 的有效标记 |

The original feature extractor samples depth for confidence scores of at least 0.70. It checks the center pixel and the surrounding 5 × 5 patch, then uses the median of at least three agreeing samples that account for at least half of the valid patch. A missing depth clears the depth, robot-relative XY and validity bit. An available 2D coordinate and its confidence remain in the original input. Inference uses the checkpoint's existing normalization and fills missing standardized values with zero.

原特征提取器对置信度至少为 0.70 的关节尝试采深度，检查中心像素及周围 5 × 5 区域中与中心深度一致的样本。符合条件的像素至少需要 3 个，且至少占区域内有效样本的一半，随后取其中位数。深度无效时清零深度、底盘 XY 和有效位，原始输入仍保留可用的二维坐标和置信度。推理沿用原权重对应的标准化参数，缺失值在标准化后填零。 [Feature extractor / 特征提取器](features.py)

### Conditional input masking / 条件屏蔽逻辑

1. **Read the geometric depth source.** Run the existing `leg_center` method for the detected person using the current YOLO box, landmarks, stereo depth and intrinsics. The trigger is its `head_depth_with_torso_support` result. This branch is reached when the hip-based estimate fails and at least two upper-body points support the chosen head depth.
2. **Check depth agreement.** When at least four valid depths exist, find their median. Mark a sample outside `max(0.40 m, 0.08 × median_depth)` as an outlier only if at least three samples and a strict majority agree with the median. Keep the original depths when there is insufficient agreement to identify an outlier.
3. **Choose the MLP input.** Enable masking only when the head-depth fallback fired and at least three usable depths remain. In this case, keep all seven values for each depth-supported joint and clear all seven values plus the 2D-valid mask for every other joint. Otherwise send the original 119 features and 2D mask. Joint slots and ordering stay fixed in both branches.
4. **Regress the person's center.** Pass the selected features to the same MLP-B and use its XY output. The geometric method supplies the trigger. Landmark depth and confidence come from measured RGB-D and YOLO outputs. The replay uses Gazebo truth for error measurement and the visual reference marker.

1. **读取几何方法的深度来源。** 使用当前帧 YOLO 人框、关节、双目深度和相机内参运行现有 `leg_center`。触发信号是该算法返回 `head_depth_with_torso_support`，即髋部估计未成立，但至少两个上半身点支持所选头部深度。
2. **检查关节深度一致性。** 至少有 4 个有效深度点时取中位数，容差为 `max(0.40 m, 0.08 × 深度中位数)`。只有至少 3 个点、且严格过半的点在容差内，才把容差外的点标为离群。支持不足时保留原深度。
3. **选择送入 MLP 的输入。** 头部深度回退成立、且仍有至少 3 个可用深度点时，保留所有深度有效节点的 7 项特征。对其余节点清零全部 7 项特征，同时关闭二维有效掩码。其他帧沿用原始 119 维特征和二维有效掩码。两个分支的关节槽位和顺序一致。
4. **回归人体中心。** 使用同一 MLP-B 预测最终 XY。几何方法提供切换信号，模型输入来自 YOLO 与双目深度。Gazebo 真值用于回放的误差统计和真值落点渲染。 [Geometric source selection / 几何深度来源](../scripts/keypoint_distance.py#L92)

### Paired box-crossing replay / 箱子横穿同帧验证

The local replay compares the original input with conditionally masked input on the same 44 frames of one Gazebo box crossing at 10 Hz. Both branches use the same RGB, stereo depth, YOLO26x-Pose observations and MLP parameters for seeds 42, 43 and 44. The switch is evaluated from sensor observations on each frame. For scoring, the 19 occluded frames have less than 98% of the clear reference's visible silhouette area. All 44 frames have an output in both branches.

本地回放使用同一段 Gazebo 箱子横穿片段，共 44 帧，采样频率 10 Hz。两条输入路径共用相同的 RGB、双目深度、YOLO26x-Pose 观测，以及种子 42、43、44 各自对应的固定 MLP 参数。每帧的输入切换由传感器观测决定。评估阶段将人体可见面积低于参考清晰图的 98% 定为遮挡，共 19 帧。两条路径在全部 44 帧均有定位输出。

| Same frames / 同帧分组 | Count / 帧数 | Ground-distance MAE (cm) / 地面距离 MAE | Mean planar XY error (cm) / XY 平均误差 | Mask triggers / 屏蔽次数 |
| --- | ---: | ---: | ---: | ---: |
| All / 全部 | 44 | 29.34 → 14.15 | 40.01 → 20.75 | 13 |
| Occluded / 遮挡 | 19 | 63.29 → 28.10 | 81.54 → 36.94 | 13 |
| Clear or nearly clear / 清楚或近乎无遮挡 | 25 | 3.54 → 3.54 | 8.44 → 8.44 | 0 |

Each error is averaged over the same frames for each seed and then averaged over the three seeds. Range MAE measures the absolute difference between the predicted and reference ground distances. Planar error measures the Euclidean distance between the predicted and reference XY points. The trigger activated on 13 of 19 occluded frames, and the other six kept their original input. In frame 16, seed 42 retained the left ear, both shoulders and the left elbow. The XY error dropped from 151.2 cm to 27.6 cm.

误差先按种子在同一批帧上统计，再对三个种子取平均。距离 MAE 衡量预测与真值的地面距离差的绝对值，XY 误差衡量两个平面坐标之间的欧氏距离。19 张遮挡帧中有 13 张触发屏蔽，其余 6 张沿用原输入。第 16 帧中，种子 42 对应的模型只保留左耳、双肩和左肘，XY 误差从 151.2 cm 降到 27.6 cm。

### Near and far range / 近距离与远距离

The range evaluation replays the conditional-masking baseline on the original 324 near and 2,898 medium-to-far test frames. Camera-forward distance is measured from the left camera on its optical axis. Ground range is measured in the horizontal plane from `base_link` to the mesh centre. The closest camera-forward subset spans about 1.27–1.74 m in ground range.

距离评估在原有 324 张近距离与 2,898 张中远距离测试帧上回放条件屏蔽基线。相机前向距离从左目光心沿光轴起算，地面距离从 `base_link` 原点量至人体几何中心的水平投影。最近一档的相机前向距离为 0.85–1.20 m，对应约 1.27–1.74 m 的底盘地面距离。

![Held-out near and far Gazebo frames with depth-supported joints, the predicted green beam, and the yellow reference point.](../docs/images/occlusion_mlp/near_far_comparison.png)

*Seed 42. Each image shows a held-out example near the median XY error of its illustrated subset. The near example is cropped by the camera's field of view, and the far example places the person on the right of the image. / 种子 42。对照图从各自留出子集中选取接近 XY 误差中位数的样本。左图在近距离由视野自然裁切，右图人物位于远距离画面右侧。*

| Test subset / 测试分组 | MLP outputs / 有效输出 | Range MAE (cm) / 距离 MAE | Mean XY error (cm) / XY 平均误差 |
| --- | ---: | ---: | ---: |
| Near, all / 近距离全部 | 324/324 | 5.28 | 6.45 |
| Camera-forward 0.85–1.20 m / 相机前向最近档 | 108/108 | 4.91 | 5.99 |
| Near, naturally cropped by the field of view / 近距离自然裁切 | 266/266 | 5.47 | 6.55 |
| Medium to far, all / 中远距离全部 | 2,898/2,898 | 3.17 | 4.84 |
| Ground range 4.0–5.5 m / 底盘地面距离 | 1,777/1,777 | 3.53 | 5.22 |
| Ground range 5.50–5.92 m / 底盘地面最远档 | 36/36 | 9.57 | 13.08 |

Direct head-point localization returned no estimate on the closest 108 frames. At 4.0–5.5 m ground range, the two methods output on 1,776 common frames. Mean XY error was **5.21 cm** for MLP-B and **10.36 cm** for `head_point`. In the farthest 36 frames, `head_point` reached **12.03 cm** and `leg_center` **8.28 cm**, both below the MLP's **13.08 cm**.

最近 108 帧中，直接头点法没有给出有效定位。在 4.0–5.5 m 地面距离段，两种方法有 1,776 张共同有效帧，MLP-B 与 `head_point` 的 XY 平均误差分别为 **5.21 cm** 和 **10.36 cm**。最远的 36 帧中，`head_point` 的 XY 平均误差为 **12.03 cm**，`leg_center` 为 **8.28 cm**，均低于 MLP 的 **13.08 cm**。

The input switch stayed off on all 324 near frames. It activated on 13 of the 2,898 scenes without an external occluder, where the XY mean increased from **8.60 to 34.00 cm** on that subset. Across the whole medium-to-far set, mean XY error increased from **4.73 to 4.84 cm**. This switch detects loss of lower-body depth support, which can also occur in an externally clear image.

324 张近距离帧均沿用原输入。2,898 张无外物遮挡的中远距离帧有 13 张触发屏蔽，这 13 帧的 XY 平均误差由 **8.60 cm 升至 34.00 cm**，中远距离总体由 **4.73 cm 升至 4.84 cm**。这个开关检测的是下半身深度支持不足，在没有外部遮挡物的画面里也可能出现。

### Comparison with single-point and geometry baselines / 与单点和几何基线的对比

The direct-head baseline uses CV3's `head_point`. It selects a depth-validated head landmark and uses its horizontal XY as the estimate. For comparison, all outputs are scored against the same full-body mesh center. Both coverage over all frames and errors on shared valid frames are reported because a method can produce a small error on its usable frames while returning few estimates.

直接头点基线使用 CV3 的 `head_point`。它选取一个具有有效深度的头部关键点，将其水平 XY 作为估计。所有方法都以同一完整人体网格中心为参考。评估同时报告全体帧的定位覆盖和共同有效帧的误差，以区分「能定位多少帧」与「这些帧定位多准」。

| Physical occlusion / 物理遮挡 | Output coverage, MLP / head / leg | Common MLP–head frames / 共同帧 | XY mean on those frames, MLP / head (cm) |
| --- | ---: | ---: | ---: |
| Four box crossings, occluded frames / 四段箱子横穿的遮挡帧 | 74/74 · 74/74 · 74/74 | 74 | 27.53 / 7.58 |
| Four person crossings, occluded frames / 四段行人横穿的遮挡帧 | 25/62 · 19/62 · 17/62 | 19 | 27.85 / 32.99 |

For the box crossings, conditional masking reduced the MLP's XY mean error from **48.96 to 27.53 cm**. `leg_center` reached **6.30 cm** and `keypoint_mean` **8.93 cm** on the same 74 frames, where a usable head observation was available throughout. In the person crossings, the selected MLP covered six more frames than `head_point` and had a smaller error on their 19 shared frames. `keypoint_mean` covered the same 25 frames as the MLP and achieved **16.76 cm**, versus **24.71 cm** for the selected MLP. The original MLP's XY mean was **23.26 cm** on those 25 frames, so this gate did not improve its XY accuracy for person crossings. The stored multi-person observations use offline target association, and these results evaluate localization for the associated target.

在箱子横穿场景中，条件屏蔽使 MLP 的 XY 平均误差由 **48.96 cm 降至 27.53 cm**。同样 74 帧都能读到可用头点，`leg_center` 的 XY 平均误差为 **6.30 cm**，`keypoint_mean` 为 **8.93 cm**。在行人横穿场景中，选定的 MLP 比直接头点多覆盖 6 帧，且在 19 张共同帧上的误差更低。`keypoint_mean` 和 MLP 覆盖了同样的 25 帧，XY 平均误差分别为 **16.76 cm** 和 **24.71 cm**。原版 MLP 在这 25 帧上的 XY 平均误差是 **23.26 cm**，说明当前开关的收益依赖遮挡类型。多人片段使用归档时的离线目标关联，因此这里评估的是已关联目标的定位能力。

The separate static holdout contains six positions and orientations with multiple physical occluders. Among 84 partially occluded frames, MLP-B returned 73 estimates, `leg_center` 41, and `keypoint_mean` 69. On the 41 frames common to all three, mean XY errors were **28.85 cm**, **14.44 cm** and **13.47 cm**, respectively. All three returned zero target estimates on the six fully hidden frames.

独立静态留出组包含六种位置与朝向组合、多个实体遮挡条件。84 张部分遮挡帧里，MLP-B 输出 73 张，`leg_center` 输出 41 张，`keypoint_mean` 输出 69 张。三者共同有效的 41 帧上，XY 平均误差依次为 **28.85 cm**、**14.44 cm** 和 **13.47 cm**。目标完全被挡住的 6 帧，三种方法均无目标位置输出。

### Leg-only visibility / 仅腿部可见

The physical leg benchmark uses 48 placements per condition and a true mesh-centre ground range of **1.39–1.94 m**. Ground truth assigns the visibility condition for evaluation. The head-fallback switch stayed off in all leg-only cases, so these outputs come from the original MLP input branch.

实体挡板腿部测试每个条件有 48 个站位，人体几何中心的实际地面距离为 **1.39–1.94 m**。仿真真值只用于评估分组。所有腿部可见场景都没有触发头部深度回退，因此这些输出来自原始 MLP 输入分支。

![Three levels of lower-body visibility from one Gazebo placement. The full-leg estimate is close to the reference, the knees-and-ankles estimate is far off, and ankles alone produce no estimate in the illustrated frame.](../docs/images/occlusion_mlp/leg_visibility_comparison.png)

*One matched human placement and one frozen checkpoint across the three physical occlusion levels. Cyan points are joints with valid depth. The green beam marks projected XY, with a dashed segment behind the occluder. The yellow cross marks ground truth. / 三档实体遮挡共用同一人体站位和同一组冻结权重。蓝点是有有效深度的关节，绿色激光标出 XY 预测，在遮挡物后的部分为虚线，黄色十字是真值。*

| Visible body region / 可见范围 | Output coverage, MLP / head / leg / node mean | MLP range MAE (cm) | MLP mean XY error (cm) |
| --- | ---: | ---: | ---: |
| Both legs / 双腿 | 48/48 · 0/48 · 0/48 · 45/48 | 15.44 | 20.78 |
| Knees and ankles / 双膝与双踝 | 48/48 · 0/48 · 0/48 · 30/48 | 166.95 | 176.15 |
| Both ankles only / 仅双踝 | 0/48 · 0/48 · 0/48 · 0/48 | — | — |

The MLP supplies a usable coarse estimate in many full-leg cases. With an XY tolerance of 25 cm, 30–34 of 48 frames per seed met the tolerance. In the knees-and-ankles condition, only 1–8 of 48 per seed met it. Higher output coverage in that condition therefore coexists with poor accuracy. In the ankles-only condition the YOLO replay found a target person box in just 1 of 48 frames, and the MLP produced no valid estimates. On the 45 full-leg frames shared with `keypoint_mean`, mean XY errors were **20.22 cm** for MLP-B and **6.83 cm** for node averaging.

双腿可见时，MLP 在许多帧能给出可用的粗略位置。以 XY 误差不超过 25 cm 为标准，各种子有 30–34/48 帧达标。只见双膝和双踝时，各种子只有 1–8/48 帧达标。这说明输出覆盖高仍可能伴随较大误差。仅双踝时，YOLO 只在 1/48 帧给出匹配的人框，MLP 没有有效位置。双腿可见并且与 `keypoint_mean` 共同有输出的 45 帧中，两者的 XY 平均误差分别为 **20.22 cm** 和 **6.83 cm**。

### Computational footprint / 计算开销

MLP-B has **74,914 trainable parameters**, occupying about **293 KiB** as FP32 tensors. The seed-42 checkpoint, including the normalization state, occupies about **300 KiB**. A batch-one CPU benchmark used the 44 box-crossing observations with 132 warm-up samples and 880 timed samples per method. The host was an Intel Core i9-14900HX with PyTorch configured for two CPU threads.

MLP-B 有 **74,914 个可训练参数**，FP32 参数约占 **293 KiB**。含标准化参数的种子 42 权重文件约 **300 KiB**。CPU 测试在 Intel Core i9-14900HX 上进行，PyTorch 设置为两个 CPU 线程，batch size 为 1。每种方法用同一段 44 帧完成 132 次预热和 880 次计时。

| Timed stage / 计时范围 | Median (ms) / 中位数 | P95 (ms) |
| --- | ---: | ---: |
| MLP forward pass / MLP 前向 | 0.07 | 0.10 |
| Original MLP after YOLO / 原版 MLP 后处理 | 0.39 | 0.53 |
| Conditional MLP after YOLO / 条件屏蔽 MLP 后处理 | 0.54 | 0.73 |
| `head_point` after YOLO / 头点几何后处理 | 0.02 | 0.03 |

The conditional pipeline timing includes RGB-D feature extraction, the geometric trigger, masking, scaling and the forward pass. Timing starts after YOLO output and registered depth are available. It excludes camera capture, stereo reconstruction, YOLO inference and ROS transport. These measurements describe the lightweight regression stage on the development machine. A robot-side end-to-end benchmark remains a separate task.

条件屏蔽流程的计时包含 RGB-D 特征构造、几何触发、掩码、标准化和 MLP 前向。计时从 YOLO 结果与配准深度已经就绪时开始。相机采集、双目重建、YOLO 推理和 ROS 传输另计。因此，亚毫秒结果描述的是开发机上的轻量定位后处理。实机端到端开销有待单独测量。

### Training distribution under occlusion / 遮挡下的训练分布

The conditional-masking baseline uses checkpoints fitted on 13,926 externally unoccluded medium-to-far training poses and 1,512 externally unoccluded near poses. In the near set, 1,248 poses are naturally cropped by the camera's field of view. In this baseline experiment, YOLO26x-Pose outputs and stereo depth from physical-occlusion frames were reserved for replay. The conditional mask changes the inference input while the fitted weights stay fixed.

条件屏蔽基线的权重使用了 13,926 个无外物遮挡的中远距离训练位姿，以及 1,512 个无外物遮挡的近距离位姿。其中有 1,248 个近距离位姿因相机视野而自然裁切。在这项基线试验中，实体遮挡帧的 YOLO26x-Pose 输出与双目深度留作回放评估。条件屏蔽只改变推理输入，沿用原模型参数。

Natural cropping, artificial node dropout and physical occlusion expose the model to different observations. A box can leave YOLO confident in a misplaced joint and supply a stable foreground depth at that pixel. Detector outputs from occluded RGB-D frames preserve those errors and give the model a chance to learn a position estimate from the remaining evidence.

自然裁切、人工删点和实体遮挡会产生不同的观测。箱子横穿时，YOLO 可能对偏离真实位置的关节仍给出高分，而该像素处又能读到稳定的箱体深度。直接使用遮挡 RGB-D 上的检测输出，可以保留这类观测误差，让模型学习如何结合剩余信息估计位置。

### v4 training on occluded observations / v4 直接使用遮挡观测训练

A follow-up experiment used the same 119-feature MLP-B architecture. It kept the original YOLO keypoint coordinates and confidence, and sampled registered stereo depth at each joint pixel when a physically valid reading was available. The model received the depth-valid flag and projected robot-relative XY. Training and inference used no manual joint removal or occlusion switch. The training mixture drew approximately 15% of each epoch from 479 usable physical-occlusion frames across 41 pose groups. A control used the same raw depth input and the same three seeds with unoccluded training data only. All moving sequences and their associated pose groups were held out of fitting and model selection.

随后用同一套 119 维 MLP-B 做了探索。保留 YOLO 的原始坐标和置信度，只要关节像素处有物理有效的配准双目深度，就连同深度有效位及反投影得到的底盘 XY 一起输入。训练和推理均未使用人工删点或遮挡开关。每轮约 15% 的样本从 41 个位姿组的 479 帧可用实体遮挡观测中抽取。对照组使用相同的原始深度输入和三个种子，仅用无外物遮挡数据训练。所有移动序列及同位姿组均留在训练和模型选择之外。

Both raw-input variants used the same early-stopping validation set. It contained 4,308 unoccluded draws and 760 draws from 140 held-out static-occlusion frames.

两种原始输入模型采用同一组数据做早停验证，其中包括 4,308 次无遮挡抽样和从 140 张留出的静态遮挡帧中抽取的 760 次验证样本。

![A held-out Gazebo box-crossing frame comparing the hand-masked baseline and direct training on occluded pose observations.](../docs/images/occlusion_mlp/learned_occlusion_comparison.png)

*Same RGB-D frame, seed 42. On the right, blue dots mark depth readings supplied to the model, including readings on the box. / 同一 RGB-D 帧，种子 42。右侧蓝点表示输入模型的深度读数，其中也包括落在箱体上的读数。*

| Held-out observations / 留出测试 | Common outputs / 共同输出帧 | Original MLP + conditional masking / 原版加条件屏蔽 | Raw input, clear training only / 原始输入，仅无遮挡训练 | Raw input, mixed physical occlusion / 原始输入，混入实体遮挡 |
| --- | ---: | ---: | ---: | ---: |
| Reference box crossing, occluded frames / 箱子参考片段的遮挡帧 | 19/19 | 36.94 | 21.07 | **11.02** |
| Other box crossings, occluded frames / 其余箱子片段的遮挡帧 | 55/55 | 24.28 | 20.37 | **10.87** |
| Independent static scenes, partial occlusion / 独立静态场景的部分遮挡 | 60/70 | 52.68 | 27.78 | **14.86** |
| Near range / 近距离 | 324/324 | 6.45 | 6.64 | **5.89** |
| Medium-to-far range / 中远距离 | 2,898/2,898 | **4.84** | 4.90 | 6.13 |

Values are mean planar XY error in centimetres, averaged across the three seeds on common output frames. The improvement over the raw-input control in the held-out box and static scenes supports the benefit of training on observed occlusion. The medium-to-far error increased, and the model still returned no valid estimate in the ankles-only benchmark. The replay used the same archived YOLO pose availability for all models.

数值为共同有效帧上的平面 XY 平均误差，单位为厘米，取三个种子平均。箱子和静态留出场景中，相比同输入的无遮挡训练对照，混入实体遮挡样本有明确收益。中远距离误差有所上升，仅露双踝时仍无有效位置。所有模型沿用归档中的 YOLO 姿态可用性记录。

### Project scope / 项目范围

The Gazebo results show that v4 can improve localisation in some partially occluded scenes when sufficient RGB-D evidence remains. The project timetable limited v4 to an offline prototype and a matched evaluation. The planned extensions include a larger occlusion dataset, systematic tuning of the clear-to-occluded training mixture, broader target assets and motions, and deployment and validation on the physical robot.

Gazebo 结果表明，当画面还保留足够的 RGB-D 信息时，直接学习部分遮挡下的观测有潜力改善定位，且已在留出的片段上看到实际收益。受工期和项目时间限制，这部分工作完成了离线原型与对照评估，未继续扩大遮挡采集规模、系统调优训练数据比例、覆盖更多人体与动作，或部署到实机验证。

### Model selection and generalization / 模型选择与泛化边界

I selected one compact MLP-B configuration and kept its parameters fixed while evaluating the input switch. This is an engineering choice for the observed Gazebo conditions. The selected model's training poses use the same standing mesh, with variation in position and orientation. The scaled, recoloured mesh used in some recorded occlusion scenes acts as a foreground distractor. Different limb proportions, clothing and movement can change the available landmarks and the relation between observed depths and the full-body center. Evaluating children and other body shapes requires unseen target assets and articulated actions such as walking, turning, crouching and sitting, with splits grouped by target asset and motion sequence.

我选择了一套紧凑的 MLP-B 配置，并在比较输入切换策略时固定模型参数。这个选择基于目前的 Gazebo 场景。选定模型的训练位姿均使用同一个站立网格，变化来自位置和朝向。部分遮挡片段里的缩放改色网格充当前景遮挡者。人体比例、衣着和动作会改变哪些关节可见，也会改变这些观测与完整人体中心的对应关系。儿童或其他体型的泛化评估需要独立目标资产，以及行走、转身、下蹲和坐姿等动作，并按人体资产和动作序列划分数据。

The head-depth fallback signals weak lower-body depth support. It can miss other forms of occlusion. A usable YOLO pose is a prerequisite for the spatial regressor. Fully hidden targets, identity tracking, and performance on physical cameras require separate evaluation. The current CV3 ROS 2 launch uses geometric localization. The MLP prototype and recorded results are stored in the local experiment workspace.

头部深度回退反映下半身深度支持不足，其他类型的遮挡可能不会触发这个开关。空间回归依赖可用的 YOLO 姿态观测。完全遮挡后的跟踪、多人身份保持和实机相机表现需要单独验证。当前 CV3 ROS 2 启动流程使用几何定位。MLP 原型和回放记录保存在本地实验工作区。

The experiment archive contains the seed-level error and coverage records. `mlp119/learned_occlusion_v1/evaluation` records the raw-input experiment. `mlp119/selected_gate_range_replay` records the distance cohorts. `occlusion_fixed_main_v1/evaluation/leg_and_head_replay` records the leg-only comparisons. `occlusion_fixed_main_v1/localization_laser/extended_physical_occlusion_replay` records the static holdout and asset inventory. The dynamic and timing audit is stored under `occlusion_fixed_main_v1/localization_laser/box_crossing_depth_only_mlp/observable_occlusion_gate/extended_audit`.

本地实验归档保留了逐种子误差与覆盖率记录。原始输入训练对照在 `mlp119/learned_occlusion_v1/evaluation`，距离分组结果在 `mlp119/selected_gate_range_replay`，腿部场景对照在 `occlusion_fixed_main_v1/evaluation/leg_and_head_replay`，静态留出组和资产清单在 `occlusion_fixed_main_v1/localization_laser/extended_physical_occlusion_replay`。动态遮挡和开销测量记录在 `occlusion_fixed_main_v1/localization_laser/box_crossing_depth_only_mlp/observable_occlusion_gate/extended_audit`。

### Simulation asset credit / 仿真资产署名

The standing target in this study is Mingfei's `actor_stand v1`. The experiment baked animation keyframe 0, aligned the mesh scale and facing direction, and made a scaled and recoloured variant used as an occluder. [Gazebo Fuel asset](https://app.gazebosim.org/Mingfei/fuel/models/actor_stand) · [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)

本实验站立目标源自 Mingfei 的 `actor_stand v1`。实验烘焙了动画第 0 关键帧，统一网格尺度和朝向，并制作了用于遮挡的缩放改色版本。 [Gazebo Fuel 资产](https://app.gazebosim.org/Mingfei/fuel/models/actor_stand) · [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)

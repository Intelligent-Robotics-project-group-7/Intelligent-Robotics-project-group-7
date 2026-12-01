# Human localization training data / 人体定位训练数据

## Data / 数据

The sibling directory `training_data/` contains the training partition in three NumPy archives.

同级目录 `training_data/` 内的三份 NumPy 文件存放训练分区数据。

| File / 文件 | Rows / 样本数 | Usable pose rows / 可用骨架样本数 |
| --- | ---: | ---: |
| `clear.npz` | 13,926 | 13,926 |
| `synthetic_occlusion.npz` | 13,926 | 10,913 |
| `gazebo_occlusion.npz` | 848 | 689 |

Read the archives with `numpy.load(path, allow_pickle=False)`. Select rows with `usable` for pose regression. Each row has 119 features ordered by COCO-17 joint. Each joint contributes normalized image coordinates, confidence, optical depth, joint XY in `base_link` and a depth-valid flag. `ground_truth_xy` is the center of the full mesh's horizontal bounds in `base_link`, in metres. Keep `split_group` with each row so a source frame and its derivatives stay in the same partition.

用 `numpy.load(path, allow_pickle=False)` 读取文件，按 `usable` 选择可用于回归的样本。119 维特征按 COCO-17 关节顺序排列，每个关节包含归一化图像坐标、置信度、光轴深度、`base_link` 中的 XY 和深度有效标记。`ground_truth_xy` 是完整人体网格在 `base_link` 中的水平外包范围中心，单位为米。按 `split_group` 分组，让原图和它的派生样本始终留在同一个数据分区。

## Generation scripts / 数据生成脚本

- `generate_pose_plan.py` writes a JSONL scene plan covering every integer heading from a mesh NPZ with `vertices`. / 从含有 `vertices` 的网格 NPZ 生成覆盖每个整数朝向的 JSONL 场景计划。
- `geometry.py` samples camera-relative positions and computes mesh-center labels. / 采样相机前方的位置并计算人体网格中心标签。
- `occlusion.py` composites RGB, depth and masks and measures the remaining visible fraction. Run YOLO26x-Pose on the composite to obtain pose observations. / 合成 RGB、深度和掩码并计算剩余可见比例，再对合成图运行 YOLO26x-Pose 获取姿态观测。
- `features.py` extracts 119 features from pose and registered depth. Pass `pose=None` for a missing pose. / 从姿态和配准深度提取 119 维特征，漏检时传入 `pose=None`。
- `export_training_data.py` exports the training partitions from the three feature archives. / 从三份特征归档中导出训练分区。

The scripts use NumPy and the RGB-D compositor also uses OpenCV. Run the scene-plan or export script with `--help` to see its arguments.

脚本依赖 NumPy，RGB-D 合成还依赖 OpenCV。场景计划和导出脚本可用 `--help` 查看参数。

## Training plan / 训练计划

We plan to use an MLP to estimate the person's full-body center (X, Y) relative to the robot from YOLO Pose keypoints, their confidence scores, and aligned depth.

计划用 MLP，根据 YOLO Pose 关键点、置信度和配准深度，预测人体几何中心相对于机器人的 (X, Y) 坐标。

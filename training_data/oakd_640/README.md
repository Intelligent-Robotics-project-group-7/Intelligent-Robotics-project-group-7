# Native OAK-D training data / 原生 OAK-D 训练数据

These archives contain measured 119-feature samples from synchronized Gazebo RGB and registered depth at 640 × 480. The balanced archives retain the original training and validation splits. The near supplement adds newly captured poses with camera-forward distance under 1.3 m and a rear wall at varying distances behind the actor.

这些数据包保存 Gazebo 原生 640 × 480 RGB 与配准深度同步采集后得到的 119 维观测。均衡集沿用原实验的训练集和验证集划分。近距离补充集使用新采位姿，人物在相机前向 1.3 m 以内，背后墙壁与人物的间距随场景变化。

| File / 文件 | Role / 用途 | Recorded poses / 采集位姿 | Usable poses / 可用位姿 |
| --- | --- | ---: | ---: |
| [balanced_train.npz](balanced_train.npz) | Balanced training / 均衡训练 | 17,664 | 17,621 |
| [balanced_validation.npz](balanced_validation.npz) | Fixed validation / 固定验证 | 2,496 | 2,488 |
| [near_under_1p3m_train.npz](near_under_1p3m_train.npz) | Near training supplement for CV4-N01 and CV4-N02 / 两版模型的近距训练补充 | 973 | 837 |

`usable` selects rows with a usable single-person YOLO pose. Rows with misses or ambiguous multiple boxes remain available through `status`. Checksums, source hashes, and checkpoint provenance are in the [data manifest](manifest.json). The held-out benchmark and raw RGB-D recording files are outside these training archives.

`usable` 标记有可用单人 YOLO 骨架的记录。漏检和多框无法唯一确定的记录可通过 `status` 查询。[数据清单](manifest.json)记录校验值、原始数据哈希和模型权重来源。独立测试集及原始 RGB-D 图像位于实验归档中。

| Field / 字段 | Meaning / 说明 |
| --- | --- |
| `features` | `N × 119` float32. Every COCO joint contributes `(u, v, confidence, depth_m, robot_x_m, robot_y_m, depth_valid)` in the order stored in `coco_order`. / 每个 COCO 关节固定占七列，顺序由 `coco_order` 给出。 |
| `uv_valid`, `usable`, `valid_depth_count` | `N × 17` observed 2D mask, usable-row mask and per-frame count of valid depth samples. / 二维观测掩码、样本可用掩码及每帧有效深度数。 |
| `ground_truth_xy` | `N × 2` full-body mesh bounds midpoint in `base_link`, metres. Positive X is forward and positive Y is left. / `base_link` 下全身网格包围盒中心的平面 XY，单位为米，X 向前，Y 向左。 |
| `episode_id`, `timestamp_ns`, `split`, `split_group`, `split_neighborhood`, `body_yaw_deg` | Original sample identity, timing, spatial partition and body heading. / 原始样本编号、时间戳、空间分组、数据划分及人体朝向。 |
| `camera_intrinsics`, `camera_rotation`, `camera_offset_m`, `pose_model_sha256` | Camera K in row-major order, rotation from camera forward/left/up to `base_link`, camera translation, and detector checksum. / 相机内参矩阵 K 按行展开，相机前／左／上坐标到 `base_link` 的旋转、相机平移及检测权重校验值。 |

```python
from pathlib import Path
import numpy as np

folder = Path("training_data/oakd_640")
with np.load(folder / "balanced_train.npz", allow_pickle=False) as data:
    usable = data["usable"]
    features = data["features"][usable]
    observed_uv = data["uv_valid"][usable]
    target_xy = data["ground_truth_xy"][usable]
```

The stored 2D coordinates are fractions of native image width and height. Depth and robot-relative XY are stored in metres. Fit standardization statistics on the usable training rows for the corresponding experiment. During fitting, valid `u`, `v`, `robot_x_m` and `robot_y_m` are standardized. Optical depth stays in metres, with zero reserved for missing depth. Confidence and `depth_valid` retain their recorded values. CV4-N01 and CV4-N02 use the same 18,458 usable training rows and fixed 2,488 usable validation rows. Their sampling schedules differ.

二维坐标是相对于原图宽高的比例，深度和相对机器人 XY 均以米存储。每组实验仅在其可用训练样本上拟合标准化参数。训练时对有效的 `u`、`v`、`robot_x_m` 和 `robot_y_m` 做标准化。光轴深度保持米制，缺失用零表示。置信度与 `depth_valid` 保留观测值。CV4-N01 和 CV4-N02 都使用 18,458 条可用训练记录和同一组 2,488 条可用验证记录，两者使用不同的采样配额。

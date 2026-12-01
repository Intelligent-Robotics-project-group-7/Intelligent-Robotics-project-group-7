# CV3 localisation v4 / CV3 人体定位 v4

v4 estimates the horizontal centre of a matched person in the robot's `base_link` frame. It feeds the model the original COCO-17 YOLO Pose coordinates and confidence scores, plus measured stereo depth at each joint pixel and the corresponding robot-relative XY. The 119-feature MLP was trained on a mixture of clear and physically occluded Gazebo observations. It performs inference without conditional joint masking.

v4 估计已匹配人体的几何中心在机器人 `base_link` 平面内的位置。输入包括 COCO-17 原始坐标、YOLO 置信度、各关节像素的实测双目深度及其底盘 XY。119 维 MLP 使用无遮挡和实体遮挡 Gazebo 观测混合训练，推理时无需条件删点。

| Folder / 目录 | Contents / 内容 |
| --- | --- |
| [training_data_generation](../training_data_generation/) | Scene planning, RGB-D compositing, feature extraction and training export / 场景计划、RGB-D 遮挡合成、特征提取和训练数据导出 |
| [training_data](../training_data/) | Three existing training exports / 原有三份训练归档 |
| [localization_v4](./) | Model code, a recorded inference sample and this integration guide / 模型代码、归档推理样例和接入说明 |
| [model_weights/v4](../model_weights/v4/) | Final v4 checkpoint with its matching normalisation / 最终 v4 权重及对应的归一化参数 |

`learned_42.pt` is the default checkpoint and is the same checkpoint used for the v4 comparison figure. The three training exports use the earlier feature-extraction policy. The v4 experiment rebuilt its inputs from the raw RGB-D observations before training. [Training data and experiments](../training_data_generation/README.md)

默认使用 `learned_42.pt`，与 v4 对照图使用的是同一组权重。三份训练归档沿用原始特征提取规则。v4 实验在训练前从原始 RGB-D 观测重新构造了输入。 [训练数据与实验](../training_data_generation/README.md)

## Run the model / 运行模型

From the repository root, run the included sample with Python, NumPy and CPU PyTorch. The inference entry point was tested with Python 3.12.

在仓库根目录运行下面这条命令即可复现随包附带的样例。Python 环境需有 NumPy 和 CPU 版 PyTorch。推理入口已在 Python 3.12 验证。

```bash
python localization_v4/predict_rgbd.py --input localization_v4/sample_box_frame16.npz
```

The sample contains the matched YOLO landmarks, rectified stereo depth and camera calibration from frame 16 of the held-out Gazebo box crossing. It requires only the bundled v4 checkpoint and the Python dependencies above. Expected output is `(3.901, 1.902) m` in `base_link`, with a ground range of `4.340 m` and 17 valid depth samples. For another recorded frame, pass your own NPZ in the format below. [Recorded sample](sample_box_frame16.npz)

样例来自留出的 Gazebo 箱子横穿序列的第 16 帧，包含已匹配的 YOLO 关节、校正后的双目深度和相机标定。运行只需随包附带的 v4 权重和上述 Python 依赖。预期输出为 `base_link` 中约 `(3.901, 1.902) m` 的平面坐标、`4.340 m` 的地面距离和 17 个有效深度样本。要复现其他帧，可按下表格式提供自己的 NPZ。 [归档样例](sample_box_frame16.npz)

| NPZ field / 字段 | Format / 格式 |
| --- | --- |
| `keypoints_uvc` | `(17, 3)` COCO-17 array of pixel u, pixel v and original confidence / 按固定顺序提供像素 u、v 和原始分数 |
| `depth_m` | Two-dimensional depth map aligned to the YOLO input image, in metres / 与 YOLO 输入画面对齐的二维深度图，单位为米 |
| `k` | Rectified camera intrinsic matrix, `3 × 3` or 9 row-major entries / 校正相机内参，矩阵或按行展平的 9 个值 |
| `camera_rotation`, `camera_offset_m` | Rotation and translation from camera forward-left-up axes to `base_link` / 相机前、左、上坐标到车体坐标的旋转和平移 |
| `depth_limits_m` | The depth sensor's valid range in metres / 深度传感器有效范围，单位为米 |

## Connect to CV3 ROS 2 / 接入 CV3 ROS 2

The existing CV3 launch runs the geometric localiser. The tested v4 path starts with a matched YOLO pose and registered depth. To wire v4 into the live pipeline, add an `mlp_v4` mode to the current `PersonDistance` node and its launch choices, following the steps below. The ROS 2 wiring remains an integration step. [Current node](../scripts/person_distance.py) · [Current launch](../launch/person_detection_eval.launch.py)

现有 CV3 启动文件使用几何定位。已验证的 v4 入口从匹配后的 YOLO 姿态和配准深度开始。接入实时流时，按下列步骤在现有 `PersonDistance` 和启动选项中增加 `mlp_v4` 模式。实时 ROS 2 接线有待验证。 [现有定位节点](../scripts/person_distance.py) · [现有启动文件](../launch/person_detection_eval.launch.py)

1. **Initialisation / 初始化。** Make the repository root importable by the node. Declare a weight-path parameter and load one checkpoint once at node start with `load_estimator`. Keep the YOLO26x-Pose ONNX detector in the existing vision pipeline. / 将仓库根目录加入节点的 Python 导入路径，新增权重路径参数，用 `load_estimator` 在初始化时只加载一次。视觉前端继续使用 YOLO26x-Pose ONNX。
2. **Synchronisation / 时间同步。** Use the existing same-stamp pose, depth and CameraInfo callback. Keep the depth aligned to the same rectified RGB image that YOLO saw. Convert `16UC1` from mm to metres. The Lucas stereo configuration remaps depth to `/robotcv3/lucas/depth` and camera info to `/stereo/left/camera_info`. / 沿用现有姿态、深度和 CameraInfo 同一时间戳回调，深度必须与 YOLO 使用的校正 RGB 对齐。`16UC1` 需从毫米转换为米。Lucas 的话题重映射见前述路径。
3. **Pose and camera / 骨架与相机。** Use the actual camera-to-`base_link` extrinsics. Supply joints by ROS `p.id` in the range 1–17 and retain the original confidence. The packaged helper maps sparse IDs into fixed COCO-17 slots. / 使用当前相机到 `base_link` 的实测外参，以 ROS 中的 1–17 号关节 ID 填充对应槽位，保留原始置信度。示例外参来自 Lucas，实际部署应从当前车体标定读取。
4. **Publish / 发布。** Set `base_frame` for the new mode. Preserve the detection stamp, publish `(x, y, 0)` in `base_link` to `/perception/people/center_poses`, and use the existing distances topic and JSON shape with ground range and bearing `atan2(y, x)`. In the absence of a matched pose, follow the existing invalid-result path. / 将新模式纳入底盘坐标输出，保留检测时间戳，将 `(x, y, 0)` 发布到 `/perception/people/center_poses`，距离 JSON 沿用原格式并填写地面距离和方位 `atan2(y, x)`。没有匹配到人体姿态时走现有无效结果路径。

The synchronous callback can call the tested API as follows. Initialise `self.v4` once with `load_estimator(weights_path)`.

同步回调可使用以下已验证的推理接口。`self.v4` 在初始化时通过 `load_estimator(weights_path)` 加载。

```python
from localization_v4.predict_rgbd import load_estimator, pose_from_keypoints, predict_pose

pose = pose_from_keypoints(
    (p.id, p.point.x, p.point.y, p.score) for p in detection.keypoints.data
)
result = predict_pose(
    self.v4, pose, image, info.k, self.camera.rotation,
    self.camera.offset_m, depth_limits_m,
)
x, y = result["xy_m"]
```

To assess live operation, record the number of valid depths and compare end-to-end output rate and error on the intended camera. A sampled depth can come from an occluder. A usable pose and a numerical XY estimate alone do not establish accurate localisation during severe occlusion.

实时评估时应同时记录有效深度数量，并在实际相机上测量端到端更新率和误差。采到的深度可能来自遮挡物。严重遮挡下，输出了 XY 仍需结合实测误差判断能否用于跟随。


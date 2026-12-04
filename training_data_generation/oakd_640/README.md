# Native OAK-D data generation / 原生 OAK-D 数据生成

The fixed TurtleBot4 Standard spawns at the world origin, facing +X. Its native OAK-D sensor renders registered 640 × 480 RGB and depth at the original camera mount. Each plan row places the standing person in front of the robot. The XY label is the midpoint of the full visual mesh bounds in the measured `base_link` frame, in metres. X points forward and Y left.

小车固定在原点。人体朝向以正对小车为 0°。Gazebo 将完整人体网格变换到实测的小车坐标系后计算水平包围盒中心。相机前向距离以光心为起点，小车地面距离是标注 XY 的欧氏范数。

| Preset | Sampling and scene | Archived placements |
| --- | --- | ---: |
| `balanced` | 960 XY sites on a 0.125 m lattice, 24 headings per site, 64 samples per integer heading. Flat ground and the standing person. | 17,664 train · 2,496 validation · 2,880 test |
| `near` | 973 distinct near positions in four reserved training regions, covering every integer heading. The 90 m wide, 100 m high wall stands 1–40 m behind the person. | 973 train |

The balanced capture used 22,784 new frames and reused 256 poses from an earlier native 640 capture. The planner preserves the original randomized order of the new poses, followed by the 256 aliases. `reuse_coarse_episode_id` identifies those earlier captures. Replaying the plan renders all selected poses. The near plan regenerates the archived 960-row prefix and the 13 additional headings that completed coverage. The same spatial split is used by both planners.

## Capture / 采集

Run these commands from the repository root. Plan generation needs Python 3.10+ and NumPy. The capture launcher needs a Linux ROS 2 Jazzy environment with Gazebo Harmonic, OGRE2, TurtleBot4 Standard description and its Create 3 dependencies, `xacro`, `robot_state_publisher`, `ros_gz_sim`, `ros_gz_bridge`, `rclpy`, `sensor_msgs`, `tf2_ros`, `cv_bridge`, Python Gazebo bindings `gz.transport13` and `gz.msgs10`, OpenCV, NumPy and SciPy.

```bash
GEN=training_data_generation/oakd_640
WORK=../oakd-work
python3 "$GEN/prepare_actor.py" --output "$WORK/actor"
python3 "$GEN/generate_plan.py" balanced --actor-dir "$WORK/actor" --output "$WORK/balanced/plan.jsonl"
python3 "$GEN/generate_plan.py" near --actor-dir "$WORK/actor" --output "$WORK/near/plan.jsonl"
bash "$GEN/run_capture.sh" "$WORK/balanced" "$WORK/actor"
bash "$GEN/run_capture.sh" "$WORK/near" "$WORK/actor"
```

默认生成与发布数据对应的训练、验证场景。要重建完整划分，可指定 `--split all`。要只检查一帧，请使用新的输出目录。

```bash
python3 "$GEN/generate_plan.py" near --actor-dir "$WORK/actor" --limit 1 --output "$WORK/smoke/plan.jsonl"
bash "$GEN/run_capture.sh" "$WORK/smoke" "$WORK/actor"
```

Each capture directory contains `capture_config.json`, `frames.jsonl`, lossless RGB PNGs and float32 depth packets under `frames/`. RGB, depth and CameraInfo must share the same timestamp. Each packet stores the intrinsics, camera transform and timestamp. The collector checks the measured scene pose and waits at least 45 ms of simulation time before accepting the sensor packet. Run the same command again to resume from sealed batch archives. New simulation runs can produce different timestamps and rendered pixels.

## YOLO features / 特征提取

Use the project's [YOLO26x-Pose ONNX export](https://github.com/Intelligent-Robotics-project-group-7/Intelligent-Robotics-project-group-7/blob/e97789b5e3b8ba923b0f05088591c6bfd9d4e566/src/robot-CV/downloads/phase2/models/yolo26x-pose.onnx) from the team main checkout. Fetch the complete Git LFS object and set MODEL to its local path. The feature builder checks its SHA-256 (`29d044a63d4d6dd4742e67b4467168fad3a5ad66a36dad3ab14b6d512ea88a1d`). This step uses Python 3.11+, NumPy, OpenCV, PyTorch and ONNX Runtime. CPU is the default. Windows DirectML users can install `onnxruntime-directml` and add `--dml-device 0`.

```bash
MODEL=/absolute/path/to/yolo26x-pose.onnx
python3 -m training_data_generation.oakd_640.build_features \
  --capture "$WORK/near" --model "$MODEL" \
  --output "$WORK/near_features.npz"
```

Use the same command with the balanced capture directory to extract its features. The published train and validation archives are ready to load directly. [Dataset archive schema](../../training_data/oakd_640/README.md)

## Standing actor / 人物来源

`prepare_actor.py` downloads the versioned Fuel archive (SHA-256 `5f15462351200143e59083be67c81ccea7adf0ce6751ff84337f325948426a2e`). For offline use, add `--source path/to/original/stand.dae`. The script bakes animation frame 0, aligns the mesh to the ground and forward axis, updates the normals and preserves the original material colors. It verifies the training DAE hash (`bb8186b755bebcc8843f44fc16a71b4946e218167e044cbdc87da2c91be61e70`) and the 7,845 ground-truth vertices at nanometre precision. Actor credit goes to Mingfei. [Gazebo Fuel actor_stand v1](https://app.gazebosim.org/Mingfei/fuel/models/actor_stand) · [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)

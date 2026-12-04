# OAK-D MLP localization

The team bringup defaults to `vision_mode:=depth` (YOLO26n and box depth). Use
`vision_mode:=mlp` to run YOLO26x-Pose and the 119-feature OAK-D MLP. Both modes
feed the existing tracker and use observation-time TF for the handoff to `map`.

The exported YOLO26x-Pose graph is stored in Git LFS at
`src/robot-CV/downloads/phase2/models/yolo26x-pose.onnx`. If your checkout only
has the LFS pointer, install Git LFS and run these commands from the repository
root after the standard vision setup:

```bash
git lfs install --local
git lfs pull --include="src/robot-CV/downloads/phase2/models/yolo26x-pose.onnx"
```

The required SHA-256 is
`29d044a63d4d6dd4742e67b4467168fad3a5ad66a36dad3ab14b6d512ea88a1d`.
The MLP weights are included at `src/robot-CV/model_weights/oakd_mlp_119.npz`.
The vision image already supplies the runtime dependencies. Rebuild
`group7_bringup` if the workspace has an earlier version installed.

```bash
source ./group7_env.sh
ros2 launch group7_bringup rescue.launch.py vision_mode:=mlp
```

For a platform that is already running, use
`ros2 launch group7_bringup vision.launch.py vision_mode:=mlp` in place of the
normal vision launch.

The MLP uses COCO-17 keypoints, same-stamp aligned metre depth and camera
intrinsics, and the optical-to-`base_link` transform at the image timestamp.
It estimates the person's planar position. The depth estimate uses that
position at `base_link` Z = 0, expressed in the optical frame for the existing
tracker. Depth support is the fraction of joints with measured depth, so the
existing tracking threshold requires at least 8 of 17 joints for handoff.
The Pose plugin publishes joints down to confidence 0.0001. The adapter and
localizer apply the usual 0.25 confidence cutoff to person boxes.

The bundled arrays are an inference export of the original
[`balanced119_near_weighted.pt`](../model_weights/balanced119_near_weighted.pt)
(seed 44, SHA-256 `b0022a8d695259b4de1cc1bdb8e920405cf1d062880641972099d4b1a1d28927`).
This candidate was selected by validation loss on the native Gazebo OAK-D
640 × 480 training run. At other camera resolutions, the node uses each
image's native dimensions and intrinsics.

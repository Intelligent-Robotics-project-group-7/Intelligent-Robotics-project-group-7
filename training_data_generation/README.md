# Human localization training data

## Data

The sibling directory `training_data/` contains the training partition in three NumPy archives.

| File | Rows | Usable pose rows |
| --- | ---: | ---: |
| `clear.npz` | 13,926 | 13,926 |
| `synthetic_occlusion.npz` | 13,926 | 10,913 |
| `gazebo_occlusion.npz` | 848 | 689 |

Read the archives with `numpy.load(path, allow_pickle=False)`. Select rows with `usable` for pose regression. Each row has 119 features ordered by COCO-17 joint. Each joint contributes normalized image coordinates, confidence, optical depth, joint XY in `base_link` and a depth-valid flag. `ground_truth_xy` is the center of the full mesh's horizontal bounds in `base_link`, in metres. Keep `split_group` with each row so a source frame and its derivatives stay in the same partition.

## Generation scripts

- `generate_pose_plan.py` takes a mesh NPZ containing `vertices` and writes a JSONL plan with every integer body heading. Run `python generate_pose_plan.py --help` for camera and sampling options.
- `geometry.py` samples camera-relative positions and computes mesh-center labels.
- `occlusion.py` composites foreground RGB, depth and masks and measures the target's remaining visible fraction. Run YOLO26x-Pose on the composited image to obtain the pose observations.
- `features.py` extracts the 119 features from the pose and registered depth. A missing pose is represented by passing `pose=None`.
- `export_training_data.py` takes the three generated feature archives and exports their training partitions. Run `python export_training_data.py --help` for input paths.

The scripts use NumPy. The RGB-D compositor also uses OpenCV.

## Training plan

We plan to use an MLP to estimate the person's full-body center (X, Y) relative to the robot from YOLO Pose keypoints, their confidence scores, and aligned depth.

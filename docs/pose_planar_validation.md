# Pose Planar Localisation Validation

The optional YOLO26n-Pose mode combines the knee-and-ankle method from [robotcv3 at `e41556a`](https://github.com/Intelligent-Robotics-project-group-7/Intelligent-Robotics-project-group-7/blob/e41556a3542807d744d49c8013801c29233665f1/scripts/keypoint_distance.py) with the existing aligned-depth estimator. It transforms the foreground range point and box bearing with the image-time TF. The tracker continues to use its existing torso support threshold for association and the established 3D output.

## Common-frame replay

The replay used the same YOLO26n-Pose detections and 165 frozen Gazebo RGB-D frames from 11 cases, with 155 visible person instances. The reference was the simulated mesh centre in the base plane. The paired comparison used the 132 instances where the original tracker-accepted torso estimate and the new planar output were both valid.

| Metric | Result |
| --- | ---: |
| Valid planar positions | 147/155 |
| Knee and ankle foreground | 118 |
| Hip-supported body points | 8 |
| Head with upper-body support | 2 |
| Torso fallback | 19 |
| Labelled lower-support torso fallbacks in the 1 m case | 15/15 |
| Paired mean XY error for torso alone | 8.19 cm |
| Paired mean XY error for the combined method | 5.34 cm |

The lower-support estimates remain separate from the 3D position used by the tracker. Their source and ROI support fraction are visible in the [target API](person_target_api.md). The paired error result uses the common valid subset.

## ROS 2 checks

Eighteen unit tests passed in the project ROS container. The service probe verified Pose preference, both torso fallbacks, Pose-only output, stale observations, missing timestamped TF, and a cleared target on loss. It also confirmed that the existing torso fields and service status keep their prior semantics.

| Gazebo case | Captured frames | Locked frames | Planar outputs | Wrong or unverified target outputs |
| --- | ---: | ---: | ---: | ---: |
| Person at 1 m | 60 | 58 | 51, all labelled lower-support torso fallback | 0 |
| Two people crossing | 60 | 22 | 22, including 10 knee-and-ankle, 10 hip-supported and 2 head-supported estimates | 0 |

The tracker withheld the target for 36 frames after selection in the crossing case. These live runs used the exported YOLO26n-Pose model and the standard launch with the robot stationary. Neither run exposed a `cmd_vel` topic.

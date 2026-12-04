# Individual contribution report v04 evidence

This directory accompanies **RGB-D Person Ranging and Localisation**. It contains the archived experiment scripts, frame-level records, derived feature arrays, training records and replay outputs used to support the report. The evidence concerns Gazebo simulation runs. The sections on composited occlusion identify derived data separately.

## Published project code and datasets

- [CV2 detection and range baseline](https://github.com/Intelligent-Robotics-project-group-7/Intelligent-Robotics-project-group-7/blob/aaff8a0d078094c6f85deed78a4617647f4c262e/README.md) and the existing [phase 2 detection records](../phase2/detection_report.json).
- [CV3 head position](../group7_head_accuracy/README.md), [leg geometry](../group7_leg_geometry/README.md) and [camera localisation configuration](../../config/person_localization.yaml).
- [CV4 inference](../../localization_v4/README.md), [scene and dataset tools](../../training_data_generation/README.md), [stereo training exports](../../training_data) and [native OAK-D training and validation exports](../../training_data/oakd_640/README.md).
- [Team Mode 2 integration and runtime weights](https://github.com/Intelligent-Robotics-project-group-7/Intelligent-Robotics-project-group-7/blob/e97789b5e3b8ba923b0f05088591c6bfd9d4e566/src/robot-CV/docs/oakd_mlp_mode.md).

## Supplementary evidence

| Report section | Evidence archive | What to inspect |
| --- | --- | --- |
| 2.1 | [CV2 four-detector comparison](cv2-detector-comparison.zip) | Per-frame detections, truth and matching records for the same 360 images, plus each model's aggregate scores. |
| 3.1–3.3 | [CV2 and CV3 replay records](cv2-cv3-replay.zip) | Six static configurations and the far-range comparison, the 48-configuration same-frame study, both camera heights, and live front/side localisation records. |
| 4.1–4.2, 5.2, 6.1–6.2 | [Stereo training experiments](stereo-training-experiments.zip) | The 744-frame pilot split and architecture comparison, the 20,160-frame sampling plan, edge and hip on-frame comparisons, near-range split and spatial rebalancing across seeds. |
| 4.3, 6.3, 7.1–7.2, 8 | [Stereo occlusion experiments](stereo-occlusion.zip) | Synthetic and scene-occlusion records, conditional masking results, reconstructed training inputs, final fit records and three-seed held-out evaluation. |
| 9.1–9.2 | [Native OAK-D training and holdout](oakd-training-and-holdout.zip) | Balanced-grid targets and pose records, validation selection, close-range variants, same-frame stereo-transfer metrics and full-range held-out predictions. |
| 9.3–9.6 | [Native OAK-D paired replays](oakd-paired-replays.zip) | Four-position results, arm-bend tests, ROS 2 throughput, Pose detector timing, and the frame-level geometric baseline and closest-range comparisons. |
| 8.1, 9.3–9.4 | [Held-out predictions and integration checks](occlusion-holdout-and-mode2-checks.zip) | Per-seed stereo predictions, the 640 × 480 validation capture and matched-resolution metrics, and the saved ROS 2 versus PyTorch result and tracker handoff. |
| 3–9 | [Archived collection, training and evaluation scripts](sources/) | Script snapshots supporting the above analyses. Filenames and relative source paths are kept for traceability. |

## RGB-D capture archives

The [raw data index](raw/README.md) links to the archived Gazebo images, depth packets and capture records, as well as the separate derived occlusion composite dataset. The [raw manifest](raw/manifest.json) includes the size and SHA-256 digest of every volume.

The [checksum manifest](checksums.json) identifies every supplemental source and archive entry and points to byte-identical evidence already in this branch. Archived runs retain original settings and may reference the original Windows workspace or ROS 2 environment. Use the linked project documentation for the production setup. Raw captures, where provided separately, should be extracted alongside the archived records, maintaining the relative paths.

All positional scores use the reference definition stated for the corresponding study. The experiments primarily assess held-out observations of one simulated person, and the recorded outputs do not establish cross-person generalisation or physical-robot performance.


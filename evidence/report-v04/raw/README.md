# Original RGB-D recordings and derived composites

Each volume is an independent ZIP archive. Extract the volumes into the same directory to retain the paths referenced by the archived scripts and metadata. The archives contain the recorded RGB and depth packets with the available capture labels, pose and calibration data. The four-detector benchmark records RGB frames. Its annotations are in the compact evidence package.

| Dataset | Recorded or derived observations | ZIP volumes |
| --- | ---: | --- |
| Original fixed-frame detector benchmark. All 360 RGB images match the recorded per-frame SHA-256 values. | 360 | [cv2-camera-inputs-01.zip](cv2-camera-inputs-01.zip) |
| Additional 973 near-distance captures, including the frames replayed in section 9.6. | 973 | [oakd-close-01.zip](oakd-close-01.zip), [oakd-close-02.zip](oakd-close-02.zip) |
| Full balanced grid, including the 256 reused captures and all 22,784 fresh captures. | 23,040 | [oakd-grid-01.zip](oakd-grid-01.zip), [oakd-grid-02.zip](oakd-grid-02.zip), [oakd-grid-03.zip](oakd-grid-03.zip), [oakd-grid-04.zip](oakd-grid-04.zip), [oakd-grid-05.zip](oakd-grid-05.zip), [oakd-grid-06.zip](oakd-grid-06.zip) |
| Four standing stations and the six standing/arm-bend fixture runs, with both native camera streams. | 192 | [oakd-standing-and-arm-bend-01.zip](oakd-standing-and-arm-bend-01.zip) |
| Original 56 medium- and long-range batches. | 20,160 | [stereo-clear-01.zip](stereo-clear-01.zip), [stereo-clear-02.zip](stereo-clear-02.zip), [stereo-clear-03.zip](stereo-clear-03.zip) |
| Derived RGB-D frames produced by depth-aware compositing, with the recorded severity and operator-independent labels. | 20,160 | [stereo-composited-occlusion-01.zip](stereo-composited-occlusion-01.zip), [stereo-composited-occlusion-02.zip](stereo-composited-occlusion-02.zip), [stereo-composited-occlusion-03.zip](stereo-composited-occlusion-03.zip) |
| Newly recorded batches used in the edge-weighted investigation. The reused source records are in the clear archive. | 3,600 | [stereo-edge-01.zip](stereo-edge-01.zip) |
| Closer captures with natural field-of-view cropping. | 2,160 | [stereo-near-01.zip](stereo-near-01.zip) |
| Recorded pilot training and test inputs, including the separate three-level leg visibility fixture. | 744 | [stereo-pilot-01.zip](stereo-pilot-01.zip) |
| 960 static and 352 dynamic Gazebo frames with occluders present in the simulation. | 1,312 | [stereo-scene-occlusion-01.zip](stereo-scene-occlusion-01.zip) |
| Additional captures for the spatially rebalanced runs. | 1,440 | [stereo-spatial-01.zip](stereo-spatial-01.zip) |

The [manifest](manifest.json) records the exact sizes and SHA-256 digests. The volumes are stored in Git LFS. A Git checkout with LFS enabled can retrieve them using `git lfs pull --include="evidence/report-v04/raw/*.zip"`.

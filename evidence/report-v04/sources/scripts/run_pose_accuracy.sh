#!/usr/bin/env bash
set -eo pipefail
if [ "${1:-}" = --inside ]; then
  source /opt/ros/jazzy/setup.bash
  source /workspace/research_ws/install/setup.bash
  set -u
  export GZ_IP=127.0.0.1 GZ_PARTITION=pose_accuracy LP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2
  python3 /tools/scripts/pose_accuracy_geometry.py /workspace /check/world.sdf
  export GZ_SIM_RESOURCE_PATH="/workspace/downloads/phase2"
  pids=()
  cleanup() { for pid in "${pids[@]}"; do kill -INT "$pid" 2>/dev/null || true; done; }
  trap cleanup EXIT
  gz sim -r -s --render-engine-server ogre2 /check/world.sdf > /check/simulation.log 2>&1 &
  pids+=("$!")
  ros2 run ros_gz_bridge parameter_bridge \
    '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' \
    '/accuracy/rgbd/image@sensor_msgs/msg/Image[gz.msgs.Image' \
    '/accuracy/rgbd/depth_image@sensor_msgs/msg/Image[gz.msgs.Image' \
    '/accuracy/rgbd/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo' \
    '/accuracy/semantic/labels_map@sensor_msgs/msg/Image[gz.msgs.Image' --ros-args \
    -r /accuracy/rgbd/image:=/oakd/rgb/preview/image_raw \
    -r /accuracy/rgbd/depth_image:=/oakd/rgb/preview/depth \
    -r /accuracy/rgbd/camera_info:=/oakd/rgb/preview/camera_info \
    -r /accuracy/semantic/labels_map:=/evaluation/semantic/labels_map > /check/bridge.log 2>&1 &
  pids+=("$!")
  python3 /workspace/scripts/person_detection_adapter.py > /check/adapter.log 2>&1 &
  pids+=("$!")
  python3 /workspace/scripts/person_distance.py --ros-args -p method:=keypoint_mean -p selection_policy:=all_valid > /check/distance.log 2>&1 &
  pids+=("$!")
  bash /workspace/scripts/run_person_detector.sh "$2" > /check/detector.log 2>&1 &
  pids+=("$!")
  python3 /tools/scripts/collect_pose_accuracy.py --output /check --model "$2"
  python3 /tools/scripts/summarize_pose_accuracy.py /check
  exit
fi
set -u
model="${1:-yolo26x-pose}"
tools_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
project_dir="${TB4_PROJECT_DIR:-$(dirname "$tools_dir")/treerobot-CV}"
source "$project_dir/scripts/container_common.sh"
tb4_check_image
tb4_check_perception
output="$(mktemp -d "$tools_dir/runs/pose_accuracy_${model}_$(date -u +%Y%m%dT%H%M%SZ)_XXXXXX")"
echo "$output"
docker run "${tb4_docker_args[@]}" --network none --env ROS_DOMAIN_ID=99 \
  --env TB4_PROJECT_DIR=/workspace --mount "type=bind,src=$tools_dir,dst=/tools,readonly" \
  --mount "type=bind,src=$output,dst=/check" "$TB4_IMAGE" bash -lc \
  "source /opt/ros/jazzy/setup.bash
   source /workspace/research_ws/install/setup.bash
   python3 -m pytest -q -p no:cacheprovider /tools/tests /workspace/tests/test_detection_metrics.py &&
   xvfb-run -a -e /check/xvfb.log -s '-screen 0 1280x720x24 -nolisten tcp' bash /tools/scripts/run_pose_accuracy.sh --inside '$model'" \
  2>&1 | tee "$output/console.log"

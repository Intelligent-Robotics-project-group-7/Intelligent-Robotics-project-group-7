#!/usr/bin/env bash
set -eo pipefail
if [ "${1:-}" = --inside ]; then
  source /opt/ros/jazzy/setup.bash
  source /workspace/research_ws/install/setup.bash
  set -u
  export GZ_IP=127.0.0.1 GZ_PARTITION=unoccluded_comparison LP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2
  export GZ_SIM_RESOURCE_PATH=/workspace/downloads/phase2
  camera_height="${TB4_CAMERA_HEIGHT:-0.9}"
  camera_x="${TB4_CAMERA_X:-0.0}"
  hfov="${TB4_CAMERA_HFOV:-1.0471975511965976}"
  python3 /tools/scripts/pose_accuracy_geometry.py /workspace /check/world.sdf \
    --camera-height "$camera_height" --camera-x "$camera_x" --hfov "$hfov" \
    --clip-near "${TB4_CAMERA_NEAR:-0.1}" --clip-far "${TB4_CAMERA_FAR:-20.0}"
  cp /tools/evidence/legacy_center_source.py /check/legacy_person_distance.py
  pids=()
  cleanup() {
    for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
    for attempt in {1..20}; do
      alive=0
      for pid in "${pids[@]}"; do if kill -0 "$pid" 2>/dev/null; then alive=1; fi; done
      if [ "$alive" = 0 ]; then break; fi
      sleep .1
    done
    for pid in "${pids[@]}"; do
      if kill -0 "$pid" 2>/dev/null; then kill -KILL -- "-$pid" 2>/dev/null || true; fi
    done
  }
  trap cleanup EXIT
  setsid gz sim -r -s --render-engine-server ogre2 /check/world.sdf > /check/simulation.log 2>&1 &
  pids+=("$!")
  setsid ros2 run ros_gz_bridge parameter_bridge \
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
  extra=()
  if [ "${TB4_ALLOW_CLIPPING:-0}" = 1 ]; then extra+=(--allow-clipping); fi
  python3 /tools/scripts/capture_unoccluded.py --output /check --camera-height "$camera_height" --camera-x "$camera_x" "${extra[@]}"
  cleanup
  for pid in "${pids[@]}"; do wait "$pid" 2>/dev/null || true; done
  pids=()
  python3 /tools/scripts/replay_unoccluded.py --output /check
  exit
fi
set -u
tools_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$(dirname "$tools_dir")/treerobot-CV/scripts/container_common.sh"
tb4_check_image
tb4_check_perception
output="$(mktemp -d "$tools_dir/runs/unoccluded_comparison_$(date -u +%Y%m%dT%H%M%SZ)_XXXXXX")"
echo "$output"
docker image inspect "$TB4_IMAGE" > "$output/image.json"
docker run "${tb4_docker_args[@]}" --network none --env ROS_DOMAIN_ID=100 \
  --env "TB4_CAMERA_HEIGHT=${TB4_CAMERA_HEIGHT:-0.9}" --env "TB4_CAMERA_X=${TB4_CAMERA_X:-0.0}" \
  --env "TB4_CAMERA_HFOV=${TB4_CAMERA_HFOV:-1.0471975511965976}" \
  --env "TB4_CAMERA_NEAR=${TB4_CAMERA_NEAR:-0.1}" --env "TB4_CAMERA_FAR=${TB4_CAMERA_FAR:-20.0}" \
  --env "TB4_ALLOW_CLIPPING=${TB4_ALLOW_CLIPPING:-0}" \
  --env TB4_PROJECT_DIR=/workspace --mount "type=bind,src=$tools_dir,dst=/tools,readonly" \
  --mount "type=bind,src=$output,dst=/check" "$TB4_IMAGE" \
  xvfb-run -a -e /check/xvfb.log -s '-screen 0 1280x720x24 -nolisten tcp' \
  bash /tools/scripts/run_unoccluded_comparison.sh --inside 2>&1 | tee "$output/console.log"

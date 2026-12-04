#!/usr/bin/env bash
# Isolated stock TurtleBot4 simulation and native OAK-D capture.
set -eo pipefail
if [[ ${1:-} == --help || $# != 2 ]]; then
  echo "Usage: bash run_capture.sh DIRECTORY_WITH_PLAN_JSONL DIRECTORY_WITH_BAKED_ACTOR"
  [[ ${1:-} == --help ]] && exit 0
  exit 2
fi
script_dir=$(cd "$(dirname "$0")" && pwd)
export OAKD_CAPTURE_DIR=$(cd "$1" && pwd)
export OAKD_ACTOR_DIR=$(cd "$2" && pwd)
test -s "$OAKD_CAPTURE_DIR/plan.jsonl"
test -s "$OAKD_ACTOR_DIR/stand.dae"
test -s "$OAKD_ACTOR_DIR/stand.npz"
if ! command -v ros2 >/dev/null; then
  source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
fi
set -u
ulimit -c 0
export GZ_IP=127.0.0.1 GZ_PARTITION="oakd_native_capture_$$"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-208}" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
description_share=$(ros2 pkg prefix --share turtlebot4_description)
export GZ_SIM_RESOURCE_PATH="$OAKD_ACTOR_DIR:$(dirname "$description_share")${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export LP_NUM_THREADS="${LP_NUM_THREADS:-4}" OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
export OAKD_NATIVE_WIDTH=640 OAKD_SETTLE_MS=45
cd "$OAKD_CAPTURE_DIR"
world=camera_smoke
xacro "$description_share/urdf/standard/turtlebot4.urdf.xacro" \
  gazebo:=ignition namespace:= > ./turtlebot4_standard.urdf
python3 "$script_dir/configure_sensor.py" ./turtlebot4_standard.urdf
python3 "$script_dir/capture_oakd.py" prepare
gz sim -r -s --render-engine-server ogre2 ./blank_stock_world.sdf > ./gazebo.log 2>&1 &
sim=$!
processes=("$sim")
cleanup() { kill -TERM "${processes[@]}" 2>/dev/null || true; }
trap cleanup EXIT
for _ in $(seq 1 25); do
  kill -0 "$sim"
  if gz service -l | grep -Fx "/world/$world/create" >/dev/null; then break; fi
  sleep 1
done
ros2 run ros_gz_sim create -world "$world" -name turtlebot4 -allow_renaming false -x 0 -y 0 -z 0 -Y 0 \
  -file ./turtlebot4_standard.urdf > ./spawn.log 2>&1
"$(ros2 pkg prefix robot_state_publisher)/lib/robot_state_publisher/robot_state_publisher" \
  ./turtlebot4_standard.urdf --ros-args -p use_sim_time:=true > ./tf.log 2>&1 &
processes+=("$!")
camera="/world/$world/model/turtlebot4/link/oakd_rgb_camera_frame/sensor/rgbd_camera"
"$(ros2 pkg prefix ros_gz_bridge)/lib/ros_gz_bridge/parameter_bridge" \
  /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
  "$camera/image@sensor_msgs/msg/Image[gz.msgs.Image" \
  "$camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image" \
  "$camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo" \
  --ros-args -r "$camera/image:=/oakd/high/rgb/preview/image_raw" \
  -r "$camera/depth_image:=/oakd/high/rgb/preview/depth" \
  -r "$camera/camera_info:=/oakd/high/rgb/preview/camera_info" > ./bridge.log 2>&1 &
processes+=("$!")
python3 -u "$script_dir/capture_oakd.py" capture

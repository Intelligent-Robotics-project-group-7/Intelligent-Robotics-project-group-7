#!/usr/bin/env bash
# Isolated stock TurtleBot4 simulation and native OAK-D capture.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
set -u
ulimit -c 0
export GZ_IP=127.0.0.1 GZ_PARTITION=group7_native_oakd_balanced360_119
export ROS_DOMAIN_ID=208 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_HOME=/tmp/.ros GZ_HOMEDIR=/tmp/.gz
export GZ_SIM_RESOURCE_PATH=/out:/assets:/opt/ros/jazzy/share
export LIBGL_ALWAYS_SOFTWARE=1
export LP_NUM_THREADS=4 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
cd /out
world=camera_smoke
xacro /opt/ros/jazzy/share/turtlebot4_description/urdf/standard/turtlebot4.urdf.xacro \
  gazebo:=ignition namespace:= > /out/turtlebot4_standard.urdf
python3 /out/trim_sensors.py /out/turtlebot4_standard.urdf
python3 /out/capture_stock_oakd.py prepare
gz sim -r -s --render-engine-server ogre2 /out/blank_stock_world.sdf > /out/gazebo.log 2>&1 &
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
  -file /out/turtlebot4_standard.urdf > /out/spawn.log 2>&1
"$(ros2 pkg prefix robot_state_publisher)/lib/robot_state_publisher/robot_state_publisher" \
  /out/turtlebot4_standard.urdf --ros-args -p use_sim_time:=true > /out/tf.log 2>&1 &
processes+=("$!")
camera="/world/$world/model/turtlebot4/link/oakd_rgb_camera_frame/sensor/rgbd_camera"
"$(ros2 pkg prefix ros_gz_bridge)/lib/ros_gz_bridge/parameter_bridge" \
  /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
  "$camera/image@sensor_msgs/msg/Image[gz.msgs.Image" \
  "$camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image" \
  "$camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo" \
  --ros-args -r "$camera/image:=/oakd/high/rgb/preview/image_raw" \
  -r "$camera/depth_image:=/oakd/high/rgb/preview/depth" \
  -r "$camera/camera_info:=/oakd/high/rgb/preview/camera_info" > /out/bridge.log 2>&1 &
processes+=("$!")
python3 -u /out/capture_stock_oakd.py capture

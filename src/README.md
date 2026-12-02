<!-- control the robot by keyboard -->
sudo apt install ros-jazzy-teleop-twist-keyboard

ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true

<!-- compare ground_truth_pose and tf_pose -->
ros2 topic echo /sim_ground_truth_pose --once   --qos-reliability best_effort

ros2 run tf2_ros tf2_echo map base_link   --ros-args -p use_sim_time:=true

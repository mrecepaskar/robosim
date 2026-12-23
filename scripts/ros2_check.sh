#!/usr/bin/env bash
# Checks that ROS 2 sees the clock and a named transform tree through the stock
# ros_gz_bridge.
. "$(dirname "$0")/env.sh"
export GZ_PARTITION=robosim_ros_check ROS_DOMAIN_ID=77
"$ROOT/build/robosim-headless" "$ROOT/tests/drop.sdf" --config "$ROOT/config/server.config" >/dev/null 2>&1 & A=$!
source /opt/ros/jazzy/setup.bash
/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
  /world/drop/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V --ros-args -r /world/drop/tf:=/tf >/dev/null 2>&1 & B=$!
trap 'kill $A $B 2>/dev/null' EXIT
sleep 3
timeout 15 ros2 topic echo --once /clock | grep -q sec || { echo "ros2: FAIL, no clock"; exit 1; }
# tf2 itself has to accept the tree and find the box's link in the world.
OUT=$(timeout 8 ros2 run tf2_ros tf2_echo world box/l --ros-args -p use_sim_time:=true 2>&1 | grep -m1 -A1 "At time")
echo "$OUT"
grep -q Translation <<<"$OUT" && echo "ros2: PASS" || { echo "ros2: FAIL, no transform"; exit 1; }

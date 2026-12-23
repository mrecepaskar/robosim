#!/usr/bin/env bash
# Checks that ROS 2 sees the simulation through the stock ros_gz_bridge.
. "$(dirname "$0")/env.sh"
export GZ_PARTITION=robosim_ros_check ROS_DOMAIN_ID=77
"$ROOT/build/robosim-headless" "$ROOT/tests/drop.sdf" --config "$ROOT/config/server.config" >/dev/null 2>&1 & A=$!
source /opt/ros/jazzy/setup.bash
/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
  /world/drop/pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V >/dev/null 2>&1 & B=$!
trap 'kill $A $B 2>/dev/null' EXIT
sleep 3
timeout 15 ros2 topic echo --once /clock && timeout 15 ros2 topic echo --once /world/drop/pose/info | head -20

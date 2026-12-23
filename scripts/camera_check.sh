#!/usr/bin/env bash
# Checks the cameras of a running x500_depth over ROS 2.
# usage: camera_check.sh MODEL OUTPUT_FOLDER   (same GZ_PARTITION as the simulator)
# Run the simulator with -RobosimShotEvery=1000: its own pictures cost camera images.
. "$(dirname "$0")/env.sh"
export ROS_DOMAIN_ID=77
MODEL="$1"; OUT="$2"; mkdir -p "$OUT"
# The model must exist before its topics do; the bridge itself can wait for them.
source /opt/ros/jazzy/setup.bash
BASE="/world/default/model/$MODEL/link/camera_link/sensor/IMX214"
/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge "$BASE/image@sensor_msgs/msg/Image[gz.msgs.Image" \
  /depth_camera@sensor_msgs/msg/Image[gz.msgs.Image /camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo \
  /world/default/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V --ros-args -r "$BASE/image:=/color" \
  -r /depth_camera:=/depth -r /camera_info:=/depth_info -r /world/default/tf:=/tf_in >"$OUT/bridge.log" 2>&1 & B=$!
trap 'kill $B 2>/dev/null' EXIT
python3 "$ROOT/scripts/check_cameras.py" "$MODEL" "$OUT"

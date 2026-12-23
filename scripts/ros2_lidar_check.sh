#!/usr/bin/env bash
# Checks that ROS 2 gets right LiDAR ranges, as LaserScan and as PointCloud2.
. "$(dirname "$0")/env.sh"
export GZ_PARTITION=robosim_ros_lidar ROS_DOMAIN_ID=77
"$ROOT/build/robosim-headless" "$ROOT/tests/lidar.sdf" --config "$ROOT/config/server.config" >/dev/null 2>&1 & A=$!
source /opt/ros/jazzy/setup.bash
/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge /around@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan \
  /around/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked >/dev/null 2>&1 & B=$!
trap 'kill $A $B 2>/dev/null' EXIT
timeout 20 python3 - <<'P'
import sys
import time

import numpy as np
import rclpy
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2

rclpy.init()
node = rclpy.create_node("lidar_check")
scans, clouds = [], []
node.create_subscription(LaserScan, "/around", scans.append, 10)
node.create_subscription(PointCloud2, "/around/points", clouds.append, 10)
end = time.time() + 15
while time.time() < end and (len(scans) < 10 or len(clouds) < 10):
    rclpy.spin_once(node, timeout_sec=0.1)
if not scans or not clouds:
    sys.exit("ros2 lidar: FAIL, nothing received")
t = [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in scans]
xyz = point_cloud2.read_points_numpy(clouds[-1], ["x", "y", "z"]).reshape(3, 5, 3)
ok = np.allclose(scans[-1].ranges, [4, 4, 5, 6, 4], atol=1e-5)
ok &= np.allclose(np.linalg.norm(xyz[1], axis=1), [4, 4, 5, 6, 4], atol=1e-5)
ok &= abs(np.median(np.diff(t)) - 0.1) < 1e-6
print("frame", scans[-1].header.frame_id, "ranges", np.round(scans[-1].ranges, 4), "period", round(float(np.median(np.diff(t))), 4))
print("ros2 lidar:", "PASS" if ok else "FAIL")
sys.exit(not ok)
P

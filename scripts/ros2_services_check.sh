#!/usr/bin/env bash
# The standard ROS 2 services for simulators against robosim. usage: ros2_services_check.sh [robosim|gazebo]
. "$(dirname "$0")/env.sh"
export GZ_PARTITION=robosim_services_check ROS_DOMAIN_ID=78
if [ "${1:-robosim}" = gazebo ]; then GZ_SIM_SERVER_CONFIG_PATH="$ROOT/config/server.config" gz sim -s -r "$ROOT/tests/drop.sdf" >"$ROOT/logs/services_sim.log" 2>&1 & A=$!
else "$ROOT/build/robosim-headless" "$ROOT/tests/drop.sdf" --config "$ROOT/config/server.config" >"$ROOT/logs/services_sim.log" 2>&1 & A=$!; fi
source /opt/ros/jazzy/setup.bash
python3 "$ROOT/ros/simulator_services.py" >"$ROOT/logs/services.log" 2>&1 & B=$!
trap 'kill $A $B 2>/dev/null; sleep 1; kill -9 $B 2>/dev/null' EXIT  # rclpy does not always let go
timeout 120 python3 "$ROOT/scripts/check_services.py" || { tail -15 "$ROOT/logs/services.log"; exit 1; }

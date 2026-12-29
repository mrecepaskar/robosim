# Sourced by the other scripts. Uses the PX4 tree for models and worlds.
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
export GZ_IP="${GZ_IP:-127.0.0.1}"
export PX4_GZ_MODELS="$PX4_DIR/Tools/simulation/gz/models"
export PX4_GZ_WORLDS="$PX4_DIR/Tools/simulation/gz/worlds"
export GZ_SIM_RESOURCE_PATH="$ROOT/assets/models:$ROOT/vehicles:$PX4_GZ_MODELS:$PX4_GZ_WORLDS${MORE_RESOURCES:+:$MORE_RESOURCES}"
export ROBOSIM_WIND_PATH="${ROBOSIM_WIND_PATH:+$ROBOSIM_WIND_PATH:}$ROOT/wind"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$PX4_DIR/build/px4_sitl_default/src/modules/simulation/gz_plugins"

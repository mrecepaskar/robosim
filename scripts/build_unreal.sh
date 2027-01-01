#!/usr/bin/env bash
# Builds the Unreal side, and its materials when they are missing.
# usage: build_unreal.sh [--materials]
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
UE="${UE_ROOT:-$HOME/UnrealEngine-5.9}/Engine"
PROJECT="$ROOT/unreal/Robosim.uproject"
mkdir -p "$ROOT/logs"
# A clean environment: a sourced ROS setup would leak into the compiler.
env -i HOME="$HOME" PATH=/usr/bin:/bin LANG=C.UTF-8 "$UE/Build/BatchFiles/Linux/Build.sh" \
  RobosimEditor Linux Development -project="$PROJECT" -NoUBA -MaxParallelActions="${JOBS:-4}" \
  >"$ROOT/logs/ue_build.log" 2>&1 || { grep -iE "error:" -A3 "$ROOT/logs/ue_build.log"; exit 1; }
if [ "${1:-}" = --materials ] || [ ! -f "$ROOT/unreal/Content/Robosim/M_Puff.uasset" ]; then
  rm -f "$ROOT"/unreal/Content/Robosim/*.uasset # all are made anew; some use others
  python3 "$ROOT/scripts/assets/clouds.py" --noise "$ROOT/build/noise"
  python3 "$ROOT/scripts/assets/waves.py" "$ROOT/build/noise/T_Waves.png"
  "$UE/Binaries/Linux/UnrealEditor-Cmd" "$PROJECT" -run=pythonscript \
    -script="$ROOT/unreal/Scripts/make_materials.py" -nullrhi -unattended -nosplash -stdout \
    >"$ROOT/logs/ue_materials.log" 2>&1 || true
  grep -q "Python script executed successfully" "$ROOT/logs/ue_materials.log" ||
    { grep -E "LogPython: Error|Error:" "$ROOT/logs/ue_materials.log" | head -20; exit 1; }
fi
echo "unreal: ok"

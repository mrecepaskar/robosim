#!/usr/bin/env bash
# Runs a world inside Unreal.
# usage: run_unreal.sh WORLD.sdf [Unreal arguments, e.g. -RenderOffscreen -RobosimFollow=x500_0]
set -euo pipefail
. "$(dirname "$0")/env.sh"
WORLD="$(realpath "$1")"; shift
exec "${UE_ROOT:-$HOME/UnrealEngine-5.9}/Engine/Binaries/Linux/UnrealEditor" "$ROOT/unreal/Robosim.uproject" \
  -game -RobosimWorld="$WORLD" -nosplash -unattended -stdout "$@"

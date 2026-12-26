#!/usr/bin/env bash
# Builds the Unreal side without the editor and cooks its content. usage: package_unreal.sh OUTPUT_FOLDER
# CONFIG=Development makes one with Unreal's log and console, for looking into a fault; not to be given away.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
UE="${UE_ROOT:-$HOME/UnrealEngine-5.9}/Engine"
# Cooking wants two console variables of the Cascade plugin. It is on only here: in the project it stopped every third
# start of the editor's binary for good, waiting for the render thread while its library was loaded.
mkdir -p "$1" "$ROOT/logs"; OUT="$(realpath "$1")"
env -i HOME="$HOME" PATH=/usr/bin:/bin LANG=C.UTF-8 "$UE/Build/BatchFiles/RunUAT.sh" BuildCookRun \
  -project="$ROOT/unreal/Robosim.uproject" -target=Robosim -platform=Linux -clientconfig="${CONFIG:-Shipping}" \
  -build -cook -stage -pak -archive -archivedirectory="$OUT" -installed -nop4 -unattended -utf8output -NoUBA \
  -MaxParallelActions="${JOBS:-4}" -AdditionalCookerOptions="-nullrhi -EnablePlugins=Cascade" >"$ROOT/logs/ue_package.log" 2>&1 ||
  { grep -aE "error:|Error:|ERROR:" "$ROOT/logs/ue_package.log" | head -20; exit 1; }
# Unreal only warns about these and draws a grey material in their place.
if grep -aE "error: |Failed to compile Material" "$ROOT/logs/ue_package.log" | sort -u | cut -c1-300 | head -20 | grep .; then
  echo "unreal package: a material does not compile"; exit 1; fi
# Nothing of Unreal's Developer and Editor folders may be inside: docs/licensing.md.
RSP="$(ls -t "$ROOT"/unreal/Intermediate/Build/Linux/x64/Robosim/"${CONFIG:-Shipping}"/Robosim*.rsp | grep -v link.rsp | head -1)"
python3 "$ROOT/scripts/unreal_parts.py" "$RSP" "$OUT/licenses" || [ "${CONFIG:-Shipping}" != Shipping ] || exit 1
echo "unreal package: ok, $(du -sh "$OUT" | cut -f1)"

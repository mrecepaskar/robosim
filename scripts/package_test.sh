#!/usr/bin/env bash
# Flies PX4 from the package in a bare Ubuntu container: no network, no Gazebo, ROS or PX4, package read-only.
# usage: package_test.sh [headless|picture] [PACKAGE_FOLDER]
# VEHICLE=x500_depth flies one with cameras; WORLD=city flies there.
# `picture` also needs a graphics card with a Mesa driver; it saves pictures to logs/package_picture/shots.
set -uo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"; MODE="${1:-headless}"; WORLD="${WORLD:-industrial_yard}"; VEHICLE="${VEHICLE:-x500}"; PKG="$(realpath "${2:-$ROOT/dist/robosim}")"
OUT="$ROOT/logs/package_$MODE"; rm -rf "$OUT"; mkdir -p "$OUT"
IMAGE=ubuntu:24.04; ARGS=(--headless); DOCKER=()
if [ "$MODE" = picture ]; then
  IMAGE=robosim-package-test
  printf 'FROM ubuntu:24.04\nRUN apt-get update && apt-get install -y --no-install-recommends mesa-vulkan-drivers\n' |
    docker build -q -t $IMAGE - >/dev/null || exit 1
  DOCKER=(--device /dev/dri --group-add "$(stat -c %g /dev/dri/renderD128)" --shm-size 1g)
  ARGS=(-- -RenderOffscreen -ResX=1920 -ResY=1080 -nosound -unattended -stdout -RobosimFollow="${VEHICLE}_0" -RobosimShots=/out/shots)
fi
cat >"$OUT/inside.sh" <<'END'
export HOME=/out/home PX4_PARAM_MIS_TAKEOFF_ALT=5; mkdir -p $HOME; cd $HOME; R=/opt/robosim
$R/robosim $WORLD --px4 $VEHICLE --no-gcs "$@" </dev/null >/out/px4.log 2>&1 & P=$!
wait_for() { for _ in $(seq $2); do grep -q "$1" /out/px4.log && return; kill -0 $P 2>/dev/null || break; sleep 0.5; done; echo "never saw: $1"; tail -5 /out/px4.log; exit 1; }
wait_for "Ready for takeoff" 360
sleep 20  # PX4 aligns its barometer with GNSS a few seconds after start.
timeout 240 $R/bin/gz topic -e -t /world/$WORLD/pose/info --json-output 2>/dev/null | awk 'NR % 10 == 1 {print; fflush()}' >/out/pose.jsonl & # each tenth: the village's are 250 kB each
sleep 1
# By the simulated clock: a busy computer is slower than real time.
now() { tail -n 1 /out/pose.jsonl | head -c 100 | grep -o '"sec":"[0-9]*"' | tr -dc 0-9; }
T=$(now); $R/px4/bin/px4-commander takeoff
for _ in $(seq 120); do [ $(($(now) - ${T:-0})) -ge 14 ] && break; sleep 0.5; done; $R/px4/bin/px4-commander land
wait_for Disarmed 240
kill $P; wait $P
sleep 1; pgrep -l 'px4|robosim|Robosim' && echo "left running after closing"
grep -aE "^Signal [0-9]+ caught|free\(\): |Segmentation" "$HOME"/.local/state/robosim/simulator.log && echo "crashed while closing"
exit 0
END
timeout -k 5 400 docker run --rm --name robosim_package_test --network none --memory 9g --user "$(id -u):$(id -g)" "${DOCKER[@]}" -e VEHICLE="$VEHICLE" -e WORLD="$WORLD" \
  -v "$PKG":/opt/robosim:ro -v "$OUT":/out $IMAGE bash /out/inside.sh "${ARGS[@]}" 2>"$OUT/stderr.log" | tee "$OUT/inside.log"
docker rm -f robosim_package_test >/dev/null 2>&1
grep -q "never saw\|left running\|crashed" "$OUT/inside.log" && { echo "package $MODE: FAIL"; exit 1; }
python3 "$ROOT/scripts/check_flight.py" "package $MODE" "${VEHICLE}_0" "$OUT"

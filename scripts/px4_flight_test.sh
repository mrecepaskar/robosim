#!/usr/bin/env bash
# Flies an unmodified PX4 x500: take off, hover, land. Records the true height.
# usage: px4_flight_test.sh [robosim|gazebo|unreal] [px4 instance] [Unreal arguments]
# VEHICLE=x500_depth (or x500_mono_cam) flies one with cameras.
# WORLD=worlds/industrial_yard.sdf flies there; the file must have the name of its world.
# VEHICLE=rc_cessna or another aeroplane takes off from the runway, flies a circuit and lands (fly_plane.py).
# SPEED=4 runs that many times faster than real time (only `robosim`).
# RECORD=1 records the run in logs/SIM_N/recording, which opens like a world.
# TOUR=1 flies a round through the industrial yard instead, under offboard control.
# `unreal` draws offscreen and saves one picture per second to logs/unreal_N/shots.
set -uo pipefail
. "$(dirname "$0")/env.sh"
SIM="${1:-robosim}"; N="${2:-0}"; shift $(( $# < 2 ? $# : 2 ))
OUT="$ROOT/logs/${SIM}_$N"; rm -rf "$OUT"; mkdir -p "$OUT/px4"
export GZ_PARTITION="robosim_test_${SIM}_$N"
WORLD="${WORLD:-$PX4_GZ_WORLDS/default.sdf}"; NAME="$(basename "$WORLD" .sdf)"; VEHICLE="${VEHICLE:-x500}"; MODEL="${VEHICLE}_$N"; BUILD="$PX4_DIR/build/px4_sitl_default"
MODELS="$PX4_GZ_MODELS"; FRAMES="$PX4_DIR/ROMFS/px4fmu_common/init.d-posix/airframes"
if [ -f "$ROOT/vehicles/$VEHICLE/px4.params" ]; then  # one of ours: a PX4 airframe with other values
  MODELS="$ROOT/vehicles"
  while IFS='= ' read -r key value _; do
    case "$key" in ''|\#*) ;; AIRFRAME) AIRFRAME_FILE="$(ls "$FRAMES/$value"_*)" ;; *) name="PX4_PARAM_$key"; export "$name=${!name:-$value}" ;; esac
  done <"$ROOT/vehicles/$VEHICLE/px4.params"
else AIRFRAME_FILE="$(ls "$FRAMES"/*_gz_"$VEHICLE")"; fi
AIRFRAME="$(basename "$AIRFRAME_FILE")"
PIDS=()
cleanup() { for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null; done
            # Up to 10 s, so that Unreal can finish a video.
            for _ in $(seq 20); do sleep 0.5; kill -0 "${PIDS[@]}" 2>/dev/null || break; done
            for p in "${PIDS[@]}"; do kill -9 "$p" 2>/dev/null; done; }
trap cleanup EXIT

if [ "$SIM" = gazebo ]; then
  GZ_SIM_SERVER_CONFIG_PATH="$ROOT/config/server.config" gz sim -s -r "$WORLD" >"$OUT/sim.log" 2>&1 &
elif [ "$SIM" = unreal ]; then
  "$ROOT/scripts/run_unreal.sh" "$WORLD" -RenderOffscreen -ResX=1920 -ResY=1080 -nosound \
    -RobosimFollow="$MODEL" -RobosimShots="$OUT/shots" ${RECORD:+-RobosimRecord="$OUT/recording"} "$@" >"$OUT/sim.log" 2>&1 &
else
  "$ROOT/build/robosim-headless" "$WORLD" --config "$ROOT/config/server.config" --speed "${SPEED:-1}" ${RECORD:+--record "$OUT/recording"} >"$OUT/sim.log" 2>&1 &
fi
SIM_PID=$!; PIDS+=($SIM_PID)

# Unreal may compile shaders first, which can take minutes.
until timeout 2 gz topic -e -t /world/$NAME/stats -n 1 2>/dev/null | grep -q sim_time; do
  kill -0 $SIM_PID 2>/dev/null || { echo "$SIM: FAIL, the simulator exited"; tail -5 "$OUT/sim.log"; exit 1; }
  sleep 0.5
done

# PX4 gives up a runway landing without a distance sensor unless told not to need one.
LAND_PARAM=; grep -q 'type=.*\(lidar\|ray\)' "$MODELS/$VEHICLE/model.sdf" || LAND_PARAM=PX4_PARAM_FW_LND_USETER=0
( cd "$OUT/px4" && exec env PX4_GZ_STANDALONE=1 PX4_GZ_WORLD="$NAME" PX4_GZ_MODELS="$MODELS" PX4_SYS_AUTOSTART="${AIRFRAME%%_*}" \
    PX4_SIM_MODEL="gz_$VEHICLE" PX4_GZ_NO_FOLLOW=1 PX4_PARAM_NAV_DLL_ACT=0 PX4_PARAM_COM_RC_IN_MODE=4 \
    PX4_PARAM_MIS_TAKEOFF_ALT=5 ${LAND_PARAM:-} "$BUILD/bin/px4" -i "$N" -d "$BUILD/etc" ) >"$OUT/px4.log" 2>&1 &
PIDS+=($!)

for _ in $(seq 40); do grep -q "Ready for takeoff" "$OUT/px4.log" && break; sleep 0.5; done
grep -q "Ready for takeoff" "$OUT/px4.log" || { echo "$SIM: FAIL, PX4 never became ready"; tail -15 "$OUT/px4.log"; exit 1; }

# PX4 1.18 aligns the barometer with GNSS once, a few seconds after start. The
# reading jumps by the world's altitude (488 m here). Taking off across that jump
# can leave the height estimate metres off, on stock Gazebo as well.
field() { "$BUILD/bin/px4-listener" --instance "$N" "$1" 2>/dev/null | awk -v k="$2:" '$1==k {print $2; exit}'; }
near() { awk -v a="$1" -v b="$2" -v d="$3" 'BEGIN {exit !(a != "" && b != "" && a-b < d && b-a < d)}'; }
NO_GPS="$(grep -s "SIM_GPS_USED 0" "$AIRFRAME_FILE")"
settled() {
  { [ -n "$NO_GPS" ] || near "$(field vehicle_air_data baro_alt_meter)" "$(field vehicle_gps_position altitude_msl_m)" 5; } &&
  near "$(field vehicle_local_position z)" 0 0.3 && near "$(field vehicle_local_position vz)" 0 0.1 &&
  { [ -n "$NO_GPS" ] || [ "$(field vehicle_status pre_flight_checks_pass)" = True ]; }
}
streak=0
for _ in $(seq 80); do
  if settled; then streak=$((streak + 1)); else streak=0; fi
  [ $streak -ge 6 ] && break
  sleep 0.5
done
[ $streak -ge 6 ] || { echo "$SIM: FAIL, the height estimate never settled"; exit 1; }

gz topic -e -t /world/$NAME/pose/info --json-output >"$OUT/pose.jsonl" 2>/dev/null &
PIDS+=($!)
sleep 1
if grep -q "rc.fw_defaults" "$AIRFRAME_FILE"; then
  python3 "$ROOT/scripts/fly_plane.py" "$N" "$MODEL" "$OUT/pose.jsonl"; exit
fi
if [ -n "${TOUR:-}" ]; then
  python3 "$ROOT/scripts/fly_tour.py" "$N" "$MODEL" "$OUT/pose.jsonl"; exit
fi
"$BUILD/bin/px4-commander" --instance "$N" takeoff >>"$OUT/cmd.log" 2>&1; sleep 14
"$BUILD/bin/px4-commander" --instance "$N" land >>"$OUT/cmd.log" 2>&1
for _ in $(seq 40); do grep -q "Disarmed" "$OUT/px4.log" && break; sleep 0.5; done
python3 "$ROOT/scripts/check_flight.py" "$SIM" "$MODEL" "$OUT"

#!/usr/bin/env bash
# Works the editor with simulated mouse and keys, without a screen, and checks the result.
# usage: editor_test.sh [SCRIPT] [WORLD] [Unreal arguments]
# PACKAGE=dist/robosim tests that package instead of the Unreal project.
set -uo pipefail
. "$(dirname "$0")/env.sh"
SCRIPT="${1:-$ROOT/tests/editor.txt}"; WORLD="${2:-$ROOT/tests/drop.sdf}"; shift $(( $# < 2 ? $# : 2 ))
OUT="$ROOT/logs/editor"; mkdir -p "$OUT"; rm -rf "${OUT:?}"/*
export GZ_PARTITION=robosim_editor_test ROBOSIM_CURVES="$OUT" ROBOSIM_DATASETS="$OUT" ROBOSIM_VIDEOS="$OUT" ROBOSIM_PICTURES="$OUT/kept" ROBOSIM_USER="$OUT/user"
# As if an agent worked there: what api/robosim_mcp.py writes for the box in the window.
[ -n "${PACKAGE:-}" ] || { export ROBOSIM_SESSION="$OUT/session"; mkdir -p "$ROBOSIM_SESSION/remote"
  printf '12:00:01\tdone\tstatus\t\tworld drop, time 0.3 s\n12:00:05\truns\tfly_to\tto=[3, 3, 4]\t\n' >"$ROBOSIM_SESSION/agent.$$"; }
sed "s|SAVED_WORLD|$OUT/editor_saved.sdf|; s|OUT/|$OUT/|" "$SCRIPT" >"$OUT/script.txt"
RUN=("$ROOT/scripts/run_unreal.sh" "$WORLD"); [ -z "${PACKAGE:-}" ] || RUN=("$PACKAGE/robosim" "$WORLD" -- -unattended -stdout)
timeout -k 15 "${LIMIT:-400}" "${RUN[@]}" -RenderOffscreen -ResX=1920 -ResY=1080 -nosound \
  -RobosimEditor -RobosimScript="$OUT/script.txt" "$@" >"$OUT/log.txt" 2>&1
grep -aoE "Script: (line|PASS|FAIL|[a-z0-9_]+ is at).*" "$OUT/log.txt" || { echo "editor: FAIL, the script did not end"; tail -5 "$OUT/log.txt"; exit 1; }
grep -aq "Script: PASS" "$OUT/log.txt"

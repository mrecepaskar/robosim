#!/usr/bin/env bash
# A system written in Python, in the package, on a bare Ubuntu without any Python.
# usage: python_check.sh [PACKAGE_FOLDER]
set -uo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"; PKG="$(realpath "${1:-$ROOT/dist/robosim}")"
docker run --rm --network none --memory 4g -e GZ_SIM_SYSTEM_PLUGIN_PATH=/tests/python -v "$PKG":/opt/robosim:ro -v "$ROOT/tests":/tests:ro ubuntu:24.04 bash -c '
  command -v python3 && echo "this image has a Python of its own"
  timeout 60 /opt/robosim/robosim /tests/python.sdf --headless -- --speed 0 --duration 6 --track box' | tee /dev/stderr | grep -q '^6.000,0.0000,0.0000,1.5000$' &&
  echo "python: PASS" || { echo "python: FAIL"; exit 1; }

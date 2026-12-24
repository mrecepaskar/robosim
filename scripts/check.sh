#!/usr/bin/env bash
# Builds the core and runs its tests without anything of a sourced ROS 2. usage: check.sh [CTEST ARGUMENTS]
cd "$(dirname "$0")/.." && B="env -i HOME=$HOME PATH=/usr/bin:/bin" && $B cmake -B build >/dev/null || exit 1
$B cmake --build build -j8 >build/build.log 2>&1 || { grep -E "error|\*\*\*" -A3 build/build.log | head -${L:-40}; exit 1; }
grep -E "warning: " build/build.log | sort -u | head
$B ctest --test-dir build -j6 "$@" | grep -vE "^ *(Start|[0-9]+/[0-9]+ .*Passed)|^Test project|^Internal|^$"

#!/usr/bin/env bash
# Fetches the released MuJoCo (Apache-2.0) for the physics engine "mujoco".
# usage: get_mujoco.sh   (result: build/mujoco/{include,lib}; 30 MB, done once)
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"; W="$ROOT/build/mujoco"; V=4.1.0
[ ! -f "$W/.done-$V" ] || exit 0
mkdir -p "$W"; cd "$W"
curl -fsSL -o mujoco.tar.gz.part "https://github.com/google-deepmind/mujoco/releases/download/$V/mujoco-$V-linux-x86_64.tar.gz"
echo "37ccefc17bbd880239337c1a51622140b19287769130acb619ceccf921eae8a7  mujoco.tar.gz.part" | sha256sum -c --quiet
tar -xzf mujoco.tar.gz.part --strip-components=1 mujoco-$V/{include,lib,LICENSE,THIRD_PARTY_NOTICES}
rm mujoco.tar.gz.part; touch ".done-$V"; echo "mujoco: ok, $W/lib"

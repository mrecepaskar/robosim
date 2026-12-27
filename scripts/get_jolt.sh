#!/usr/bin/env bash
# Fetches the source of Jolt Physics (MIT) for the physics engine "jolt" (src/jolt/).
# usage: get_jolt.sh   (result: build/jolt/src; 20 MB to load, done once)
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"; W="$ROOT/build/jolt"; V=5.7.0
[ ! -f "$W/.done-$V" ] || exit 0
mkdir -p "$W/src"; cd "$W"
curl -fsSL -o jolt.tar.gz.part "https://github.com/jrouwe/JoltPhysics/archive/refs/tags/v$V.tar.gz"
echo "9a0a405f2375dc4bd9f72486c56e1cbc7794c6a62e42fc48fadea45dfc93dacc  jolt.tar.gz.part" | sha256sum -c --quiet
tar -xzf jolt.tar.gz.part -C src --strip-components=1 JoltPhysics-$V/{Jolt,Build,LICENSE}
rm jolt.tar.gz.part; touch ".done-$V"; echo "jolt: ok, $W/src"

#!/usr/bin/env bash
# Builds Gazebo's message library with our patch (third_party/gz-transport/), for the package.
# usage: get_gz_transport.sh   (result: build/gz-transport/out/lib/libgz-transport13.so.13; 1 MB to load, done once)
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"; W="$ROOT/build/gz-transport"; V=13.7.1; P="$ROOT/third_party/gz-transport/keep_telling.patch"
DONE="$W/.done-$V-$(cat "$P" "$0" | sha256sum | cut -c1-16)"
[ ! -f "$DONE" ] || exit 0
have="$(dpkg-query -W -f '${Version}' libgz-transport13-dev)"
[ "${have%%-*}" = "$V" ] || { echo "get_gz_transport: the patch is for $V, installed is $have"; exit 1; }
rm -rf "$W"; mkdir -p "$W/src"; cd "$W"
curl -fsSL -o t.tgz.part "https://github.com/gazebosim/gz-transport/archive/refs/tags/gz-transport13_$V.tar.gz"
echo "13f9116828803191674bdde172de64f85671c8615c0d0f34c72b8ec9aca79592  t.tgz.part" | sha256sum -c --quiet
tar -xzf t.tgz.part -C src --strip-components=1; rm t.tgz.part
patch -d src -p1 --quiet <"$P"
# symbolic: libgz-transport13-log holds unpatched copies of the same functions, which would otherwise win here.
env -i HOME="$HOME" PATH=/usr/bin:/bin cmake -S src -B out -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=RelWithDebInfo -DSKIP_PYBIND11=ON -DCMAKE_SHARED_LINKER_FLAGS=-Wl,-Bsymbolic-functions >cmake.txt
env -i HOME="$HOME" PATH=/usr/bin:/bin cmake --build out --target gz-transport13 -j"${JOBS:-4}" >build.txt
cp src/LICENSE "$W/LICENSE"; touch "$DONE"; echo "gz-transport: ok, $(ls out/lib/libgz-transport13.so.13)"

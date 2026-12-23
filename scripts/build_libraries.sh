#!/usr/bin/env bash
# Builds the two libraries that the package cannot take from Ubuntu: Ubuntu's GDAL
# brings Poppler, MySQL and rttopo along, its libtiff JBIG-KIT, and all of those are
# GPL. Ours only read height maps, and are otherwise the same versions.
# usage: build_libraries.sh   (result: build/libraries/lib; done once)
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"; W="$ROOT/build/libraries"
[ ! -f "$W/.done-1" ] || exit 0
mkdir -p "$W/src"; cd "$W/src"
fetch() { # URL SHA256
  local f="${1##*/}"
  [ -f "$f" ] || { curl -fsSL -o "$f.part" "$1"; mv "$f.part" "$f"; }
  echo "$2  $f" | sha256sum -c --quiet; tar -xzf "$f"
}
fetch https://download.osgeo.org/libtiff/tiff-4.5.1.tar.gz d7f38b6788e4a8f5da7940c5ac9424f494d8a79eba53d555f4a507167dca5e2b
fetch https://github.com/OSGeo/gdal/releases/download/v3.8.4/gdal-3.8.4.tar.gz c435a2ec08eca3d4c2bfe774081f8c433c00e56ee2f0f2f4f6494c2d078fcfb9
# A clean environment: a sourced ROS 2 would offer other builds of the same libraries.
run() { env -i HOME="$HOME" PATH=/usr/bin:/bin "$@"; }
common=(-DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$W" -DCMAKE_INSTALL_LIBDIR=lib -DBUILD_SHARED_LIBS=ON)
run cmake -S tiff-4.5.1 -B tiff "${common[@]}" -Djbig=OFF -Dlerc=OFF -Dcxx=OFF \
  -Dtiff-tools=OFF -Dtiff-tests=OFF -Dtiff-contrib=OFF -Dtiff-docs=OFF
run cmake --build tiff -j6 --target install
run cmake -S gdal-3.8.4 -B gdal "${common[@]}" -DBUILD_APPS=OFF -DBUILD_TESTING=OFF -DBUILD_PYTHON_BINDINGS=OFF \
  -DBUILD_JAVA_BINDINGS=OFF -DBUILD_CSHARP_BINDINGS=OFF -DGDAL_USE_EXTERNAL_LIBS=OFF -DGDAL_USE_INTERNAL_LIBS=ON \
  -DGDAL_BUILD_OPTIONAL_DRIVERS=OFF -DOGR_BUILD_OPTIONAL_DRIVERS=OFF \
  -DGDAL_ENABLE_DRIVER_AAIGRID=ON -DGDAL_ENABLE_DRIVER_SRTMHGT=ON -DGDAL_ENABLE_DRIVER_HFA=ON -DGDAL_ENABLE_DRIVER_PNG=ON \
  -DGDAL_ENABLE_DRIVER_JPEG=ON -DGDAL_ENABLE_DRIVER_RAW=ON
run cmake --build gdal -j6 --target install
touch "$W/.done-1"; echo "libraries: ok, $W/lib"

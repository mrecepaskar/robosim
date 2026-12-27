#!/usr/bin/env bash
# Builds build/tools/trim: the steady flight of a model with robosim::Aircraft.
cd "$(dirname "$0")/../.."; mkdir -p build/tools
[ build/tools/trim -nt scripts/aero/trim.cpp ] && [ build/tools/trim -nt src/flight/airframe.hpp ] && [ build/tools/trim -nt src/flight/profile.hpp ] && [ build/tools/trim -nt src/flight/propeller.hpp ] && exit
exec env -i HOME="$HOME" PATH=/usr/bin:/bin bash -c 'g++ -std=c++20 -O3 -o build/tools/trim scripts/aero/trim.cpp $(pkg-config --cflags --libs sdformat14 gz-math7)'

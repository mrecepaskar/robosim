#!/usr/bin/env bash
# Puts everything robosim needs into one folder that runs on a PC with neither Unreal, Gazebo nor PX4.
# usage: package.sh [OUTPUT_FOLDER]   (default: dist/robosim; an older package there is replaced)
# UNREAL_STAGE=FOLDER takes a finished package_unreal.sh result instead of building it.
# The result is for our own machines: docs/licensing.md says what is missing before others may have it.
set -euo pipefail
. "$(dirname "$0")/env.sh"
OUT="$(realpath -m "${1:-$ROOT/dist/robosim}")"; SYS=/usr/lib/x86_64-linux-gnu; PX4_BUILD="$PX4_DIR/build/px4_sitl_default"
command -v patchelf >/dev/null || { echo "package: patchelf is missing"; exit 1; }
[ -d "$ROOT/assets/skies" ] || { echo "package: run scripts/assets/clouds.py first"; exit 1; }
[ -d "$ROOT/assets/models" ] || { echo "package: run scripts/assets/build.py first"; exit 1; }
if [ -e "$OUT" ] && [ ! -f "$OUT/.robosim-package" ]; then echo "package: $OUT is not a robosim package, not replacing it"; exit 1; fi
if [ -z "${UNREAL_STAGE:-}" ]; then
  UNREAL_STAGE="$ROOT/logs/stage"; "$ROOT/scripts/package_unreal.sh" "$UNREAL_STAGE"
fi
rm -rf "$OUT"; mkdir -p "$OUT"/{bin,lib/gz-sim-8/plugins,lib/gz-physics-7/engine-plugins,assets,px4,licenses}; touch "$OUT/.robosim-package"

# Unreal, without debug symbols and Vulkan's developer layers.
cp -a "$UNREAL_STAGE/Linux" "$OUT/engine"
[ ! -d "$UNREAL_STAGE/licenses" ] || cp -a "$UNREAL_STAGE/licenses" "$OUT/licenses/unreal"
rm -f "$OUT/engine/Robosim.sh"; BIN="$OUT/engine/Robosim/Binaries/Linux"
[ -f "$BIN/Robosim" ] || mv "$BIN/Robosim-Linux-Shipping" "$BIN/Robosim"
find "$OUT/engine" \( -name '*.debug' -o -name '*.sym' -o -name 'libVkLayer_*' -o -name 'VkLayer_*' \) -delete
# Without any certificate file Unreal crashes in OpenSSL when it closes, on a system without ca-certificates.
mkdir -p "$OUT/engine/Robosim/Content/Certificates"
cp "${UE_ROOT:-$HOME/UnrealEngine-5.9}/Engine/Content/Certificates/ThirdParty/cacert.pem" "$OUT/engine/Robosim/Content/Certificates/"

cp -a "$ROOT/config" "$ROOT/api" "$ROOT/ros" "$ROOT/docs" "$ROOT/README.md" "$ROOT/README.tr.md" "$ROOT/worlds" "$ROOT/scenarios" "$ROOT/wind" "$ROOT/vehicles" "$OUT/"; cp -a "$ROOT/assets/models" "$ROOT/assets/skies" "$ROOT/assets/ui" "$OUT/assets/"; rm -rf "$OUT/api/__pycache__"
"$ROOT/scripts/packs.py" --outside | while read -r one; do rm -rf "${OUT:?}/${one:?}"; done; rm "$OUT/config/addons.json"  # add-ons: docs/addons.md
cp "$ROOT/packaging/robosim" "$ROOT"/packaging/{NOTICE,LICENSE}.txt "$OUT/"; cp "$ROOT/packaging/gz" /usr/libexec/gz/transport13/gz-transport-{topic,service} "$OUT/bin/"
cp "$ROOT/build/robosim-headless" "$OUT/bin/"; cp -L "$ROOT/build/librobosim_core.so" "$OUT/lib/"
"$ROOT/scripts/get_gz_transport.sh"; cp -L "$ROOT/build/gz-transport/out/lib/libgz-transport13.so.13" "$OUT/lib/"  # instead of Ubuntu's: third_party/gz-transport
basename "$(readlink -f $SYS/libgz-sim8.so.8)" | sed 's/.*\.so\.//' >"$OUT/bin/gz-sim-version"

# All of Gazebo's systems, so that other people's models work. Left out: its own renderer (Unreal draws).
for f in $SYS/gz-sim-8/plugins/libgz-sim*.so; do
  case "$f" in *-sensors-system.so|*rendering*|*camera-video*) continue ;; esac
  cp -L "$f" "$OUT/lib/gz-sim-8/plugins/"
done
# Ours, some of them in the place of Gazebo's.
cp "$ROOT"/build/gazebo/lib/*/gz-sim-8/plugins/*.so "$OUT/lib/gz-sim-8/plugins/"
cp -L $SYS/gz-physics-7/engine-plugins/libgz-physics*-plugin.so "$OUT/lib/gz-physics-7/engine-plugins/"
cp "$ROOT"/build/gazebo/lib/*/gz-physics-7/engine-plugins/*.so "$OUT/lib/gz-physics-7/engine-plugins/"; cat "$ROOT"/build/mujoco/{LICENSE,THIRD_PARTY_NOTICES} >"$OUT/licenses/mujoco"; cp "$ROOT/build/jolt/src/LICENSE" "$OUT/licenses/jolt"

# Python for systems written in it; libgz-sim starts it in any case. Without the modules that bring
# GPL libraries (readline, gdbm), without crypt, and without terminals, windows and Python's own tests.
PY="$(ldd $SYS/libgz-sim8.so.8 | grep -om1 'python3\.[0-9]*' | head -1)"
[ -f "/usr/lib/${PY:-none}/os.py" ] || { echo "package: no Python library found"; exit 1; }
mkdir -p "$OUT/python/lib/$PY/lib-dynload"
tar -C "/usr/lib/$PY" -c --exclude=__pycache__ --exclude=lib-dynload --exclude='config-*' --exclude=test --exclude=idlelib \
  --exclude=ensurepip --exclude=turtledemo --exclude=tkinter --exclude=lib2to3 --exclude=EXTERNALLY-MANAGED \
  --exclude=sitecustomize.py --exclude=_sysconfigdata* . | tar -C "$OUT/python/lib/$PY" -x
for f in "/usr/lib/$PY"/lib-dynload/*.so; do
  case "${f##*/}" in readline*|_crypt*|_gdbm*|_dbm*|_curses*|_tkinter*|*test*|xx*|_xx*|ossaudiodev*) ;; *) cp "$f" "$OUT/python/lib/$PY/lib-dynload/" ;; esac
done
PY_PACKAGES=(python3-gz-math7 python3-gz-msgs10 python3-gz-sim8 python3-gz-transport13 python3-sdformat14 python3-protobuf)
for p in "${PY_PACKAGES[@]}"; do
  dpkg -L "$p" | grep '^/usr/lib/python3/dist-packages/' | grep -v 'egg-info\|dist-info\|\.pth$' | while read -r f; do [ -f "$f" ] && echo "${f#/usr/}"; done
  cp -L "/usr/share/doc/$p/copyright" "$OUT/licenses/$p"
done | tar -C /usr -ch -T - | tar -C "$OUT/python" -x

cp -a "$PX4_BUILD/bin" "$PX4_BUILD/etc" "$PX4_GZ_MODELS" "$PX4_GZ_WORLDS" "$OUT/px4/"
mkdir "$OUT/px4/plugins"; cp "$PX4_BUILD"/src/modules/simulation/gz_plugins/*.so "$OUT/px4/plugins/"
# Not needed: a template, and an optical flow that brings OpenCV (src/flow.cpp does its work).
rm "$OUT"/px4/plugins/lib{TemplatePlugin,OpticalFlow,OpticalFlowSystem}.so
cp "$PX4_DIR/LICENSE" "$OUT/licenses/PX4"; cp "$PX4_DIR/Tools/simulation/gz/LICENSE" "$OUT/licenses/PX4-gazebo-models"

# The libraries all of these need, our own builds first, then Ubuntu's (PX4's plugins may name ROS's copies). glibc has to be the one of the host.
"$ROOT/scripts/build_libraries.sh"; OWN="$ROOT/build/libraries"
cp "$OWN/src/gdal-3.8.4/LICENSE.TXT" "$OUT/licenses/gdal"; cp "$OWN/src/tiff-4.5.1/LICENSE.md" "$OUT/licenses/libtiff"
"$ROOT/scripts/build_video.sh"; VIDEO="$ROOT/build/video"  # sends and records the pictures of cameras
cp "$VIDEO/src/ffmpeg-7.1.1/COPYING.LGPLv2.1" "$OUT/licenses/ffmpeg"; cp "$VIDEO/src/openh264-2.6.0/LICENSE" "$OUT/licenses/openh264"; cp "$VIDEO/src/kvazaar-2.3.1/LICENSE" "$OUT/licenses/kvazaar"
mapfile -t BINARIES < <(find "$OUT/bin" "$OUT/lib" "$OUT/python" "$OUT/px4/bin" "$OUT/px4/plugins" -type f -exec sh -c 'head -c4 "$1" | grep -q ELF' _ {} \; -print)
for f in "${BINARIES[@]}"; do LD_LIBRARY_PATH="$OWN/lib:$VIDEO/lib:$SYS" ldd "$f"; done | awk '/not found/ {print "MISSING", $1} $2=="=>" && $3 ~ /^\// {print $1, $3}' | sort -u >"$OUT/.libs"
! grep MISSING "$OUT/.libs" || exit 1
while read -r name path; do
  case "$name" in libc.so.*|libm.so.*|libdl.so.*|libpthread.so.*|librt.so.*|libresolv.so.*|libutil.so.*|ld-linux*|librobosim_core.so) continue ;; esac
  [ -e "$OUT/lib/$name" ] || cp -L "$path" "$OUT/lib/$name"
  real="$(readlink -f "$path")"
  pkg="$( (dpkg -S "$real" || dpkg -S "/${real#/usr/}") 2>/dev/null | head -1 | cut -d: -f1)" || true
  if [ -n "$pkg" ]; then [ -e "$OUT/licenses/$pkg" ] || cp -L "/usr/share/doc/$pkg/copyright" "$OUT/licenses/$pkg" || echo "package: no licence text for $pkg"
  else case "$path" in "$ROOT"/*|"$PX4_DIR"/*) ;; *) echo "package: $path belongs to no Ubuntu package" ;; esac; fi
done <"$OUT/.libs"
for f in "$OUT"/licenses/*; do
  [ -f "$f" ] || continue
  known=; while read -r pattern licence; do [[ $pattern != \#* && ${f##*/} == $pattern ]] && known=1; done <"$ROOT/packaging/licenses.txt"
  [ -n "$known" ] || { echo "package: read the licence of ${f##*/} and list it in packaging/licenses.txt"; exit 1; }
done
cp "$ROOT/LICENSE" "$OUT/licenses/robosim"
cp "$ROOT/packaging/licenses.txt" "$OUT/licenses/README.txt"
"$ROOT/scripts/library_sources.sh" "$OUT" >"$OUT/SOURCES.txt"
mkdir "$OUT/lib/proj"; cp /usr/share/proj/proj.db "$OUT/lib/proj/"
ln -s . "$OUT/lib/x86_64-linux-gnu"  # where Gazebo looks below its install prefix
rm "$OUT/.libs"; chmod -R u+w "$OUT/lib" "$OUT/bin" "$OUT/python" "$OUT/px4"

# Our library in the place of ODE's, which it loads (src/still.cpp).
mv "$OUT/lib/libode.so.8" "$OUT/lib/libode_real.so.8"; cp -L "$ROOT/build/librobosim_still.so" "$OUT/lib/libode.so.8"
patchelf --set-soname libode_real.so.8 "$OUT/lib/libode_real.so.8"
patchelf --set-soname libode.so.8 --add-needed libode_real.so.8 "$OUT/lib/libode.so.8"

# Every file finds lib/ from where it lies. DT_RPATH, unlike RUNPATH, wins over an
# LD_LIBRARY_PATH, which a sourced ROS 2 fills with other builds of these libraries.
find "$OUT/bin" "$OUT/lib" "$OUT/python" "$OUT/px4/bin" "$OUT/px4/plugins" -type f | while read -r f; do
  head -c4 "$f" | grep -q ELF || continue
  patchelf --force-rpath --set-rpath "\$ORIGIN/$(realpath --relative-to="$(dirname "$f")" "$OUT/lib")" "$f"
done
strip --strip-debug "$OUT"/px4/plugins/*.so "$OUT/px4/bin/px4" "$OUT/lib/librobosim_core.so" "$OUT/lib/libgz-transport13.so.13" "$OUT/bin/robosim-headless"
# Compilers write the names of source files into programs: the home folder of who built them is nobody's business.
python3 - "$OUT" "$HOME" <<'END'
import os, sys
home = sys.argv[2].encode(); other = b"/build".ljust(len(home), b"_")[:len(home)]
for root, _, files in os.walk(sys.argv[1]):
    for path in (os.path.join(root, f) for f in files):
        if os.path.islink(path): continue
        with open(path, "rb") as f:
            if f.read(4) != b"\x7fELF": continue
            f.seek(0); data = f.read()
        if home in data:
            with open(path, "r+b") as f: f.write(data.replace(home, other))
END
chmod +x "$OUT/robosim" "$OUT/bin/"*
# Worlds share their trees, barks and rocks: what is there twice becomes one file with two names. tar keeps that.
python3 - "$OUT"/{assets,vehicles,px4} <<'END'
import collections, filecmp, os, stat, sys
alike, saved = collections.defaultdict(list), 0
for top in sys.argv[1:]:
    for root, _, files in os.walk(top):
        for path in (os.path.join(root, f) for f in sorted(files)):
            s = os.lstat(path)
            if not stat.S_ISREG(s.st_mode) or s.st_size < 4096: continue
            for first in alike[s.st_size, s.st_mode]:
                if os.path.samefile(first, path): break
                if filecmp.cmp(first, path, shallow=False):
                    os.link(first, path + ".same"); os.replace(path + ".same", path); saved += s.st_size
                    break
            else: alike[s.st_size, s.st_mode].append(path)
print(f"package: {saved / 1e6:.0f} MB were there twice")
END
echo "package: ok, $OUT, $(du -sh "$OUT" | cut -f1)"

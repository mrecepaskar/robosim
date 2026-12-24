#!/usr/bin/env bash
# Lists where the source of the package's GPL, LGPL, MPL and FreeImage libraries lies: the exact versions of Ubuntu.
# usage: library_sources.sh [PACKAGE_FOLDER] [--check | --download FOLDER]
# --check asks Launchpad whether every link opens; --download fetches the sources, to be offered beside a release.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
PKG="$ROOT/dist/robosim"; [[ "${1:-}" = "" || "$1" = --* ]] || { PKG="$1"; shift; }
LIST="$(for f in "$PKG"/licenses/*; do
  name="${f##*/}"
  while read -r pattern licence; do
    [[ $pattern != \#* && $name == $pattern ]] || continue
    [[ "${licence%%(*}" =~ GPL|MPL|FreeImage ]] || break
    [ "$name" = ffmpeg ] && break  # not Ubuntu's: named below
    dpkg-query -W -f '${source:Package} ${source:Version} ${Package}\n' "$name" || echo "MISSING $name"
    break
  done <"$ROOT/packaging/licenses.txt"
done | sort -u | awk '{k=$1" "$2; n[k]=n[k]" "$3} END {for (k in n) print k n[k]}' | sort)"
! grep MISSING <<<"$LIST" >&2 || exit 1
[ -n "$LIST" ] || { echo "library_sources: nothing found in $PKG/licenses" >&2; exit 1; }
url() { echo "https://launchpad.net/ubuntu/+source/$1/$(sed 's/+/%2B/g; s/~/%7E/g' <<<"$2")"; }
FFMPEG=https://ffmpeg.org/releases/ffmpeg-7.1.1.tar.xz
case "${1:-}" in
  "") cat <<'END'
Source of the libraries in lib/ whose licence (GPL with exception, LGPL, MPL, FreeImage) asks for it.
They are the unchanged builds of Ubuntu 24.04, but for FFmpeg; only the folder where they look for each other was set
with patchelf. Each is a file of its own: put another build of the same library in its place and
robosim uses that one.

END
      while read -r src version packages; do printf '%s %s\n  used: %s\n  %s\n' "$src" "$version" "$packages" "$(url "$src" "$version")"; done <<<"$LIST"
      printf 'ffmpeg 7.1.1\n  used: libavformat libavcodec libavutil libswscale libswresample, configured as in scripts/build_video.sh\n  %s\n' "$FFMPEG" ;;
  --check) while read -r src version _; do
      u="$(url "$src" "$version")"
      { c="$(curl -sLo /dev/null -m 40 -w '%{http_code}' "$u" || true)"; [ "$c" = 200 ] && echo "ok $u" || echo "FAIL $c $u"; } &
    done <<<"$LIST" | sort | tee /dev/stderr | { ! grep -q FAIL; } ;;
  --download) mkdir -p "$2"; cd "$2"
    while read -r src version _; do
      page="$(curl -sfL -m 60 "$(url "$src" "$version")")"
      grep -o 'https\?://launchpad.net/ubuntu/+archive/primary/+sourcefiles/[^"]*' <<<"$page" | sort -u | while read -r f; do
        curl -sfL -m 600 -o "$(basename "$f" | sed 's/%2B/+/g; s/%7E/~/g')" "$f"; done
      ls | grep -q "^${src}_.*\.dsc$" || { echo "library_sources: no source of $src $version" >&2; exit 1; }
    done <<<"$LIST"; curl -sfL -m 600 -O "$FFMPEG"; echo "sources: $(ls | wc -l) files, $(du -sh . | cut -f1)" ;;
esac

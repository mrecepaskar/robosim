#!/usr/bin/env bash
# Packs dist/robosim into the files of a release. It publishes nothing. usage: release.sh [PACKAGE_FOLDER] [OUTPUT_FOLDER]
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"; PKG="$(realpath "${1:-$ROOT/dist/robosim}")"; OUT="$(realpath -m "${2:-$ROOT/dist/release}")"
"$ROOT/scripts/release_check.sh" "$PKG"
mkdir -p "$OUT"; NAME=robosim-linux-x86_64.tar.zst
tar -C "$(dirname "$PKG")" --owner=0 --group=0 --transform "s,^$(basename "$PKG"),robosim," -cf - "$(basename "$PKG")" | zstd -q -f -T4 -9 -o "$OUT/$NAME"
(cd "$OUT" && sha256sum "$NAME" >"$NAME.sha256")
# GitHub takes files of up to 2 GiB.
[ "$(stat -c %s "$OUT/$NAME")" -lt 2147483648 ] || { echo "release: the archive is too large for GitHub"; exit 1; }
if [ -z "${NO_SOURCES:-}" ]; then
  "$ROOT/scripts/library_sources.sh" "$PKG" --download "$OUT/library_sources"
  tar -C "$OUT" -cf "$OUT/library_sources.tar" library_sources; rm -r "$OUT/library_sources"
fi
echo "release: ok"; ls -lh "$OUT" | awk 'NR>1 {print "  "$9, $5}'

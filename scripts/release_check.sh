#!/usr/bin/env bash
# Says what a package still lacks before others may have it (docs/licensing.md). usage: release_check.sh [PACKAGE_FOLDER]
set -uo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"; PKG="${1:-$ROOT/dist/robosim}"; BAD=0
check() { if "${@:2}" >/dev/null 2>&1; then echo "ok    $1"; else echo "LACKS $1"; BAD=1; fi; }
no() { ! "$@"; }
check "a licence for the users" test -s "$PKG/LICENSE.txt"
check "that licence disclaiming everything for Epic" grep -q "EPIC GAMES, INC. AND ITS AFFILIATES MAKE NO REPRESENTATIONS" "$PKG/LICENSE.txt"
check "Epic's credits" grep -q "Unreal® is a trademark or registered trademark of Epic Games, Inc." "$PKG/NOTICE.txt"
check "licences of the parts inside Unreal, written for a Shipping build" test -s "$PKG/licenses/unreal/README.txt"
check "the list of library sources" test -s "$PKG/SOURCES.txt"
check "links to the library sources that open" "$ROOT/scripts/library_sources.sh" "$PKG" --check
check "no GPL library" no grep -rlqE "libpoppler|libmysqlclient|librttopo|libjbig|libreadline" "$PKG/lib" --include=*.so* -s
fresh() { [ ! -e "$PKG/engine/Robosim/Saved" ] && [ -z "$(find "$PKG" -name __pycache__ -print -quit)" ]; }
check "being fresh from package.sh, without traces of our runs" fresh
check "no path of the developer's home folder in our binaries" no grep -rqaF --exclude-dir=__pycache__ "$HOME" "$PKG/bin" "$PKG/lib" "$PKG/px4" "$PKG/python" "$PKG/config" "$PKG/worlds" "$PKG/engine/Robosim"
check "a licence for our own source" test -s "$ROOT/LICENSE"
exit $BAD

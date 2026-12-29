#!/usr/bin/env bash
# Fetches a small add-on by clicks in the window, from a server on this PC. usage: packs_window_test.sh
set -uo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"; W="$(mktemp -d)"; S="$W/source"
trap 'kill $SERVER 2>/dev/null; rm -rf "$W"' EXIT
mkdir -p "$S"/{scripts,config,worlds} "$S"/assets/models/{tree_of_test,wood_things}; cp "$ROOT/scripts/packs.py" "$S/scripts/"
cat >"$S/config/addons.json" <<'END'
{"url": "http://127.0.0.1:1", "package": [], "packs": {
 "trees": {"title": "Tree library", "about": "One tree for this test", "models": ["tree_*"]},
 "wood": {"title": "Wood of the test", "about": "One box in it", "needs": ["trees"], "models": ["wood_*"], "worlds": ["wood"]}}}
END
box() { echo "<sdf version='1.9'><model name='$1'><link name='link'><visual name='v'><geometry><box><size>1 1 1</size></box></geometry></visual><collision name='c'><geometry><box><size>1 1 1</size></box></geometry></collision></link></model></sdf>"; }
for m in tree_of_test wood_things; do box $m >"$S/assets/models/$m/model.sdf"; head -c 5000000 /dev/urandom >"$S/assets/models/$m/fill.bin"
  echo "<model><name>$m</name><version>1</version><sdf version='1.9'>model.sdf</sdf></model>" >"$S/assets/models/$m/model.config"; done
cat >"$S/worlds/wood.sdf" <<'END'
<sdf version='1.9'><world name='wood'><model name='ground'><static>true</static><link name='link'><collision name='c'><geometry><plane><size>50 50</size></plane></geometry></collision>
<visual name='v'><geometry><plane><size>50 50</size></plane></geometry></visual></link></model>
<include><uri>model://wood_things</uri><name>wood_box</name><pose>0 0 0.5 0 0 0</pose></include></world></sdf>
END
python3 -B "$S/scripts/packs.py" --out "$W/served" --list "$W/packs.json" || exit 1
python3 - "$W" <<'END' & SERVER=$!
import functools, http.server, sys, time
class Slow(http.server.SimpleHTTPRequestHandler):
    def copyfile(self, source, to):
        while block := source.read(1 << 17): to.write(block); time.sleep(.05)
    def log_message(self, *_): pass
server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), functools.partial(Slow, directory=sys.argv[1] + "/served"))
open(sys.argv[1] + "/port", "w").write(str(server.server_port)); server.serve_forever()
END
until [ -s "$W/port" ]; do sleep 0.1; done
export ROBOSIM_PACKS="$W/home" ROBOSIM_PACKS_LIST="$W/packs.json" ROBOSIM_PACKS_URL="http://127.0.0.1:$(cat "$W/port")"
export MORE_RESOURCES="$W/home/trees/models:$W/home/trees/worlds:$W/home/wood/models:$W/home/wood/worlds"
"$ROOT/scripts/editor_test.sh" "$ROOT/tests/packs.txt" "$ROOT/tests/drop.sdf" -RobosimHome

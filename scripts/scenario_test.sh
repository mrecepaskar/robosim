#!/usr/bin/env bash
# `robosim test` and `robosim show` with a package: a good mission passes, faults are found; live, too, all fly. usage: scenario_test.sh [PACKAGE_FOLDER]   (about 7 minutes)
set -uo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"; PKG="${1:-$ROOT/dist/robosim}"; OUT="$(mktemp -d)"; BAD=0
"$PKG/robosim" test "$ROOT/tests/faults.toml" --out "$OUT/faults"; [ $? = 1 ] || { echo "FAIL: it should end with 1"; BAD=1; }
python3 -I - "$OUT/faults/report.json" <<'P' || BAD=1
import json, sys
cases = {c["case"]: c for c in json.load(open(sys.argv[1]))["cases"]}
bad = [n for n, c in cases.items() if c["pass"] != (n == "good")]
bad += [] if any("crashed" in w for w in cases["a motor stops"]["wrong"]) else ["the motor's reason"]
bad += [] if any("off_route" in w for w in cases["led astray"]["wrong"]) else ["the reason of the false GNSS"]
print("wrong: " + ", ".join(bad) if bad else "every verdict is right")
sys.exit(bool(bad))
P
"$PKG/robosim" test "$ROOT/tests/pressed.toml" --out "$OUT/pressed"
python3 -I -c 'import json, sys; c = json.load(open(sys.argv[1]))["cases"][0]; sys.exit(c["vehicles"][0]["reached"] != 3 or len(c["wrong"]) != 1 or "touchdown" not in c["wrong"][0])' "$OUT/pressed/report.json" ||
  { echo "FAIL: the one that is pressed down flies on, but touched too hard"; BAD=1; }
"$PKG/robosim" test /dev/null 2>/dev/null; [ $? = 2 ] || { echo "FAIL: a bad file should end with 2"; BAD=1; }
# The second time an aeroplane with wheels has the PX4 number of one that was thrown: it must not wait for a throw.
export XDG_STATE_HOME="$OUT/state" GZ_PARTITION="scenario_test_$$"
for third in wing_820 robosim_trainer; do
  sed "s/wing_820/$third/" "$ROOT/tests/show.toml" >"$OUT/show.toml"
  "$PKG/robosim" show "$OUT/show.toml" --headless --close || { echo "FAIL: show with $third"; BAD=1; }
done
[ -z "$(ls "$OUT/state/robosim/sessions")" ] || { echo "FAIL: show left its session behind"; BAD=1; }
[ $BAD = 0 ] && { echo PASS; rm -rf "$OUT"; } || echo "FAIL, see $OUT"
exit $BAD

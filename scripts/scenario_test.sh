#!/usr/bin/env bash
# `robosim test` with a package: a good mission passes, faults are found. usage: scenario_test.sh [PACKAGE_FOLDER]   (about 1 minute)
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
"$PKG/robosim" test /dev/null 2>/dev/null; [ $? = 2 ] || { echo "FAIL: a bad file should end with 2"; BAD=1; }
[ $BAD = 0 ] && { echo PASS; rm -rf "$OUT"; } || echo "FAIL, see $OUT"
exit $BAD

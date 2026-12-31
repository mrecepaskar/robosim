"""The skies of real places: what is concluded from an hour of a record, the table, and the words for the services. Nothing is fetched."""
import io
import json
import re
import sys
import urllib.error
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "api"))
import robosim_sky as sky  # noqa: E402

failures = 0


def check(what, good, more=""):
    global failures
    failures += not good
    print("ok  " if good else "FAIL", what, more)


KINDS = {n: level for n, level in re.findall(r'^\{"(\w+)", *(\d)', (ROOT / "src/cloud_kinds.inc").read_text(), re.M)}
check("the kinds are read", len(KINDS) == 24, len(KINDS))


def of(t=20, wet=50, fall=0, snow=0, code=0, low=0, mid=0, high=0, wind=3, month=7, hour=14, lat=40):
    return sky.sky_of([t, wet, fall, snow, code, 1010, low, mid, high, wind, 270], month, hour, lat)


def kinds(got):
    return [k for k in got["clouds"] if k in KINDS]


check("a summer afternoon has fair cumulus", kinds(of(low=35))[0].startswith("cumulus"), kinds(of(low=35)))
check("the same cover at night has not", not kinds(of(low=35, hour=2))[0].startswith(("cumulus_h", "cumulus_m", "cumulus_c")), kinds(of(low=35, hour=2)))
check("July in the south is winter", kinds(of(low=60, lat=-40)) != kinds(of(low=60)), (kinds(of(low=60, lat=-40)), kinds(of(low=60))))
check("thunder has its cloud", "cumulonimbus" in kinds(of(code=95, fall=5, low=80, wet=70)))
check("long rain has its own", "nimbostratus" in kinds(of(t=6, fall=1.5, low=100, mid=100, wet=92, month=1)))
cold = of(t=-3, fall=.8, snow=.6, low=100, mid=100, wet=92, month=1)
check("snow falls and lies", cold["weather"]["snow"] == .8 and cold["weather"]["snow_cover"] == 1 and not cold["weather"]["rain"], cold["weather"])
fog = of(t=4, wet=99, code=45, low=100, wind=1, month=1, hour=8)
check("fog", fog["weather"]["visibility"] == 300 and kinds(fog) == ["stratus"], fog["clouds"])
check("a clear day is told as clear", of()["weather"]["clouds"] == 0 and of()["clouds"] == {"auto": True})
dry, damp = (of(low=30, t=30, wet=w)["clouds"] for w in (20, 60))
check("dry air has its clouds higher", max(v for k, v in dry.items() if "base" in k) > 1.5 * max(v for k, v in damp.items() if "base" in k))
check("the words", sky.words({"a": True, "b": 1.5}) == "a=yes b=1.5")

table = sky.climates()["places"]
wrong, most = [], 0
for name, place in table.items():
    if len(place["hours"]) != 12 or any(len(m) != 8 for m in place["hours"]):
        wrong.append(name)
        continue
    for month, parts in enumerate(place["hours"], 1):
        for part, rows in enumerate(parts):
            for row in rows:
                got = sky.sky_of(row, month, part * 3 + 1, place["at"][0])
                named = kinds(got)
                levels = [KINDS[k] for k in named]
                most = max(most, len(named))
                good = (len(row) == len(sky.FIELDS) and len(named) <= 4 and levels.count("2") <= 1 and all(0 < got["clouds"][k] <= 1 for k in named)
                        and all(k.split(".")[0] in KINDS or k == "auto" for k in got["clouds"]) and 850 <= got["temperature"]["pressure"] <= 1090
                        and (not got["weather"]["rain"] or any(k in ("nimbostratus", "stratus", "stratocumulus", "cumulus_congestus", "cumulonimbus")
                             or k.startswith("stratoc") for k in named))
                        and -80 < got["temperature"]["ground"] < 60)
                if not good:
                    wrong.append((name, month, part, row, got["clouds"]))
check(f"every hour of {len(table)} places gives a sky", not wrong and table, wrong[:3])
first = next(iter(table))
a, b = (sky.sky(first, month=4, draw=s)[0] for s in ("7", "7"))
check("the same draw, the same sky", a == b)
check("another draw, others", len({json.dumps(sky.sky(first, month=4, draw=str(s))[0]) for s in range(20)}) > 3)
at = table[first]["at"]
check("a place near one of the table", sky.where(f"{at[0] + .1},{at[1]}")[2] == first)
for bad in ("Atlantis", "91,0", "a,b"):
    try:
        sky.where(bad)
        check(f"{bad} is refused", False)
    except sky.Failed as error:
        check(f"{bad} is refused:", True, str(error)[:60])

asked = []


def fetched(request, timeout):
    asked.append(request)
    return io.BytesIO(json.dumps({"hourly": {f: [i] * 24 for i, f in enumerate(sky.FIELDS)}}).encode())


sky.urllib.request.urlopen = fetched
got, about = sky.sky(first, "2024-06-15", 14)
url = asked[0].full_url
check("a day is asked for once, with nothing but the place and the date", len(asked) == 1 and "start_date=2024-06-15" in url
      and set(re.findall(r"[?&](\w+)=", url)) == {"latitude", "longitude", "start_date", "end_date", "hourly", "wind_speed_unit", "timezone"}, about)


def offline(request, timeout):
    raise urllib.error.URLError("no network")


sky.urllib.request.urlopen = offline
for date, why in (("2024-06-15", "no network"), ("2999-01-01", "not over")):
    try:
        sky.sky(first, date)
        check(why, False)
    except sky.Failed as error:
        check("refused:", why in str(error), str(error))
sys.exit(failures > 0)

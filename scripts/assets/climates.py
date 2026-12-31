#!/usr/bin/env python3
"""Makes api/climates.json, the usual skies of places for `robosim sky`, from hours of ERA5.

usage: climates.py FOLDER [OUT]

FOLDER holds PLACE.json for each place, as archive-api.open-meteo.com/v1/archive gives it for whole years with the fields of api/robosim_sky.py,
wind_speed_unit=ms and timezone=auto. For each month and each three hours of the day some real hours are kept: first the most ordinary one, the middle
of the most frequent kind of sky; then PARTS others, one from the middle of each equal part when they are put in order from clear to rain.
A mean is never kept: half of the days clear and half overcast are not a sky that is half covered."""
import collections
import json
import re
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "api"))
from robosim_sky import FIELDS, TABLE  # noqa: E402

PARTS = 7
SPREAD = np.array([4, 12, .5, .5, 1e9, 1e9, 20, 25, 30, 2, 1e9])  # what counts as a difference, in the order of FIELDS


def frequent(rows):
    """The middle one of the most frequent kind of sky."""
    same = rows
    # First how much there is of anything, then where: else the many sorts of a grey day count for less than the one of a clear day.
    for kind in (lambda r: (r[2] > .05, int(max(r[6], r[7], r[8] / 2) > 15) + int(max(r[6], r[7]) > 75)), lambda r: int(r[6] > 20) + int(r[6] > 75), lambda r: (r[7] > 40, r[8] > 40)):
        kinds = [kind(r) for r in same]
        most = collections.Counter(kinds).most_common(1)[0][0]
        same = same[[k == most for k in kinds]]
    away = np.abs(same[:, None] - same[None]) / SPREAD
    return same[away.sum((1, 2)).argmin()]


def short(row):
    whole = {1, 4, 5, 6, 7, 8, 10}
    return [int(round(v)) if i in whole or v == int(v) else round(v, 1) for i, v in enumerate(row.tolist())]


places = {}
for path in sorted(Path(sys.argv[1]).glob("*.json")):
    record = json.loads(path.read_text())
    hourly = record["hourly"]
    table = np.array([hourly[f] for f in FIELDS], float).T
    month, hour = (np.array([int(re.split("[-T:]", t)[i]) for t in hourly["time"]]) for i in (1, 3))
    whole = ~np.isnan(table).any(1)
    hours = []
    for m in range(1, 13):
        hours.append([])
        for part in range(8):
            rows = table[whole & (month == m) & (hour // 3 == part)]
            order = np.argsort(rows[:, 2] * 1000 + rows[:, 6] * 2 + rows[:, 7] + rows[:, 8] / 2, kind="stable")
            picked = rows[order[((np.arange(PARTS) + .5) / PARTS * len(rows)).astype(int)]]
            hours[-1].append([short(frequent(rows)), *map(short, picked)])
    places[path.stem.replace("_", " ")] = {"at": [round(record["latitude"], 2), round(record["longitude"], 2)], "hours": hours}
out = Path(sys.argv[2]) if len(sys.argv) > 2 else TABLE
out.write_text(json.dumps({"from": "ERA5 of the Copernicus Climate Change Service, 2022 to 2024, by open-meteo.com, CC BY 4.0", "places": places}, separators=(",", ":")) + "\n")
print(f"{out}: {len(places)} places, {out.stat().st_size / 1e6:.1f} MB")

#!/usr/bin/env python3
"""Fields: the calendars name only surfaces that exist, follow the year, and a border comes straight out of the map that M_Terrain reads."""
import json
import re
import sys
import tempfile
from pathlib import Path

try:
    import cv2
    import numpy as np
except ImportError as missing:
    sys.exit(f"fields_test: {missing}")

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts/assets"))
import fields as F

bad = 0


def check(what, right, seen=""):
    global bad
    bad += not right
    print("ok  " if right else "BAD ", what, "" if right else seen)


code = (ROOT / "scripts/assets/surfaces.py").read_text()
used = {look.surface for calendar in F.CALENDAR.values() for look in calendar.values()}
check("every surface of the calendars is made by surfaces.py", all(f'"{name}"' in code for name in used), [n for n in used if f'"{n}"' not in code])
check("every calendar begins with the year", all(min(c) == 1 and max(c) < 13 for c in F.CALENDAR.values()))
check("every crop that is sown has a calendar", set(F.SHARES) <= set(F.CALENDAR))

known = {name: dict(title=name, size=4, tall=.5, row=.125, gap=0, wind=.5, detail="", photo="") for name in used | {"soil_seedbed", "straw", "rock_ledges"}}
square = [(-90, -90), (90, -90), (90, 90), (-90, 90)]
wheat = F.Field(square, "wheat")
seen = [F.look(wheat, month, known) for month in (1.5, 5.5, 6.8, 7.6, 9.5)]
check("wheat stands, ripens, is cut and ploughed", [s[0].state for s in seen] == [F.STANDING] * 3 + [F.STUBBLE, F.BARE] and [s[0].surface for s in seen][1:4] == ["wheat_green", "wheat_ripe", "stubble"], [s[0].surface for s in seen])
check("it grows", F.look(wheat, 3.7, known)[1] < F.look(wheat, 4.9, known)[1])
check("a field sown late is behind", F.look(F.Field(square, "wheat", shift=.5), 6.7, known)[0].surface == "wheat_turning")
check("rock stays rock", F.look(F.Field(square, "rock_ledges"), 1.2, known)[0].surface == F.look(F.Field(square, "rock_ledges"), 7, known)[0].surface == "rock_ledges")

# Two fields whose borders run aslant, 2.4 m apart; pixels of 1 m.
with tempfile.TemporaryDirectory() as folder:
    models = Path(folder)
    (models / "ground_library/materials").mkdir(parents=True)
    (models / "ground_library/materials/surfaces.json").write_text(json.dumps(known))
    slope = lambda x: 7 + .083 * x
    low = F.Field([(-200, -200), (200, -200), (200, slope(200) - 1.2), (-200, slope(-200) - 1.2)], "wheat")
    high = F.Field([(-200, slope(-200) + 1.2), (200, slope(200) + 1.2), (200, 200), (-200, 200)], "maize")
    over = F.Field([(-60, -120), (-20, -120), (-20, -80), (-60, -80)], "sunflower")
    F.write(models, "land", [low, high, over], -256, 256, 512, 512)
    m = cv2.imread(str(models / "land/materials/fields/map.png"), cv2.IMREAD_UNCHANGED).astype(int)
    pictures = (models / "land/materials/fields/pictures.txt").read_text().split()
    data = cv2.imread(str(models / "land/materials/fields/data.png"), cv2.IMREAD_UNCHANGED)
    ring = F.Field([(100 * np.cos(v), 100 * np.sin(v)) for v in np.linspace(0, 6.2, 40)], "wheat", round=True)
    hill = F.Field([(120, 120), (220, 120), (220, 160), (120, 160)], "wheat", centre=(170, -900))
    F.write(models, "curved", [ring, hill], -256, 256, 512, 512)
    curved = cv2.imread(str(models / "curved/materials/fields/data.png"), cv2.IMREAD_UNCHANGED)
edge, number, verge = (m[..., 1] * 256 + m[..., 0]) / 65535 * F.FAR - 4, m[..., 2] + 256 * ((255 - m[..., 3]) % 4), (255 - m[..., 3]) // 4 * .1
at = lambda x, y: (int(256 - y), int(x + 256))
check("each place knows its field", [number[at(0, -50)], number[at(0, 60)], number[at(-40, -100)], number[at(-240, 0)]] == [1, 2, 3, 0])
check("data and pictures fit", data.shape == (8 * F.STEPS, F.MOST, 4) and len(pictures) == len(set(pictures)) and pictures[0].endswith("soil_seedbed") and data[..., 0].size)
kinds = [{int(curved[8 * step + 7, k, c]) // 32 for step in range(F.STEPS)} for c in (1,) for k in (1, 2)]
check("rows run round where an arm turns, only while the crop stands, and along a hill all year", any(v & 2 for v in kinds[0]) and any(not v & 2 for v in kinds[0]) and all(v & 4 for v in kinds[1]), kinds)
first = lambda calendar, state: min(day for day, now in calendar.items() if now.state == state and day > 1)
check("machines reach a part of a field later, and nothing else changes", first(F.late("wheat"), F.STUBBLE) - first(F.CALENDAR["wheat"], F.STUBBLE) > .5 and len(F.late("wheat")) == len(F.CALENDAR["wheat"]))



def distance(x, y, mine):
    """The same sum as in struct Crops of make_materials.py: how far (x, y) lies inside the field `mine`."""
    c, r = x + 256 - .5, 256 - y - .5
    i, j = int(np.floor(c)), int(np.floor(r))
    total = 0
    for dj in (0, 1):
        for di in (0, 1):
            own, d = number[j + dj, i + di], edge[j + dj, i + di]
            part = (c - i if di else 1 - c + i) * (r - j if dj else 1 - r + j)
            total += part * (d if own == mine else -d - (verge[j + dj, i + di] if own else 0))
    return total


wrong = [abs(distance(x, slope(x) - 1.2, 1)) for x in np.arange(-150, 150, .7)] + [abs(distance(x, slope(x) + 1.2, 2)) for x in np.arange(-150, 150, .7)]
check("the border between two fields is straight to 10 cm", max(wrong) < .1, max(wrong))
wrong = [abs(distance(-20, y, 3)) for y in np.arange(-117, -83, .7)]
check("so is that of a field on another", max(wrong) < .1, max(wrong))
shader = (ROOT / "unreal/Scripts/make_materials.py").read_text()
check("the shader reads the numbers as they are written", re.search(r"% 4\)", shader) and re.search(r"/ 4\) \* 0\.1", shader) and "* 200 - 4" in shader)
print("fields:", "failed" if bad else "passed")
sys.exit(bool(bad))

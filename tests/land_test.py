#!/usr/bin/env python3
"""Untouched land: water cuts valleys that lead out of the land, hard layers stand as ledges, and the map of what lies where is read as it is written."""
import json
import sys
import tempfile
from pathlib import Path

try:
    import cv2
    import numpy as np
    import scipy  # noqa: F401
except ImportError as missing:
    sys.exit(f"land_test: {missing}")

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts/assets"))
import erode as E
import fields as F
import wild

bad = 0


def check(what, right, seen=""):
    global bad
    bad += not right
    print("ok  " if right else "BAD ", what, "" if right else seen)


n, metres = 129, 640.0
bump = np.hypot(*np.mgrid[-1:1:n * 1j, -1:1:n * 1j])
start = (90 * np.clip(1.1 - bump, 0, 1) + wild.fbm(n, metres, 120, 1)).astype(np.float32)
start[40:44, 40:44] -= 25         # a hollow without a way out
worn, area = E.erode(start, metres, 30, soft=.04, creep=.05)
check("water takes land away and adds none", np.isfinite(worn).all() and worn.mean() < start.mean() and worn.max() <= start.max() + .1, (start.mean(), worn.mean()))
check("its rim stays", np.array_equal(worn[0], start[0]) and np.array_equal(worn[:, -1], start[:, -1]))
leaves = np.concatenate([area[0], area[-1], area[1:-1, 0], area[1:-1, -1]]).sum()
check("all rain leaves over the rim, out of hollows too", abs(leaves / (n * (metres / (n - 1))) ** 2 - 1) < .01, leaves)
check("there are valleys", np.percentile(area, 99) > 30 * np.median(area), (np.percentile(area, 99), np.median(area)))
upper = np.zeros_like(worn)
upper[:n // 2] = 1
told = E.flow(worn, metres, of=upper) + E.flow(worn, metres, of=1 - upper)
check("what comes from one half and from the other is all there is", np.allclose(told, E.flow(worn, metres), rtol=1e-4), abs(told - E.flow(worn, metres)).max())
known = json.loads((ROOT / "assets/ui/worlds.json").read_text())
check("the first page has a picture and a name of each world", all(w.stem in known and (ROOT / f"assets/ui/worlds/{w.stem}.jpg").exists() for w in (ROOT / "worlds").glob("*.sdf") if w.stem in ("badlands", "pasture", "limestone", "farmland", "harvest", "highland", "dunes", "canyon", "glacier", "volcano", "coast", "lake", "river", "delta")))
again, _ = E.erode(start, metres, 30, soft=.04, creep=.05)
check("the same land each time", np.array_equal(worn, again))
layers = np.ones(100)
layers[40:50] = .02
steps, _ = E.erode(start, metres, 30, soft=.04, creep=.05, layers=layers, low=0, thick=1)
part = lambda h: (wild.slope(h, metres) > 20)[(h > 38) & (h < 42)].mean()
share = lambda h: (h > 40).mean()
check("a hard layer protects what is above it", share(steps) > share(worn), (share(steps), share(worn)))

line = np.linspace(-1, 1, 17)
coarse = (np.add.outer(line ** 2, line)).astype(np.float32)
fine = E.sized(coarse, 1025)
check("a finer grid has the same land and no steps", abs(fine[::64, ::64] - coarse)[1:-1, 1:-1].max() < .01 and abs(np.diff(fine, 3, axis=0))[8:-8].max() < 1e-5, abs(np.diff(fine, 3, axis=0))[8:-8].max())

ring = wild.block(3, 2)
tri = ring.p[ring.index]
out = (np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]) * (tri.mean(1) - [0, 0, .18])).sum(1)
check("a stone is closed and looks outwards", (out > 0).all() and .7 < np.ptp(ring.p, axis=0)[0] < 1.6, np.ptp(ring.p, axis=0))

known = {name: dict(title=name, size=4, tall=.1, row=0, gap=0, wind=0, detail="", photo="") for name in ("soil_seedbed", "straw", "scree", "snow_old", "turf_grazed")}
with tempfile.TemporaryDirectory() as folder:
    models = Path(folder)
    (models / "ground_library/materials").mkdir(parents=True)
    (models / "ground_library/materials/surfaces.json").write_text(json.dumps(known))
    which = np.ones((256, 256), int)
    which[:, 100:] = 2
    which[200:, :] = 0
    kinds = [F.Field([], "scree", drawn=True, wild=True), F.Field([], {1: F.Look("snow_old"), 7: F.Look("turf_grazed")}, drawn=True, wild=True)]
    F.paint(models, "land", kinds, which, -128, 128, 256)
    m = cv2.imread(str(models / "land/materials/fields/map.png"), cv2.IMREAD_UNCHANGED).astype(int)
    data = cv2.imread(str(models / "land/materials/fields/data.png"), cv2.IMREAD_UNCHANGED).astype(int)
number, edge = m[..., 2] + 256 * ((255 - m[..., 3]) % 4), (m[..., 1] * 256 + m[..., 0]) / 65535 * F.FAR - 4
check("each place has its ground", np.array_equal(number, which))
check("and knows how far its border is", abs(edge[50, 110] - 10.5) < .6 and abs(edge[190, 20] - 9.5) < .6, (edge[50, 110], edge[190, 20]))
drawn = lambda kind, step: data[8 * step + 7, kind, 1] % 32 == 16
check("the photo gives the colour, but not that of snow", drawn(1, 0) and drawn(1, 13) and not drawn(2, 0) and drawn(2, 13))
code = (ROOT / "scripts/assets/surfaces.py").read_text()
worlds = "".join((ROOT / f"scripts/assets/{w}.py").read_text() for w in ("badlands", "pasture", "limestone"))
check("surfaces of its own are made by surfaces.py", all(f'@surface("{s}"' in code for s in ("turf_grazed", "turf_stony", "scree", "scree_fine", "stone_plates", "limestone", "clay_crust", "wash", "soil_red_stony", "snow_old")) and "drawn=True" in worlds)
# A real place: water is where the measured heights are even, the shadows of the day of the picture go, and single trees are found.
import math  # noqa: E402

import real  # noqa: E402

n, step = 401, 2.0
rng = np.random.default_rng(3)
y, x = (np.mgrid[0:n, 0:n] - 200) * step
land = np.float32(20 + .05 * x + 160 * np.exp(-((x - 120) ** 2 + y ** 2) / 2 / 50 ** 2) + cv2.GaussianBlur(rng.standard_normal((n, n)), (0, 0), 2) * 4)
lake = np.hypot(x + 250, y) < 90
land[lake] = 4
top, wet = real.level_water(land, step, 5000)
check("a lake is found where it is, and nothing else", (wet & lake).sum() > .93 * lake.sum() and (wet & ~lake).sum() < .03 * lake.sum(), ((wet & lake).sum() / lake.sum(), (wet & ~lake).sum()))
check("it lies at its own height", abs(top[wet] - 4).max() < .05, abs(top[wet] - 4).max())
sun = real.shading(land, step, math.radians(130), math.radians(35))
behind, before = sun[200 - 40, 260 - 40], sun[200 + 25, 260 + 25]        # north-west of the hill, and south-east
check("the far side of a hill is dark, the near one is not", behind < .2 < .8 < before, (behind, before))
seen = np.repeat((.25 * (.12 + .88 * sun))[..., None], 3, 2).astype(np.float32)
clear, shade = real.sunless(seen, land, step * (n - 1))
spread = lambda a: np.log(a.mean(2)[~lake]).std()
check("without its sun the picture is more even", spread(clear) < .75 * spread(seen), (spread(clear), spread(seen)))
seen = np.full((600, 600, 3), .3, np.float32)
spots = [(50, 60), (100, 20), (-80, -90), (0, 120)]
for a, b in spots:
    cv2.circle(seen, (int((a + 150) * 2), int((150 - b) * 2)), 4, (.04, .07, .03), -1)
a, b, _ = real.dark_spots(seen, 300, 4, .3)
check("four trees are four dark spots", len(a) == 4 and all(np.hypot(a - p, b - q).min() < 1 for p, q in spots), (a, b))
east, north = real.swiss_grid(46.951083, 7.438632)        # the old observatory of Bern, where the grid begins
back = real.swiss_degrees(east, north)
check("the grid of Switzerland, there and back", abs(east - 2600000) < 2 and abs(north - 1200000) < 2 and np.allclose(back, (46.951083, 7.438632), atol=2e-5), (east, north, back))
print("land:", "failed" if bad else "passed")
sys.exit(bool(bad))

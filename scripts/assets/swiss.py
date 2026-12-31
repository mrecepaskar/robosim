#!/usr/bin/env python3
"""Makes the models of worlds/alpine_valley.sdf: the real valley of Lauterbrunnen, from open data
of the Swiss Federal Office of Topography (swissALTI3D, swissSURFACE3D, SWISSIMAGE; (c) swisstopo).
Every tree stands where one stands in the scan. usage: swiss.py"""
import json
import sys
import urllib.request
from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np
from scipy.ndimage import gaussian_filter, laplace, map_coordinates, maximum_filter, uniform_filter

from build import OUT, block, quad
from gltf import AGENT, CACHE, ModelWriter, Part, get, merge
from ground import landscape, maps
from plants import scatter, small, tree
from solid import merge as merge_solids
from trees import stand
from world import World

CREDIT = "Source: Federal Office of Topography swisstopo; textures and plants from polyhaven.com (CC0)"
FOLDER = CACHE / "swisstopo"
EAST, NORTH = range(2633, 2639), range(1161, 1156, -1)  # kilometres in the Swiss grid
API = "https://data.geo.admin.ch/api/stac/v0.9/collections/"
KINDS = {"lti3d": ("ch.swisstopo.swissalti3d", "_2_2056_5728.tif"), "dop10": ("ch.swisstopo.swissimage-dop10", "_2_2056.tif"),
         "dsm": ("ch.swisstopo.swisssurface3d-raster", "_0.5_2056_5728.tif")}
POINTS, STEP = 2049, 2.0
WEST_COLUMN, NORTH_ROW = 575, 451  # of the cut in the 2 m mosaic


def download():
    jobs = []
    for kind, (collection, ending) in KINDS.items():
        if all((FOLDER / f"{kind}_{e}-{n}.tif").exists() for e in EAST for n in NORTH):
            continue
        newest, url = {}, f"{API}{collection}/items?bbox=7.88,46.565,7.935,46.605&limit=100"
        while url:
            with urllib.request.urlopen(urllib.request.Request(url, headers=AGENT), timeout=60) as r:
                page = json.load(r)
            url = next((l["href"] for l in page.get("links", []) if l["rel"] == "next"), None)
            for f in page["features"]:
                year, tile = f["id"].split("_")[-2:]
                for name, asset in f["assets"].items():
                    if name.endswith(ending):
                        newest[tile] = max(newest.get(tile, ("", "")), (year, asset["href"]))
        jobs += [(href, FOLDER / f"{kind}_{tile}.tif") for tile, (_, href) in newest.items()]
    with ThreadPoolExecutor(6) as pool:
        list(pool.map(lambda j: get(*j), jobs))


def mosaic(kind, shrink=None):
    def read(e, n):
        image = cv2.imread(str(FOLDER / f"{kind}_{e}-{n}.tif"), cv2.IMREAD_UNCHANGED)
        return shrink(image) if shrink else image
    whole = np.vstack([np.hstack([read(e, n) for e in EAST]) for n in NORTH])
    return whole


def cut(image, scale=1):
    return image[NORTH_ROW * scale:(NORTH_ROW + POINTS) * scale, WEST_COLUMN * scale:(WEST_COLUMN + POINTS) * scale]


download()
ground = cut(mosaic("lti3d")).astype(np.float64)
photo = cut(mosaic("dop10"))[..., :3].astype(np.float64)
canopy = cut(mosaic("dsm", lambda a: cv2.resize(a, (1000, 1000), interpolation=cv2.INTER_AREA)), 2).astype(np.float64)  # 1 m
tall = canopy - cv2.resize(ground, (canopy.shape[1], canopy.shape[0]), interpolation=cv2.INTER_LINEAR)
np.savez_compressed(FOLDER / "cut.npz", ground=ground.astype(np.float32), tall=tall.astype(np.float32))

# The photo has the shadows of one morning in it; most of that comes out.
value = photo.mean(-1)
wide = gaussian_filter(value, 35)
gain = np.clip((np.median(value) / wide) ** 0.75, 0.6, 3.2)
sunny = np.abs(gain - 1) < 0.15
for c in (0, 2):  # shadows are blue: give them the colours of the sunny side
    share = np.median(photo[sunny][:, c] / (photo[sunny][:, 1] + 1))
    here = gaussian_filter(photo[..., c], 35) / (gaussian_filter(photo[..., 1], 35) + 1)
    photo[..., c] *= (share / here) ** np.clip(1.5 * (gain - 1), 0, 0.85)
photo *= gain[..., None]
# Mown and dry meadows of that day become green.
plants = np.clip((photo[..., 2] / (photo[..., 0] + 1) - 1.05) / 0.25, 0, 1) * np.clip(1.2 - np.hypot(*np.gradient(ground, STEP)), 0, 1)
photo *= 1 - plants[..., None] * np.array([0.25, 0.05, 0.3])
field = plants * (cv2.resize(tall, (POINTS, POINTS), interpolation=cv2.INTER_AREA) < 1) * np.clip((photo[..., 2] / (photo[..., 0] + 1) - 1.15) / 0.1, 0, 1)
photo[..., 2] -= field * np.clip(photo[..., 2] - 0.8 * photo[..., 1], 0, None)
grey = photo.mean(-1, keepdims=True)
photo = np.clip(grey + 1.22 * (photo - grey), 0, 255) * np.array([0.93, 0.97, 0.98])

# The origin of the world is a meadow on the valley floor.
row, column = 1351, 958
zero = landscape("alpine_valley", ground, STEP, (row, column), cv2.resize(photo.astype(np.uint8), (2048, 2048), interpolation=cv2.INTER_AREA),
                 [("leafy_grass", 3, 0), ("aerial_grass_rock", 14, 0), ("rock_face_03", 9, 44)], CREDIT)
print(f"alpine_valley: {ground.min():.0f} to {ground.max():.0f} m, origin at {zero:.1f} m, east {(2633 + (WEST_COLUMN + column) / 500):.3f} north {1162 - (NORTH_ROW + row) / 500:.3f}")


def place(r, c):
    """Metres east and north of the origin, and the height there; r and c in cells of 2 m."""
    r, c = np.asarray(r, float), np.asarray(c, float)
    z = map_coordinates(ground, [r, c], order=1, mode="nearest")
    return np.column_stack([(c - column) * STEP, (row - r) * STEP, z - zero])


rng = np.random.default_rng(3)
# Roofs are smooth, trees are not.
smooth = (uniform_filter(np.abs(laplace(tall)), 3) < 0.45) & (tall > 2.2) & (tall < 25)
mask = cv2.dilate(cv2.morphologyEx(smooth.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)), np.ones((3, 3), np.uint8))
# Tree tops: the highest points around, but not on roofs or cliffs.
soft = gaussian_filter(tall, 0.8)
tops = (soft == maximum_filter(soft, 5)) & (soft > 3.5) & (soft < 48)
steep = np.hypot(*np.gradient(cv2.resize(ground, (soft.shape[1], soft.shape[0])), 1.0)) > 1.6
r, c = np.nonzero(tops & ~steep & (mask == 0))
height = soft[r, c]
spot = place(r / 2 - 0.25, c / 2 - 0.25)
away = np.hypot(spot[:, 0], spot[:, 1])
# All of them near by; further away fewer, since nobody can count them there.
keep = rng.random(len(r)) < np.clip(1.25 - away / 2600, 0.45, 1)
spot, height, away = spot[keep], height[keep], away[keep]
print(len(height), "trees of", len(r))
firs = rng.random(len(height)) < np.clip(0.62 + (spot[:, 2] - 20) / 150, 0.62, 0.97)
kind = np.where(~firs, 2, np.where(rng.random(len(height)) < np.clip(1.1 - height / 60, 0.6, 1), 1, 0))
kind[(kind == 2) & (rng.random(len(kind)) < 0.35)] = 3
kinds, trunks, about, tones = {}, [], {}, {}
for i, name in enumerate(("fir_large", "spruce", "sycamore_maple", "oriental_beech")):
    m = kind == i
    near = away[m] < 450
    if i > 1:  # leaf trees, which have a year
        rng.uniform(0, 6.28, m.sum())
        those, more, tone, stems = stand(name, spot[m], np.clip(height[m], 3.5, 34), np.random.default_rng(90 + i), np.ones(m.sum(), bool))
        kinds, about, tones = kinds | those, about | more, tones | tone
        trunks += [(x, y, z - 0.5, max(q * 0.8, 0.06), h * 0.7) for (x, y, z), (q, h) in zip(spot[m][near], stems[near])]
        continue
    parts, natural, radius, levels = tree(name)
    scale = np.clip(height[m] / natural, 0.2, 3.2)
    kinds[name] = (parts, np.column_stack([spot[m], rng.uniform(0, 6.28, m.sum()), scale]), levels)
    trunks += [(x, y, z - 0.5, max(radius * k * 0.8, 0.06), natural * k * 0.7) for (x, y, z), k in zip(spot[m][near], scale[near])]
print(len(trunks), "trunks to hit")
scatter(OUT, "alpine_forest", kinds, CREDIT, trunks, tones=tones, about=about)

# Grass and stones where drones start.
def meadow(count, reach, limit=0.4):
    x, y = rng.normal(0, reach, (2, count))
    rr, cc = row - y / STEP, column + x / STEP
    open_ground = map_coordinates(tall, [2 * rr, 2 * cc], order=1, mode="nearest") < limit
    clear = np.hypot(x, y) > 1.6
    p = place(rr, cc)[open_ground & clear]
    return p


nodes = [f"grass_medium_01_{n}_LOD0" for n in ("tall_a", "tall_b", "tall_c")]
tufts = [v["all"] for v in small("grass_medium_01", nodes).values()]
grass = {}
for i in range(4):  # squares of 1.5 m full of grass
    patch = []
    for k in range(26):
        q = tufts[k % 3][0].moved((0, 0, 0), rng.uniform(0, 6.28))
        q.p = q.p * rng.uniform(0.55, 1.0)
        patch.append(q.moved((*rng.uniform(-0.85, 0.85, 2), -0.02)))
    p = meadow(2600, 38)
    few = []
    for q in patch[:7]:  # for the distance
        middle = q.p.mean(0) * [1, 1, 0]
        few.append(Part(q.material, (q.p - middle) * [2.2, 2.2, 1.1] + middle, q.n, q.uv, q.index))
    grass[f"patch{i}"] = ({"all": (merge(patch), tufts[0][1])}, np.column_stack([p, rng.uniform(0, 6.28, len(p)), rng.uniform(0.75, 1.1, len(p))]), {"all": [(16, merge(few)), (55, None)]})
print("grass", [len(g[0]["all"][0].index) for g in grass.values()], "triangles a patch")
scatter(OUT, "alpine_meadow", grass, CREDIT)

# Houses: a chalet of the same footprint and height.
count, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
walls, roofs, bases, boxes = [], [], [], []
w = ModelWriter(OUT, "alpine_houses")
for i in range(1, count):
    if not 40 < stats[i, 4] < 1500:
        continue
    ys, xs = np.nonzero(labels == i) if count < 50 else (lambda b: (b[0] + stats[i, 1], b[1] + stats[i, 0]))(
        np.nonzero(labels[stats[i, 1]:stats[i, 1] + stats[i, 3], stats[i, 0]:stats[i, 0] + stats[i, 2]] == i))
    if steep[ys, xs].mean() > 0.2:
        continue
    (cx, cy), (a, b), turn = cv2.minAreaRect(np.column_stack([xs, ys]).astype(np.float32))
    a, b = a + 1, b + 1
    if min(a, b) < 5 or max(a, b) > 4 * min(a, b) or len(xs) / (a * b) < 0.62:
        continue
    if a < b:
        a, b, turn = b, a, turn + 90
    top = np.percentile(tall[ys, xs], 95)
    at = place([cy / 2], [cx / 2])[0]
    yaw = -np.radians(turn)
    if top > 1.6 * b:
        continue
    rise = min(b * 0.24, top * 0.45)
    eave = top - rise
    walls += [q.moved(at, yaw) for q in block((-a / 2, -b / 2, 1.6), (a / 2, b / 2, eave), 3.0)[:4]]
    bases += [q.moved(at, yaw) for q in block((-a / 2 - 0.05, -b / 2 - 0.05, -3), (a / 2 + 0.05, b / 2 + 0.05, 1.7), 3.0)]
    over = 0.9
    slope = rise / (b / 2)
    low, x0 = eave - over * slope, a / 2 + over
    for s in (-1, 1):
        edge = np.array([-s * x0, s * (b / 2 + over), low])
        roofs.append(quad(edge, (2 * s * x0, 0, 0), (0, -s * (b / 2 + over), eave + rise - low), 2.5).moved(at, yaw))
        x = s * a / 2
        p = np.array([[x, -s * b / 2, eave], [x, s * b / 2, eave], [x, 0, eave + rise]])
        walls.append(Part("", p, np.array([[s, 0, 0.0]] * 3), np.array([[0, 0], [b / 3, 0], [b / 6, -rise / 3]]), np.array([[0, 1, 2]])).moved(at, yaw))
    if np.hypot(at[0], at[1]) < 700:
        w.collisions.append(f'<collision name="c{len(w.collisions)}"><pose>{at[0]:.2f} {at[1]:.2f} {at[2] + top / 2 - 1.5:.2f} 0 0 {yaw:.3f}</pose>'
                            f"<geometry><box><size>{a:.2f} {b:.2f} {top + 2:.2f}</size></box></geometry></collision>")
print(len(bases) // 6, "houses")


w.add("walls", walls, maps("brown_planks_05"))
w.add("roofs", roofs, maps("grey_roof_tiles_02"))
w.add("bases", bases, maps("beige_wall_001"))
w.save(CREDIT)

for name in ("alpine_forest", "alpine_houses"):
    merge_solids(name)

world = World("alpine_valley", "swiss.py", CREDIT, (46.58, 7.91, round(float(zero), 1)), (0.55, 0.42, -0.72))
for model in ("alpine_valley", "alpine_forest", "alpine_meadow", "alpine_houses"):
    world.put(model)
world.save()

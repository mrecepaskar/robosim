#!/usr/bin/env python3
"""Makes worlds/airfield.sdf: a small aerodrome among fields, woods and hills, for aeroplanes.
The runway lies along x; a plane at the origin stands at its western end. usage: airfield.py"""
import cv2
import numpy as np
from scipy.ndimage import gaussian_filter, map_coordinates

import fields as F
from build import CREDIT, OUT, block, noise, quad
from gltf import ModelWriter, Part, merge
from ground import landscape, maps
from plants import scatter, small, tree
from solid import merge as merge_solids
from trees import stand
from world import World

POINTS, STEP = 1025, 4.0
ROW, COLUMN = 512, 420
LENGTH, WIDTH = 900, 24  # of the runway, which starts 40 m behind the origin
rng = np.random.default_rng(5)

yy, xx = np.mgrid[0:POINTS, 0:POINTS]
x, y = (xx - COLUMN) * STEP, (ROW - yy) * STEP


def outside(x0, x1, y0, y1):
    """Metres from a rectangle."""
    return np.hypot(np.maximum(np.maximum(x0 - x, x - x1), 0), np.maximum(np.maximum(y0 - y, y - y1), 0))


# Flat around the runway, rolling further out, hills at the edge.
apart = outside(-160, 1010, -110, 190)
hills = noise((POINTS, POINTS), 420, 420, 11)
rolling = noise((POINTS, POINTS), 130, 130, 12)
swell = np.clip(apart / 900, 0, 1) ** 1.5
rim = np.clip((np.maximum(abs(xx - 512), abs(yy - 512)) / 512 - 0.55) / 0.45, 0, 1) ** 1.4
ground = swell * (28 * (hills - 0.4) + 9 * (rolling - 0.5)) + rim * (70 + 190 * hills)
ground = gaussian_filter(ground, 2)
ground[apart < 12] = 0
ground -= ground[ROW, COLUMN]

# Fields: every point belongs to the nearest of many seeds, measured along the lie of the land.
turn = 0.25
u, v = (x * np.cos(turn) + y * np.sin(turn)) / 260, (-x * np.sin(turn) + y * np.cos(turn)) / 150
u = u + 0.35 * (np.floor(v) % 2) + 0.03 * np.sin(v * 5)
cell = np.stack([np.floor(u), np.floor(v)]).astype(int)
key = (cell[0] * 73856093 ^ cell[1] * 19349663) & 0xFFFF
colour = np.zeros((POINTS, POINTS, 3)) + [45, 78, 69]  # BGR, what grows between the fields
border = np.minimum(np.minimum(u % 1, 1 - u % 1) * 260, np.minimum(v % 1, 1 - v % 1) * 150)
wood = np.clip((noise((POINTS, POINTS), 95, 95, 13) + 0.75 * rim - 0.80) / 0.05, 0, 1) * (apart > 130)
meadow = np.array([46, 74, 62.0])
near = np.clip(1 - apart / 60, 0, 1)[..., None]
colour = np.where((border < 4)[..., None], [40, 63, 51], colour)
colour = colour * (1 - wood[..., None]) + np.array([26, 42, 34]) * wood[..., None]
# The grass beside the runway: here denser, there dry or trodden, without any order.
uneven = sum(a * (gaussian_filter(rng.standard_normal((POINTS, POINTS)), s) * s * 3.545) for s, a in ((1.2, .035), (3.5, .05), (10, .05)))
dry = np.clip(.5 + .5 * gaussian_filter(rng.standard_normal((POINTS, POINTS)), 5) * 5 * 3.545, 0, 1)[..., None] * .35
meadow = (meadow * (1 - dry) + np.array([56, 88, 84.0]) * dry) * np.exp(uneven)[..., None]
colour = colour * (1 - near) + meadow * near
road = (abs(y + 150 + 14 * np.sin(x / 300)) < 4) | ((abs(x - 120 - 10 * np.sin(y / 200)) < 4) & (y < -150))
colour = np.where(road[..., None], [118, 126, 132], colour)
colour *= (0.82 + 0.36 * noise((POINTS, POINTS), 9, 9, 14))[..., None]
photo = cv2.resize(np.clip(colour, 0, 255).astype(np.uint8), (2048, 2048), interpolation=cv2.INTER_LINEAR)
landscape("airfield_ground", ground, STEP, (ROW, COLUMN), photo, [("grass_ground", 2.5, 0), ("aerial_rocks_02", 12, 40)], CREDIT,
          fields=(-COLUMN * STEP, ROW * STEP, (POINTS - 1) * STEP))
# What the farmers grow around it, through the year. Not on the aerodrome, in the woods, on the roads and on the hills.
free = (apart > 14) & (wood < 0.15) & ~cv2.dilate(road.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool) & (rim < 0.35)
print(len(F.write(OUT, "airfield_ground", F.quilt(260, 150, turn, 2480, np.random.default_rng(31)), -COLUMN * STEP, ROW * STEP, (POINTS - 1) * STEP, free=free)), "surfaces")


def place(px, py):
    return np.column_stack([px, py, map_coordinates(ground, [ROW - np.asarray(py) / STEP, COLUMN + np.asarray(px) / STEP], order=1)])


# Trees: woods, rows along some fields, some alone.
half = STEP * 508
px, py = rng.uniform(-COLUMN * STEP + 20, (POINTS - COLUMN) * STEP - 20, 150000), rng.uniform(-half, half, 150000)
r, c = np.clip(np.round(ROW - py / STEP).astype(int), 0, POINTS - 1), np.clip(np.round(COLUMN + px / STEP).astype(int), 0, POINTS - 1)
hedge = (border[r, c] < 5) & (key[r, c] % 5 < 2) & (apart[r, c] > 100)
ok = ((wood[r, c] > 0.5) & (rng.random(len(r)) < np.clip(1.2 - apart[r, c] / 2600, 0.4, 1))) | hedge | ((rng.random(len(r)) < 0.004) & (apart[r, c] > 60))
ok &= ~road[r, c]
spots = place(px[ok], py[ok])
print(len(spots), "trees")
sort = noise((POINTS, POINTS), 60, 60, 15)[r[ok], c[ok]]
which = np.where(hedge[ok] | (sort < 0.55), 0, np.where(sort < 0.85, 1, 2))
which[(which == 0) & (rng.random(len(which)) < 0.45)] = 3
# Bushes and trees along the fence.
forest, trunks, about, tones = {}, [], {}, {}
crowded = wood[r[ok], c[ok]] > 0.62
for i, name in enumerate(("pedunculate_oak", "spruce", "fir_large", "field_maple")):
    m = which == i
    high = rng.normal((13, 17, 19, 12)[i], 2.6, m.sum()).clip(6, 28)
    turn = rng.uniform(0, 6.28, m.sum())
    close = (abs(spots[m][:, 1]) < 420) & (spots[m][:, 0] > -500) & (spots[m][:, 0] < 1400)
    if i in (0, 3):  # leaf trees, which have a year
        kinds, more, tone, stems = stand(name, spots[m], high, np.random.default_rng(40 + i), crowded[m], 5)
        forest, about, tones = forest | kinds, about | more, tones | tone
        trunks += [(a, b, z - 0.5, max(q * 0.8, 0.06), h * 0.7) for (a, b, z), (q, h) in zip(spots[m][close], stems[close])]
        continue
    parts, natural, radius, levels = tree(name)
    scale = high / natural
    forest[name] = (parts, np.column_stack([spots[m], turn, scale]), levels)
    trunks += [(a, b, z - 0.5, max(radius * k * 0.8, 0.06), natural * k * 0.7) for (a, b, z), k in zip(spots[m][close], scale[close])]
print(len(trunks), "trunks to hit")
scatter(OUT, "airfield_trees", forest, CREDIT, trunks, tones=tones, about=about)

# Grass beside the first part of the runway.
nodes = [f"grass_medium_01_{n}_LOD0" for n in ("tall_a", "tall_b", "tall_c")]
tufts = [g["all"] for g in small("grass_medium_01", nodes).values()]
grass = {}
for i in range(4):
    patch = []
    for k in range(26):
        q = tufts[k % 3][0].moved((0, 0, 0), rng.uniform(0, 6.28))
        q.p = q.p * [1, 1, 0.75] * rng.uniform(0.45, 0.9)
        patch.append(q.moved((*rng.uniform(-0.85, 0.85, 2), -0.02)))
    few = [Part(q.material, (q.p - q.p.mean(0) * [1, 1, 0]) * [2.2, 2.2, 1.1] + q.p.mean(0) * [1, 1, 0], q.n, q.uv, q.index) for q in patch[:7]]
    gx, gy = rng.uniform(-60, 160, 5200), rng.uniform(-48, 48, 5200)
    free = (abs(gy) > WIDTH / 2 + 1.4) & ~((gx > 38) & (gx < 62) & (gy > 0))
    grass[f"patch{i}"] = ({"all": (merge(patch), tufts[0][1])}, np.column_stack([place(gx[free], gy[free]), rng.uniform(0, 6.28, free.sum()), rng.uniform(0.7, 1.1, free.sum())]),
                          {"all": [(16, merge(few)), (55, None)]})
scatter(OUT, "airfield_grass", grass, CREDIT)

# The runway and what belongs to it. Paint lies 5 mm above the asphalt.
w = ModelWriter(OUT, "airfield_runway")
top, x0, x1 = 0.03, -40, LENGTH - 40
flat = lambda a, b, c, d, z, tile: quad((a, c, z), (b - a, 0, 0), (0, d - c, 0), tile)
asphalt, white, yellow, concrete, lights, ends, boards = [], [], [], [], [], [], []
for a in range(x0, x1, 60):
    asphalt.append(flat(a, a + 60, -WIDTH / 2, WIDTH / 2, top, 6))
asphalt += [flat(40, 60, WIDTH / 2, 70, top, 6), flat(800, 815, WIDTH / 2, 70, top, 6), flat(60, 800, 58, 70, top, 6)]
concrete.append(flat(-30, 170, 70, 130, top, 5))
for s in (-1, 1):
    white.append(flat(x0 + 2, x1 - 2, s * (WIDTH / 2 - 0.9) - 0.2, s * (WIDTH / 2 - 0.9) + 0.2, top + 0.005, 1))
    lo, hi = (x0, x0 + 1) if s < 0 else (x1 - 1, x1)
for a in range(x0 + 70, x1 - 70, 50):
    white.append(flat(a, a + 30, -0.25, 0.25, top + 0.005, 1))
for start in (x0 + 5, x1 - 25):
    for k in range(4):
        for s in (-1, 1):
            white.append(flat(start, start + 20, s * (1.8 + 2.4 * k) - 0.75, s * (1.8 + 2.4 * k) + 0.75, top + 0.005, 1))
for start in (x0 + 190, x1 - 220):  # where to touch down
    for s in (-1, 1):
        white.append(flat(start, start + 30, s * 5 - 1.5, s * 5 + 1.5, top + 0.005, 1))


def digits(text, at, turn):
    """The number of a runway from strokes, 9 m high, read in the direction of landing."""
    strokes = {"0": [(0, 0, .8, 9), (2.2, 0, 3, 9), (0, 0, 3, .9), (0, 8.1, 3, 9)], "9": [(2.2, 0, 3, 9), (0, 4.4, .8, 9), (0, 8.1, 3, 9), (0, 4.4, 3, 5.3)],
               "2": [(0, 0, 3, .9), (0, 0, .8, 5), (0, 4.1, 3, 5), (2.2, 4.1, 3, 9), (0, 8.1, 3, 9)], "7": [(2.2, 0, 3, 9), (0, 8.1, 3, 9)]}
    for i, d in enumerate(text):
        for a, b, c, e in strokes[d]:
            left, right = i * 4.2 - 3.6 + a, i * 4.2 - 3.6 + c
            # Up along the runway is +x for turn 0.
            q = flat(b, e, -right, -left, 0, 1)
            white.append(q.moved((at, 0, top + 0.005), turn))


digits("09", x0 + 32, 0)
digits("27", x1 - 32, np.pi)
yellow += [flat(49.7, 50.3, WIDTH / 2, 100, top + 0.005, 1), flat(807.2, 807.8, WIDTH / 2, 64, top + 0.005, 1), flat(50, 807.5, 63.7, 64.3, top + 0.005, 1), flat(-10, 150, 99.7, 100.3, top + 0.005, 1)]
for i in range(4):
    yellow.append(flat(40.5, 59.5, WIDTH / 2 + 12 + i * 0.6, WIDTH / 2 + 12.3 + i * 0.6, top + 0.005, 1))
for a in range(x0, x1 + 1, 60):
    for s in (-1, 1):
        lights += [q.moved((a, s * (WIDTH / 2 + 1), 0)) for q in block((-0.09, -0.09, 0), (0.09, 0.09, 0.32))]
for k in range(5):
    for s in (-1, 1):
        ends += [q.moved((x0 - 1, s * (2 + 2.4 * k), 0)) for q in block((-0.09, -0.09, 0), (0.09, 0.09, 0.3))]
w.add("asphalt", asphalt, maps("asphalt_track", "2k"), diffuse=(0.6, 0.6, 0.62))
w.add("apron", concrete, maps("concrete_pavement", "2k"), diffuse=(0.75, 0.75, 0.75))
w.add("white", white, diffuse=(0.78, 0.78, 0.76), roughness=0.7)
w.add("yellow", yellow, diffuse=(0.8, 0.5, 0.05), roughness=0.7)
w.add("lights", lights, diffuse=(0.9, 0.85, 0.6), roughness=0.3)
w.add("ends", ends, diffuse=(0.05, 0.6, 0.1), roughness=0.3)
w.box((x0, -WIDTH / 2, -1), (x1, WIDTH / 2, top))
for lo, hi in (((40, WIDTH / 2, -1), (60, 70, top)), ((800, WIDTH / 2, -1), (815, 70, top)), ((60, 58, -1), (800, 70, top)), ((-30, 70, -1), (170, 130, top))):
    w.box(lo, hi)
w.save(CREDIT)


def hangar(name, wide, deep, eave, tint):
    """A steel hall with a round roof, its open front towards -y."""
    w = ModelWriter(OUT, name)
    a = np.linspace(0, np.pi, 25)
    rise = wide * 0.2
    arc = np.column_stack([-np.cos(a) * wide / 2, eave + np.sin(a) * rise])
    shell, inside, frame = [], [], []
    for (ax, az), (bx, bz) in zip(arc, arc[1:]):
        shell.append(quad((bx, 0, bz), (ax - bx, 0, az - bz), (0, deep, 0), 2.0) if False else quad((ax, 0, az), (bx - ax, 0, bz - az), (0, deep, 0), 2.0))
        inside.append(quad((bx, 0.05, bz - 0.12), (ax - bx, 0, az - bz), (0, deep - 0.1, 0), 2.0))
        shell += [quad((bx, deep, 0), (ax - bx, 0, 0), (0, 0, min(az, bz)), 2.0)]
        inside += [quad((ax, deep - 0.1, 0), (bx - ax, 0, 0), (0, 0, min(az, bz)), 2.0)]
        k = min(az, bz)
        if k > eave + 0.3:  # above the gate
            shell.append(quad((ax, 0, eave), (bx - ax, 0, 0), (0, 0, k - eave), 2.0))
    for s in (-1, 1):
        shell.append(quad((s * wide / 2, 0 if s > 0 else deep, 0), (0, s * deep, 0), (0, 0, eave), 2.0))
        inside.append(quad((s * (wide / 2 - 0.1), deep if s > 0 else 0, 0), (0, -s * deep, 0), (0, 0, eave), 2.0))
        # The gates stand open at both sides.
        lo, hi = sorted((s * wide / 2, s * wide * 0.33))
        shell += block((lo, -0.25, 0.05), (hi, -0.1, eave), 2.0)
    for k in range(int(deep // 5) + 1):
        y = min(0.2 + 5 * k, deep - 0.4)
        for (ax, az), (bx, bz) in zip(arc[::3], arc[3::3]):
            frame.append(quad((bx, y, bz - 0.35), (ax - bx, 0, az - bz), (0, 0.18, 0), 1))
            frame.append(quad((ax, y, az - 0.35), (bx - ax, 0, bz - az), (0, 0, 0.25), 1))
        for s in (-1, 1):
            frame += block((s * (wide / 2 - 0.3) - 0.09, y, 0), (s * (wide / 2 - 0.3) + 0.09, y + 0.18, eave))
    sheet = maps("box_profile_metal_sheet", "2k")
    w.add("shell", shell, sheet, diffuse=tint)
    w.add("inside", inside, sheet, diffuse=(0.55, 0.55, 0.55))
    w.add("frame", frame, diffuse=(0.35, 0.37, 0.4), roughness=0.5, metalness=0.6)
    w.add("floor", [quad((-wide / 2, 0, 0.05), (wide, 0, 0), (0, deep, 0), 4)], maps("garage_floor", "2k"))
    for s in (-1, 1):
        w.box((s * wide / 2 - 0.1, 0, 0), (s * wide / 2 + 0.1, deep, eave))
        lo, hi = sorted((s * wide / 2, s * wide * 0.33))
        w.box((lo, -0.25, 0), (hi, -0.1, eave))
    w.box((-wide / 2, deep - 0.1, 0), (wide / 2, deep, eave + rise * 0.8))
    w.box((-wide / 2, 0, eave + 0.1), (wide / 2, deep, eave + 0.3))
    w.save(CREDIT)


hangar("hangar_large", 30, 26, 7, (0.72, 0.76, 0.8))
hangar("hangar_small", 16, 16, 4.6, (0.45, 0.6, 0.5))

# A tower with a glass cabin, and a wind sock.
w = ModelWriter(OUT, "control_tower")
w.add("walls", block((-3, -3, 0), (3, 3, 11), 3) + block((-9, -4, 0), (-3, 4, 3.6), 3), maps("beige_wall_001"))
w.add("slabs", block((-4.2, -4.2, 11), (4.2, 4.2, 11.35), 3) + block((-4.3, -4.3, 14.3), (4.3, 4.3, 14.75), 3) + block((-9.3, -4.3, 3.6), (-2.9, 4.3, 3.9), 3), maps("concrete_wall_008", "2k"))
w.add("glass", block((-3.4, -3.4, 12.2), (3.4, 3.4, 14.3)), diffuse=(0.03, 0.05, 0.055), roughness=0.05)
bars = block((-3.5, -3.5, 11.35), (3.5, 3.5, 12.2))
for s in (-1, 1):
    for t in (-3.45, -1.2, 1.2, 3.45):
        bars += block((s * 3.45 - 0.06, t - 0.06, 12.2), (s * 3.45 + 0.06, t + 0.06, 14.3)) + block((t - 0.06, s * 3.45 - 0.06, 12.2), (t + 0.06, s * 3.45 + 0.06, 14.3))
    for t in np.arange(-4, 4.1, 1):
        bars += block((s * 4.1 - 0.02, t - 0.02, 11.35), (s * 4.1 + 0.02, t + 0.02, 12.4)) + block((t - 0.02, s * 4.1 - 0.02, 11.35), (t + 0.02, s * 4.1 + 0.02, 12.4))
    bars += block((s * 4.1 - 0.03, -4.1, 12.38), (s * 4.1 + 0.03, 4.1, 12.44)) + block((-4.1, s * 4.1 - 0.03, 12.38), (4.1, s * 4.1 + 0.03, 12.44))
bars += block((-0.04, -0.04, 14.75), (0.04, 0.04, 19)) + block((1.96, 1.96, 14.75), (2.04, 2.04, 17))
w.add("bars", bars, diffuse=(0.75, 0.75, 0.75), roughness=0.4)
panes = []
for z in (2.0, 5.0, 8.0):
    for s in (-1, 1):
        panes += block((-0.6, s * 3.02 - 0.02, z - 0.5), (0.6, s * 3.02 + 0.02, z + 0.9)) + (block((3.0, -0.6, z - 0.5), (3.04, 0.6, z + 0.9)) if s > 0 else [])
for t in (-7.6, -5.4):
    panes += block((t - 0.7, -4.04, 1), (t + 0.7, -3.98, 2.6))
w.add("panes", panes, diffuse=(0.03, 0.04, 0.05), roughness=0.08)
w.box((-3, -3, 0), (3, 3, 11))
w.box((-9, -4, 0), (-3, 4, 3.9))
w.box((-4.2, -4.2, 11), (4.2, 4.2, 14.75))
w.save(CREDIT)

w = ModelWriter(OUT, "wind_sock")
w.add("pole", block((-0.05, -0.05, 0), (0.05, 0.05, 6.2)), diffuse=(0.85, 0.85, 0.85), roughness=0.4)
sock = {0: [], 1: []}
a = np.linspace(0, 2 * np.pi, 17)
for k in range(5):
    r0, r1 = 0.45 - 0.05 * k, 0.45 - 0.05 * (k + 1)
    p = [np.column_stack([np.full(17, 0.1 + d * 0.6), r * np.cos(a), 6.0 + r * np.sin(a) - 0.05 * d ** 1.6]) for d, r in ((k, r0), (k + 1, r1))]
    n = np.column_stack([np.zeros(17), np.cos(a), np.sin(a)])
    i = np.arange(16)
    f = np.concatenate([np.stack([i, i + 1, i + 18], 1), np.stack([i, i + 18, i + 17], 1)])
    sock[k % 2] += [Part("", np.concatenate(p), np.concatenate([n, n]), np.zeros((34, 2)), f), Part("", np.concatenate(p), -np.concatenate([n, n]), np.zeros((34, 2)), f[:, ::-1])]
w.add("orange", sock[0], diffuse=(0.9, 0.2, 0.02), roughness=0.9)
w.add("white", sock[1], diffuse=(0.85, 0.85, 0.85), roughness=0.9)
w.box((-0.05, -0.05, 0), (0.05, 0.05, 6.2))
w.save(CREDIT)

for name in ("airfield_trees",):
    merge_solids(name)

world = World("airfield", "airfield.py", CREDIT, sun=(0.62, 0.5, -0.6))
for name in ("airfield_ground", "airfield_runway", "airfield_trees", "airfield_grass"):
    world.put(name)
world.put("hangar_large", 5, 131)
world.put("hangar_large", 42, 131)
for i in range(3):
    world.put("hangar_small", 74 + 19 * i, 131)
world.put("control_tower", 146, 134, 0)
world.put("wind_sock", 20, 34, 0.35)
world.put("wind_sock", 780, 34, 0.35)
for car, x, y, yaw in (("car_pickup", 150, 121, 0.1), ("car_suv", 157, 121, 0.05), ("car_estate_80s", 161, 128, 1.5)):
    world.put(car, x, y, yaw)
for x, y in ((128, 129.4), (128.7, 129.6), (128.3, 130.2)):
    world.put(f"barrel_0{1 + int(x * 7) % 3}", x, y, x)
world.put("storage_tank", 185, 118)
world.put("storage_tank", 194, 118, 0.6)
world.put("propane_tank", 60, 131.5)
world.put("wooden_crate", 27, 134, 0.3)
world.put("wooden_crate", 28.1, 134.6, -0.1)
world.put("industrial_storage_cart", 30, 137, 0.6)
world.save()

#!/usr/bin/env python3
"""Builds the world `farmland`: a plain of Anatolia with some two hundred fields that follow the farmer's year, a farm to fly from,
a stony ridge with steppe, a dry stream and a salt pan. Run library.py and surfaces.py first."""
from multiprocessing import Pool

import cv2
import numpy as np
from scipy.ndimage import gaussian_filter, map_coordinates

import fields as F
from beyond import beyond
from build import OUT
from ground import landscape
from land import W, blob, grown, noise
from plants import scatter
from trees import shapes, stand
from world import World

CREDIT = "Made here plant by plant, and from images of polyhaven.com, which are CC0"
STEP, POINTS = 3.0, 1025
MIDDLE = 512
HALF = STEP * MIDDLE
PI = np.pi
rng = np.random.default_rng(21)


yy, xx = np.mgrid[0:POINTS, 0:POINTS].astype(float)
x, y = (xx - MIDDLE) * STEP, (MIDDLE - yy) * STEP
stream = lambda px: -470 + 60 * np.sin(px / 210) + 26 * np.sin(px / 77 + 1)      # its y
foot = lambda px: 620 + 70 * np.sin(px / 260 + 2) + 25 * np.sin(px / 95)          # where the ridge begins
away = np.hypot(np.maximum(np.abs(x) - 90, 0), np.maximum(np.abs(y) - 90, 0))      # from the farm
ground = 9 * (noise(170, 1) - .5) + 3 * (noise(60, 2) - .5)
rise = np.clip((y - foot(x)) / 520, 0, 1)
spurs = 1 - np.abs(2 * noise(74, 3) - 1)
ground += rise ** 1.25 * (74 + 46 * noise(150, 4) + 46 * (spurs - .5)) + rise ** .8 * (9 * (noise(22, 5) - .5) + 4 * (noise(9, 6) - .5))
ground = gaussian_filter(ground, 1.3)
deep = np.exp(-((y - stream(x)) / 13) ** 2)
ground -= 2.6 * deep
PAN = (880.0, -950.0, 170.0, 115.0)
pan = np.hypot((x - PAN[0]) / PAN[2], (y - PAN[1]) / PAN[3])
flat = np.clip((1.35 - pan) / .5, 0, 1)
ground = ground * (1 - flat) + flat * (ground[pan < 1.2].mean() - 2)
level = np.clip(away / 160, 0, 1) ** 1.5
ground = (ground - ground[MIDDLE, MIDDLE]) * level


def height(px, py):
    return map_coordinates(ground, [MIDDLE - np.atleast_1d(py) / STEP, MIDDLE + np.atleast_1d(px) / STEP], order=1)


def bent(p):
    """No border of real fields is quite straight."""
    p = np.asarray(p, float)
    return p + np.column_stack([14 * np.sin(p[:, 1] / 310 + 1) + 5 * np.sin(p[:, 0] / 130), 12 * np.sin(p[:, 0] / 350) + 5 * np.sin(p[:, 1] / 140 + 2)])


def line(a, b, wide):
    """A strip along a way that bends with the land."""
    t = np.linspace(0, 1, 24)[:, None]
    p = np.asarray(a) * (1 - t) + np.asarray(b) * t
    s = np.asarray(b, float) - a
    n = np.array([-s[1], s[0]]) / np.hypot(*s) * wide / 2
    return np.concatenate([bent(p + n), bent(p - n)[::-1]])


# ---- the fields: blocks between the tracks, cut into strips as they were inherited ----
fields, strips = [], []
cols, lines = [-1500, -1060, -640, -190, 230, 660, 1090, 1500], [-1500, -1130, -790, -430, -130, 190, 560, 900]
queue = []
for i in range(7):
    for j in range(7):
        x0, x1, y0, y1 = cols[i] + 4, cols[i + 1] - 4, lines[j] + 4, lines[j + 1] - 4
        along = rng.random() < .55       # which way the strips run
        at, end = (y0, y1) if along else (x0, x1)
        base = 0 if along else PI / 2
        while at < end - 1:
            wide = rng.choice((28, 45, 75, 115, 170), p=(.14, .26, .28, .22, .10)) * rng.uniform(.85, 1.15)
            if end - at - wide < 26:
                wide = end - at
            a, b = at + .8, at + wide - .8
            cut = [x0, x1] if along else [y0, y1]
            if wide > 90 and rng.random() < .6:
                cut.insert(1, np.mean(cut) + rng.uniform(-60, 60))
            for lo, hi in zip(cut, cut[1:]):
                box = (lo + .8, hi - .8, a, b) if along else (a, b, lo + .8, hi - .8)
                queue.append((box, base if (hi - lo) > wide * .8 else base + PI / 2))
            at += wide
home = lambda b: b[0] < 118 and b[1] > -118 and b[2] < 108 and b[3] > -108
# Beside the farm some are being reaped and ploughed: x0, x1, y0, y1, where the part begins that is done later, what grows
WORK = (234.0, 656.0)
FRONT = {"red": (-124.0, -22.0, -78.0), "plough": (-20.4, 62.0, 18.0), "yellow": (63.6, 186.0, 118.0)}
SPRING = {5.0: F.L("wheat_green", .72, grow=.85), 6.1: F.L("wheat_turning", .85), 6.6: F.L("wheat_ripe", .82)}
WHEAT = {**F.CALENDAR["wheat"], **SPRING}
FALLOW = {**{d: l for d, l in F.CALENDAR["barley"].items() if d < 7.5}, 7.6: F.L("soil_ploughed", **F.WORKED), 9.4: F.L("soil_harrowed", **F.WORKED), 10.4: F.L("cereal_sprout", .05), 11.4: F.L("cereal_tillers", .07)}
ROUND = {(0, 1): "maize", (1, 1): "alfalfa", (1, 0): "beet"}      # blocks with an arm that waters a circle, and what grows there
circles = []


def ring(x0, x1, y0, y1, n=12):
    """The outline of a box with many points, so that it can bend."""
    a, b = np.linspace(x0, x1, n), np.linspace(y0, y1, n)
    return np.concatenate([np.column_stack([a, np.full(n, y0)]), np.column_stack([np.full(n, x1), b]), np.column_stack([a[::-1], np.full(n, y1)]), np.column_stack([np.full(n, x0), b[::-1]])])


def block(x, y):
    return int(np.searchsorted(cols, x)) - 1, int(np.searchsorted(lines, y)) - 1


for name, (y0, y1, front) in FRONT.items():
    crop = WHEAT if name != "plough" else FALLOW
    for a, b, grows in ((y0, front + 2, crop), (front, y1, F.late(crop))):      # the later one lies on top
        fields.append(F.Field(bent(ring(*WORK, a, b)), grows, lines=24 if name != "plough" else 0, uneven=.6, worn=.5, weeds=.15, tint=(1.03, 1.0, .97) if name == "red" else (.97, .98, 1.0), soil=F.SOILS[1]))
for (i, j), crop in ROUND.items():
    x0, x1, y0, y1 = cols[i] + 5, cols[i + 1] - 5, lines[j] + 5, lines[j + 1] - 5
    c = bent([((x0 + x1) / 2, (y0 + y1) / 2)])[0]
    w = np.linspace(0, 2 * PI, 72, endpoint=False)
    fields.append(F.Field(bent(ring(x0, x1, y0, y1)), ("wheat_dry", "fallow_poppy", "black")[j + i - 1], lines=0, uneven=.8, soil=F.SOILS[2]))
    fields.append(F.Field(c + 158 * np.column_stack([np.cos(w), np.sin(w)]), crop, lines=50, gauge=.9, wheel=.8, round=True, uneven=.35, worn=.8))
    circles.append((*c, rng.uniform(0, 6.28)))
SPLIT = {"wheat", "barley", "wheat_dry", "sunflower", "maize", "canola", "pulses", "potato"}
last = None
for (x0, x1, y0, y1), turn in queue:
    here = block((x0 + x1) / 2, (y0 + y1) / 2)
    if here in ROUND or here == block(np.mean(WORK), 0):
        continue
    if home((x0, x1, y0, y1)):
        if x1 - x0 < 60 or y1 - y0 < 60:
            continue
    n = 8
    edge = np.concatenate([np.column_stack([np.linspace(x0, x1, n), np.full(n, y0)]), np.column_stack([np.full(n, x1), np.linspace(y0, y1, n)]), np.column_stack([np.linspace(x1, x0, n), np.full(n, y1)]), np.column_stack([np.full(n, x0), np.linspace(y1, y0, n)])])
    # The stream, the foot of the ridge and the salt take their share.
    s, m = stream(edge[:, 0]), (y0 + y1) / 2
    if y0 < s.max() + 24 and y1 > s.min() - 24:
        above = m > s.mean()
        edge[:, 1] = np.maximum(edge[:, 1], s + 24) if above else np.minimum(edge[:, 1], s - 24)
    edge[:, 1] = np.minimum(edge[:, 1], foot(edge[:, 0]) - 6)
    if np.hypot((np.clip(PAN[0], x0, x1) - PAN[0]) / PAN[2], (np.clip(PAN[1], y0, y1) - PAN[1]) / PAN[3]) < 1.25 or edge[:, 1].max() - edge[:, 1].min() < 18:
        continue
    fields.append(F.sown(bent(edge), turn, rng, (x1 - x0) * (y1 - y0), last))
    if home((x0, x1, y0, y1)):       # beside the farm
        fields[-1].grows = "alfalfa"
    last = fields[-1].grows
    # Now and then the work of a field takes more than a day: one part is a step ahead.
    straight = np.ptp(edge[:n, 1]) < 1 and np.ptp(edge[2 * n:3 * n, 1]) < 1
    if last in SPLIT and straight and (x1 - x0) * (y1 - y0) > 14000 and rng.random() < .3:
        whole, at, flat_ = fields.pop(), rng.uniform(.3, .7), abs(np.sin(turn)) < .5
        m = y0 + at * (y1 - y0) if flat_ else x0 + at * (x1 - x0)
        for part, grows in (((x0, x1, y0, m + 2), last), ((x0, x1, m, y1), F.late(last))) if flat_ else (((x0, m + 2, y0, y1), last), ((m, x1, y0, y1), F.late(last))):
            fields.append(F.replace(whole, corners=bent(ring(*part)), grows=grows))
    strips.append((x0, x1, y0, y1))
print(len(fields), "fields")


# ---- what nature laid out ----
px = np.linspace(-HALF, HALF, 150)
wild = [W(np.concatenate([np.column_stack([px, stream(px) + 17 + 5 * np.sin(px / 23)]), np.column_stack([px, stream(px) - 17 - 5 * np.sin(px / 31)])[::-1]]), "hay", 5, uneven=.8),
        W(np.concatenate([np.column_stack([px, stream(px) + 6 + 2 * np.sin(px / 19)]), np.column_stack([px, stream(px) - 6 - 2 * np.sin(px / 14)])[::-1]]), "gravel", 3)]
for k, cx in enumerate((-900, -420, 260, 820)):
    wild.append(W(blob(cx, float(stream(np.array(cx))) + 9, 26, 5, 0, 70 + k), "reeds", 2))
wild += [W(blob(PAN[0], PAN[1], PAN[2] * 1.3, PAN[3] * 1.32, 0, 1, .08), "weeds", 16), W(blob(PAN[0], PAN[1], PAN[2] * 1.12, PAN[3] * 1.12, 0, 2, .08), "soil_cracked", 14), W(blob(PAN[0], PAN[1], PAN[2] * .92, PAN[3] * .92, 0, 3, .1), "salt_crust", 18)]
# The ridge: steppe all over, and in it what the rain has laid bare.
wild.append(W(np.concatenate([np.column_stack([px, foot(px) + 4]), [(HALF, HALF), (-HALF, HALF)]]), "steppe", 5, uneven=.8))
stones, k = [], 0
kinds = ("rock_ledges", "rock_slope", "ground_rock", "rock_boulders", "grass_dry", "rock_broken", "pasture", "rock_slope", "rock_ledges", "ground_rock", "rock_boulders", "rock_slope")
r2 = np.random.default_rng(5)
for a in np.arange(-1400, 1401, 235):
    for b in (105, 290, 480, 690):
        cx, cy = a + r2.uniform(-70, 70), float(foot(np.array(a))) + b + r2.uniform(-50, 50)
        if cy > HALF - 40:
            continue
        kind = kinds[(k * 5 + int(b > 300) * 2) % len(kinds)] if b > 150 else ("weeds", "rock_slope", "pasture", "grass_dry", "ground_rock")[k % 5]
        wild.append(W(blob(cx, cy, r2.uniform(45, 120), r2.uniform(35, 80), r2.uniform(-.4, .4), k), kind, 24 if b > 150 else 16, uneven=.5))
        stones.append((cx, cy, kind))
        k += 1
for a in cols[1:-1]:
    top = float(foot(np.array(a))) - 3
    wild.append(W(line((a, -HALF + 4), (a, top), 6.4), "track", 0, lines=3.2))
for b in lines[1:-1]:
    if b == -130:       # the road from the village to the town
        wild.append(W(line((-HALF + 4, b), (HALF - 4, b), 10.5), "pasture", 0))
        wild.append(F.Field(line((-HALF + 4, b), (HALF - 4, b), 7.0), "asphalt", lines=0, uneven=.15, soft=0))
    elif b < 560:
        wild.append(W(line((-HALF + 4, b), (HALF - 4, b), 6.4), "track", 0, lines=3.2))
wild.append(W(blob(0, 0, 62, 52, 0, 9, .05), "yard", 6))
wild.append(W(blob(-52, 60, 40, 24, .1, 10, .1), "pasture", 4))
print(len(wild), "wild places")
everything = fields + wild

# ---- the land from above, between them: verges, steppe on the ridge ----
verge, steppe = np.array([46, 80, 73.0]), np.array([70, 98, 101.0])       # BGR
colour = grown(verge, 101)
colour = np.where((rise > 0)[..., None], steppe * (.92 + .16 * noise(5, 12))[..., None] * (1 + .12 * (noise(46, 13)[..., None] - .5) * [-1, 0, 1.4]), colour)
photo = cv2.resize(colour.clip(0, 255).astype(np.uint8), (1024, 1024), interpolation=cv2.INTER_AREA)
landscape("farmland_ground", ground, STEP, (MIDDLE, MIDDLE), photo, [("grass_ground", 2.5, 0), ("aerial_rocks_02", 14, 36)], CREDIT, fields=(-HALF, HALF, 2 * HALF))
used = F.write(OUT, "farmland_ground", everything, -HALF, HALF, 2 * HALF, 2048)
print(len(used), "surfaces:", *used)

w = World("farmland", "farmland.py", CREDIT, place=(38.35, 33.10, 1010), sun=(.55, .52, -.65))
w.text += "    <robosim:dry_summer>0.9</robosim:dry_summer>\n"
w.put("farmland_ground")
beyond("farmland", None, None, ground, STEP, 60, 77, least=70)
w.put("farmland_beyond")
taken = []


def put(name, a, b, yaw=0.0, r=0.0, sink=0.0):
    w.put(name, round(a, 2), round(b, 2), yaw, round(float(height(a, b)[0]) - sink, 3))
    if r:
        taken.append((a, b, r))


# ---- the farm ----
put("landing_pad", 0, 0, 0, 8), put("ground_station", 5, -5, 2.5, 3), put("drone_dock", 8, 3, -.6, 3)
put("barn", 34, 22, PI, 14), put("silo", 52, 12, 0, 7), put("silo", 52, 0, 0, 7), put("house_village", -34, 26, PI, 11), put("shed", -20, 34, PI, 4), put("hay_bales", 38, -14, .4, 5), put("hay_bales", 30, -20, 1.1, 5), put("water_tower", -46, -18, 0, 6)
put("car_pickup", 14, 20, 1.2, 3), put("pallet_boxes", 24, 6, .3, 2), put("oil_tank", 46, 28, 0, 4), put("solar_table", -30, -28, 0, 5), put("solar_table", -22, -28, 0, 5), put("wind_sock", -12, -20, 0, 3)
for a in range(-1480, 1500, 40):
    put("pole_wires_40", a, -121 + 12 * np.sin(a / 350), 0, 3)
for a in (-3, 3):
    for b in (0, 1):
        put("fence_wood", -52 + a * 5, 47 + b * 26, 0)
# ---- stones on the ridge, along the stream and where ploughs threw them out of the fields ----
boulders = ("rock_large", "rock_block", "rock_flat", "rock_low", "rock_round", "rock_wide", "rock_moss", "rock_needle")
for a, b, kind in stones:
    if kind in ("rock_ledges", "rock_slope", "rock_boulders", "ground_rock", "rock_broken"):
        for _ in range(4):
            q = np.array([a, b]) + rng.normal(0, 42, 2)
            if abs(q).max() < HALF - 30:
                put(boulders[rng.integers(len(boulders))], *q, rng.uniform(0, 6.28), 3, .15)
for a in rng.uniform(-HALF + 40, HALF - 40, 22):
    put(("stones_10", "rock_round", "rock_flat", "stones_10")[rng.integers(4)], a, float(stream(np.array(a))) + rng.normal(0, 5), rng.uniform(0, 6.28), 3, .1)

# ---- trees: poplars in rows, willows on the stream, almonds and oaks alone ----
where, kind = [], []
species = (("lombardy_poplar", 16), ("white_willow", 11), ("almond", 5.5), ("oleaster", 5), ("pedunculate_oak", 11), ("walnut", 10), ("greek_juniper", 4.5), ("hazel", 2.3), ("kermes_oak", 1.7))
def tree(a, b, k):
    if abs(a) < HALF - 20 and abs(b) < HALF - 20:
        where.append((a, b)), kind.append(k)
for a, b0, b1 in ((-190, -420, -140), (230, 200, 540), (660, -780, -520), (-640, 200, 480), (-1060, -120, 170)):
    for b in np.arange(b0, b1, 3.4):
        q = bent([(a + 5.2, b)])[0]
        tree(*(q + rng.normal(0, .25, 2)), 0) if rng.random() < .93 else None
for a in np.arange(-HALF + 30, HALF - 30, 13):
    if rng.random() < .55:
        tree(a, float(stream(np.array(a))) + rng.choice((-1, 1)) * rng.uniform(11, 17), rng.choice((1, 3), p=(.7, .3)))
for (x0, x1, y0, y1) in strips:
    if rng.random() < .30 and y1 < 520:
        q = bent([(rng.choice((x0, x1)), rng.uniform(y0, y1))])[0]
        tree(*q, rng.choice((2, 3, 4, 5), p=(.35, .2, .25, .2)))
# Thorns and saplings that no plough reaches, in torn lines on the borders
for (x0, x1, y0, y1) in strips:
    if rng.random() < .34 and y1 < 540:
        side = rng.integers(4)
        p, q = (((x0, y0), (x1, y0)), ((x0, y1), (x1, y1)), ((x0, y0), (x0, y1)), ((x1, y0), (x1, y1)))[side]
        long = np.hypot(q[0] - p[0], q[1] - p[1])
        at, thick = 0.0, rng.uniform(1.2, 5)
        while at < long:
            at += rng.exponential(thick) + (rng.uniform(10, 50) if rng.random() < .10 else .5)
            t = min(at / long, 1)
            c = bent([(p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1]))])[0] + rng.normal(0, .5, 2)
            tree(*c, rng.choice((7, 8, 3, 2), p=(.52, .36, .08, .04)))
for a in np.arange(-HALF + 30, HALF - 30, 9):        # and along the road
    if rng.random() < .16:
        c = bent([(a, -130 + rng.choice((-1, 1)) * rng.uniform(5.5, 7))])[0]
        tree(*c, rng.choice((7, 8, 3, 4, 2), p=(.4, .25, .15, .08, .12)))
orchard = (-150, 60)      # almonds in rows west of the farm
for i in range(7):
    for j in range(9):
        tree(orchard[0] + 6 * i, orchard[1] + 6 * j, 2)
for a, b, k in ((-44, 6, 5), (-26, 44, 5), (22, 40, 4), (-58, -34, 2), (58, 40, 2), (10, -40, 2)):
    tree(a, b, k)
for _ in range(260):
    a, b = rng.uniform(-HALF + 30, HALF - 30), rng.uniform(500, HALF - 30)
    if b > foot(np.array(a)) + 25:
        tree(a, b, rng.choice((6, 4, 2), p=(.7, .2, .1)))
where, kind, taken = np.array(where, float), np.array(kind), np.array(taken)
near = np.min(np.hypot(where[:, None, 0] - taken[None, :, 0], where[:, None, 1] - taken[None, :, 1]) - taken[None, :, 2], 1)
where, kind = where[near > 1.5], kind[near > 1.5]
zs, forest, about, tones, trunks = height(*where.T), {}, {}, {}, []
with Pool(4) as pool:      # each makes the shapes of one species, and they wait in the cache
    pool.map(shapes, [name for name, _ in species])
for i, (name, high) in enumerate(species):
    m = kind == i
    size = high * rng.uniform(.75, 1.15, m.sum())
    made, more, tone, stems = stand(name, np.column_stack([where[m], zs[m]]), size, np.random.default_rng(90 + i), None)
    forest, about, tones = forest | made, about | more, tones | tone
    trunks += [(a, b, z - .3, max(q * .9, .06), h * .65) for (a, b), z, (q, h) in zip(where[m], zs[m], stems) if np.hypot(a, b) < 700]
print(len(where), "trees,", len(trunks), "to hit")
scatter(OUT, "farmland_trees", forest, CREDIT, trunks, tones=tones, about=about)
w.put("farmland_trees")
for a, b, turn in circles:
    w.put("pivot_150", round(a, 2), round(b, 2), round(turn, 3), round(float(height(a, b)[0]) - .1, 3))
w.save()


# ---- the same land in the middle of July, with everybody at work ----
def way(points):
    return " ".join(f"{a:.1f},{b:.1f}" for a, b in points)


def passes(front, up, wide, many, begin, jump):
    """Up and down beside a front, each time some strips farther, so that the turns are wide enough."""
    order = [k for pair in zip(range(0, many), range(jump, jump + many)) for k in pair]
    out = []
    for n, k in enumerate(order):
        xs = np.linspace(WORK[0] + 8 if n else begin, WORK[1] - 8, 16)
        row = [(a, front + up * (k + .5) * wide) for a in xs]
        out += row if n % 2 == 0 else row[::-1]
    return bent(out)


w.name = "harvest"
w.text = w.text.replace('<world name="farmland">', '<world name="harvest">').replace('<robosim:weather sky="few_clouds"/>', '<robosim:weather sky="few_clouds" season="7.5"/>\n    <robosim:wind speed="3" direction="230" turbulence="0.7"/>')
low = 0
for model, name, wide, tool, begin, speed, jump, makes in (("combine", "red", 5.15, 5.4, 330, 1.6, 4, "stubble"), ("combine_yellow", "yellow", 5.15, 5.4, 420, 1.5, 4, "stubble"), ("tractor_plough", "plough", 1.65, 1.7, 370, 1.9, 6, "soil")):
    p = passes(FRONT[name][2], 1, wide, 6, begin, jump)
    a, b = p[0]
    turn = float(np.arctan2(p[1][1] - b, p[1][0] - a))
    w.put(model, round(a, 2), round(b, 2), round(turn, 4), round(float(height(a, b)[0]) + .12, 3))
    w.text += f'    <robosim:route model="{model}_0" points="{way(p)}" speed="{speed}" loop="no" heeds="no"/>\n'
    q = bent([(v, FRONT[name][2] + .5 * wide) for v in np.linspace(WORK[0], begin + (5.4 if tool > 2 else -3), 9)])
    w.text += f'    <robosim:worked points="{way(q)}" width="{tool}" makes="{makes}"/>\n'
x, y = bent([(300, FRONT["red"][2] - 14)])[0]
w.put("tractor_trailer", round(x, 2), round(y, 2), .05, round(float(height(x, y)[0]) + .1, 3))
road = bent([(a, -130 - 1.7) for a in np.linspace(-500, 900, 60)])
back = bent([(a, -130 + 1.7) for a in np.linspace(900, -500, 60)])
w.put("robosim_car", round(road[0][0], 2), round(road[0][1], 2), float(np.arctan2(*(road[1] - road[0])[::-1])), round(float(height(*road[0])[0]) + .1, 3))
w.text += f'    <robosim:route model="robosim_car_0" points="{way(np.concatenate([road, back]))}" speed="14" loop="yes"/>\n'
w.put("tractor_drill", 22, -14, 2.2, round(float(height(22, -14)[0]) + .1, 3))
# Round bales on what the red one has reaped, one each time that so much straw was picked up
from kit import Kit, tilted, turned
k = Kit("harvest_bales", "Bales of straw on a stubble field", "Parts of worlds")
bale = turned([(0, -.6), (.5, -.61), (.72, -.58), (.76, -.5), (.77, 0), (.76, .5), (.72, .58), (.5, .61), (0, .6)], sides=30, smooth=60)
for j in range(6):
    for a in np.arange(WORK[0] + 20 + 11 * (j % 3), WORK[1] - 12, 38):
        q = bent([(a + rng.normal(0, 4), FRONT["yellow"][0] + 5 + 8.2 * j + rng.normal(0, .5))])[0]
        k.copy("bale", lambda: {"straw": [tilted(bale, 90, (1, 0, 0))]}, (*q, float(height(*q)[0]) + .72), rng.uniform(-.5, .5), near=1e9)
        k.pillar(*q, float(height(*q)[0]), float(height(*q)[0]) + 1.4, .7)
k.save()
w.put("harvest_bales")
# Sprinklers in the beet or potato field that is nearest to the farm
wet = min((f for f in fields if f.grows in ("beet", "potato", "maize", "cotton") and not f.round), key=lambda f: np.hypot(*np.mean(f.corners, 0)))
c, s = np.cos(wet.angle), np.sin(wet.angle)
for n in (-1, 0, 1):
    m = np.mean(wet.corners, 0) + n * 18 * np.array((-s, c)) - 48 * np.array((c, s))
    e = m + 96 * np.array((c, s))
    h0, h1 = height(*m)[0], height(*e)[0]
    w.put("sprinkler_line", round(m[0], 2), round(m[1], 2), round(wet.angle, 4), round(float(h0), 3), pitch=-float(np.arctan2(h1 - h0, 96)))
print("sprinklers in", wet.grows, np.round(np.mean(wet.corners, 0)))
w.text = w.text.replace("<uri>model://tractor_trailer</uri>", "<uri>model://tractor_trailer</uri><static>true</static>")      # it waits: none of its wheels has to be reckoned
w.save()

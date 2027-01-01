#!/usr/bin/env python3
"""Builds the world `limestone`: dry hills of the south, ledges and bare pavements of limestone with red earth between them, hollows where the rock dissolved,
yellow grass, and round bushes of oak and juniper. Run library.py, surfaces.py and trees.py first."""
import sys
from multiprocessing import Pool

import cv2
import numpy as np
from scipy.ndimage import gaussian_filter, map_coordinates

import fields as F
from beyond import beyond
from build import OUT
from erode import erode, flow, light, sized
from ground import landscape
from plants import scatter
from trees import shapes, stand
from wild import A, boulders, crisp, fbm, hollow, kept, lighter, over, picture, slope, smooth, strewn, warped
from world import World

CREDIT = "Shaped here by running water, with surfaces made plant by plant and stone by stone; images of rock from polyhaven.com, which are CC0"
LAND, POINTS, PIXELS = 2560.0, 2049, 6144
m = POINTS // 2
HOLLOWS = ((-210, 170, 70, 13), (-70, 330, 44, 9), (260, -240, 85, 15), (420, -90, 40, 7), (-480, -140, 60, 10), (560, 380, 95, 18), (-760, 420, 60, 11), (-330, -560, 75, 12), (150, 640, 55, 9))       # x, y, metres wide, deep


def land():
    n = 257
    y, x = np.mgrid[0:n, 0:n] / (n - 1) * LAND - LAND / 2
    y = -y
    q, q2 = fbm(n, LAND, 800, 11), fbm(n, LAND, 300, 12)
    h = 34 * q + 12 * q2 + 105 * smooth(350, 1250, y + .3 * x + 160 * q2) + 55 * smooth(500, 1200, -x + 100 * q) + .02 * x
    h = gaussian_filter(h, 2)
    hard = np.ones(300)
    hard[np.random.default_rng(6).random(300) < .24] = .10        # beds of limestone between marl: they come out as ledges
    dip = 14 * q2 + .05 * x - .03 * y
    for points, many, creep in ((257, 26, 6.0), (513, 24, 2.0), (1025, 12, .5), (2049, 5, .1)):
        h = sized(h, points) if points > n else h
        h += (.8 if points < 2049 else .2) * fbm(points, LAND, 7000 / points, points)
        h, _ = erode(h, LAND, many, soft=.018, power=.42, creep=creep, repose=.75, layers=hard, low=-150, thick=2.2, dip=sized(dip, points))
    h, dip = warped(h, LAND, 24, 300, 35, sized(dip, POINTS))
    y, x = np.mgrid[0:POINTS, 0:POINTS] / (POINTS - 1) * LAND - LAND / 2
    y = -y
    edge = fbm(POINTS, LAND, 60, 36, 5)
    for a, b, r, deep in HOLLOWS:
        d = np.hypot(x - a, y - b) + .13 * r * edge
        h -= deep * smooth(r, .25 * r, d)
    h += .18 * fbm(POINTS, LAND, 7, 52, 2.5)
    pad = smooth(60, 24, np.hypot(x, y))
    h = h * (1 - pad) + pad * h[m - 11:m + 12, m - 11:m + 12].mean()
    h -= h[m, m]
    return h, dip, flow(h, LAND, 8)


h, dip, area = kept("limestone", land)
noise = lambda widest, seed, *more: fbm(POINTS, LAND, widest, seed, *more)
wet, steep, low, wide_low = np.log10(area + 1), slope(h, LAND), hollow(h, LAND, 7), hollow(h, LAND, 40)
at_bed = (h - dip + 1.1 * noise(30, 61)) / 2.2        # which bed comes out here

# ---- what lies where ----
bed = np.floor(at_bed).astype(int)
strong = (np.random.default_rng(6).random(300) < .24)[np.clip(bed + 68, 0, 299)]
ledge = gaussian_filter(strong.astype(np.float32), 1.1)
cliff = smooth(43, 50, steep + 3 * noise(18, 62))
rock = np.clip(smooth(.55, .9, ledge * smooth(7, 17, steep) * 1.0 + .30 * noise(24, 63, 0, .65)) + smooth(1.7, 1.95, noise(110, 64, 0, .7) - .25 * wide_low + .3 * smooth(6, 14, steep)), 0, 1)
deep_soil = smooth(.3, 1.6, wide_low + .6 * noise(80, 65) + 1.0 * smooth(2.9, 4.2, wet)) * (1 - rock)
red = smooth(.5, 1.2, noise(140, 66, 0, .6) + .55 * smooth(10, 22, steep) + .3 * noise(20, 67)) * (1 - rock)
grassy = np.clip(.62 + .28 * noise(65, 68) + .5 * deep_soil - .75 * red, 0, 1) * (1 - rock)

# ---- its picture from above ----
earth = A([.285, .178, .112]) * np.exp(.12 * noise(40, 69) + .07 * noise(6, 70))[..., None]
straw = over(np.broadcast_to(A([.385, .305, .165]), (POINTS, POINTS, 3)), A([.265, .225, .105]), smooth(-.2, 1.5, noise(55, 71) + deep_soil)) * np.exp(.09 * noise(12, 72))[..., None]
pale = A([.465, .440, .385]) * np.exp(.10 * noise(30, 73) + .12 * noise(4, 74) + .10 * np.sin(6.28 * at_bed * 2))[..., None]
pale = over(pale, A([.43, .33, .23]), .5 * smooth(.5, 1.4, noise(60, 75)))
colour = over(earth, straw, .92 * grassy)
colour = over(colour, A([.150, .165, .060]), .6 * deep_soil * smooth(.6, 2.2, wide_low * .5 + smooth(3.3, 4.6, wet)))
bare = over(pale, pale * .45, .8 * smooth(.10, .45, low))                             # joints and steps in shade
colour = over(colour, pale * .95, cliff)
gully = smooth(3.9, 4.6, wet + .15 * noise(10, 76)) * (1 - cliff) * smooth(.06, .25, low) * smooth(2, 5, steep)
colour = over(colour, A([.43, .36, .275]), .75 * gully)
print("land", h.min().round(1), h.max().round(1), "steepest", steep.max().round(), *(f"{k} {v.mean():.3f}" for k, v in dict(cliff=cliff, rock=rock, red=red, grassy=grassy, deep=deep_soil).items()))

photo = np.dstack([cv2.resize(colour[..., k], (PIXELS, PIXELS), interpolation=cv2.INTER_CUBIC) for k in range(3)])
big = lambda a: cv2.resize(np.float32(a), (PIXELS, PIXELS), interpolation=cv2.INTER_LINEAR)
fine = fbm(PIXELS, LAND, 4, 21, 1.3, .8)
stone = crisp(rock * (1 - cliff), fine, PIXELS)
photo = over(photo, np.dstack([cv2.resize(bare[..., k], (PIXELS, PIXELS), interpolation=cv2.INTER_CUBIC) for k in range(3)]), stone)
photo *= np.exp((.075 + .05 * stone) * fine)[..., None]
# Blocks of the pavement: joints that cross each other.
from scipy.spatial import cKDTree
rng = np.random.default_rng(5)
seeds = rng.uniform(0, LAND, (int((LAND / 4.2) ** 2), 2))
yy, xx = np.nonzero(stone > .3)
q = np.column_stack([xx, yy]) * LAND / PIXELS + np.column_stack([fine[yy, xx], fine[yy, PIXELS - 1 - xx]]) * .5
far, _ = cKDTree(seeds).query(q, 2, workers=6)
joint = np.zeros((PIXELS, PIXELS), np.float32)
joint[yy, xx] = smooth(.55, .15, (far[:, 1] - far[:, 0]) / 2)
photo = over(photo, A([.20, .15, .085]), .7 * joint * stone)


def look(a, px, py, order=1):
    return map_coordinates(a, [(LAND / 2 - py) * (POINTS - 1) / LAND, (px + LAND / 2) * (POINTS - 1) / LAND], order=order)


rows = []
rough = smooth(.1, 1.3, gaussian_filter(rock, 9) * 2.2 + .5 * noise(45, 77))
for number, odds, least, most in ((260000, .42 * rough + .05 * red + .12 * gully, .22, 1.1), (26000, .5 * rough * smooth(6, 16, steep) + .03, .6, 3.0)):
    px, py = np.where(rng.random(number) < .55, rng.normal(0, 400, (2, number)), rng.uniform(-LAND / 2 + 4, LAND / 2 - 4, (2, number))).clip(-LAND / 2 + 4, LAND / 2 - 4)
    ok = (rng.random(number) < look(odds, px, py)) & (np.hypot(px, py) > 14)
    px, py = px[ok], py[ok]
    r = least * (most / least) ** (rng.random(len(px)) ** 3)
    rows.append(np.column_stack([px, py, look(h, px, py) - .14 * r, r, rng.choice(2, len(px), p=(.7, .3))]))
places = np.concatenate(rows)
kinds = [(.45, .425, .37), (.42, .335, .245)]
photo = strewn(photo, LAND, places, kinds)

# ---- bushes and single trees: where the rock holds water, and on the slopes that look north ----
d = np.gradient(gaussian_filter(h, 4), LAND / (POINTS - 1))
north = smooth(-.05, .28, d[0])           # rows run south: the land falls to the north
close = np.clip(.10 + .55 * north + .30 * rock + .28 * noise(120, 78) + .2 * noise(35, 79) - .5 * red, 0, 1) * (1 - cliff)
species = (("kermes_oak", 2.0, .46), ("greek_juniper", 3.4, .24), ("hazel", 2.2, .07), ("oleaster", 3.2, .13), ("almond", 4.5, .045), ("pedunculate_oak", 8.0, .045))
px, py = rng.uniform(-LAND / 2 + 20, LAND / 2 - 20, (2, 90000))
ok = (rng.random(len(px)) < .55 * look(close, px, py) ** 1.4) & (np.hypot(px, py) > 20)
where = np.column_stack([px, py])[ok]
kind = rng.choice(len(species), len(where), p=A([s[2] for s in species]) / sum(s[2] for s in species))
print(len(where), "bushes and trees,", len(places), "stones")

if "look" in sys.argv:
    lit = .35 + .8 * big(light(h, LAND))[..., None]
    seen = strewn(photo, LAND, np.column_stack([where, where[:, 0] * 0, 2.6 + 0 * where[:, 0], 0 * where[:, 0]]), [(.045, .06, .025)])
    seen = (picture(seen) * lit).clip(0, 255).astype(np.uint8)
    cv2.imwrite(sys.argv[-1], np.hstack([cv2.resize(seen, (1000, 1000), interpolation=cv2.INTER_AREA), seen[1300:2300, 1500:2500]])), sys.exit()

photo = over(photo, photo * .55, .6 * gaussian_filter(cv2.resize((np.histogram2d(-where[:, 1], where[:, 0], PIXELS // 4, [[-LAND / 2, LAND / 2]] * 2)[0] > 0).astype(np.float32), (PIXELS, PIXELS)), 2))       # litter and shade below them
stone = cv2.resize(stone, (POINTS, POINTS), interpolation=cv2.INTER_AREA)
which = np.select([cliff > .5, stone > .5, gully > .5, grassy > .72, red > .5], [0, 1, 2, 3, 4], 5)[:-1, :-1]
step = LAND / (POINTS - 1)
landscape("limestone_ground", h, step, (m, m), picture(photo), [("aerial_rocks_02", 14, 0), ("rock_face_03", 9, 46)], CREDIT, fields=(-LAND / 2, LAND / 2, LAND))
f = lambda what, **more: F.Field([], what, lines=0, drawn=True, wild=True, **{"uneven": .5, "soft": 1.5, **more})
print(*F.paint(OUT, "limestone_ground", [f("limestone"), f("wash"), f("steppe"), f("soil_red_stony"), f("stone_plates")], which, -LAND / 2, LAND / 2, LAND))
print("stones", *boulders("limestone_stones", places, kinds, CREDIT))

zs, forest, about, tones, trunks = look(h, *where.T), {}, {}, {}, []
with Pool(3) as pool:
    pool.map(shapes, [s[0] for s in species])
for i, (name, high, _) in enumerate(species):
    k = kind == i
    size = high * rng.uniform(.55, 1.3, k.sum())
    made, more, tone, stems = stand(name, np.column_stack([where[k], zs[k]]), size, np.random.default_rng(290 + i), None)
    forest, about, tones = forest | made, about | more, tones | tone
    trunks += [(a, b, z - .3, max(r * .9, .06), t * .65) for (a, b), z, (r, t) in zip(where[k], zs[k], stems) if np.hypot(a, b) < 500 and i]
scatter(OUT, "limestone_trees", forest, CREDIT, trunks, tones={k: (1, 1, 1) for k in tones}, about=about)
lighter(OUT / "limestone_trees", 2.0)

w = World("limestone", "limestone.py", CREDIT, place=(37.20, 31.05, 640), sun=(.66, .40, -.58))
w.text = w.text.replace('<robosim:weather sky="few_clouds"/>', '<robosim:weather sky="few_clouds" season="8.3"/>') + "    <robosim:dry_summer>1.0</robosim:dry_summer>\n"
for model in ("limestone_ground", "limestone_stones", "limestone_trees"):
    w.put(model)
beyond("limestone", None, None, h, step, 190, 81, least=170, seen=photo)
w.put("limestone_beyond")
w.put("landing_pad", 0, 0, 0, 0), w.put("ground_station", 6, -5, 2.5, 0)
w.save()

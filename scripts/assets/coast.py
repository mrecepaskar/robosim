#!/usr/bin/env python3
"""Builds the world `coast`: a bay with a sandy beach and dunes between two rocky headlands with cliffs, pines and scrub above them, and a clear sea.
Run library.py, surfaces.py and trees.py first."""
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
from water import shore, water
from wild import A, boulders, crisp, dusty, fbm, filled, hollow, kept, over, picture, slope, smooth, strewn, warped
from world import World

CREDIT = "Shaped here by waves and running water, with surfaces made plant by plant and stone by stone; images of rock from polyhaven.com, which are CC0"
LAND, POINTS, PIXELS = 2560.0, 2049, 6144
STEP, m = LAND / (POINTS - 1), POINTS // 2


def grid(n):
    y, x = np.mgrid[0:n, 0:n] / (n - 1) * LAND - LAND / 2
    return x, -y


def line(x):
    """Where the sea meets the land: y at each x. A bay between headlands that the sea cut less."""
    return -165 + 120 * np.cos(x / 400) * smooth(900, 300, abs(x)) - 330 * smooth(330, 620, abs(x + 20)) + 120 * smooth(700, 1100, abs(x)) * np.sin(x / 170)


def land():
    n = 513
    x, y = grid(n)
    wild = smooth(300, 560, abs(x + 20))                # 0 in the bay, 1 at the rocky coast
    s = y - line(x) + wild * (70 * fbm(n, LAND, 330, 3) + 26 * fbm(n, LAND, 90, 4)) + (1 - wild) * 7 * fbm(n, LAND, 260, 5)
    hills = 24 + 30 * smooth(40, 900, s) * (1 + .5 * fbm(n, LAND, 700, 6)) + 70 * smooth(500, 1500, s + 250 * fbm(n, LAND, 600, 7)) + 13 * fbm(n, LAND, 260, 8)
    cliffs = hills * smooth(-6, 34, s)
    plain = 4.5 * smooth(20, 90, s) + .012 * np.maximum(s, 0) + 60 * smooth(330, 1100, s + 120 * fbm(n, LAND, 400, 9))
    h = wild * cliffs + (1 - wild) * plain
    hard = np.ones(300)
    hard[np.random.default_rng(3).random(300) < .35] = .25
    dip = 9 * fbm(n, LAND, 500, 10) + .09 * x + .05 * y
    for points, many, creep in ((513, 16, 2.0), (1025, 9, .5), (2049, 5, .1)):
        h = sized(h, points) if points > n else h
        h += (.6 if points < 2049 else .2) * sized(wild, points) * fbm(points, LAND, 7000 / points, points)
        h, _ = erode(h, LAND, many, soft=.02, power=.42, creep=creep, repose=1.6, layers=hard, low=-150, thick=1.8, dip=sized(dip, points))
    h, dip, wild, s = warped(h, LAND, 9, 120, 35, sized(dip, POINTS), sized(wild, POINTS), sized(s, POINTS))
    # Below the cliffs a shelf that the waves cut, then sand; in the bay the sand falls gently, with two bars.
    sea = -2.2 * smooth(0, -26, s) - .046 * np.maximum(-s, 0)
    bars = .30 * np.exp(-((s + 42 + 7 * fbm(POINTS, LAND, 160, 14)) / 11) ** 2) + .5 * np.exp(-((s + 105 + 12 * fbm(POINTS, LAND, 200, 15)) / 20) ** 2)
    rocky = -7.5 * smooth(0, -60, s) - .05 * np.maximum(-s - 40, 0) + 2.6 * smooth(-150, -10, s) * np.maximum(fbm(POINTS, LAND, 38, 16, 2), -.6) + 1.0 * smooth(-170, -60, s) * fbm(POINTS, LAND, 90, 17)
    floor = np.maximum((1 - wild) * (sea + bars * smooth(0, -20, s)) + wild * rocky, -40)
    # The beach: up to where the highest waves come, then dunes.
    beach = .052 * np.maximum(s, 0)
    ridge = np.maximum(fbm(POINTS, LAND, 60, 18, 3), -1) + 1
    beach = np.minimum(beach, 2.1 + .01 * s) + smooth(40, 62, s) * smooth(170, 95, s) * (1.3 + 1.5 * ridge)
    t = smooth(120, 200, s)
    flat = beach * (1 - t) + np.maximum(h, 2.5) * t
    up = wild * np.maximum(h, .2) + (1 - wild) * flat
    share = smooth(-3, 3, s)
    h = up * share + floor * (1 - share)
    x, y = grid(POINTS)
    h = filled(h, LAND, free=h < .3)
    h += .12 * wild * fbm(POINTS, LAND, 7, 52, 2.5)
    pad = smooth(55, 22, np.hypot(x, y))
    h = h * (1 - pad) + pad * h[m - 11:m + 12, m - 11:m + 12].mean()
    return h, dip, wild, s, flow(np.maximum(h, 0), LAND, 8)


h, dip, wild, s, area = kept("coast", land)         # the sea lies at 0
noise = lambda widest, seed, *more: fbm(POINTS, LAND, widest, seed, *more)
wet, steep, low, wide_low = np.log10(area + 1), slope(h, LAND), hollow(h, LAND, 7), hollow(h, LAND, 40)
dry, off = h > 0, shore(-h, LAND)
inland = cv2.distanceTransform((h > 0).astype(np.uint8), cv2.DIST_L2, 5) * STEP

# ---- what lies where ----
wild = wild + (np.clip(.55 + .45 * noise(330, 59), 0, 1) - wild) * smooth(170, 420, s + 90 * noise(160, 58))      # inland no border runs on from the bay
cliff = smooth(44, 52, steep + 3 * noise(18, 62)) * dry
bare = smooth(26, 8, inland + 7 * noise(20, 60)) * wild               # salt spray keeps the edge free
rock = np.clip(smooth(.2, .7, .35 * noise(24, 63, 0, .65) + .9 * smooth(18, 34, steep) + .9 * bare + .25 * smooth(1.2, 1.9, noise(90, 64))), 0, 1) * smooth(.25, .5, wild) * dry
sand = (1 - smooth(.3, .55, wild + .12 * noise(20, 65))) * smooth(150, 118, s + 9 * noise(30, 66))
dune = sand * smooth(36, 62, s + 5 * noise(15, 67))
tuft = np.clip(dune * (.25 + .62 * noise(9, 68, 1.0, .75) + .45 * smooth(80, 130, s)), 0, 1)        # beach grass
pebble = smooth(.28, .5, wild) * smooth(11, 4, inland) * smooth(30, 14, steep) * dry
green = np.clip(.50 + .30 * noise(60, 69) + .4 * smooth(.2, 1.5, wide_low), 0, 1) * (1 - rock) * (1 - sand) * dry
sea_rock = np.clip(smooth(.25, .55, wild + .15 * noise(50, 70)) * smooth(-.9, .3, noise(45, 71) + smooth(-190, -40, s) * 1.5 - .6), 0, 1) * ~dry
weed = smooth(.0, .35, noise(70, 72, 3) + .25 * smooth(2.5, 6, -h) - .25) * smooth(2.0, 4.5, -h + .5 * noise(20, 73)) * smooth(34, 24, -h) * (1 - .6 * sea_rock) * ~dry        # meadows of Posidonia

# ---- its picture from above ----
earth = A([.235, .165, .105]) * np.exp(.12 * noise(40, 74) + .07 * noise(6, 75))[..., None]
straw = over(np.broadcast_to(A([.330, .275, .150]), (POINTS, POINTS, 3)), A([.190, .185, .080]), smooth(-.4, 1.3, noise(55, 76) + 1.5 * green - .8)) * np.exp(.09 * noise(12, 77))[..., None]
stone = A([.400, .365, .305]) * np.exp(.10 * noise(30, 78) + .12 * noise(4, 79) + .12 * np.sin(6.28 * (h - dip) / 1.8))[..., None]
stone = over(stone, A([.36, .235, .14]), .55 * smooth(.3, 1.3, noise(45, 80)))
shells = A([.520, .440, .325]) * np.exp(.04 * noise(30, 81) + .03 * noise(5, 82))[..., None]
colour = over(earth, straw, .95 * green)
colour = over(colour, stone, np.maximum(rock, cliff))
colour = over(colour, shells, sand)
colour = over(colour, A([.255, .245, .125]), .75 * tuft)
colour = over(colour, A([.36, .33, .285]) * np.exp(.15 * noise(3, 83))[..., None], pebble)
# The sea wets the sand up to where waves run; above lies what the last high tide left: shells, leaves of sea grass.
reach = .55 + .16 * noise(28, 84)
damp = smooth(reach + .12, reach - .12, h) * dry
colour = colour * (1 - (.52 * sand + .45 * (1 - sand)) * damp)[..., None]
drift = np.exp(-((h - 1.05 - .22 * noise(22, 85) - .06 * noise(3, 86)) / .07) ** 2) * sand * smooth(-.5, .6, noise(7, 87, 1))
colour = over(colour, A([.14, .105, .065]), .7 * drift)
black = smooth(1.5, .7, h + .3 * noise(8, 88)) * np.maximum(rock, cliff)               # what the tide wets is dark with algae
colour = over(colour, A([.075, .066, .045]), .8 * black)
floor = shells * .48          # wet sand is half as bright as dry sand
floor = over(floor, A([.17, .155, .095]) * np.exp(.35 * noise(7, 89))[..., None], sea_rock)
floor = over(floor, A([.045, .060, .030]) * np.exp(.25 * noise(5, 90))[..., None], .93 * weed)
colour = np.where(dry[..., None], colour, floor)
print("land", h.min().round(1), h.max().round(1), "steepest", steep.max().round(), *(f"{k} {v.mean():.3f}" for k, v in dict(cliff=cliff, rock=rock, sand=sand, tuft=tuft, green=green, weed=weed, sea=~dry).items()))

big = lambda a: cv2.resize(np.float32(a), (PIXELS, PIXELS), interpolation=cv2.INTER_LINEAR)
photo = np.dstack([cv2.resize(colour[..., k], (PIXELS, PIXELS), interpolation=cv2.INTER_CUBIC) for k in range(3)])
fine = fbm(PIXELS, LAND, 4, 21, 1.3, .8)
photo *= np.exp(big(.02 + .07 * (1 - sand) * dry + .06 * rock + .08 * weed) * fine)[..., None]


def look(a, px, py, order=1):
    return map_coordinates(a, [(LAND / 2 - py) * (POINTS - 1) / LAND, (px + LAND / 2) * (POINTS - 1) / LAND], order=order)


rng = np.random.default_rng(5)
rows = []
foot = smooth(30, 3, np.where(dry, inland, off)) * smooth(.3, .6, wild)
for number, odds, least, most in ((200000, .30 * foot + .12 * rock, .25, 1.2), (50000, .55 * foot, .9, 4.5)):
    px, py = rng.uniform(-LAND / 2 + 4, LAND / 2 - 4, (2, number))
    ok = rng.random(number) < look(np.float32(odds), px, py)
    px, py = px[ok], py[ok]
    r = least * (most / least) ** (rng.random(len(px)) ** 2.6)
    z = look(h, px, py)
    rows.append(np.column_stack([px, py, z - .16 * r, r, np.where(z < .9, 2, rng.choice(2, len(px), p=(.7, .3)))]))
places = np.concatenate(rows)
kinds = [(.39, .36, .30), (.34, .24, .155), (.10, .088, .062)]
photo = strewn(photo, LAND, places, kinds)

# ---- pines and scrub ----
close = np.clip(.30 + .40 * noise(150, 91) + .28 * noise(40, 92) - .5 * bare, 0, 1) * (1 - cliff) * (1 - sand) * smooth(12, 45, inland) * dry
species = (("turkish_pine", 11.0, .24), ("stone_pine", 11.5, .05), ("kermes_oak", 2.0, .30), ("greek_juniper", 3.0, .15), ("olive", 4.5, .05), ("strawberry_tree", 3.2, .12), ("laurel", 3.5, .09))
px, py = rng.uniform(-LAND / 2 + 20, LAND / 2 - 20, (2, 110000))
ok = (rng.random(len(px)) < .8 * look(close, px, py) ** 1.3) & (np.hypot(px, py) > 26)
where = np.column_stack([px, py])[ok]
kind = rng.choice(len(species), len(where), p=A([t[2] for t in species]) / sum(t[2] for t in species))
print(len(where), "trees and bushes,", len(places), "stones")

if "look" in sys.argv:
    lit = .35 + .8 * big(light(h, LAND))[..., None]
    seen = strewn(photo, LAND, np.column_stack([where, where[:, 0] * 0, 3.6 + 0 * where[:, 0], 0 * where[:, 0]]), [(.045, .06, .025)])
    seen = seen * np.exp(-np.clip(big(-h), 0, 40)[..., None] * A([.34, .065, .022])) * lit
    seen = picture(seen)
    cv2.imwrite(sys.argv[-1], np.hstack([cv2.resize(seen, (1000, 1000), interpolation=cv2.INTER_AREA), seen[2900:3900, 2000:3000]])), sys.exit()

photo = over(photo, photo * .55, .6 * gaussian_filter(cv2.resize((np.histogram2d(-where[:, 1], where[:, 0], PIXELS // 4, [[-LAND / 2, LAND / 2]] * 2)[0] > 0).astype(np.float32), (PIXELS, PIXELS)), 2))
which = np.select([cliff > .5, ~dry & (sea_rock > .5), ~dry & (weed > .5), ~dry, (pebble > .5) & (rock < .6), rock > .5, tuft > .5, (sand > .5) & (s > 20), sand > .5, green > .55], [0, 3, 8, 5, 2, 3, 4, 5, 1, 6], 7)[:-1, :-1]
zero = float(h[m, m])
landscape("coast_ground", h, STEP, (m, m), picture(photo), [("aerial_rocks_02", 14, 0), ("rock_face_03", 9, 46)], CREDIT, fields=(-LAND / 2, LAND / 2, LAND))
f = lambda what, **more: F.Field([], what, lines=0, drawn=True, wild=True, **{"uneven": .5, "soft": 1.5, **more})
print(*F.paint(OUT, "coast_ground", [f("sand"), f("river_stones"), f("rock_ledges"), f("grass_dry"), f("sand_ripples"), f("steppe_green"), f("steppe"), f("steppe_green")], which, -LAND / 2, LAND / 2, LAND))
places[:, 2] -= zero
print("stones", *boulders("coast_stones", places, kinds, CREDIT))

zs, forest, about, tones, trunks = look(h, *where.T) - zero, {}, {}, {}, []
with Pool(3) as pool:
    pool.map(shapes, [t[0] for t in species])
for i, (name, high, _) in enumerate(species):
    k = kind == i
    size = high * rng.uniform(.55, 1.3, k.sum())
    made, more, tone, stems = stand(name, np.column_stack([where[k], zs[k]]), size, np.random.default_rng(290 + i), None)
    forest, about, tones = forest | made, about | more, tones | tone
    trunks += [(a, b, z - .3, max(r * .9, .06), t * .65) for (a, b), z, (r, t) in zip(where[k], zs[k], stems) if np.hypot(a, b) < 500 and high > 3]
scatter(OUT, "coast_trees", forest, CREDIT, trunks, tones={k: (1, 1, 1) for k in tones}, about=about)
dusty(OUT / "coast_trees")
water("coast_water", h - zero, LAND, -zero, CREDIT, colour=(.0035, .018, .027), clear=11, swell=(.35, 42, 80), far=30000, reach=600, middle=(0, -250))


def sea(p):
    """Beyond the square the coast goes on to the east and the west."""
    x, y = p[..., 0], p[..., 1]
    return smooth(60, -60, y + 250 + .10 * abs(x) * np.sin(x / 2600)), -zero - 40


w = World("coast", "coast.py", CREDIT, place=(36.62, 29.10, 6), sun=(.66, .40, -.58))
w.text = w.text.replace('<robosim:weather sky="few_clouds"/>', '<robosim:weather sky="few_clouds" season="7.2"/>') + "    <robosim:dry_summer>.8</robosim:dry_summer>\n"
for model in ("coast_ground", "coast_stones", "coast_trees"):
    w.put(model)
beyond("coast", None, None, np.maximum(h, -3) - zero, STEP, 190, 83, least=170, seen=photo[:int(PIXELS * .45)], sea=sea, above=-zero + 8)
w.put("coast_beyond"), w.put("coast_water")
w.put("landing_pad", 0, 0, 0, 0), w.put("ground_station", 6, 5, 2.5, 0)
w.save()

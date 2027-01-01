#!/usr/bin/env python3
"""Builds the world `pasture`: a high valley above the trees, as in the mountains of the Black Sea: short green turf with patches, boulders and paths of animals, a brook,
slopes of broken stone below walls of rock, and snow of last winter in the gullies. Run library.py, surfaces.py and trees.py first."""
import sys

import cv2
import numpy as np
from scipy.ndimage import gaussian_filter, map_coordinates

import fields as F
from beyond import beyond
from build import OUT
from erode import erode, flow, light, sized
from ground import landscape
from wild import A, away, boulders, crisp, fbm, hollow, kept, line, over, picture, slope, smooth, strewn, warped
from world import World

CREDIT = "Shaped here by running water, with surfaces made plant by plant and stone by stone; images of rock from polyhaven.com, which are CC0"
LAND, POINTS, PIXELS = 3072.0, 2049, 6144
m = POINTS // 2
BROOK = line([(-1650, -470), (-1250, -300), (-950, -330), (-640, -170), (-330, -190), (-60, -110), (240, -170), (520, -40), (800, -20), (1080, 190), (1350, 260), (1650, 520)])


def land():
    n = 257
    y, x = np.mgrid[0:n, 0:n] / (n - 1) * LAND - LAND / 2
    y = -y
    q, q2 = fbm(n, LAND, 900, 1), fbm(n, LAND, 330, 2)
    far = away(BROOK, n, LAND)
    north = np.where(y > np.interp(x, BROOK[:, 0], BROOK[:, 1]), 1, 0)
    # A trough that ice once filled: a broad floor, slopes that grow steeper, and a wall with hard layers above, higher in the north.
    rise = 1.05 + .5 * gaussian_filter(north.astype(float), 12)
    h = .030 * x + far * .075 + 330 * rise * smooth(190, 1700, far + 130 * q + 50 * q2) ** 1.25 * (1 + .22 * q)
    h += 15 * fbm(n, LAND, 300, 3) * smooth(60, 300, far)
    rock = smooth(210, 330, h - .03 * x + 45 * q2)
    hard = np.ones(300)
    hard[np.random.default_rng(4).random(300) < .16] = .22
    dip = 26 * q + .10 * y
    for points, many, creep in ((257, 26, 9.0), (513, 22, 3.0), (1025, 12, .9), (2049, 5, .25)):
        h = sized(h, points) if points > n else h
        r = sized(rock, points).clip(0, 1)
        h += (.3 + 3.6 * r) * (1.2 if points < 2049 else .35) * fbm(points, LAND, 9000 / points, points)
        h, _ = erode(h, LAND, many, soft=.010 + .020 * r, power=.44, creep=creep * (1.5 - r), repose=.72, layers=hard, low=-60, thick=3, dip=sized(dip, points) + 1e4 * (r < .4))
    h, rock = warped(h, LAND, 30, 380, 33, sized(rock, POINTS))
    crag = 1 - np.abs(fbm(POINTS, LAND, 46, 53, 3.5, .62))
    h += 4.5 * crag * smooth(30, 48, slope(h, LAND)) * smooth(.3, .8, rock)        # joints and ribs of the walls
    far = away(BROOK, POINTS, LAND)
    h -= 1.5 * smooth(5.5, 2.5, far + 1.5 * fbm(POINTS, LAND, 22, 51, 4)) + 1.3 * smooth(40, 8, far)
    h += .22 * fbm(POINTS, LAND, 9, 52, 3) * smooth(4, 12, far)                     # humps of the turf
    pad = smooth(60, 22, np.hypot(*np.meshgrid(*[np.linspace(-LAND / 2, LAND / 2, POINTS)] * 2)))
    h = h * (1 - pad) + pad * h[m - 9:m + 10, m - 9:m + 10].mean()
    h -= h[m, m]
    return h, rock.clip(0, 1), flow(h, LAND, 8)


h, rock, area = kept("pasture", land)
noise = lambda widest, seed, *more: fbm(POINTS, LAND, widest, seed, *more)
wet, steep, low, wide_low = np.log10(area + 1), slope(h, LAND), hollow(h, LAND, 8), hollow(h, LAND, 45)
far = away(BROOK, POINTS, LAND)
high = smooth(120, 380, h + 30 * noise(260, 60))

# ---- what lies where ----
cliff = smooth(41, 47, steep + 3 * noise(20, 61))
scree = smooth(.32, .62, gaussian_filter(cliff, 30) * 1.6 + .9 * smooth(27, 37, steep) * high + .22 * noise(70, 62) + .25 * smooth(2.4, 3.6, wet) * high - .25) * (1 - cliff)
scree = scree * smooth(.15, .40, gaussian_filter(scree, 9))            # no lone spots of it on the turf
worn = smooth(1.95, 2.25, noise(48, 63, 0, .8) + .75 * smooth(20, 32, steep) + .30 * noise(330, 59) - .20 * wide_low) * (1 - scree) * (1 - cliff)                  # the turf slid or was trodden away
bed = smooth(5.2, 3.6, far + 1.5 * noise(22, 51, 4))
bar = smooth(.5, .9, smooth(17, 7, far) * (.55 + .8 * noise(38, 64))) * (1 - bed)
stony = smooth(.8, 1.6, noise(105, 65, 0, .65) + .55 * high + .9 * smooth(.02, .4, gaussian_filter(scree, 26))) * (1 - scree) * (1 - cliff)
lush = np.clip(.45 + .16 * wide_low + .42 * smooth(2.7, 4.2, wet) + .22 * noise(210, 66) + .15 * noise(33, 67) - .35 * high, 0, 1)
snow = smooth(.5, .62, .50 * smooth(1.2, 5.5, hollow(h, LAND, 22)) + .55 * smooth(150, 330, h) * smooth(12, 24, steep) * smooth(2.0, 3.4, wet) + .07 * noise(18, 68)) * (1 - cliff)

# ---- its picture from above ----
green = over(np.broadcast_to(A([.118, .150, .042]), (POINTS, POINTS, 3)), A([.066, .116, .026]), lush)
green = over(green, A([.190, .175, .070]), .5 * smooth(.7, 1.7, noise(90, 69) + .5 * noise(17, 70) - 1.2 * (lush - .45)))         # old grass that no animal eats
green = green * np.exp(.10 * noise(26, 71) + .07 * noise(6, 72))[..., None]
soil = A([.165, .118, .078]) * np.exp(.13 * noise(21, 73))[..., None]
stone = A([.315, .300, .270]) * np.exp(.15 * noise(60, 74) + .10 * noise(9, 75))[..., None]
stone = over(stone, A([.36, .285, .20]), .45 * smooth(.2, 1.3, noise(120, 76)))           # rust
colour = over(green, over(stone, green, .35), .24 * stony)
loose = np.broadcast_to(stone * .86, colour.shape)
colour = over(colour, stone * np.exp(.13 * np.sin(h / 2.1 + 1.4 * noise(80, 77)) + .16 * noise(13, 84) - .9 * np.clip(.35 * hollow(h, LAND, 5), 0, .6))[..., None] * .92, cliff)
colour = over(colour, green * .8, .7 * cliff * smooth(.7, 1.4, noise(28, 78)) * (1 - smooth(50, 62, steep)))                       # ledges with grass
colour = over(colour, A([.33, .30, .25]), bar)
colour = over(colour, A([.085, .085, .065]), bed)
colour = over(colour, colour * .62, .7 * smooth(3.1, 4.0, wet) * smooth(1, 4, far - 5) * (1 - scree) * smooth(.05, .5, low))     # small runnels
print("land", h.min().round(1), h.max().round(1), "steepest", steep.max().round(), *(f"{k} {v.mean():.3f}" for k, v in dict(cliff=cliff, scree=scree, worn=worn, snow=snow, stony=stony).items()))

photo = np.dstack([cv2.resize(colour[..., k], (PIXELS, PIXELS), interpolation=cv2.INTER_CUBIC) for k in range(3)])
big = lambda a: cv2.resize(np.float32(a), (PIXELS, PIXELS), interpolation=cv2.INTER_LINEAR)
turf = (1 - scree) * (1 - cliff) * (1 - bed) * (1 - bar)
rng = np.random.default_rng(5)


def look(a, px, py):
    return map_coordinates(a, [(LAND / 2 - py) * (POINTS - 1) / LAND, (px + LAND / 2) * (POINTS - 1) / LAND], order=1)


# Paths of animals: each keeps its height along the slope, and where many pass they lie side by side.
d = np.gradient(gaussian_filter(h, 6))
ink = np.zeros((PIXELS, PIXELS), np.uint8)
many = 2600
p = rng.uniform(-LAND / 2 + 60, LAND / 2 - 60, (2, many))
sign, drift = rng.choice((-1, 1), many), rng.normal(0, .07, many)
keep = (look(steep, *p) > 9) & (look(turf, *p) > .5) & (look(noise(260, 79), *p) > .25)
p, sign, drift = p[:, keep], sign[keep], drift[keep]
trail = [p.copy()]
for _ in range(70):
    gx, gy = look(d[1], *p), -look(d[0], *p)
    g = np.maximum(np.hypot(gx, gy), 1e-4)
    p = p + 2.5 * np.stack([-gy * sign + gx * drift, gx * sign + gy * drift]) / g
    trail.append(p.copy())
trail = np.stack(trail, 0)
for i in range(trail.shape[2]):
    way = np.column_stack([trail[:, 0, i] + LAND / 2, LAND / 2 - trail[:, 1, i]]) * PIXELS / LAND
    cv2.polylines(ink, [np.round(way[:rng.integers(20, 71)] * 16).astype(np.int32)], False, int(rng.uniform(70, 210)), 1, cv2.LINE_AA, 4)
# And the few that lead somewhere, trodden bare.
for way in ([(-120, -60), (-60, 20), (60, 120), (40, 260), (190, 420), (420, 520), (560, 760)], [(-60, 20), (-240, 60), (-470, 30), (-800, 110), (-1100, 60), (-1500, 180)], [(60, 120), (330, 160), (620, 260), (900, 420), (1300, 600)], [(0, -60), (40, -140), (20, -260), (-150, -420), (-90, -640)]):
    for k in range(4):
        q = line(way) + rng.normal(0, 1.1, 2) + 1.3 * np.sin(np.arange(len(line(way)))[:, None] / rng.uniform(4, 11) + rng.uniform(0, 6, 2))
        cv2.polylines(ink, [np.round(np.column_stack([q[:, 0] + LAND / 2, LAND / 2 - q[:, 1]]) * PIXELS / LAND * 16).astype(np.int32)], False, 255, 1, cv2.LINE_AA, 4)
fine = fbm(PIXELS, LAND, 5, 21, 1.6, .75)
bald = crisp(worn * turf, fine, PIXELS, .35, .12)
photo = over(photo, np.dstack([cv2.resize(soil[..., k], (PIXELS, PIXELS), interpolation=cv2.INTER_CUBIC) for k in range(3)]), .85 * bald)
rubble = crisp(scree * (1 - cliff), fine + .5 * big(noise(14, 86)), PIXELS, .45, .20)
photo = over(photo, np.dstack([cv2.resize(loose[..., k], (PIXELS, PIXELS), interpolation=cv2.INTER_CUBIC) for k in range(3)]), rubble)
bald = bald * (1 - rubble)
rim = np.clip(bald - np.roll(bald, -3, 0), 0, 1)             # the turf ends in a step with its shade
photo = over(photo, photo * .45, .6 * rim)
photo = over(photo, A([.27, .195, .125]), .72 * ink.astype(np.float32) / 255 * big(turf))
tuft = gaussian_filter(rng.normal(0, 1, (PIXELS, PIXELS)).astype(np.float32), .8)
tuft /= tuft.std()
# From the air turf is no carpet: tussocks with their shade, herbs, droppings; and slopes of stone are all light and shade.
photo *= np.exp(.07 * fine + (.085 + .10 * big(scree) + .05 * big(stony) + .06 * big(cliff)) * tuft)[..., None]
photo = over(photo, A([.045, .070, .022]), .55 * smooth(1.5, 2.3, tuft + .5 * big(noise(40, 83))) * big(turf * (1 - worn)))

# ---- stones: trains of boulders below the walls, some far out on the turf ----
def sown(many, odds):
    """Half of them within some hundred metres of the pad, where one comes close to them."""
    px, py = np.where(rng.random(many) < .5, rng.normal(0, 430, (2, many)), rng.uniform(-LAND / 2 + 4, LAND / 2 - 4, (2, many))).clip(-LAND / 2 + 4, LAND / 2 - 4)
    ok = (rng.random(many) < look(odds, px, py)) & (np.hypot(px, py) > 14)
    return px[ok], py[ok]


rows = []
trains = smooth(.35, 1.5, noise(85, 80) + .7 * stony)
for number, odds, least, most in ((420000, .55 * scree * smooth(-.4, .8, noise(50, 81)) + .34 * stony * trains + .25 * bar, .22, 1.3), (34000, .5 * scree * trains + .30 * stony * trains + .16 * turf, .5, 3.4), (150000, .30 * turf * smooth(-.5, 1.2, noise(140, 82)) + .55 * smooth(9, 4, far) * (1 - smooth(4, 2, far)) + .2 * bed, .2, .8)):
    px, py = sown(number, odds)
    r = least * (most / least) ** (rng.random(len(px)) ** 2.8)
    rows.append(np.column_stack([px, py, look(h, px, py) - .12 * r, r, rng.choice(3, len(px), p=(.5, .32, .18))]))
# Where rock lies close below the turf a heap of it comes out.
cx, cy = sown(2600, .55 * turf * smooth(-.2, 1.2, noise(170, 85)))
each = rng.integers(8, 70, len(cx))
px, py = (np.repeat(c, each) + rng.normal(0, 1, each.sum()) * np.repeat(rng.uniform(1.2, 7, len(cx)), each) for c in (cx, cy))
ok = (np.hypot(px, py) > 14) & (np.maximum(np.abs(px), np.abs(py)) < LAND / 2 - 4)
px, py = px[ok], py[ok]
r = .22 * 7.5 ** (rng.random(len(px)) ** 2.4)
rows.append(np.column_stack([px, py, look(h, px, py) - .25 * r, r, rng.choice(3, len(px), p=(.5, .35, .15))]))
# Fields of blocks that frost pushed down the slopes long ago: streams of them, with turf between.
stream = smooth(.34, .10, np.abs(noise(330, 87, 0, .55))) * smooth(-.5, .6, noise(190, 88)) * turf * smooth(1, 4, steep)
print("blocks", stream.mean(), stream[m - 300:m + 300, m - 300:m + 300].mean())
px, py = sown(420000, .62 * stream * smooth(-1.1, .6, noise(13, 89)))
r = .28 * 9 ** (rng.random(len(px)) ** 2.3)
rows.append(np.column_stack([px, py, look(h, px, py) - .2 * r, r, rng.choice(3, len(px), p=(.55, .33, .12))]))
places = np.concatenate(rows)
kinds = [(.33, .315, .285), (.245, .235, .215), (.38, .315, .235)]
photo = strewn(photo, LAND, places, kinds)

if "look" in sys.argv:
    lit = .35 + .8 * big(light(h, LAND))[..., None]
    seen = over(photo, A([.75, .77, .80]), big(snow))
    seen = (picture(seen) * lit).clip(0, 255).astype(np.uint8)
    cv2.imwrite(sys.argv[-1], np.hstack([cv2.resize(seen, (1000, 1000), interpolation=cv2.INTER_AREA), seen[1300:2300, 1900:2900]])), print(len(places)), sys.exit()

# What lies there and what the photo shows end at the same line.
small = lambda a: cv2.resize(a, (POINTS, POINTS), interpolation=cv2.INTER_AREA) > .5
rubble, bald = small(rubble), small(bald)
which = np.select([snow > .5, cliff > .5, bed > .5, bar > .5, rubble & (scree > .7), rubble, bald, stony > .5, lush > .72], [1, 0, 2, 3, 4, 5, 6, 7, 8], 9)[:-1, :-1]
step = LAND / (POINTS - 1)
landscape("pasture_ground", h, step, (m, m), picture(photo), [("aerial_rocks_02", 14, 0), ("rock_face_03", 11, 44)], CREDIT, fields=(-LAND / 2, LAND / 2, LAND))
L = F.Look
f = lambda what, **more: F.Field([], what, lines=0, drawn=True, wild=True, **{"uneven": .5, "soft": 1.5, **more})
kept_snow = {1: L("snow_old"), 7.3: L("scree_fine"), 11.2: L("snow_old")}
print(*F.paint(OUT, "pasture_ground", [f(kept_snow), f("gravel"), f("gravel"), f("scree"), f("scree_fine"), f("scree_fine"), f("turf_stony"), f({1: L("turf_grazed"), 5.6: L("meadow_flowers", .16), 8.2: L("turf_grazed")}), f("turf_grazed")], which, -LAND / 2, LAND / 2, LAND))
print("stones", *boulders("pasture_stones", places, kinds, CREDIT))

w = World("pasture", "pasture.py", CREDIT, place=(40.84, 41.16, 2350), sun=(.62, .42, -.60))
w.text = w.text.replace('<robosim:weather sky="few_clouds"/>', '<robosim:weather sky="few_clouds" season="6.4"/>')
w.put("pasture_ground"), w.put("pasture_stones")
beyond("pasture", None, None, h, step, 420, 80, least=380, seen=photo)
w.put("pasture_beyond")
w.put("landing_pad", 0, 0, 0, 0), w.put("ground_station", 6, -5, 2.5, 0)
w.save()

#!/usr/bin/env python3
"""Builds the world `badlands`: hills of bare clay in layers of grey, cream and red, cut by gullies, a plain of scrub before them and the dry wash that drains it. Run library.py and surfaces.py first."""
import sys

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
from wild import A, lighter, away, bands, boulders, fbm, hollow, kept, line, over, picture, slope, smooth, strewn, warped
from world import World

CREDIT = "Shaped here by running water, with surfaces made stone by stone; images of rock from polyhaven.com, which are CC0"
LAND, POINTS, PIXELS = 2048.0, 2049, 4096
m = POINTS // 2
# The wash that drains it all, dry but for some days of a year.
WASH = line([(1100, 130), (820, 60), (640, -120), (420, -60), (250, -130), (60, -200), (-130, -170), (-300, -150), (-470, -270), (-640, -230), (-820, -420), (-1100, -520)])


def land():
    n = 257
    y, x = np.mgrid[0:n, 0:n] / (n - 1) * LAND - LAND / 2
    y = -y

    # ---- what was there before the rain: a tableland in the north-east, pieces of it, and the plain ----
    q, q2 = fbm(n, LAND, 700, 1), fbm(n, LAND, 260, 2)
    shape = smooth(-20, 470, x * .55 + y * .83 + 150 * q + 60 * q2)
    for cx, cy, r, high in ((-380, 120, 150, .66), (-150, -300, 95, .44), (330, -330, 175, .70), (-700, 330, 190, .75), (690, -660, 130, .42), (-560, -560, 110, .34), (140, 190, 90, .40)):
        shape = np.maximum(shape, high * smooth(r * 1.3, r * .2, np.hypot(x - cx + 50 * q2, y - cy + 50 * q)))
    shape *= smooth(45, 150, np.hypot(x, y)) * smooth(30, 130, away(WASH, n, LAND))       # room for the pad and the wash
    valley = .016 * (x * .55 + y * .83)            # the plain falls to the south-west
    h = 112 * shape * (1 + .10 * q2) + 2 * fbm(n, LAND, 90, 3) * shape + valley + 2.2 * fbm(n, LAND, 420, 4)
    hard = np.ones(200)
    hard[np.random.default_rng(8).random(200) < .12] = .35
    hard[104:108], hard[134:138] = .05, .08
    dip = 6 * q + .008 * x
    firm = .42 + .58 * smooth(.01, .10, shape)
    steps = ((257, 50, 2.5), (513, 50, .7), (1025, 26, .16), (2049, 9, .05))
    for points, many, creep in steps:
        h = sized(h, points) if points > n else h
        h += (.5 if points < 2049 else .14) * fbm(points, LAND, 6000 / points, points) * (sized(shape, points) > .03)
        h, _ = erode(h, LAND, many, soft=.045 * sized(firm, points), power=.42, creep=creep, repose=.9, layers=hard, low=-40, thick=1, dip=sized(dip, points))
    h, dip, shape = warped(h, LAND, 22, 240, 31, sized(dip, POINTS), sized(shape, POINTS))
    bank = away(WASH, POINTS, LAND) + 7 * fbm(POINTS, LAND, 60, 51, 4)
    h -= 2.8 * smooth(21, 12, bank) * (1 + .12 * fbm(POINTS, LAND, 25, 52))
    pad = smooth(55, 24, np.hypot(*np.meshgrid(*[np.linspace(-LAND / 2, LAND / 2, POINTS)] * 2)))
    h = h * (1 - pad) + pad * h[m - 14:m + 15, m - 14:m + 15].mean()
    h -= h[m, m]
    return h, dip, shape, flow(h, LAND, 10)


h, dip, shape, area = kept("badlands", land)

# ---- its picture from above ----
wet, steep, low = np.log10(area + 1), slope(h, LAND), hollow(h, LAND, 5)
z = h - dip + .35 * fbm(POINTS, LAND, 16, 7) + .12 * fbm(POINTS, LAND, 3, 8)
grey = [(.40, .40, .35), (.34, .35, .31), (.46, .45, .39), (.29, .30, .26), (.50, .48, .42), (.37, .36, .30), (.55, .52, .45)]
red = [(.36, .165, .115), (.30, .125, .085), (.42, .23, .165), (.26, .115, .085), (.47, .32, .24)]
cream = [(.52, .46, .36), (.46, .40, .30), (.58, .52, .42), (.40, .31, .23)]
colour = bands(z, [(-60, grey), (52, grey + cream[:1]), (62, red), (84, red + cream), (96, cream), (110, red + cream)], 3, spread=.07)
# Each flood that laid the clay down left a thin line.
colour = colour * np.exp(.10 * np.sin(z * 2.9 + 1.5 * fbm(POINTS, LAND, 300, 9)) + .07 * np.sin(z * 6.7) + .05 * np.sin(z * 1.1))[..., None]
scrub = bands(z * 0, [(-60, [(.37, .315, .225)])], 1, spread=0) * np.exp(.13 * fbm(POINTS, LAND, 130, 12) + .07 * fbm(POINTS, LAND, 9, 13))[..., None]
# What the rain washes off the red beds runs down the gullies and over the grey foot.
share = flow(h, LAND, 10, of=smooth(60, 63, z) * smooth(88, 82, z)) / area
stain = gaussian_filter(smooth(.05, .30, share) * smooth(.7, 1.6, wet), 1.1)
stain = np.clip(1.9 * stain, 0, 1) * (.55 + .45 * smooth(-20, 45, z))
colour = over(colour, colour * .2 + A([.30, .125, .085]) * .8, .9 * stain * smooth(65, 61, z))
colour = over(colour, colour * .50, .75 * np.clip(low * 1.5 - .1, 0, 1) * smooth(10, 26, steep))     # rills are in shade and damp
colour = over(colour, np.minimum(colour * 1.14 + .03, 1), .6 * np.clip(-low * 1.2, 0, 1))             # crests are bleached
bare = np.clip(smooth(7, 15, steep + 3 * fbm(POINTS, LAND, 30, 14)) * smooth(.01, .05, shape) + smooth(.45, .6, shape) * .55, 0, 1)
colour = over(scrub, colour, bare)
apron = gaussian_filter(bare, 26) * (1 - bare)       # at the foot of the hills lies what came down: pale silt without plants
colour = over(colour, A([.43, .40, .33]), .8 * smooth(.08, .5, apron + .10 * fbm(POINTS, LAND, 40, 15)))
wash = smooth(4.15, 4.75, wet + .18 * fbm(POINTS, LAND, 12, 16)) * (1 - smooth(5, 12, steep))
main = away(WASH, POINTS, LAND) + 7 * fbm(POINTS, LAND, 60, 51, 4)
braid = np.abs(fbm(POINTS, LAND, 45, 17)) < .28      # threads of the last flood
bed = np.maximum(wash, smooth(19, 15, main))
colour = over(colour, colour * .82, .6 * bed * gaussian_filter(braid.astype(np.float32), 1))
colour = over(colour, A([.50, .455, .375]) * np.exp(.10 * fbm(POINTS, LAND, 7, 18))[..., None], bed)
grow_ = (1 - bare) * (1 - bed)
dense = np.clip(.42 + .30 * fbm(POINTS, LAND, 170, 19) + .22 * fbm(POINTS, LAND, 35, 20) + .35 * smooth(2.5, 4, wet) - .9 * smooth(.1, .5, apron), 0, 1) * grow_
print("land", h.min().round(1), h.max().round(1), "steepest", steep.max().round())

photo = np.dstack([cv2.resize(colour[..., k], (PIXELS, PIXELS), interpolation=cv2.INTER_CUBIC) for k in range(3)])
big = lambda a: cv2.resize(np.float32(a), (PIXELS, PIXELS), interpolation=cv2.INTER_LINEAR)
fine = fbm(PIXELS, LAND, 5, 21, .8, .75)
tuft = gaussian_filter(np.random.default_rng(23).normal(0, 1, (PIXELS, PIXELS)).astype(np.float32), .8)
photo *= np.exp(.055 * fine + .05 * tuft / tuft.std() * (1 + big(grow_)))[..., None]
# Low bushes of thyme, wormwood and saltwort stand singly, each on its little mound.
spots = gaussian_filter(np.random.default_rng(22).random((PIXELS, PIXELS)).astype(np.float32), 1.25)
spots = (spots - spots.mean()) / spots.std()
photo = over(photo, A([.135, .135, .075]) * np.exp(.2 * fine)[..., None], .85 * smooth(1.75, 2.15, spots + 1.9 * big(dense) - .4) * big(grow_))

# ---- stones: below the hard layers, and in the washes ----
rng = np.random.default_rng(5)
many = 60000
px, py = rng.uniform(-LAND / 2 + 3, LAND / 2 - 3, (2, many * 6))
at = lambda a, order=1: map_coordinates(a, [(LAND / 2 - py) * (POINTS - 1) / LAND, (px + LAND / 2) * (POINTS - 1) / LAND], order=order)
ledge = np.zeros_like(h)
for a, b in ((60, 69), (90, 99)):
    ledge = np.maximum(ledge, smooth(a - 42, a, z) * smooth(b, b - 3, z) * .9)
odds = .9 * at(gaussian_filter(ledge * smooth(8, 20, steep), 2)) * smooth(.5, 1.4, at(fbm(POINTS, LAND, 90, 24)) + .9) + .30 * at(bed) + .012 * at(grow_)
keep = (rng.random(len(px)) < odds * .8) & (np.hypot(px, py) > 14)
wide_ = .16 * (2.6 / .16) ** (rng.random(len(px)) ** 3.4) * np.where(at(bed) > .4, .45, 1)
kind = np.where(at(z) > 74, 1, 0) + 0
places = np.column_stack([px, py, at(h) - .06 * wide_, wide_, kind])[keep][:many]
kinds = [(.33, .215, .16), (.45, .385, .295)]
photo = strewn(photo, LAND, places, kinds)

if "look" in sys.argv:
    lit = .35 + .8 * big(light(h, LAND))[..., None]
    seen = (picture(photo) * lit).clip(0, 255).astype(np.uint8)
    cv2.imwrite(sys.argv[-1], np.hstack([cv2.resize(seen, (1000, 1000), interpolation=cv2.INTER_AREA), seen[900:1900, 2300:3300]])), sys.exit()

which = np.select([bed > .5, bare > .5, apron > .25], [2, 1, 3], 4)[:-1, :-1]
step = LAND / (POINTS - 1)
landscape("badlands_ground", h, step, (m, m), picture(photo), [("aerial_rocks_02", 14, 0), ("rock_face_03", 9, 80)], CREDIT, fields=(-LAND / 2, LAND / 2, LAND))
f = lambda what, **more: F.Field([], what, lines=0, drawn=True, wild=True, **{"uneven": .4, "soft": 1.0, **more})
print(*F.paint(OUT, "badlands_ground", [f("clay_crust", uneven=.2), f("wash"), f("wash", uneven=.3), f("steppe")], which, -LAND / 2, LAND / 2, LAND))
print("stones", *boulders("badlands_stones", places, kinds, CREDIT))

bx, by = rng.normal(0, 420, (2, 30000)).clip(-LAND / 2 + 5, LAND / 2 - 5)
ok = (rng.random(len(bx)) < .75 * map_coordinates(dense, [(LAND / 2 - by) * step ** -1, (bx + LAND / 2) * step ** -1], order=1) ** 1.5) & (np.hypot(bx, by) > 13)
where = np.column_stack([bx, by])[ok]
shapes("kermes_oak")
made, about, tone, _ = stand("kermes_oak", np.column_stack([where, map_coordinates(h, [(LAND / 2 - where[:, 1]) / step, (where[:, 0] + LAND / 2) / step], order=1)]), .62 * rng.lognormal(0, .35, len(where)), np.random.default_rng(91), None)
scatter(OUT, "badlands_bushes", made, CREDIT, tones={k: (1, 1, 1) for k in tone}, about=about)
lighter(OUT / "badlands_bushes", 2.0)
print(len(where), "bushes")

w = World("badlands", "badlands.py", CREDIT, place=(40.11, 31.62, 520), sun=(.60, .50, -.55))
w.text = w.text.replace('<robosim:weather sky="few_clouds"/>', '<robosim:weather sky="few_clouds" season="6.5"/>') + "    <robosim:dry_summer>1.0</robosim:dry_summer>\n"
w.put("badlands_ground"), w.put("badlands_stones"), w.put("badlands_bushes")
beyond("badlands", None, None, h, step, 120, 79, least=110, seen=photo)
w.put("badlands_beyond")
w.put("landing_pad", 0, 0, 0, 0), w.put("ground_station", 6, -5, 2.5, 0)
w.save()

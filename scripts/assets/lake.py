#!/usr/bin/env python3
"""Builds the world `lake`: a lake high on a mountain, in a hollow that a glacier left, below walls of rock with slopes of stones and the last snow; its brook leaves over the edge.
Run library.py, surfaces.py and trees.py first."""
import sys

import cv2
import numpy as np
from scipy.ndimage import gaussian_filter, gaussian_filter1d

from erode import erode, flow, sized
from river import along, near
from water import water
from wild import A, fbm, filled, kept, line, over, slope, smooth, warped
from wilds import CREDIT, Land

LAND, POINTS = 2560.0, 2049
STEP, m = LAND / (POINTS - 1), POINTS // 2
OUTLET = line([(-120, 150), (-128, 96), (-110, 40), (-135, -30), (-118, -110), (-150, -210), (-130, -330), (-175, -470), (-150, -640), (-200, -850), (-190, -1100), (-220, -1500)], 1.0)


def land():
    n = 513
    y, x = np.mgrid[0:n, 0:n] / (n - 1) * LAND - LAND / 2
    y = -y
    q, q2 = fbm(n, LAND, 800, 1), fbm(n, LAND, 260, 2)
    u, v = (x - 20) / 1.35, y - 330
    r = np.hypot(u, v) + 45 * fbm(n, LAND, 330, 3) + 16 * fbm(n, LAND, 90, 4)
    south = smooth(-.15, -.85, v / np.maximum(np.hypot(u, v), 1))
    walls = 330 * smooth(250, 760, r) * (1 + .22 * q) + 90 * smooth(200, 420, r) + 60 * q2 * smooth(300, 600, r)
    edge = 7 + 10 * smooth(240, 420, r) + 9 * q2 - 420 * smooth(430, 1500, -v + 130 * q + 60 * q2)
    h = walls * (1 - south) + edge * south
    hard = np.ones(400)
    hard[np.random.default_rng(8).random(400) < .3] = .22
    dip = 30 * fbm(n, LAND, 700, 5) + .18 * x - .1 * y
    for points, many, creep in ((513, 26, 2.5), (1025, 12, 1.6), (2049, 4, .5)):
        h = sized(h, points) if points > n else h
        h += (2.6 if points < 2049 else .25) * fbm(points, LAND, 7000 / points, points)
        h, _ = erode(h, LAND, many, soft=.02, power=.44, creep=creep, repose=1.5, layers=hard, low=-600, thick=3.4, dip=sized(dip, points))
    h, dip = warped(h, LAND, 20, 260, 35, sized(dip, POINTS))
    y, x = np.mgrid[0:POINTS, 0:POINTS] / (POINTS - 1) * LAND - LAND / 2
    y = -y
    noise = lambda widest, seed, *more: fbm(POINTS, LAND, widest, seed, *more)
    u, v = (x - 20) / 1.35, y - 330
    r = np.hypot(u, v) + 45 * sized(fbm(n, LAND, 330, 3), POINTS) + 16 * sized(fbm(n, LAND, 90, 4), POINTS) + 5 * noise(30, 20)
    # Its bed: a shelf of stones, then steep and deep; round it a gentle shore, and slopes of stones below the walls.
    shelf = 205
    bed = -.055 * np.maximum(shelf - r, 0) - 25 * smooth(shelf - 22, shelf - 130, r)
    shore = .35 + .050 * np.maximum(r - shelf, 0) + .9 * smooth(0, 1.4, noise(26, 21)) * smooth(shelf + 4, shelf + 30, r) + .35 * noise(10, 22) * smooth(shelf + 3, shelf + 20, r)
    basin = np.where(r < shelf, bed, 0) + np.where(r >= shelf, shore, .35 * smooth(shelf - 9, shelf, r))
    t = smooth(shelf + 22, shelf + 120, r + 15 * noise(60, 23))
    south = smooth(-.15, -.6, v / np.maximum(np.hypot(u, v), 1))
    talus = np.maximum(basin, .62 * (r - shelf - 75) + 2)                        # stones that fell from the walls lie at 32 degrees
    talus = np.minimum(np.maximum(h, 1.5), talus + 90 * smooth(330, 420, r))
    h = basin * (1 - t) + np.where(south > .3, np.maximum(h, -900), talus) * t
    d, s = near(OUTLET, x, y, 60)
    total = along(OUTLET)
    under = np.array([h[int(np.clip((LAND / 2 - b) / STEP, 0, POINTS - 1)), int(np.clip((a + LAND / 2) / STEP, 0, POINTS - 1))] for a, b in OUTLET])
    run = np.minimum.accumulate(gaussian_filter1d(np.minimum(under - .9, 0), 6, mode="nearest"))
    run = np.minimum(run, -.0016 * total)
    top = np.interp(s, total, run).astype(np.float32)
    k = smooth(60, 16, d)
    h = h * (1 - k) + np.minimum(h, top + .3 + .30 * np.maximum(d - 2.5, 0) ** 1.15) * k
    cut = .55 * smooth(3.4, 1.0, d + .6 * noise(8, 31)) * (r > shelf - 14)
    h = np.where(cut > .02, np.minimum(h, top + .28 - 1.5 * cut), h)
    h = filled(h, LAND, free=(cut > .02) | (r < shelf + 8))
    h += .07 * noise(6, 52, 2.5) * (r > shelf)
    pad = smooth(48, 20, np.hypot(x, y))
    h = h * (1 - pad) + pad * np.maximum(h[m - 11:m + 12, m - 11:m + 12].mean(), 2.5)
    return h, dip, r, d, s, top, flow(h, LAND, 8)


if __name__ == "__main__":
    h, dip, r, d, s, top, area = kept("lake", land)          # the lake lies at 0
    L = Land("lake", h, LAND)
    noise, x, y = L.noise, L.x, L.y
    lake = (h < 0) & (r < 230)
    small = np.where((d < 7) & ~lake & (r > 196), top - h, 0).clip(0)
    wet = np.log10(area + 1)
    d_ = np.gradient(gaussian_filter(h, 4), STEP)
    north = smooth(-.05, .6, d_[0])
    cliff = smooth(47, 55, L.steep + 3 * noise(18, 62))
    rock = np.clip(smooth(.4, .9, .95 * smooth(39, 48, L.steep) + .32 * noise(24, 63, 0, .65) + .35 * smooth(.9, 1.7, noise(70, 64))), 0, 1)
    scree = smooth(25, 30, L.steep) * smooth(44, 39, L.steep) * smooth(-.9, .3, noise(55, 65) + .5 * L.wide_low + .4) * (1 - rock)
    shore = smooth(14, 3, abs(r - 205)) * (r < 222)
    turf = np.clip(.72 + .33 * noise(40, 66) + .15 * noise(9, 67) - .5 * smooth(18, 30, L.steep), 0, 1) * (1 - rock) * (1 - scree) * (1 - shore)
    snow = smooth(.30, .55, .6 * smooth(.2, 2.6, L.wide_low) + .5 * smooth(0, .8, L.low) + .45 * north - .52 + .25 * noise(60, 68) + .28 * smooth(120, 330, h)) * smooth(52, 42, L.steep) * smooth(18, 50, h)
    gully = smooth(3.9, 4.7, wet) * smooth(8, 18, L.steep) * smooth(.05, .3, L.low)

    earth = A([.155, .125, .092]) * np.exp(.14 * noise(40, 70) + .08 * noise(6, 71))[..., None]
    grass = over(np.broadcast_to(A([.125, .150, .052]), h.shape + (3,)), A([.235, .205, .105]), smooth(-.4, 1.4, noise(60, 72) + .6 * noise(12, 73) + .004 * h)) * np.exp(.11 * noise(10, 74))[..., None]
    stone = A([.315, .300, .275]) * np.exp(.14 * noise(30, 76) + .15 * noise(4, 77) + .16 * np.sin(6.28 * (h - dip) / 3.4))[..., None]
    stone = over(stone, A([.21, .195, .175]), .6 * smooth(.2, 1.2, noise(110, 78)))
    grit = A([.300, .285, .258]) * np.exp(.10 * noise(20, 79) + .09 * noise(5, 80))[..., None]
    L.lay(earth, 1, "scree_fine", .10)
    L.lay(grass, .93 * turf, "turf_stony", .08)
    L.lay(grass * A([.9, 1.05, .8]), .9 * turf * smooth(.0, .9, L.wide_low + .5 * noise(50, 81)) * smooth(14, 7, L.steep), "meadow_flowers", .06)
    L.lay(grit, scree, "scree", .12)
    L.lay(stone, rock, "rock_broken", .13, sharp=True)
    L.lay(stone * .9, cliff, None, .13)
    L.lay(grit * .85, np.maximum(.7 * gully, shore), "river_stones", .12)
    L.lay(grit * A([.55, .55, .48]), smooth(.25, .05, h) * (r < 240), "river_stones", .12)
    L.lay(grit * .6, smooth(4.5, 2.5, d) * (r > 200), "river_stones", .12)
    L.lay(A([.72, .74, .76]) * np.exp(.04 * noise(9, 82) - .10 * smooth(.2, 1.4, noise(25, 83)))[..., None], snow, "snow_old", .02, sharp=True)
    L.lay(grit * A([.36, .37, .31]) * np.exp(-.25 * smooth(0, 6, -h))[..., None], lake, "river_stones", .12)
    print("land", L.h.min().round(1), L.h.max().round(1), *(f"{k} {v.mean():.3f}" for k, v in dict(turf=turf, rock=rock, scree=scree, snow=snow, cliff=cliff, lake=lake).items()), "deepest", -h[lake].min().round(1), "brook", small.max().round(1))
    L.paint()
    L.stones(((230000, (.24 * scree + .10 * rock + .10 * shore + .02 * turf) * (1 - snow), .22, .9), (42000, (.20 * scree + .10 * rock + .05 * turf + .12 * shore) * (1 - snow), .8, 3.2), (2500, .35 * scree * smooth(330, 250, r) + .05 * turf, 2.5, 6.5)),
             [(.32, .305, .28), (.24, .225, .205), (.37, .355, .33)])
    L.grow((("rowan", 4, .15), ("greek_juniper", 1.5, .55), ("nordmann_fir", 9, .5 * smooth(-60, -170, h)), ("scots_pine", 8, .35 * smooth(-40, -130, h))),
           np.clip(.05 * turf + .8 * smooth(-60, -190, h) * smooth(-.4, .8, noise(90, 84)), 0, 1) * (1 - cliff) * (1 - scree) * (h > .8 - 900 * (h < -5)), 60000)
    if "look" in sys.argv:
        L.seen(sys.argv[-1], (np.where(lake, -h, small), (.36, .10, .06)), (-100, 130))
    L.write(dust=False)

    water("lake_water", np.where(r < 235, h, 99) - L.zero, LAND, -L.zero, CREDIT, colour=(.008, .032, .040), clear=14, fetch=450, fine=3, reach=420, middle=(20, 330))
    mine = (d < 9) & (r > 190)
    t = np.gradient(gaussian_filter1d(OUTLET, 10, axis=0), axis=0)
    t /= np.linalg.norm(t, axis=1, keepdims=True)
    at = np.clip(s.astype(int), 0, len(t) - 1)
    fall_ = np.interp(s, along(OUTLET), np.clip(-np.gradient(gaussian_filter1d(np.interp(along(OUTLET), np.sort(s[mine]), top[mine][np.argsort(s[mine])]), 4)), 0, 1))
    fast = np.clip(.6 + 9 * fall_, 0, 3.2) * mine
    water("lake_brook", np.where(mine, L.h, 99), LAND, 0, CREDIT, colour=(.015, .040, .038), clear=5, fetch=10, flow=(t[at, 0] * fast, t[at, 1] * fast), white=np.clip(smooth(.04, .30, fall_) * .8, 0, 1), fine=1.5, reach=560, middle=(-140, -260), surface=np.float32(top - L.zero))
    L.world((40.83, 41.16, 2950), season=7.3, hills=(520, 93, 420), more=("lake_water", "lake_brook"))

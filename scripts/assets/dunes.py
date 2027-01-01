#!/usr/bin/env python3
"""Builds the world `dunes`: a sea of sand whose dunes the wind itself piled up here, grain by grain, with flats of gravel and dry clay between them.
Run library.py, surfaces.py and trees.py first."""
import sys

import cv2
import numpy as np
from scipy.ndimage import gaussian_filter

from erode import erode, sized
from wild import A, fbm, kept, over, smooth, warped
from wilds import CREDIT, Land

LAND, POINTS = 2560.0, 2049


def piled(n, cell, rounds, seed=3, slab=.7):
    """Sand that the wind carries towards +x, after Werner: slabs hop on, stay more often on sand than on bare ground, always in the lee of a dune, and slide where it is steeper than 33 degrees."""
    rng = np.random.default_rng(seed)
    h = (8.5 * (1 + .5 * gaussian_filter(rng.normal(size=(n, n)), 12, mode="wrap") * 40) + rng.random((n, n)) * slab).clip(0)
    h = np.round(h / slab) * slab
    lee, steep = np.arange(n) * cell * np.tan(np.radians(15)), cell * np.tan(np.radians(33))
    rows, cols = np.mgrid[0:n, 0:n]
    for _ in range(rounds):
        high = h + lee
        before = np.maximum.accumulate(np.concatenate([high - lee[-1] - lee[1], high], 1), 1)[:, n:]        # the land goes on round its edge
        shade = before > high + 1e-3
        go = (rng.random((n, n)) < .15) & ~shade & (h > slab * .5)
        r, c = rows[go], cols[go]
        np.subtract.at(h, (r, c), slab)
        while len(r):
            c = (c + 3) % n
            r = (r + (rng.random(len(r)) < .15) * rng.choice((-1, 1), len(r))) % n
            stay = shade[r, c] | (rng.random(len(c)) < np.where(h[r, c] > slab * .5, .6, .3))
            np.add.at(h, (r[stay], c[stay]), slab)
            r, c = r[~stay], c[~stay]
        for axis, way in ((1, -1), (1, 1), (0, 1), (0, -1)) * 2:
            d = h - np.roll(h, way, axis)
            move = np.clip((d - steep) * .5, 0, None) * .7
            h += np.roll(move, -way, axis) - move
    return h


def land():
    n = 320
    sand = piled(n, LAND / n, 4200)
    soft = gaussian_filter(sand, 5, mode="wrap")
    r, c = np.unravel_index(soft.argmin(), soft.shape)                  # a flat in the middle
    sand = np.roll(sand, (n // 2 - r, n // 2 - c), (0, 1))
    sand = sized(.72 * gaussian_filter(sand, (.9, 1.0), mode="wrap"), POINTS).clip(0)
    sand = np.maximum(sand - .35, 0) 
    sand, = warped(sand, LAND, 14, 190, 7)
    ground = 7 * fbm(POINTS, LAND, 1100, 5) + .5 * fbm(POINTS, LAND, 90, 6)
    sand = sand.clip(0)
    # What is high moves on faster than what is low, until the lee side lies as steep as sand can, below an edge as sharp as a knife.
    h = sand
    for _ in range(9):
        y, x = np.mgrid[0:POINTS, 0:POINTS].astype(np.float32)
        for _ in range(3):
            h = cv2.remap(h, x - 1.1 * np.clip(h, 0, 30) / 10, y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        h, _ = erode(h, LAND, 5, soft=0, creep=.0, repose=.63)
    for points, many in ((513, 120), (1025, 240), (2049, 40)):             # and it slides until nothing is steeper
        h, _ = erode(sized(h, points), LAND, many, soft=0, creep=.0, repose=.53)
    h = gaussian_filter(h, .8)
    sand = np.maximum(h, 0)
    wavy = smooth(.3, 2, sand)
    h = ground + sand + (.16 * fbm(POINTS, LAND, 24, 8, 3) + .2 * fbm(POINTS, LAND, 70, 9, 20)) * wavy
    m = POINTS // 2
    y, x = np.mgrid[0:POINTS, 0:POINTS] / (POINTS - 1) * LAND - LAND / 2
    pad = smooth(50, 20, np.hypot(x, y))
    return h * (1 - pad) + pad * h[m - 8:m + 9, m - 8:m + 9].mean(), sand


if __name__ == "__main__":
    h, sand = kept("dunes", land)
    L = Land("dunes", h, LAND)
    noise = L.noise
    dx = np.gradient(gaussian_filter(h, 1), L.step)
    lee = smooth(24, 30, L.steep) * (dx[1] < 0)
    flat = smooth(.9, .2, sand + .25 * noise(30, 60))
    clay = flat * smooth(.3, .9, noise(160, 61) + .5 * L.wide_low)
    tone = np.exp(.05 * noise(220, 62) + .03 * noise(40, 63))[..., None]
    grains = over(np.broadcast_to(A([.520, .365, .205]), h.shape + (3,)), A([.560, .425, .265]), smooth(-.8, 1.2, noise(300, 64) + .4 * noise(60, 65))) * tone
    L.lay(grains, 1, "sand_wind", .025)
    L.lay(grains * A([.93, .90, .86]), .8 * smooth(.1, 1.2, L.low + .3 * noise(20, 66)), "", .025)            # coarse, dark grains gather in the troughs
    L.lay(grains * 1.04, lee, "", .012)
    L.lay(A([.375, .290, .195]) * np.exp(.10 * noise(25, 67) + .07 * noise(5, 68))[..., None], .9 * flat, "gravel", .09)
    L.lay(A([.505, .430, .325]) * np.exp(.05 * noise(18, 69))[..., None], clay, "playa", .03)
    L.lay(grains, .8 * flat * smooth(.7, 1.3, noise(60, 70, 2) + .25 * noise(7, 71)), "sand_wind", .03)
    print("land", L.h.min().round(1), L.h.max().round(1), "steepest", L.steep.max().round(), *(f"{k} {v.mean():.3f}" for k, v in dict(lee=lee, flat=flat, clay=clay).items()))
    L.paint()
    L.stones(((60000, .25 * flat * (1 - clay), .15, .5), (3000, .2 * flat, .5, 1.6)), [(.25, .185, .125), (.33, .26, .18)])
    L.grow((("oleaster", 2.2, .6), ("kermes_oak", 1.1, .4)), flat * smooth(.2, 1.2, noise(90, 72) + .5 * L.wide_low) * .12, 50000)
    if "look" in sys.argv:
        L.seen(sys.argv[-1])
    L.write(rocks=(("aerial_rocks_02", 14, 0), ("aerial_rocks_02", 9, 80)))
    L.world((29.20, 26.90, 340), season=9.6, dry=1.0, hills=(60, 101, 45))

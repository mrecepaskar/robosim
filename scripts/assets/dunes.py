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
    h = (26.0 * (1 + .45 * gaussian_filter(rng.normal(size=(n, n)), 12, mode="wrap") * 36) + rng.random((n, n)) * slab).clip(4.0)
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
    sand = sized(.62 * gaussian_filter(sand, (1.1, 1.2), mode="wrap"), POINTS).clip(0)
    sand, = warped(sand, LAND, 14, 210, 7)
    # Broad gentle megadune (draa) waves so dunes stretch continuously to the horizon without exceeding 33 deg angle of repose.
    y, x = np.mgrid[0:POINTS, 0:POINTS] / (POINTS - 1) * LAND - LAND / 2
    draa = 5.5 * (0.5 + 0.5 * np.sin((x + 110.0 * fbm(POINTS, LAND, 650, 11)) / 92.0))
    draa += 3.0 * (0.5 + 0.5 * np.sin((x * 0.85 + y * 0.52 + 80.0 * fbm(POINTS, LAND, 420, 12)) / 62.0))
    sand = (sand + draa).clip(0)
    ground = 5 * fbm(POINTS, LAND, 1100, 5) + .3 * fbm(POINTS, LAND, 90, 6)
    # Wind-shear slip faces capped cleanly at <=32 deg angle of repose so zero rock steepness ever triggers.
    h = sand.astype(np.float32)
    for _ in range(4):
        yg, xg = np.mgrid[0:POINTS, 0:POINTS].astype(np.float32)
        for _ in range(2):
            h = cv2.remap(h, xg - .6 * np.clip(h, 0, 20) / 10, yg, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        h, _ = erode(h, LAND, 12, soft=0, creep=.0, repose=.54)
    for points, many in ((513, 200), (1025, 320), (2049, 160)):
        h, _ = erode(sized(h, points), LAND, many, soft=0, creep=.0, repose=.48)
    h = gaussian_filter(h, 1.4)
    sand = np.maximum(h, 0)
    wavy = smooth(.3, 2, sand)
    h = ground + sand + (.18 * fbm(POINTS, LAND, 24, 8, 3) + .24 * fbm(POINTS, LAND, 70, 9, 20)) * wavy
    m = POINTS // 2
    pad = smooth(36, 14, np.hypot(x, y))
    return h * (1 - pad) + pad * h[m - 6:m + 7, m - 6:m + 7].mean(), sand


if __name__ == "__main__":
    h, sand = kept("dunes", land)
    L = Land("dunes", h, LAND)
    noise = L.noise
    dx = np.gradient(gaussian_filter(h, 1), L.step)
    lee = smooth(22, 29, L.steep) * (dx[1] < 0)
    tone = np.exp(.06 * noise(240, 62) + .035 * noise(45, 63))[..., None]
    grains = over(np.broadcast_to(A([.515, .355, .195]), h.shape + (3,)), A([.565, .420, .255]), smooth(-.8, 1.2, noise(300, 64) + .4 * noise(60, 65))) * tone
    L.lay(grains, 1, "sand_wind", .028)
    L.lay(grains * A([.90, .86, .81]), .85 * smooth(.08, 1.1, L.low + .25 * L.wide_low + .3 * noise(20, 66)), "sand", .028)  # coarse, darker sand in troughs
    L.lay(grains * 1.05, lee, "sand_wind", .012)
    print("land", L.h.min().round(1), L.h.max().round(1), "steepest", L.steep.max().round(), f"lee {lee.mean():.3f}")
    L.paint()
    # Continuous sand sea: no bare gravel flats or scattered stones breaking the erg.
    if "look" in sys.argv:
        L.seen(sys.argv[-1])
    L.write(rocks=(("aerial_rocks_02", 14, 0), ("aerial_rocks_02", 9, 80)))
    L.world((29.20, 26.90, 340), season=9.6, dry=1.0, hills=(60, 101, 45))

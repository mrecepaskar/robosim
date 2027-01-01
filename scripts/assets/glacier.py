#!/usr/bin/env python3
"""Builds the world `glacier`: high mountains in snow, a glacier that flows down between them with its crevasses and bands of stones, drifts that the wind carved, and bare rock where it is too steep.
Run library.py and surfaces.py first."""
import sys

import cv2
import numpy as np
from scipy.ndimage import gaussian_filter

from erode import erode, sized
from river import near
from wild import A, fbm, kept, line, over, smooth, warped
from wilds import CREDIT, Land

LAND, POINTS = 2560.0, 2049
ICE = line([(-1100, 1500), (-900, 1050), (-560, 760), (-330, 430), (-60, 200), (40, -60), (200, -330), (250, -620), (420, -900), (430, -1500)], 3.0)


def land():
    n = 513
    y, x = np.mgrid[0:n, 0:n] / (n - 1) * LAND - LAND / 2
    y = -y
    off, down = near(ICE, x, y, 2600)
    q = fbm(n, LAND, 520, 1)
    h = .16 * (1900 - down) + 430 * smooth(190, 900, off + 90 * q) + 75 * fbm(n, LAND, 420, 2) * smooth(160, 420, off)
    hard = np.ones(600)
    hard[np.random.default_rng(4).random(600) < .3] = .3
    dip = 40 * fbm(n, LAND, 800, 3) + .25 * x
    for points, many, creep in ((513, 34, 1.5), (1025, 16, .7), (2049, 6, .15)):
        h = sized(h, points) if points > n else h
        h += (2.2 if points < 2049 else .35) * fbm(points, LAND, 7000 / points, points)
        h, _ = erode(h, LAND, many, soft=.021, power=.44, creep=creep, repose=1.25, layers=hard, low=-500, thick=4.5, dip=sized(dip, points))
    h, dip = warped(h, LAND, 20, 260, 35, sized(dip, POINTS))
    y, x = np.mgrid[0:POINTS, 0:POINTS] / (POINTS - 1) * LAND - LAND / 2
    y = -y
    off, down = near(ICE, x, y, 420)
    wide = 165 + 22 * fbm(POINTS, LAND, 300, 5)
    ice = .16 * (1900 - down) + 9 - 11 * (np.clip(off / wide, 0, 1.3)) ** 2.5 + 5 * np.sin(down / 210) + .8 * fbm(POINTS, LAND, 60, 6)
    t = smooth(1.12, .88, off / wide)
    h = h * (1 - t) + ice * t
    return h, dip, off / wide, down


def crevasses(off, down, L):
    """Cracks across the ice, bent downhill towards its middle, in fields where it runs over steps."""
    bend = down + 60 * off ** 2 + 7 * L.noise(170, 30) + 1.3 * L.noise(18, 31)
    field = smooth(.1, .8, np.sin(down / 210 + .9) + .4 * L.noise(150, 32)) * smooth(1.0, .75, off)
    each = bend / 21
    gone = np.random.default_rng(9).random(400)[np.floor(each).astype(int) % 400]
    wide = .13 * field * (.4 + gone) * smooth(-.9, .2, L.noise(45, 33) + gone - .5)
    wide = np.maximum(wide, 1e-4)
    return smooth(wide, wide * .55, abs(each % 1 - .5)) * (wide > .025), field


if __name__ == "__main__":
    h, dip, off, down = kept("glacier", land)
    L = Land("glacier", h, LAND)
    noise, x, y = L.noise, L.x, L.y
    ice = smooth(1.04, .96, off)
    crack, field = crevasses(off, down, L)
    crack *= smooth(40, 70, np.hypot(x, y))
    h = h - 6 * crack
    # Drifts: ridges along the west wind, steep on one side.
    wind = .22 * np.abs(fbm(POINTS, LAND, 46, 40, 2, .6)) + .10 * fbm(POINTS, LAND, 13, 41, 1.5)
    even = smooth(38, 25, L.steep)
    h = h + wind * even * smooth(40, 70, np.hypot(x, y))
    m = POINTS // 2
    pad = smooth(75, 9, np.hypot(x, y))
    h = h * (1 - pad) + pad * h[m, m]
    L = Land("glacier", h, LAND)
    d = np.gradient(gaussian_filter(h, 3), L.step)
    sunny = smooth(-.1, .7, -d[0])
    cliff = smooth(50, 58, L.steep + 3 * noise(18, 62)) * (1 - ice)
    rock = np.clip(smooth(.45, .8, .95 * smooth(36, 49, L.steep) + .28 * noise(22, 63, 0, .65) + .22 * sunny - .25 * L.low), 0, 1) * (1 - ice)
    blue = ice * np.clip(.75 * field * smooth(-.4, .8, noise(50, 64)) + .5 * smooth(.3, 1.2, noise(90, 65)), 0, 1) * (1 - .6 * smooth(0, .3, L.low))
    band = ice * np.exp(-((off - .42 - .05 * noise(200, 66)) / .055) ** 2) + ice * smooth(.84, .97, off + .05 * noise(40, 67))          # stones that it carries
    snow = A([.865, .880, .905]) * np.exp(.030 * noise(60, 70) + .020 * noise(9, 71) - .07 * smooth(.02, .25, L.low - .1))[..., None]
    stone = A([.235, .222, .205]) * np.exp(.14 * noise(30, 76) + .16 * noise(4, 77) + .15 * np.sin(6.28 * (h - dip) / 4.5))[..., None]
    L.lay(snow, 1, "snow_wind", .012)
    L.lay(A([.50, .625, .690]) * np.exp(.07 * noise(14, 78) + .05 * noise(4, 79))[..., None], .85 * blue, "ice", .03)
    L.lay(A([.215, .205, .190]) * np.exp(.13 * noise(6, 80))[..., None], .9 * smooth(.35, .75, band * (1 + .45 * noise(10, 81, 1.0, .7))), "scree", .12, sharp=True)
    L.lay(stone, rock, "rock_broken", .13, sharp=True)
    L.lay(stone * .95, cliff, None, .13)
    deep = np.clip(1.6 * gaussian_filter(crack, 1.3), 0, 1)                     # its walls are blue: light has gone a long way through the ice there
    L.lay(over(np.broadcast_to(A([.34, .58, .70]), h.shape + (3,)), A([.045, .190, .300]), crack), deep, "ice", .03)
    print("land", L.h.min().round(1), L.h.max().round(1), *(f"{k} {v.mean():.3f}" for k, v in dict(rock=rock, cliff=cliff, ice=ice, crack=crack, blue=blue).items()))
    L.paint()
    L.stones(((120000, .35 * smooth(.3, .7, band) + .06 * rock, .25, 1.2), (30000, .25 * smooth(.3, .7, band) + .05 * rock, .9, 4.5)), [(.235, .222, .205), (.30, .285, .262)])
    if "look" in sys.argv:
        L.seen(sys.argv[-1])
    L.write()
    L.world((40.84, 41.13, 3180), season=3.2, hills=(700, 107, 620))

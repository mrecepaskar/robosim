#!/usr/bin/env python3
"""Builds the world `volcano`: a cone of black cinders with its crater, streams of broken lava that ran from its foot, moss where they are old, and rust-red and yellow ground at the vents.
Run library.py, surfaces.py and trees.py first."""
import sys

import numpy as np
from scipy.ndimage import gaussian_filter

from erode import erode, flow, sized
from river import near
from wild import A, fbm, kept, line, over, smooth, warped
from wilds import CREDIT, Land

LAND, POINTS = 2560.0, 2049
CONE, SMALL = (330, 480), (-620, 690)
FLOWS = ((line([(270, 30), (250, -60), (160, -230), (190, -420), (60, -640), (110, -900), (-20, -1400)]), 165, 10.0), (line([(570, 110), (620, 10), (700, -90), (760, -330), (940, -520), (1010, -800), (1400, -1100)]), 115, 7.0),
         (line([(-530, 440), (-490, 330), (-380, 190), (-420, 10), (-330, -180), (-420, -380), (-360, -700), (-520, -1400)]), 140, 6.0))


def land():
    y, x = np.mgrid[0:POINTS, 0:POINTS] / (POINTS - 1) * LAND - LAND / 2
    y = -y
    noise = lambda widest, seed, *more: fbm(POINTS, LAND, widest, seed, *more)
    h = .035 * y + 14 * noise(700, 1) + 5 * noise(210, 2) + 1.2 * noise(60, 3)
    for (a, b), foot, high, mouth, deep, seed in ((CONE, 430, 215, 78, 70, 4), (SMALL, 230, 105, 42, 34, 5)):
        r = np.hypot(x - a, y - b) * (1 + .05 * noise(260, seed)) + 5 * noise(50, seed + 5)
        slope_ = np.clip((foot - r) / (foot - mouth), 0, 1)
        cone = high * (slope_ ** 1.12) * (1 + .10 * np.sin(np.arctan2(y - b, x - a) + 1.1))
        bowl = (high - deep) + deep * np.clip(r / mouth, 0, 1) ** 1.7
        cone = np.where(r < mouth, np.minimum(bowl, high * 1.1), cone)
        h = h * (1 - .7 * smooth(0, .3, slope_)) + .7 * smooth(0, .3, slope_) * (.035 * b) + cone
    h, _ = erode(h, LAND, 7, soft=.010, power=.42, creep=.35, repose=.66, low=-100)            # cinders lie at 33 degrees; rain draws gullies
    lava, age = np.zeros_like(h), np.zeros_like(h)
    for i, (way, wide, thick) in enumerate(FLOWS):
        off, down = near(way, x, y, 330)
        reach = wide * (.45 + .8 * smooth(0, 600, down)) + 26 * noise(130, 20 + i) + 9 * noise(30, 30 + i)
        on = smooth(0, 9, reach - off)
        # Ridges that the skin of the stream folded up, bent downhill; levees at its sides.
        fold = np.sin((down + .35 * off ** 2 / wide + 11 * noise(60, 40 + i)) / 3.6)
        body = thick * (.55 + .45 * smooth(0, 40, reach - off)) + 1.6 * np.exp(-((reach - off - 13) / 8) ** 2) + .55 * fold * smooth(10, 40, reach - off)
        new = on > lava
        h = np.maximum(h, h + body * on * (1 - .6 * lava))
        age = np.where(new, i, age)
        lava = np.maximum(lava, on)
    rough = np.abs(noise(16, 50, 1.3, .75)) * 1.5 + .5 * noise(5, 51, 1.3, .8)
    h = h + lava * rough
    h, lava, age = warped(h, LAND, 5, 80, 35, lava, age)
    m = POINTS // 2
    pad = smooth(50, 22, np.hypot(x, y))
    return h * (1 - pad) + pad * np.median(h[m - 9:m + 10, m - 9:m + 10]), lava * (1 - pad), age, flow(h, LAND, 6)


if __name__ == "__main__":
    h, lava, age, area = kept("volcano", land)
    L = Land("volcano", h, LAND)
    noise, x, y = L.noise, L.x, L.y
    lava = smooth(.3, .7, lava)
    old = smooth(1.4, 1.9, age)                                                  # the western stream is some thousand years older
    cones = np.maximum(smooth(460, 370, np.hypot(x - CONE[0], y - CONE[1])), smooth(255, 195, np.hypot(x - SMALL[0], y - SMALL[1])))
    vent = np.maximum(smooth(95, 60, abs(np.hypot(x - CONE[0], y - CONE[1]) - 15)), smooth(55, 30, np.hypot(x - SMALL[0], y - SMALL[1])))
    cinder = cones * (1 - lava)
    moss = lava * np.clip(smooth(.0, .9, noise(45, 60) + .5 * noise(9, 61) + 1.6 * old - .6 - 1.2 * L.low - 1.2 * smooth(36, 52, L.steep)), 0, 1)
    plain = (1 - cones) * (1 - lava)
    far = smooth(150, 900, np.minimum(np.hypot(x - CONE[0], y - CONE[1]) - 330, np.hypot(x - SMALL[0], y - SMALL[1])))             # the ash lies deep near the cones, further away grass has come through
    grass = plain * np.clip(1.15 * far + .22 * noise(160, 62) + .20 * noise(28, 63) + .18 * noise(5, 79) + .35 * L.wide_low, 0, 1)
    ash = A([.062, .058, .056]) * np.exp(.13 * noise(40, 64) + .07 * noise(6, 65))[..., None]
    L.lay(ash, 1, "scree_fine", .10)
    L.lay(A([.150, .122, .085]) * np.exp(.10 * noise(25, 66))[..., None], .7 * plain * smooth(-.2, .6, far + .3 * noise(40, 58)), "scree_fine", .10)
    L.lay(over(np.broadcast_to(A([.215, .200, .098]), h.shape + (3,)), A([.130, .150, .058]), smooth(-.8, 1.8, noise(90, 67) + .5 * noise(12, 59))), .88 * grass, "steppe_green", .08)
    L.lay(A([.066, .057, .053]) * np.exp(.10 * noise(60, 68) + .08 * noise(5, 69))[..., None], cinder, "scree_fine", .10)
    red = np.clip(vent * smooth(-.6, .6, noise(30, 70)) + .5 * cinder * smooth(.9, 1.6, noise(110, 71)), 0, 1)
    L.lay(A([.215, .078, .045]) * np.exp(.14 * noise(8, 72))[..., None], .9 * red, "scree_fine", .11)
    L.lay(A([.420, .360, .165]), vent * smooth(.7, 1.3, noise(22, 73) + .4 * noise(6, 74)) * .8, "clay_crust", .07)          # sulphur
    rough = A([.040, .038, .038]) * np.exp(.20 * noise(12, 75) + .22 * noise(3, 76) - .5 * smooth(0, .5, L.low))[..., None]
    L.lay(rough, lava, "lava", .16, sharp=True)
    L.lay(over(np.broadcast_to(A([.150, .165, .072]), h.shape + (3,)), A([.215, .215, .120]), smooth(-.4, 1.2, noise(18, 77))) * np.exp(.10 * noise(4, 78))[..., None], .92 * moss, "moss", .10)
    L.lay(L.colour, smooth(50, 58, L.steep), None, .14)
    print("land", L.h.min().round(1), L.h.max().round(1), *(f"{k} {v.mean():.3f}" for k, v in dict(lava=lava, moss=moss, cinder=cinder, grass=grass, red=red).items()))
    L.paint()
    L.stones(((170000, .28 * lava + .03 * plain, .25, 1.2), (40000, .22 * lava + .03 * cinder, .9, 3.6)), [(.048, .045, .045), (.080, .066, .060)])
    L.grow((("greek_juniper", 1.8, .5), ("birch", 4, .35), ("oleaster", 2.5, .3)), np.clip(.10 * grass + .05 * moss * old, 0, 1), 60000)
    if "look" in sys.argv:
        L.seen(sys.argv[-1], at=(100, 200))
    L.write(dust=False, rocks=(("aerial_rocks_02", 14, 0), ("aerial_rocks_02", 9, 72)))
    L.world((38.58, 28.53, 760), season=5.6, hills=(120, 109, 90))

#!/usr/bin/env python3
"""Builds the world `canyon`: a river that cut deep into a plateau of layered rock, with walls that stand in steps, blocks that broke off them, and a green strip along the water.
Run library.py, surfaces.py and trees.py first."""
import sys

import numpy as np
from scipy.ndimage import gaussian_filter1d

from erode import erode, flow, sized
from river import along, near
from water import water
from wild import A, bands, fbm, filled, kept, line, over, smooth, warped
from wilds import CREDIT, Land

LAND, POINTS = 2560.0, 2049
WAY = line([(-1700, 330), (-1280, 250), (-1050, 60), (-800, -60), (-640, -260), (-400, -330), (-210, -200), (-130, -20), (60, 95), (270, 40), (390, -150), (560, -290), (800, -230), (930, -40), (1120, 90), (1300, 60), (1700, 160)], 2.0)
DEEP = 155.0


def land():
    n = 513
    y, x = np.mgrid[0:n, 0:n] / (n - 1) * LAND - LAND / 2
    y = -y
    off, _ = near(WAY, x, y, 1800)
    q = fbm(n, LAND, 420, 1)
    gap = off + 42 * q + 20 * fbm(n, LAND, 130, 2)
    h = DEEP * smooth(16, 215, gap) ** .75 + 12 * fbm(n, LAND, 700, 3) + .018 * np.maximum(off - 200, 0)
    hard, rng = np.ones(300), np.random.default_rng(12)
    for i in range(0, 300, 7):
        hard[i:i + rng.integers(2, 5)] = .05                              # thick beds that stand as walls, soft ones between them as slopes
    dip = 5 * fbm(n, LAND, 900, 4) + .012 * x
    for points, many, creep in ((513, 34, .8), (1025, 22, .25), (2049, 11, .04)):
        h = sized(h, points) if points > n else h
        h += (1.2 if points < 2049 else .3) * fbm(points, LAND, 7000 / points, points)
        h, _ = erode(h, LAND, many, soft=.03, power=.42, creep=creep, repose=3.2, layers=hard, low=-60, thick=3.2, dip=sized(dip, points))
    h, dip = warped(h, LAND, 9, 90, 35, sized(dip, POINTS))
    y, x = np.mgrid[0:POINTS, 0:POINTS] / (POINTS - 1) * LAND - LAND / 2
    y = -y
    off, down = near(WAY, x, y, 120)
    top = (-.004 * (down - 1900)).astype(np.float32)
    n2 = fbm(POINTS, LAND, 24, 21)
    strand = top + .8 + .5 * fbm(POINTS, LAND, 50, 22) + .2 * n2 + .05 * np.maximum(off - 14, 0)
    wide = 11 + 3 * np.sin(down / 70) + 1.4 * n2
    bed = strand - (2.3 + .8 * np.sin(down / 44)) * smooth(wide * 1.25, wide * .4, off)
    bed = np.minimum(bed, np.where(off < wide * .75, top - .32, 99))          # it never falls dry
    t = smooth(24, 46, off + 9 * fbm(POINTS, LAND, 70, 23))
    h = bed * (1 - t) + np.maximum(h, strand) * t
    h = filled(h, LAND, free=off < 40)
    h += .07 * fbm(POINTS, LAND, 6, 52, 2.5)
    m = POINTS // 2
    pad = smooth(46, 18, np.hypot(x, y))
    return h * (1 - pad) + pad * np.median(h[m - 9:m + 10, m - 9:m + 10]), dip, off, down, top, flow(h, LAND, 8)


if __name__ == "__main__":
    h, dip, off, down, top, area = kept("canyon", land)
    L = Land("canyon", h, LAND)
    noise, x, y = L.noise, L.x, L.y
    deep = np.where(off < 40, top - h, 0).clip(0)
    wet = np.log10(area + 1)
    cliff = smooth(44, 52, L.steep + 2 * noise(18, 62))
    strand = smooth(44, 30, off) * smooth(4.5, 2.5, h - top) * (1 - cliff)
    rock = np.clip(smooth(.45, .9, .9 * smooth(28, 40, L.steep) + .3 * noise(24, 63, 0, .65) + .5 * smooth(1.0, 1.7, noise(80, 64))), 0, 1) * (1 - strand)
    talus = smooth(22, 28, L.steep) * smooth(42, 37, L.steep) * (1 - rock) * (1 - strand)
    layers = bands(h - dip + .8 * noise(40, 65), ((-60, [(.42, .235, .135), (.36, .185, .105), (.47, .30, .19)]), (40, [(.46, .29, .18), (.52, .385, .265), (.38, .205, .12)]), (95, [(.53, .44, .33), (.47, .33, .225), (.56, .48, .375)])), 7, thin=.5, thick=5.0)
    stone = layers * np.exp(.09 * noise(30, 66) + .11 * noise(4, 67))[..., None]
    streak = smooth(.4, 1.4, noise(9, 68) + .7 * noise(40, 69)) * cliff                                 # dark varnish that water draws down the walls
    soil = A([.335, .205, .125]) * np.exp(.10 * noise(40, 70) + .06 * noise(6, 71))[..., None]
    scrub = over(np.broadcast_to(A([.300, .255, .150]), h.shape + (3,)), A([.215, .205, .105]), smooth(-.4, 1.2, noise(50, 72) + L.wide_low * .4))
    L.lay(soil, 1, "soil_red_stony", .08)
    L.lay(scrub, .7 * smooth(.0, .9, noise(28, 73) + .6 * L.wide_low + .2) * smooth(24, 14, L.steep), "steppe", .08)
    L.lay(over(stone, soil, .35), talus, "scree", .12)
    L.lay(stone, rock, "rock_ledges", .10, sharp=True)
    L.lay(stone * (1 - .55 * streak)[..., None], cliff, None, .10)
    gravel = A([.335, .270, .205]) * np.exp(.09 * noise(8, 74))[..., None]
    L.lay(gravel, strand, "river_stones", .11)
    L.lay(A([.420, .315, .215]), strand * smooth(.2, .8, noise(26, 75)), "sand", .03)
    L.lay(A([.135, .160, .060]), .85 * strand * smooth(1.0, 1.7, h - top + .3 * noise(12, 76)) * smooth(-.3, .5, noise(34, 77)), "meadow", .09)
    L.lay(L.colour * .55, smooth(.30, .06, h - top) * (off < 42), "")
    L.lay(gravel * A([.62, .60, .52]), deep > 0, "river_stones", .11)
    print("land", L.h.min().round(1), L.h.max().round(1), "steepest", L.steep.max().round(), *(f"{k} {v.mean():.3f}" for k, v in dict(cliff=cliff, rock=rock, talus=talus, strand=strand, water=deep > 0).items()))
    L.paint()
    at_wall = smooth(50, 60, L.steep)
    L.stones(((150000, .25 * talus + .08 * rock + .08 * strand, .25, 1.1), (40000, .22 * talus + .05 * rock + .10 * strand + .05 * at_wall, .9, 3.5), (26000, .30 * at_wall + .05 * talus, 2.5, 9.0)),
             [(.43, .265, .165), (.50, .37, .255), (.36, .205, .125)], pick=lambda a, b, z: np.where(z + L.zero > 95, 1, np.where(L.rng.random(len(z)) < .35, 2, 0)))
    side = strand * smooth(.9, 1.6, h - top)
    L.grow((("white_willow", 8, .8 * side), ("white_poplar", 13, .5 * side), ("oleaster", 4, .5 * side), ("greek_juniper", 2.8, .7 * (1 - side)), ("kermes_oak", 1.6, .55 * (1 - side)), ("almond", 3.5, .12 * (1 - side))),
           np.clip(.5 * side * smooth(-.3, .5, noise(40, 78)) + .16 * smooth(0, 1.2, noise(110, 79) + .5 * L.wide_low), 0, 1) * (1 - cliff) * (L.steep < 38) * (deep <= 0), 60000)
    if "look" in sys.argv:
        L.seen(sys.argv[-1], (deep, (.45, .22, .32)), (0, 0))
    L.write()
    t = np.gradient(gaussian_filter1d(WAY, 12, axis=0), axis=0)
    t /= np.linalg.norm(t, axis=1, keepdims=True)
    at = np.clip((down / along(WAY)[-1] * (len(WAY) - 1)).astype(int), 0, len(WAY) - 1)
    rapid = smooth(.45, .95, np.cos(down / 44))
    fast = (.5 + 1.6 * smooth(.1, 1.3, deep) + 1.0 * rapid) * (off < 42)
    water("canyon_water", np.where(off < 42, L.h, 99), LAND, 0, CREDIT, colour=(.030, .055, .038), clear=2.2, fetch=40, flow=(t[at, 0] * fast, t[at, 1] * fast),
          white=.7 * rapid * smooth(1.9, .8, deep) * smooth(.15, .45, deep) * smooth(-.6, .6, noise(9, 84, 1.0)), fine=2.5, reach=1300, surface=np.float32(top - L.zero))
    L.world((38.62, 38.45, 980), season=8.2, dry=.9, hills=(90, 103, 60), more=("canyon_water",))

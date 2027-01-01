#!/usr/bin/env python3
"""Builds the world `river`: a mountain river between banks of gravel in a green valley, and a brook that rises from a spring, falls over a cliff and runs to it.
Run library.py, surfaces.py and trees.py first."""
import sys

import cv2
import numpy as np
from scipy.ndimage import gaussian_filter, gaussian_filter1d, maximum_filter
from scipy.spatial import cKDTree

from erode import erode, flow, sized
from water import fall, water
from wild import A, fbm, filled, hollow, kept, line, over, slope, smooth, warped
from wilds import CREDIT, Land

LAND, POINTS = 2560.0, 2049
STEP, m = LAND / (POINTS - 1), POINTS // 2
MAIN = line([(-1700, -330), (-1250, -250), (-980, -90), (-760, -170), (-560, -60), (-330, -150), (-120, -80), (90, -140), (300, -50), (520, -140), (700, -20), (930, -110), (1250, 40), (1700, 60)], 2.0)
SIDE = line([(-1000, -95), (-850, -60), (-700, -95), (-520, -130), (-400, -95), (-210, -150), (-60, -140), (60, -85), (200, -110), (360, -115), (560, -65), (760, -90), (900, -70)], 2.0)
BROOK = line([(-250, 560), (-235, 500), (-262, 440), (-236, 380), (-250, 322), (-246, 296), (-243, 262), (-258, 200), (-225, 140), (-236, 70), (-205, 10), (-190, -60), (-170, -105)], 1.0)
LIP = 300.0             # the brook falls where it comes to this y
DROP = 24.0


def along(p):
    return np.append(0, np.cumsum(np.hypot(*np.diff(p, axis=0).T)))


def near(points, x, y, reach):
    """For each place within reach of a line: how far off it is, and how far down the line (elsewhere: reach, 0)."""
    off, down = np.full(x.shape, reach, np.float32), np.zeros(x.shape, np.float32)
    lo, hi = points.min(0) - reach, points.max(0) + reach
    box = (x > lo[0]) & (x < hi[0]) & (y > lo[1]) & (y < hi[1])
    d, i = cKDTree(points).query(np.column_stack([x[box], y[box]]), distance_upper_bound=reach, workers=6)
    ok = np.isfinite(d)
    a, b = off[box], down[box]
    a[ok], b[ok] = d[ok], along(points)[i[ok]]
    off[box], down[box] = a, b
    return off, down


def level(down):
    """The river falls 5 m on a kilometre, more at some rapids than between them."""
    return -5.0e-3 * (down - 1700) - .30 * np.sin(down / 52) * .5


def land():
    n = 513
    y, x = np.mgrid[0:n, 0:n] / (n - 1) * LAND - LAND / 2
    y = -y
    off, _ = near(MAIN, x, y, 1400)
    q = fbm(n, LAND, 700, 1)
    h = 2 + 250 * smooth(150, 1300, off + 150 * q) ** 1.15 + 20 * smooth(120, 420, off) * (1 + .5 * fbm(n, LAND, 240, 2))
    hard = np.ones(300)
    hard[np.random.default_rng(6).random(300) < .22] = .2
    dip = 12 * fbm(n, LAND, 600, 3) + .06 * x
    for points, many, creep in ((513, 30, 2.5), (1025, 14, .6), (2049, 5, .1)):
        h = sized(h, points) if points > n else h
        h += (.9 if points < 2049 else .2) * fbm(points, LAND, 7000 / points, points)
        h, _ = erode(h, LAND, many, soft=.022, power=.44, creep=creep, repose=.85, layers=hard, low=-150, thick=2.6, dip=sized(dip, points))
    h, dip = warped(h, LAND, 14, 200, 35, sized(dip, POINTS))
    y, x = np.mgrid[0:POINTS, 0:POINTS] / (POINTS - 1) * LAND - LAND / 2
    y = -y
    noise = lambda widest, seed, *more: fbm(POINTS, LAND, widest, seed, *more)
    off, down = near(MAIN, x, y, 330)
    far2, _ = near(SIDE, x, y, 60)
    top = level(down)
    # The flood plain: terraces with trees, then bars of gravel, then the channels.
    n1, n2 = noise(60, 21), noise(18, 22)
    plain = top + 1.9 + .5 * noise(90, 23) + 1.2 * smooth(70, 130, off)
    bar = top + .42 + .38 * n1 + .16 * n2 + .05 * noise(5, 20)
    edge = smooth(-6, 6, off - 72 - 28 * noise(210, 24) - 5 * n2)
    bed = bar * (1 - edge) + plain * edge
    wide = 15 + 4 * np.sin(down / 83) + 1.6 * n2
    cut = lambda d, w, deep: deep * smooth(w * 1.25, w * .35, d)
    channel = np.maximum(cut(off, wide, 2.1 + .8 * np.sin(down / 52)), cut(far2 + 1.2 * n2, np.maximum(6.5 + 2 * n1, 3), 1.35))
    bed = bed - channel - .12 * noise(6, 25) * (channel > .1)
    t = smooth(135, 290, off + 40 * noise(150, 26))
    h = bed * (1 - t) + np.maximum(h, top + 3) * t
    # The brook: a bench above a cliff, a pool below it.
    d, s = near(BROOK, x, y, 260)
    lip = along(BROOK)[np.argmin(abs(BROOK[:, 1] - LIP))]
    beside = smooth(260, 60, d)
    foot = level(1700 + -190 + 250) + 2.2
    rise = LIP + 16 * fbm(POINTS, LAND, 90, 27, 2) * smooth(6, 60, d) + .0016 * (x + 245) ** 2 * .5
    bench = foot + DROP + 6 + .06 * np.maximum(y - LIP, 0) + 1.6 * noise(40, 28)
    low = foot + 3.5 + .045 * np.maximum(y, 0) * .5 + 1.2 * noise(40, 29)
    step = smooth(-2.2, 2.2, y - rise + 1.6 * noise(7, 30))
    shelf = low * (1 - step) + bench * step
    h = h * (1 - beside * smooth(40, 130, y)) + shelf * beside * smooth(40, 130, y)
    water_ = brook(s, lip, foot)
    valley = water_ + .35 + .16 * np.maximum(d - 2, 0) ** 1.1
    k = smooth(70, 20, d) * smooth(along(BROOK)[-1] - 12, along(BROOK)[-1] - 50, s)
    h = np.where(d < 70, h * (1 - k) + np.minimum(h, valley) * k, h)
    pool = np.hypot(x + 243.5, y - LIP + 11)
    wide = np.maximum(1.9 + .5 * noise(9, 31), 1.2)
    dug = np.maximum(.55 * smooth(wide * 1.5, wide * .4, d), 2.4 * smooth(10.5, 3, pool + .8 * n2))
    h = np.where(k > .5, np.minimum(h, np.where(dug > .02, water_ + .28 - 1.5 * dug, h)), h)
    h = filled(h, LAND, free=(dug > .02) & (k > .5) | (off < 90))
    h += .05 * noise(6, 52, 2.5)
    pad = smooth(52, 22, np.hypot(x, y))
    h = h * (1 - pad) + pad * np.maximum(h[m - 11:m + 12, m - 11:m + 12].mean(), float(top[m, m]) + 2.6)
    return h, dip, off, down, far2, top, d, s, water_, flow(h, LAND, 8)


def brook(s, lip, foot):
    """The height of its water, s metres from the spring: quick above the fall, in steps below it."""
    end = along(BROOK)[-1]
    above = foot + DROP + 4.6 + .065 * (lip - s)
    u = np.clip((s - lip - 3) / (end - lip - 3), 0, 1)
    goal = level(1700 - 180 + 250)
    below = foot + 1.0 + (goal - foot - 1.0) * (u - .012 * np.sin(u * 60))
    return np.where(s < lip + 1.2, above, below).astype(np.float32)


def main():
    h, dip, off, down, far2, top, d, s, run, area = kept("river", land)
    L = Land("river", h, LAND)
    noise, x, y = L.noise, L.x, L.y
    lip, end = along(BROOK)[np.argmin(abs(BROOK[:, 1] - LIP))], along(BROOK)[-1]
    deep = np.where((off < 150) & (L.h + L.zero < top + .5), top - h, 0)
    deep = np.where(deep > 0, deep, 0)
    small = np.where((d < 14) & (s < end - 3), run - h, 0).clip(0)
    either = np.maximum(deep, small)
    over_ = h - top

    wet = np.log10(area + 1)
    cliff = smooth(41, 50, L.steep + 3 * noise(18, 62))
    rock = np.clip(smooth(.45, .9, .9 * smooth(32, 43, L.steep) + .3 * noise(24, 63, 0, .65) + .25 * smooth(1.8, 2.4, noise(90, 64))), 0, 1)
    bars = smooth(1.35, .95, over_ + .18 * noise(12, 65)) * smooth(150, 110, off)          # what each flood turns over
    young = bars * smooth(.55, 1.0, over_ + .30 * noise(14, 66)) * smooth(-.2, .5, noise(30, 67))      # willows begin there
    banks = (1 - smooth(38, 46, L.steep)) * smooth(5.5, 2.2, d) * smooth(end - 30, end - 60, s)
    wood = np.clip(.5 + .42 * noise(170, 68) + .25 * noise(45, 69) + .25 * smooth(8, 25, L.steep) - .25 * smooth(150, 230, over_), 0, 1) * (1 - cliff) * (1 - bars)
    meadow = (1 - rock) * (1 - bars)

    earth = A([.120, .092, .060]) * np.exp(.12 * noise(40, 70) + .07 * noise(6, 71))[..., None]
    grass = over(np.broadcast_to(A([.100, .135, .042]), h.shape + (3,)), A([.155, .152, .066]), smooth(-.2, 1.5, noise(70, 72) + .5 * noise(15, 73))) * np.exp(.10 * noise(12, 74) + .05 * noise(4, 75))[..., None]
    stone = A([.175, .168, .156]) * np.exp(.12 * noise(30, 76) + .14 * noise(4, 77) + .12 * np.sin(6.28 * (h - dip) / 2.2))[..., None]
    pebbles = over(np.broadcast_to(A([.150, .145, .132]), h.shape + (3,)), A([.110, .103, .088]), smooth(-.8, 1.2, noise(25, 78) + .6 * noise(7, 79))) * np.exp(.07 * noise(3, 80))[..., None]
    L.lay(earth, 1, "forest_soil")
    L.lay(grass, .95 * meadow * smooth(.95, .55, wood), "meadow", .07)
    L.lay(grass * A([.72, .80, .70]), .85 * meadow * smooth(.55, .8, wood), "forest_soil", .08)
    L.lay(stone, rock, "rock_ledges", .12, sharp=True)
    L.lay(stone * .92, cliff, None, .12)
    L.lay(pebbles, bars, "river_stones", .11)
    L.lay(A([.170, .150, .112]), bars * smooth(.35, .9, noise(16, 81) + .3 * (over_ < .5)) * smooth(.9, .3, over_), "sand", .03)
    L.lay(A([.125, .150, .060]), .7 * young, "weeds", .09, height=.22)
    L.lay(pebbles * .72, banks, "river_stones", .11)
    damp = np.maximum(smooth(.24, .05, over_ + .05 * noise(5, 82)) * smooth(150, 110, off), smooth(.45, .1, h - run) * smooth(9, 5, d))
    L.lay(L.colour * .52, damp, "")
    L.lay(A([.060, .085, .030]), .75 * smooth(13, 3, np.hypot(x + 243.5, y - LIP + 4)) * smooth(28, 45, L.steep), "")          # moss in the spray of the fall
    L.lay(pebbles * A([.62, .62, .52]), either > 0, "river_stones", .11)
    # The foot of a wall, too, is rock: a picture of grass that is laid from above runs down it in stripes.
    wall = maximum_filter(np.where(L.steep > 62, L.steep, 0), 5)
    L.lay(stone * .92, smooth(62, 66, wall) * (L.steep > 30) * (1 - cliff) * (either <= 0), None, .12)
    L.lay(L.colour, np.maximum(smooth(46, 52, L.steep), smooth(62, 66, wall) * (L.steep > 30)), None, .12)
    print("land", L.h.min().round(1), L.h.max().round(1), *(f"{k} {v.mean():.3f}" for k, v in dict(bars=bars, wood=wood, rock=rock, cliff=cliff, water=either > 0).items()), "deepest", either.max().round(1), "pad over the river", round(L.zero - float(top[m, m]), 1))
    L.paint()
    foot = smooth(60, 10, abs(y - LIP + 14)) * smooth(120, 60, abs(x + 245)) * smooth(300, 200, h)
    L.stones(((90000, .10 * bars + .05 * rock + .30 * banks, .2, .7), (26000, .05 * bars + .25 * banks + .12 * rock + .5 * foot, .6, 2.6), (1500, .25 * banks + .8 * foot + .03 * bars, 1.5, 4.0)),
             [(.34, .33, .31), (.25, .235, .20), (.40, .385, .355)])
    along_ = smooth(1.3, 2.0, over_) * smooth(150, 105, off)
    water_side = np.clip(along_ + smooth(25, 6, d), 0, 1)
    up = smooth(40, 190, over_)
    dry = 1 - water_side
    L.grow((("white_willow", 11, .9 * water_side + .25 * young), ("alder", 13, 1.1 * water_side), ("white_poplar", 17, .5 * water_side), ("lombardy_poplar", 21, .12 * water_side), ("oriental_plane", 15, .25 * water_side), ("oriental_beech", 18, .9 * dry * (1 - .3 * up)),
            ("hornbeam", 12, .35 * dry), ("nordmann_fir", 21, .7 * dry * up), ("oriental_spruce", 21, .7 * dry * up), ("sweet_chestnut", 15, .25 * dry * (1 - up)), ("hazel", 3.5, .5 * dry), ("rowan", 7, .2 * dry * up)),
           np.clip(smooth(.50, .78, wood) + .07 * meadow + .55 * along_ * smooth(-.3, .7, noise(40, 83)) + .04 * young + .35 * smooth(22, 7, d) * smooth(2.5, 4, d), 0, 1) * (either <= 0), 170000)
    if "look" in sys.argv:
        L.seen(sys.argv[-1], (either, (.45, .16, .17)), (-120, 90))
    L.write(dust=False)

    # ---- the water ----
    way = lambda p, w=12: gaussian_filter1d(np.gradient(p, axis=0), w, axis=0)


    def drift(points, off_, fast, reach):
        """How water flows along a line."""
        at = np.minimum(cKDTree(points).query(np.column_stack([x[reach], y[reach]]), workers=6)[1], len(points) - 1)
        d_ = way(points)[at]
        d_ /= np.linalg.norm(d_, axis=1, keepdims=True)
        u, v = np.zeros_like(h), np.zeros_like(h)
        u[reach], v[reach] = d_[:, 0] * fast[reach], d_[:, 1] * fast[reach]
        return u, v


    reach = (off < 150) & (deep > -1)
    quick = .35 + 1.9 * smooth(.1, 1.2, deep) * smooth(18, 4, off) + 1.1 * smooth(.2, .9, np.cos(down / 52)) * smooth(15, 5, off)
    rapid = smooth(.35, .95, np.cos(down / 52)) * smooth(1.9, .7, deep) * smooth(.15, .45, deep) * smooth(-.6, .6, noise(9, 84, 1.0))
    outside = np.where(off < 150, L.h, 99)
    water("river_water", outside, LAND, 0, CREDIT, colour=(.020, .050, .045), clear=3.2, fetch=60, flow=drift(MAIN, off, quick, reach), white=.75 * rapid, fine=2.5, reach=1300, surface=np.float32(top - L.zero))
    mine = (d < 15) & (s < end - 2)
    falls = smooth(.0, 1, .25 + .5 * noise(6, 85, 1.0) + .5 * np.sin(s / 7)) * .75
    water("river_brook", np.where(mine, L.h, 99), LAND, 0, CREDIT, colour=(.020, .045, .040), clear=4, fetch=10, flow=drift(BROOK, d, 1.0 + .8 * falls, mine), white=np.maximum(falls * .7, smooth(9, 2, np.hypot(x + 243.5, y - LIP + 5))),
          fine=1.25, reach=620, middle=(-245, 250), surface=np.float32(run - L.zero), leave=abs(s - lip - 1.2) < 2.2)
    i = int(np.argmin(abs(BROOK[:, 1] - LIP)))
    t = way(BROOK)[i] / np.linalg.norm(way(BROOK)[i])
    fall("river_fall", BROOK[i], t, 3.4, float(run[(abs(s - lip) < 1) & (d < 2)].mean()) - L.zero, float(run[(abs(s - lip - 6) < 2) & (d < 3)].mean()) - L.zero, CREDIT, colour=(.020, .045, .040))
    L.world((40.93, 40.85, 610), season=6.4, hills=(260, 91, 230), more=("river_water", "river_brook", "river_fall"))


if __name__ == "__main__":
    main()

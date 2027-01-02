#!/usr/bin/env python3
"""Builds the world `canyon`: Horseshoe Bend of the Colorado River in Arizona, as it was measured from the air: a river that turns back on itself 300 m below a plateau of red sandstone, and green only where the roots reach it.
Run library.py, surfaces.py and trees.py first."""
import sys

import cv2
import numpy as np
from scipy.ndimage import binary_closing, binary_erosion, binary_fill_holes, distance_transform_edt, gaussian_filter

import real
import wilds
from water import water
from wild import A, over, smooth
from wilds import Land

PLACE, LAND, WIDE = (36.87925, -111.50988), 3000.0, 24000.0


def downstream(wet, step, start):
    """Which way a river flows, from how far each place is from where it enters: (east, north), length 1."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import dijkstra
    some = wet[::8, ::8]
    n = len(some)
    number = np.arange(n * n).reshape(n, n)
    pairs = [(number[:, :-1], number[:, 1:], some[:, :-1] & some[:, 1:], 1), (number[:-1], number[1:], some[:-1] & some[1:], 1), (number[:-1, :-1], number[1:, 1:], some[:-1, :-1] & some[1:, 1:], 1.414), (number[1:, :-1], number[:-1, 1:], some[1:, :-1] & some[:-1, 1:], 1.414)]
    a, b, w = (np.concatenate(v) for v in zip(*((p[k], q[k], np.full(k.sum(), float(c))) for p, q, k, c in pairs)))
    far = dijkstra(coo_matrix((w, (a, b)), (n * n, n * n)).tocsr(), directed=False, indices=number[start[0] // 8, start[1] // 8]).reshape(n, n)
    ok = np.isfinite(far)
    i, j = distance_transform_edt(~ok, return_distances=False, return_indices=True)
    far = gaussian_filter(far[i, j], 2)
    v, u = np.gradient(far)
    size = np.maximum(np.hypot(u, v), 1e-6)
    return tuple(cv2.resize(np.float32(c / size), wet.shape[::-1]) for c in (u, -v)), ok


if __name__ == "__main__":
    wilds.CREDIT = real.CREDIT
    h = real.heights("canyon", *PLACE, LAND, 2049)
    seen, shade = real.sunless(real.square("picture", "canyon", *PLACE, LAND, 6144), h, LAND, snow=False)
    step = LAND / 2048
    top, wet = real.level_water(h, step, 1500)
    wet &= top < h.min() + 6
    wet |= binary_closing(np.pad(wet, 30, mode="edge"), iterations=26)[30:-30, 30:-30] & (h - top < .9)        # the steps between two measured levels
    wet |= (distance_transform_edt(~wet) * step < 45) & (gaussian_filter(h, 2) - top < .7) & (np.hypot(*np.gradient(gaussian_filter(h, 3), step)) < .05)        # and the rapids between them
    wet |= binary_fill_holes(wet) & (h - top < 2.0)        # absorb tiny DEM sandbar specks inside the channel
    inside = distance_transform_edt(wet) * step
    h = np.where(wet, top - np.minimum(.25 + .13 * inside, 2.6), h)
    i, j = np.mgrid[-1024:1025, -1024:1025] * step
    h = np.float32(h + (h[1024, 1024] - h) * smooth(15, 6, np.hypot(i, j)))        # room for the pad
    L = Land("canyon", h, LAND)
    noise, x, y = L.noise, L.x, L.y
    flat = np.hypot(x, y)
    print("middle", L.zero, "steep there", L.steep[1014:1035, 1014:1035].max().round(1), "above the river", round(L.zero - float(top[1024, 1024]), 1))
    small = cv2.resize(seen, (2049, 2049), interpolation=cv2.INTER_AREA)
    grey = small.mean(2)
    green = gaussian_filter(small[..., 1] - .5 * small[..., 0] - .5 * small[..., 2], 1.5) / np.maximum(gaussian_filter(grey, 1.5), .02)
    above = h - top
    low = smooth(16, 9, above) * (distance_transform_edt(~wet) * step < 190)
    grows = np.clip(smooth(-.02, .06, green) * low + .6 * low * smooth(.20, .11, gaussian_filter(grey, 2)), 0, 1) * ~wet
    cliff = smooth(46, 54, L.steep)
    rock = np.clip(smooth(26, 38, L.steep) + .8 * smooth(.25, .36, grey) * (above > 120), 0, 1) * (1 - low)
    sand = low * smooth(.20, .28, grey) * (1 - grows) * smooth(9, 5, above)
    L.lay(small, 1, "soil_red_stony", .02)
    L.lay(small, low, "forest_soil", .02)
    L.lay(small, .9 * grows, "weeds", .02, height=.25)
    L.lay(small, sand, "sand", .02)
    L.lay(small, smooth(20, 26, L.steep) * (1 - low), "scree", .02)
    L.lay(small, rock, "rock_ledges", .02)
    L.lay(small, cliff, None, .02)
    bed = A([.075, .085, .05])
    L.lay(bed, binary_erosion(wet, iterations=1), "sand", .02)
    print("land", L.h.min().round(1), L.h.max().round(1), *(f"{k} {v.mean():.3f}" for k, v in dict(cliff=cliff, rock=rock, grows=grows, low=low, water=wet).items()))
    L.paint()
    river = cv2.GaussianBlur(cv2.resize(np.float32(wet), (6144, 6144)), (0, 0), 1.5)
    L.photo = (over(seen, bed, river) * np.exp(.05 * cv2.resize(np.float32(noise(5, 21)), (6144, 6144)))[..., None]).astype(np.float32)
    # Blocks that broke off the walls lie at their feet.
    foot = smooth(24, 30, L.steep) * smooth(44, 38, L.steep) * (1 - low)
    near_wall = gaussian_filter(cliff, 8) * (1 - cliff) * (1 - low)
    tone = [tuple(np.clip(c * 1.15, 0, 1)) for c in np.percentile(small[(foot > .5) & (grey > .12)], (35, 55, 75), axis=0)]
    L.stones(((160000, .22 * foot + .12 * near_wall, .3, 1.3), (70000, .16 * foot + .22 * near_wall, 1.1, 4.0), (16000, .25 * near_wall, 3.0, 8.0)), tone)
    # Willows, tamarisks and Russian olives in a strip at the water, a few cottonwoods; on the plateau low bushes stand alone, where the picture shows them.
    groves = smooth(.35, .9, noise(70, 78)) * smooth(2.5, 4, above)
    L.grow((("white_willow", 4.5, .9 * (1 - .6 * groves)), ("oleaster", 4.2, .8), ("white_poplar", 11, .55 * groves)), .75 * grows * smooth(.3, .6, grows) * (L.steep < 35) * (above > .3), 330000)
    a, b, _ = real.dark_spots(seen, LAND, 2.6, .34)
    ok = (L.look(low, a, b) < .1) & (L.look(L.steep, a, b) < 33) & (np.hypot(a, b) > 22)
    a, b = a[ok], b[ok]
    some = L.rng.random(len(a)) < min(1, 9000 / max(len(a), 1))
    a, b = a[some], b[some]
    print("plants at the river", len(L.where), "alone", len(a))
    L.species = (*L.species, ("greek_juniper", 1.3, 1), ("kermes_oak", .8, 1))
    L.kind = np.concatenate([L.kind, 3 + (L.rng.random(len(a)) < .55)])
    L.where = np.concatenate([L.where, np.column_stack([a, b])])
    L.shade = .8
    if "look" in sys.argv:
        L.seen(sys.argv[-1])
    L.write()
    rows = np.nonzero(wet[2, :] | wet[3, :])[0]
    ends = [(r, c) for r, c in ((0, k) for k in np.nonzero(wet[0])[0])] + [(r, 2048) for r in np.nonzero(wet[:, -1])[0]] + [(r, 0) for r in np.nonzero(wet[:, 0])[0]] + [(2048, k) for k in np.nonzero(wet[-1])[0]]
    high = max(ends, key=lambda e: top[e])
    high = ((min(max(high[0], 16), 2032)), min(max(high[1], 16), 2032))
    i, j = distance_transform_edt(~wet[::8, ::8], return_distances=False, return_indices=True)
    high = (i[high[0] // 8, high[1] // 8] * 8, j[high[0] // 8, high[1] // 8] * 8)
    (u, v), ok = downstream(wet, step, high)
    print("river enters at", x[high], y[high], "reached", ok.sum() / max(wet[::8, ::8].sum(), 1))
    fast = (.35 + .75 * smooth(4, 40, inside)) * (distance_transform_edt(~wet) * step < 12)
    water("canyon_water", np.where(distance_transform_edt(~wet) * step < 14, L.h, 99), LAND, 0, real.CREDIT, colour=(.020, .058, .036), clear=3.5, fetch=150, flow=(u * fast, v * fast), fine=3.0, reach=1300, surface=np.float32(top - L.zero))
    L.world((*PLACE, round(L.zero)), season=6.3, dry=.9, sky="few_clouds", more=("canyon_water",),
            real=(real.heights("canyon_wide", *PLACE, WIDE, 2001) - L.zero, real.sunless(real.square("picture", "canyon_wide", *PLACE, WIDE, 4096), real.heights("canyon_wide", *PLACE, WIDE, 2001), WIDE, snow=False)[0], WIDE))

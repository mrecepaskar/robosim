#!/usr/bin/env python3
"""Builds the world `lake`: the Stellisee above Zermatt with the Matterhorn behind it, as they were measured from the air: meadows between slabs of rock, moraines of the Findel glacier, pines and larches where the picture has them.
Run library.py, surfaces.py and trees.py first."""
import sys

import cv2
import numpy as np
from scipy.ndimage import binary_erosion, distance_transform_edt, gaussian_filter

import real
import wilds
from water import water
from wild import A, over, smooth
from wilds import Land

PLACE, LAND, WIDE = (2628145.0, 1095825.0), 4096.0, 30000.0        # in the grid of Switzerland
CREDIT = ("Source: Federal Office of Topography swisstopo (swissALTI3D, SWISSIMAGE). Far heights beyond the border: produced using Copernicus WorldDEM-30 (c) DLR e.V. 2010-2014 and (c) Airbus Defence and Space GmbH "
          "2014-2018 provided under COPERNICUS by the European Union and ESA; all rights reserved. Plants and surfaces made here; images of rock from polyhaven.com, which are CC0")


def far_land():
    """Heights and colours of 30 km around, also beyond the border."""
    at = np.linspace(-WIDE / 2, WIDE / 2, 2001)
    east, north = np.meshgrid(PLACE[0] + at, PLACE[1] - at)
    rough, fine = real.rough_heights(*real.swiss_degrees(east, north)), real.swiss_heights(*PLACE, WIDE, 2001)
    here = gaussian_filter(np.float32(distance_transform_edt(~np.isnan(fine)) > 6), 2) * ~np.isnan(fine)
    h = np.where(np.isnan(fine), rough, rough + (np.nan_to_num(fine) - rough) * here).astype(np.float32)
    seen = real.swiss_picture("lake", *PLACE, WIDE, 4096)
    none = cv2.dilate(np.uint8((seen.max(2) < .002) | (seen.min(2) > .985)), np.ones((5, 5), np.uint8)) & cv2.resize(np.uint8(np.isnan(fine) | (here < .5)), (4096, 4096))
    gy, gx = np.gradient(h, WIDE / 2000)
    steep, high = np.degrees(np.arctan(np.hypot(gx, gy))), h + 130 * gaussian_filter(np.random.default_rng(4).standard_normal(h.shape), 4) * 14
    guess = np.broadcast_to(A([.17, .155, .135]), (*h.shape, 3))
    guess = over(guess, A([.085, .10, .04]), smooth(2700, 2300, high) * smooth(42, 32, steep))
    guess = over(guess, A([.02, .035, .016]), smooth(2050, 1850, high) * smooth(45, 35, steep))
    guess = over(guess, A([.78, .81, .86]), smooth(2950, 3250, high) * smooth(50, 38, steep))
    gone = cv2.GaussianBlur(np.float32(none), (0, 0), 2)
    return h, real.sunless(over(seen, cv2.resize(np.float32(guess), (4096, 4096)), gone).astype(np.float32), h, WIDE)[0]


if __name__ == "__main__":
    wilds.CREDIT = CREDIT
    h = real.swiss_heights(*PLACE, LAND, 2049)
    seen, shade = real.sunless(real.swiss_picture("lake", *PLACE, LAND, 6144), h, LAND)
    step = LAND / 2048
    top, wet = real.level_water(h, step, 1500)
    inside, outside = distance_transform_edt(wet) * step, distance_transform_edt(~wet) * step
    # Smooth signed-distance shoreline carving eliminates 2 m grid staircase teeth at the water edge.
    sd = gaussian_filter(inside - outside, 1.8)
    bed_h = top - np.minimum(.18 * np.maximum(sd, 0), 9.0)
    shore_t = smooth(-2.0, 3.0, sd)
    h = np.where(sd > -2.0, np.minimum(h, h * (1 - shore_t) + bed_h * shore_t), h)
    i, j = np.mgrid[-1024:1025, -1024:1025] * step
    h = h + (h[1024, 1024] - h) * smooth(15, 6, np.hypot(i, j)) * ~wet        # room for the pad
    L = Land("lake", h.astype(np.float32), LAND)
    noise, x, y = L.noise, L.x, L.y
    print("middle", L.zero, "steep there", L.steep[1021:1028, 1021:1028].max().round(1), "to the shore", outside[1024, 1024])
    small = cv2.resize(seen, (2049, 2049), interpolation=cv2.INTER_AREA)
    grey = small.mean(2)
    soft = gaussian_filter(grey, 1.2)
    green = gaussian_filter(small[..., 1] - .5 * small[..., 0] - .5 * small[..., 2], 1.2) / np.maximum(soft, .02)
    cliff = smooth(48, 56, L.steep)
    usual = float(np.median(grey[~wet]))
    dark = smooth(.55, .30, soft / usual) * ~wet * (L.steep < 46)
    turf = smooth(.02, .10, green) * ~wet * smooth(40, 30, L.steep) * (1 - dark)
    bare = (1 - turf) * (1 - dark) * ~wet
    scree = bare * smooth(18, 28, L.steep) * smooth(46, 40, L.steep)
    L.lay(small, 1, "turf_stony", .02)
    L.lay(small, bare, "scree_fine", .02)
    L.lay(small, scree, "scree", .02)
    L.lay(small, bare * smooth(36, 44, L.steep), "rock_ledges", .02)
    L.lay(small, .8 * turf * smooth(-.1, .5, noise(14, 31)), "turf_grazed", .02)
    L.lay(small, dark, "forest_soil", .02)
    L.lay(small, smooth(5, 2, outside) * (L.steep < 20), "gravel", .02)
    L.lay(small, cliff, None, .02)
    bed = A([.15, .145, .10])
    L.lay(bed, binary_erosion(wet), "river_stones", .02)
    print("land", L.h.min().round(1), L.h.max().round(1), "usual", round(usual, 3), *(f"{k} {v.mean():.3f}" for k, v in dict(cliff=cliff, scree=scree, turf=turf, dark=dark, water=wet).items()))
    L.paint()
    lakes = cv2.resize(np.float32(smooth(-.5, 3.5, sd)), (6144, 6144), interpolation=cv2.INTER_LINEAR)
    L.photo = (over(seen, bed, lakes) * np.exp(.05 * cv2.resize(np.float32(noise(5, 21)), (6144, 6144)))[..., None]).astype(np.float32)
    tone = [tuple(c) for c in np.percentile(small[(bare > .9) & (L.steep < 40)], (30, 50, 70), axis=0)]
    L.stones(((220000, .30 * scree + .07 * bare + .035 * turf + .10 * smooth(9, 2, outside) * ~wet, .2, 1.0), (70000, .20 * scree + .05 * bare + .02 * turf + .06 * smooth(12, 3, outside) * ~wet, .8, 3.0), (9000, .14 * scree + .02 * turf, 2.0, 5.0)), tone)
    # Each tree stands where the picture has its crown, and close together in the dark woods; where nothing is dark there is none.
    low = L.h < 2420 - L.zero + 0
    a, b, much = real.dark_spots(seen, LAND, 4.2, .45)
    ok = (L.look(wet, a, b) < .05) & (L.look(L.steep, a, b) < 44) & (L.look(low, a, b) > .5) & (L.look(soft, a, b) < .8 * usual) & (L.look(green, a, b) > 0) & (np.hypot(a, b) > 25)
    a, b = a[ok], b[ok]
    L.grow((("scots_pine", 10, .5), ("oriental_spruce", 13, .5)), .9 * dark * low * smooth(.55, .9, gaussian_filter(dark, 3) * 1.6) * smooth(-.02, .05, green), 330000)
    print("crowns in the picture", len(a), "in the woods", len(L.where))
    L.kind = np.concatenate([L.kind, (L.rng.random(len(a)) < .4).astype(int)])
    L.where = np.concatenate([L.where, np.column_stack([a, b])])
    L.shade = .8
    if "look" in sys.argv:
        L.seen(sys.argv[-1])
    L.write(dust=False, rocks=(("aerial_rocks_02", 14, 0), ("rock_face_03", 12, 50)))
    water("lake_water", np.where(sd > -3.0, L.h, 99), LAND, 0, CREDIT, colour=(.008, .030, .028), clear=9, fetch=250, fine=2, reach=320, middle=(-130, 0), surface=np.float32(top - L.zero))
    wide, colours = far_land()
    lat, lon = (float(v) for v in real.swiss_degrees(*PLACE))
    L.world((round(lat, 5), round(lon, 5), round(L.zero)), season=7.3, more=("lake_water",), real=(wide - L.zero, colours, WIDE))

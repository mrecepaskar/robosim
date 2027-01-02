#!/usr/bin/env python3
"""Builds the world `delta`: the Nisqually River Delta meeting Puget Sound in Washington, as measured from the air (USGS 3DEP 1 m lidar & USDA NAIP 0.6 m imagery): winding delta channels, tidal islands, marshes, and coastal forest.
Run library.py, surfaces.py and trees.py first."""
import sys

import cv2
import numpy as np
from scipy.ndimage import binary_erosion, binary_fill_holes, distance_transform_edt, gaussian_filter

import real
import wilds
from water import water
from wild import A, over, smooth
from wilds import Land

# Nisqually River Delta, Washington (branching tidal channels, islands, wooded bluff to the south, Puget Sound to the north).
PLACE, LAND, WIDE = (47.0860, -122.7020), 4096.0, 24000.0


if __name__ == "__main__":
    wilds.CREDIT = real.CREDIT
    h = real.heights("delta", *PLACE, LAND, 2049)
    seen, shade = real.sunless(real.square("picture", "delta", *PLACE, LAND, 6144), h, LAND, snow=False)
    step = LAND / 2048
    top, wet = real.level_water(h, step, 2500)
    sea_level = float(np.percentile(top[wet], 15)) if wet.any() else 0.0
    wet = wet | (h <= sea_level + 0.15)
    wet |= binary_fill_holes(wet) & (h - sea_level < 0.8)
    inside, outside = distance_transform_edt(wet) * step, distance_transform_edt(~wet) * step
    sd = gaussian_filter(inside - outside, 1.6)
    bed_h = sea_level - np.minimum(.18 * np.maximum(sd, 0), 8.0)
    shore_t = smooth(-1.5, 2.5, sd)
    h = np.where(sd > -1.5, np.minimum(h, h * (1 - shore_t) + bed_h * shore_t), h)
    i, j = np.mgrid[-1024:1025, -1024:1025] * step
    h = np.float32(h + (h[1024, 1024] - h) * smooth(14, 5, np.hypot(i, j)) * ~wet)
    L = Land("delta", h, LAND)
    noise = L.noise
    print("middle", round(L.zero, 1), "sea", round(sea_level, 1), "water share", round(float(wet.mean()), 3))
    small = cv2.resize(seen, (2049, 2049), interpolation=cv2.INTER_AREA)
    grey = small.mean(2)
    soft = gaussian_filter(grey, 1.2)
    green = gaussian_filter(small[..., 1] - .5 * small[..., 0] - .5 * small[..., 2], 1.2) / np.maximum(soft, .02)
    usual = float(np.median(grey[~wet])) if (~wet).any() else .15
    dark = smooth(.55, .28, soft / max(usual, .02)) * ~wet * (L.steep < 40)
    marsh = (~wet) & (h - sea_level < 3.5)
    L.lay(small, 1, "mud", .02)
    L.lay(small, marsh, "reeds", .02)
    L.lay(small, (~wet) & ~marsh, "meadow", .02)
    L.lay(small, dark, "forest_soil", .02)
    bed = A([.065, .072, .055])
    L.lay(bed, binary_erosion(wet), "mud", .02)
    L.paint()
    waters = cv2.resize(np.float32(smooth(-.5, 3.0, sd)), (6144, 6144), interpolation=cv2.INTER_LINEAR)
    L.photo = (over(seen, bed, waters) * np.exp(.04 * cv2.resize(np.float32(noise(5, 21)), (6144, 6144)))[..., None]).astype(np.float32)
    # Trees strictly where real NAIP imagery shows dark forest crowns (riparian groves + coastal bluff).
    a, b, _ = real.dark_spots(seen, LAND, 4.0, .42)
    ok = (L.look(wet, a, b) < .05) & (L.look(L.steep, a, b) < 38) & (L.look(soft, a, b) < .78 * usual) & (L.look(green, a, b) > -.01) & (np.hypot(a, b) > 20)
    a, b = a[ok], b[ok]
    L.grow((("alder", 13, .45), ("white_willow", 11, .30), ("oriental_spruce", 16, .25)), .85 * dark * smooth(.55, .9, gaussian_filter(dark, 3) * 1.6) * smooth(-.02, .05, green) * ~wet, 240000)
    print("crowns in picture", len(a), "in woods", len(L.where))
    L.kind = np.concatenate([L.kind, (L.rng.random(len(a)) < .45).astype(int)])
    L.where = np.concatenate([L.where, np.column_stack([a, b])])
    L.shade = .8
    if "look" in sys.argv:
        L.seen(sys.argv[-1])
    L.write(dust=False)
    water("delta_water", np.where(sd > -3.0, L.h, 99), LAND, sea_level - L.zero, real.CREDIT, colour=(.014, .026, .022), clear=2.2, fetch=3000, swell=(.12, 24, 70), fine=8, reach=1200, middle=(0, 200))
    at = np.linspace(-WIDE / 2, WIDE / 2, 2001)
    k = np.cos(np.radians(PLACE[0]))
    lat_g = np.broadcast_to(PLACE[0] - at[:, None] / 111320.0, (2001, 2001))
    lon_g = np.broadcast_to(PLACE[1] + at[None, :] / (111320.0 * k), (2001, 2001))
    wide_h = real.rough_heights(lat_g, lon_g).astype(np.float32)
    wide_c = real.sunless(real.square("picture", "delta", *PLACE, WIDE, 4096), wide_h, WIDE, snow=False)[0]
    L.world((*PLACE, round(L.zero)), season=7.2, sky="few_clouds", more=("delta_water",), real=(wide_h - L.zero, wide_c, WIDE))

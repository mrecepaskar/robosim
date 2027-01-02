#!/usr/bin/env python3
"""Builds the world `volcano`: Wizard Island and the western caldera rim of Crater Lake in Oregon, as measured from the air: a 230 m cinder cone with a summit crater rising out of deep cobalt water beneath 600 m caldera walls.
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

# Centered on Wizard Island (cinder cone + summit crater) with Watchman/Hillman caldera cliffs to the west and Crater Lake all around.
PLACE, LAND, WIDE = (42.9390, -122.1450), 4096.0, 30000.0


if __name__ == "__main__":
    wilds.CREDIT = real.CREDIT
    h = real.heights("volcano", *PLACE, LAND, 2049)
    seen, shade = real.sunless(real.square("picture", "volcano", *PLACE, LAND, 6144), h, LAND, snow=True)
    step = LAND / 2048
    top, wet = real.level_water(h, step, 4000)
    # Crater Lake sits near the lowest flat water surface (~1883 m ASL); keep only the main lake level.
    lake_level = float(np.median(top[wet])) if wet.any() else float(h.min()) + 1.0
    wet = wet & (np.abs(top - lake_level) < 4.0)
    wet |= binary_fill_holes(wet) & (h - lake_level < 2.0)
    inside, outside = distance_transform_edt(wet) * step, distance_transform_edt(~wet) * step
    # Smooth signed-distance shoreline carving (no 2 m grid staircase at the water edge).
    sd = gaussian_filter(inside - outside, 1.8)
    bed_h = lake_level - np.minimum(.22 * np.maximum(sd, 0), 18.0)
    shore_t = smooth(-2.0, 3.0, sd)
    h = np.where(sd > -2.0, np.minimum(h, h * (1 - shore_t) + bed_h * shore_t), h)
    # Keep a small level landing spot near the summit/shoulder if dry.
    i, j = np.mgrid[-1024:1025, -1024:1025] * step
    h = np.float32(h + (h[1024, 1024] - h) * smooth(14, 5, np.hypot(i, j)) * ~wet)
    L = Land("volcano", h, LAND)
    noise, x, y = L.noise, L.x, L.y
    print("middle", round(L.zero, 1), "lake", round(lake_level, 1), "water share", round(float(wet.mean()), 3))
    small = cv2.resize(seen, (2049, 2049), interpolation=cv2.INTER_AREA)
    grey = small.mean(2)
    soft = gaussian_filter(grey, 1.2)
    green = gaussian_filter(small[..., 1] - .5 * small[..., 0] - .5 * small[..., 2], 1.2) / np.maximum(soft, .02)
    cliff = smooth(46, 54, L.steep)
    usual = float(np.median(grey[~wet])) if (~wet).any() else .15
    dark = smooth(.55, .28, soft / max(usual, .02)) * ~wet * (L.steep < 46)
    scree = ~wet * smooth(18, 32, L.steep) * smooth(48, 40, L.steep)
    L.lay(small, 1, "scree_fine", .02)
    L.lay(small, scree, "scree", .02)
    L.lay(small, ~wet * smooth(34, 44, L.steep), "rock_ledges", .02)
    L.lay(small, dark, "forest_soil", .02)
    L.lay(small, cliff, None, .02)
    bed = A([.035, .045, .055])
    L.lay(bed, binary_erosion(wet), "scree_fine", .02)
    L.paint()
    lakes = cv2.resize(np.float32(smooth(-.5, 3.5, sd)), (6144, 6144), interpolation=cv2.INTER_LINEAR)
    L.photo = (over(seen, bed, lakes) * np.exp(.04 * cv2.resize(np.float32(noise(5, 21)), (6144, 6144)))[..., None]).astype(np.float32)
    dry_mask = (~wet) & (L.steep < 42)
    tone = [tuple(c) for c in np.percentile(small[dry_mask], (30, 50, 70), axis=0)] if dry_mask.any() else [(.10, .09, .08)] * 3
    L.stones(((140000, .20 * scree + .06 * ~wet, .25, 1.1), (45000, .16 * scree, .9, 3.2)), tone)
    # Conifers only where the real orthophoto shows dark forest crowns (no stray lone trees on bare cinder).
    a, b, _ = real.dark_spots(seen, LAND, 4.0, .42)
    ok = (L.look(wet, a, b) < .05) & (L.look(L.steep, a, b) < 40) & (L.look(soft, a, b) < .78 * usual) & (L.look(green, a, b) > -.01) & (np.hypot(a, b) > 20)
    a, b = a[ok], b[ok]
    L.grow((("scots_pine", 11, .5), ("oriental_spruce", 14, .5)), .85 * dark * smooth(.55, .9, gaussian_filter(dark, 3) * 1.6) * smooth(-.02, .05, green) * ~wet, 240000)
    print("crowns in picture", len(a), "in woods", len(L.where))
    L.kind = np.concatenate([L.kind, (L.rng.random(len(a)) < .45).astype(int)])
    L.where = np.concatenate([L.where, np.column_stack([a, b])])
    L.shade = .8
    if "look" in sys.argv:
        L.seen(sys.argv[-1])
    L.write(dust=False, rocks=(("aerial_rocks_02", 14, 0), ("rock_face_03", 12, 46)))
    water("volcano_water", np.where(sd > -3.0, L.h, 99), LAND, lake_level - L.zero, real.CREDIT, colour=(.003, .014, .034), clear=14, fetch=4000, swell=(.10, 22, 60), fine=9, reach=1200, middle=(0, 0))
    wide_h = real.heights("volcano", *PLACE, WIDE, 2001)
    wide_c = real.sunless(real.square("picture", "volcano", *PLACE, WIDE, 4096), wide_h, WIDE, snow=True)[0]
    L.world((*PLACE, round(L.zero)), season=7.2, sky="few_clouds", more=("volcano_water",), real=(wide_h - L.zero, wide_c, WIDE))

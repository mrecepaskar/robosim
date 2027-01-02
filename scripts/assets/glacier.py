#!/usr/bin/env python3
"""Builds the world `glacier`: Grosser Aletschgletscher (Konkordiaplatz, Bernese Alps, Switzerland), Europe's largest valley glacier, as measured from the air (swisstopo swissALTI3D & SWISSIMAGE).
Run library.py, surfaces.py and trees.py first."""
import sys

import cv2
import numpy as np
from scipy.ndimage import gaussian_filter

import real
import wilds
from wild import smooth
from wilds import Land

# Grosser Aletschgletscher at Konkordiaplatz (~2750 m ASL, 1.5 km wide ice highway with medial moraines & 4000 m alpine walls).
PLACE, LAND, WIDE = (2646500.0, 1149500.0), 4096.0, 30000.0
CREDIT = ("Source: Federal Office of Topography swisstopo (swissALTI3D, SWISSIMAGE). Far heights: produced using Copernicus WorldDEM-30 (c) DLR e.V. 2010-2014 and (c) Airbus Defence and Space GmbH "
          "2014-2018 provided under COPERNICUS by the European Union and ESA; all rights reserved. Surfaces made here; images of rock from polyhaven.com, which are CC0")


def far_land(inner_h):
    """30 km alpine backdrop seamlessly blended at the 4 km inner boundary (no step/wall artifact)."""
    at = np.linspace(-WIDE / 2, WIDE / 2, 2001)
    east, north = np.meshgrid(PLACE[0] + at, PLACE[1] - at)
    h = real.rough_heights(*real.swiss_degrees(east, north)).astype(np.float32)
    # Match inner edge smoothly so no vertical seam appears between LAND and WIDE.
    half = int(round((LAND / 2) / (WIDE / 2000)))
    c0, c1 = 1000 - half, 1000 + half + 1
    inner_small = cv2.resize(inner_h, (c1 - c0, c1 - c0), interpolation=cv2.INTER_AREA)
    h[c0:c1, c0:c1] = inner_small
    h = gaussian_filter(h, 0.8)
    seen = real.swiss_picture("glacier", *PLACE, WIDE, 4096)
    return h, real.sunless(seen, h, WIDE, snow=True)[0]


if __name__ == "__main__":
    wilds.CREDIT = CREDIT
    h = real.swiss_heights(*PLACE, LAND, 2049)
    seen, shade = real.sunless(real.swiss_picture("glacier", *PLACE, LAND, 6144), h, LAND, snow=True)
    step = LAND / 2048
    i, j = np.mgrid[-1024:1025, -1024:1025] * step
    h = np.float32(h + (h[1024, 1024] - h) * smooth(14, 5, np.hypot(i, j)))
    L = Land("glacier", h, LAND)
    noise = L.noise
    print("middle", round(L.zero, 1), "min/max", round(float(L.h.min()), 1), round(float(L.h.max()), 1))
    small = cv2.resize(seen, (2049, 2049), interpolation=cv2.INTER_AREA)
    grey = small.mean(2)
    cliff = smooth(46, 54, L.steep)
    ice = smooth(.35, .58, grey) * (L.steep < 48)
    bare = 1 - ice
    scree = bare * smooth(18, 30, L.steep) * smooth(48, 40, L.steep)
    L.lay(small, 1, "scree_fine", .02)
    L.lay(small, scree, "scree", .02)
    L.lay(small, bare * smooth(34, 44, L.steep), "rock_ledges", .02)
    L.lay(small, ice, "ice", .02)
    L.lay(small, cliff, None, .02)
    L.paint()
    L.photo = (seen * np.exp(.04 * cv2.resize(np.float32(noise(5, 21)), (6144, 6144)))[..., None]).astype(np.float32)
    if "look" in sys.argv:
        L.seen(sys.argv[-1])
    L.write(dust=False, rocks=(("aerial_rocks_02", 14, 0), ("rock_face_03", 12, 48)))
    wide, colours = far_land(h)
    lat, lon = (float(v) for v in real.swiss_degrees(*PLACE))
    L.world((round(lat, 5), round(lon, 5), round(L.zero)), season=7.5, sky="clear", real=(wide - L.zero, colours, WIDE))

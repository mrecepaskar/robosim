"""Pieces that the worlds with fields are put together from."""
import cv2
import numpy as np

import fields as F


def noise(cells, seed, points=1025):
    """Soft hills and hollows from 0 to 1, `cells` points of the grid apart."""
    small = np.random.default_rng(seed).random((points // cells + 4, points // cells + 4)).astype(np.float32)
    return cv2.resize(small, None, fx=cells, fy=cells, interpolation=cv2.INTER_CUBIC)[:points, :points].clip(0, 1)


def blob(cx, cy, a, b, turn=0.0, seed=0, torn=.22):
    """The outline of a piece of nature, about `a` by `b` metres from its middle."""
    r = np.random.default_rng(seed)
    w = np.linspace(0, 2 * np.pi, 40, endpoint=False)
    k = 1 + torn * sum(r.normal(0, 1 / (i + 1)) * np.sin((i + 2) * w + r.uniform(0, 6.28)) for i in range(5))
    p = np.column_stack([a * k * np.cos(w), b * k * np.sin(w)])
    return p @ np.array([[np.cos(turn), np.sin(turn)], [-np.sin(turn), np.cos(turn)]]) + [cx, cy]


def grown(colour, seed, dry=(74, 118, 138)):
    """Wild grass seen from above (BGR): greener in hollows, thin and pale in others, in patches of all sizes. `dry` is the colour where it is thin."""
    patch = .42 * noise(70, seed) + .30 * noise(24, seed + 1) + .20 * noise(8, seed + 2) + .16 * noise(3, seed + 3) - .54
    thin = np.clip(patch * 2.6 + .12, 0, .75)[..., None]
    lush = np.clip(-patch * 2.6 - .1, 0, .6)[..., None]
    out = colour * (1 - thin) + np.array(dry, float) * thin
    out = out * (1 - lush * [.40, .22, .42])
    return out * (.90 + .20 * noise(2, seed + 4))[..., None]


def W(corners, grows, soft=6.0, **more):
    """What nature laid out: no rows, no wheels, a torn edge."""
    return F.Field(corners, grows, **{"lines": 0, "soft": soft, "wild": True, **more})

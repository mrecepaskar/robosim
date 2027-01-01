"""Land that water has shaped: ridges, valleys and gullies as in nature, ledges where hard layers come out, and slopes of loose stones. Needs a C++ compiler."""
import ctypes
import subprocess
from pathlib import Path

import cv2
import numpy as np

from gltf import CACHE

_lib = None
P = lambda kind: np.ctypeslib.ndpointer(kind, flags="C_CONTIGUOUS")


def _load():
    global _lib
    if _lib is None:
        source, made = Path(__file__).with_suffix(".cpp"), CACHE / "baked" / "erode.so"
        made.parent.mkdir(parents=True, exist_ok=True)
        if not made.exists() or made.stat().st_mtime < source.stat().st_mtime:
            subprocess.run(["c++", "-O3", "-march=native", "-shared", "-fPIC", "-o", made, source], check=True)
        _lib = ctypes.CDLL(str(made))
        f, u, i, r = P(np.float32), P(np.uint8), ctypes.c_int, ctypes.c_float
        _lib.erode.argtypes = [f, u, i, r, i, r, f, f, i, r, r, f, f, f, r, ctypes.c_uint32, f]
        _lib.flow.argtypes = [f, u, f, i, r, i, ctypes.c_uint32, f]
        _lib.erode.restype = _lib.flow.restype = None
    return _lib


def rim(n):
    out = np.zeros((n, n), np.uint8)
    out[[0, -1]] = out[:, [0, -1]] = 1
    return out


def spread(a, n, begin=(0.0, 0.0), step=None):
    """A picture at n x n places between its points, smooth and without the steps that interpolation by tables leaves: they would show as hatching in the light."""
    from scipy.ndimage import spline_filter
    from scipy.sparse import csr_matrix
    a = spline_filter(np.asarray(a, np.float64), order=3, mode="mirror").astype(np.float32)
    sides = []
    for axis in (0, 1):
        many = a.shape[axis]
        at = begin[axis] + np.arange(n) * ((many - 1) / (n - 1) if step is None else step)
        i = np.clip(np.floor(at).astype(int), 0, many - 1)
        t = at - i
        weight = np.stack([(1 - t) ** 3 / 6, (4 - 6 * t ** 2 + 3 * t ** 3) / 6, (1 + 3 * t + 3 * t ** 2 - 3 * t ** 3) / 6, t ** 3 / 6], 1)
        where = np.abs(i[:, None] + np.arange(-1, 3))
        where = np.where(where > many - 1, 2 * (many - 1) - where, where)
        sides.append(csr_matrix((weight.ravel().astype(np.float32), (np.repeat(np.arange(n), 4), where.ravel())), (n, many)))
    return (sides[1] @ (sides[0] @ a).T).T.astype(np.float32, order="C")


def sized(a, n):
    """A picture with its corners kept, as n x n points."""
    a = np.asarray(a, np.float32)
    if a.ndim < 2:
        return np.full((n, n), float(a), np.float32)
    return a.copy() if len(a) == n else spread(a, n)


def erode(h, metres, steps, soft=.02, power=.45, rise=0.0, creep=.05, repose=.7, layers=(1.0,), low=0.0, thick=1e6, dip=0.0, out=None, seed=1):
    """h: n x n heights of a square of `metres`; steps: how long; soft: how fast rivers cut; rise: metres a step; creep: m2 a step, rounds what is small;
    repose: slope at which stones lie; layers: softness by height over `dip`, from `low` on, each `thick` metres. Returns heights and the drained area."""
    h = np.ascontiguousarray(h, np.float32).copy()
    n = len(h)
    area, layers = np.empty_like(h), np.ascontiguousarray(layers, np.float32)
    _load().erode(h, rim(n) if out is None else np.ascontiguousarray(sized(out, n) > .5, np.uint8), n, metres / (n - 1), steps, power, sized(soft, n), layers, len(layers), low, thick, sized(dip, n), sized(rise, n), sized(creep, n), repose, seed, area)
    return h, area


def flow(h, metres, rounds=6, out=None, seed=1, of=1.0):
    """Square metres that drain through each place. of: a picture of how much of each counts, so one sees where that goes which the rain takes from there."""
    h = np.ascontiguousarray(h, np.float32)
    area = np.empty_like(h)
    _load().flow(h, rim(len(h)) if out is None else np.ascontiguousarray(out, np.uint8), np.ascontiguousarray(sized(of, len(h))), len(h), metres / (len(h) - 1), rounds, seed, area)
    return area


def grow(h, metres, plan, **more):
    """The same at finer and finer grids: plan: (points, steps) after each other. What is given as a picture is fitted to each."""
    for n, steps in plan:
        h, area = erode(sized(h, n), metres, steps, **more)
    return h, area


def light(h, metres, sun=(-.5, .55, .68)):
    """Seen from above, lit from the north-west: to look at it."""
    d = np.gradient(h, metres / (len(h) - 1))
    up = np.dstack([-d[1], d[0], np.ones_like(h)])
    return np.clip((up / np.linalg.norm(up, axis=-1, keepdims=True)) @ (np.array(sun) / np.linalg.norm(sun)), 0, 1)

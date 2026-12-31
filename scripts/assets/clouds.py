#!/usr/bin/env python3
"""The cloud library: one map for each kind of cloud, seen from above, that repeats at its edges.

usage: clouds.py [KIND...] [--out FOLDER]        makes assets/skies/KIND.png; src/cloud_kinds.inc describes them
       clouds.py --noise FOLDER                  makes the three-dimensional noise that M_Clouds rounds and frays them with

Low and middle clouds (volumes), 8 bit each:
  red    how early a place is covered: with a share c of the sky covered, all places above 1 - c are. The values are ranks, so it is exact.
  green  how high the cloud grows there, of the thickness of its layer
  blue   how firm it is: 0 frayed and thin, 1 like a cauliflower
  alpha  a second storey: the anvil of a thundercloud
High clouds of ice (thin sheets):
  red    ranks as above;  green  how thick, of the most;  blue  grains and ripples;  alpha  unused (1)
"""
import argparse
import ast
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parent.parent.parent
N = 1024
cv2.setNumThreads(3)

KEYS = ("level", "base", "winter", "thick", "period", "cover", "takes", "depth", "wind", "about")
KINDS = {row[0]: dict(zip(KEYS, row[1:])) for row in (ast.literal_eval("(" + line.strip()[1:-2] + ")")
         for line in (ROOT / "src/cloud_kinds.inc").read_text().splitlines() if line.startswith("{"))}



def fineness(n):
    """Maps of n x n from now on."""
    global N, X, Y
    N = n
    Y, X = np.meshgrid(np.arange(n) / n, np.arange(n) / n, indexing="ij")


fineness(N)


def rank(f):
    """Each place gets the share of the map that is below it."""
    out = np.empty(f.size, np.float32)
    out[np.argsort(f, axis=None, kind="stable")] = np.linspace(0, 1, f.size, dtype=np.float32)
    return out.reshape(f.shape)


def noise(rng, slope=-1.6, low=1, high=None, stretch=1.0, turn=0.0, n=None):
    """Repeats at its edges. Waves from `low` to `high` a period; `stretch`: so many times longer along `turn` (radians)."""
    n = n or N
    high = high or n / 2
    ky, kx = np.meshgrid(np.fft.fftfreq(n) * n, np.fft.fftfreq(n) * n, indexing="ij")
    c, s = np.cos(turn), np.sin(turn)
    k = np.hypot((c * kx + s * ky) * stretch, -s * kx + c * ky)
    with np.errstate(divide="ignore"):
        a = np.where((k >= low) & (k <= high), k ** (slope - .5), 0)
    f = np.fft.ifft2(np.fft.fft2(rng.standard_normal((n, n))) * a).real
    return ((f - f.mean()) / f.std()).astype(np.float32)


def warped(f, dx, dy):
    """f, read dx, dy periods beside."""
    return cv2.remap(np.pad(f, ((0, 1), (0, 1)), mode="wrap").astype(np.float32), ((X + dx) % 1 * N).astype(np.float32), ((Y + dy) % 1 * N).astype(np.float32), cv2.INTER_LINEAR)


def places(rng, many, where=None):
    """Points, more of them where `where` is large."""
    if where is None:
        return rng.random((many, 2))
    p = np.exp(where).ravel().astype(np.float64)
    at = rng.choice(p.size, many, p=p / p.sum())
    return (np.stack([at % N, at // N], 1) + rng.random((many, 2))) / N


def cells(points, warp=(0, 0), near=2):
    """Distances to the nearest points, in periods, and which they are."""
    q = np.stack([(X + warp[0]) % 1, (Y + warp[1]) % 1], -1).reshape(-1, 2)
    d, i = cKDTree(points % 1, boxsize=1).query(q, k=near, workers=3)
    return d.reshape(N, N, near).astype(np.float32), i.reshape(N, N, near)


def heaps(rng, period, small, large, power, many, where, ragged=.35, near=12):
    """Rising bubbles of all sizes: few large, many small. Returns a hill for each place, and how large its heap is (0..1)."""
    u = rng.random(many)
    r = (small ** (1 - power) + u * (large ** (1 - power) - small ** (1 - power))) ** (1 / (1 - power)) / period
    at = places(rng, many, where)
    e = [noise(rng, -1.5, 6, 300) * ragged * .006 * 24000 / period * (small + large) / 1500 for _ in range(2)]
    d, i = cells(at, e, near)
    hill = np.clip(1 - (d / r[i]) ** 2, 0, 1) * (r[i] / r.max()) ** .5
    best = hill.argmax(-1)[..., None]
    f = np.sqrt((hill ** 2).sum(-1))
    size = np.take_along_axis((r[i] / r.max()), best, -1)[..., 0]
    gap = np.exp(-np.min(d / r[i], -1))  # orders the places between them
    return f + 1e-3 * gap, np.clip(size, 0, 1)


def pack(red, green=None, blue=None, alpha=None):
    one = np.ones((N, N), np.float32)
    c = [np.broadcast_to(np.asarray(q if q is not None else d, np.float32), (N, N)) for q, d in ((red, one), (green, one), (blue, one), (alpha, one * 0))]
    return np.clip(np.stack(c, -1) * 255 + .5, 0, 255).astype(np.uint8)


def cumulus(rng, k, small, large, power, many, clump=1.0, streets=None, firm=1.0, ragged=.35):
    where = noise(rng, -1.6, 1, 10) * clump
    if streets:
        bands = warped(np.cos(2 * np.pi * Y * streets).astype(np.float32), 0, noise(rng, -2, 1, 5) * .012)
        where = where * .5 + bands * 2.2
    f, size = heaps(rng, k["period"], small, large, power, many, where, ragged)
    return pack(rank(f + .04 * noise(rng, -1.5, 20, 300) * (f > .02)), .35 + .65 * size ** .7, firm)


def lumps(rng, k, across, open_=False, bands=0, relief=.6):
    """Cells of convection in a sheet; with `bands` waves a period they line up in rolls."""
    at = places(rng, int((k["period"] / across) ** 2))
    for _ in range(2):  # evenly, as convection does
        d, i = cells(at, near=1)
        m = [np.bincount(i.ravel(), ((c - at[i[..., 0], a] + .5) % 1 - .5).ravel(), len(at)) for a, c in enumerate((X, Y))]
        at = (at + np.stack(m, 1) / np.maximum(np.bincount(i.ravel(), minlength=len(at)), 1)[:, None]) % 1
    w = [(noise(rng, -1.6, 4, 200) * .22 + noise(rng, -1.2, k["period"] / across, N / 2) * .16) * across / k["period"] for _ in range(2)]
    d, i = cells(at, w, 2)
    wall = np.clip((d[..., 1] - d[..., 0]) / (across / k["period"]) * 1.2, 0, 1)  # 0 between two cells, 1 in the middle
    f = 1 - wall if open_ else wall ** .7
    if bands:
        f = f * .45 + .55 * (.5 + .5 * warped(np.cos(2 * np.pi * (Y * bands)).astype(np.float32), 0, noise(rng, -1.9, 1, 40) * .55 / bands))
    big = noise(rng, -1.7, 1, 8)
    g = f + .3 * noise(rng, -1.4, 20, 400) + (.28 if not open_ else .5) * big
    return pack(rank(g), np.clip(1 - relief + relief * f + .1 * big, .15, 1), .55)


def threads(rng, k, heads, length, bend, spread):
    """Ice that falls out of heads and is drawn into threads by the wind, which blows faster above."""
    acc = np.zeros((N, N), np.float32)
    clump = noise(rng, -1.7, 1, 7) * 1.6
    at = places(rng, heads, clump)
    L = rng.lognormal(0, .45, heads) * length / k["period"]
    side = rng.normal(0, 1, heads) * .18 + .35 * bend
    slow = [noise(rng, -2.3, 1, 6) * .012 for _ in range(2)]
    weight = rng.lognormal(0, .6, heads)
    for s in np.linspace(0, 1, 420):
        x, y = at[:, 0] - L * s, at[:, 1] + L * side * s ** 2
        ix, iy = (x * N).astype(int) % N, (y * N).astype(int) % N
        x, y = (x + slow[0][iy, ix]) % 1 * N, (y + slow[1][iy, ix]) % 1 * N
        x0, y0 = x.astype(int) % N, y.astype(int) % N
        v = weight * (np.exp(-3.2 * s) * (1 - np.exp(-40 * s - .3)))
        np.add.at(acc, (y0, x0), v.astype(np.float32) * (1 - (y % 1)))
        np.add.at(acc, ((y0 + 1) % N, x0), v.astype(np.float32) * (y % 1))
    wide = np.zeros_like(acc)
    for sigma, share in ((.8, .5), (2.5, .3), (spread, .45)):
        b = cv2.GaussianBlur(np.pad(acc, 64, mode="wrap"), (0, 0), sigma)[64:-64, 64:-64]
        wide += share * b
    wide *= np.exp(.35 * noise(rng, -1.2, 10, 500, stretch=12))
    return wide / np.percentile(wide, 99.3)


def fallen(rng, heads, length, swirl, bend=0.0, fade=1.0, low=2, high=40):
    """Ice that falls out of `heads` and is drawn out by the wind, which is another one at each height: every place holds what came past it, `length`
    periods long. `swirl`: how far eddies push it aside; `bend`: how much its way turns (hooks)."""
    a, b = (noise(rng, -2.1, low, high) for _ in range(2))
    steps = 9
    way = 2.0 ** -steps * length
    dx, dy = way * (1 + .35 * a), way * swirl * b + 0 * a
    f, all_ = heads.copy(), heads.copy()
    keep = np.exp(-fade * 3 * 2.0 ** -steps)
    for _ in range(steps):  # twice as far each time
        all_ = all_ + keep * warped(all_, dx, dy)
        dx, dy = dx + warped(dx, dx, dy), dy + warped(dy, dx, dy) + bend * dx * np.abs(dx)
        keep = keep ** 2
    return all_ / np.percentile(all_, 99.7)


def feathers(rng, many, spread, length, swirl, grain, bend=0.0, veil=.25, group=1.6):
    """Cirrus: fields of heads, each with its trail; the finest threads are heads some 30 m wide."""
    fields = np.clip(noise(rng, -1.6, 2, 11, stretch=1.7) * group - .55, 0, None)
    fine = np.clip(noise(rng, -.6, 24, N / 2, stretch=.35) - spread, 0, None) ** 1.5
    lumps_ = np.clip(noise(rng, -1.1, many, many * 5) - .1, 0, None)
    f = fallen(rng, fields * lumps_ * fine, length, swirl, bend)
    soft = fallen(rng, fields * lumps_, length * .8, swirl, bend)
    return np.clip(f * (1 - veil) + soft * veil, 0, None) * (1 + grain * noise(rng, -1, 60, N / 2, stretch=3))


def sheet(f, grain=None, first=None):
    """A thin sheet: its thickness is the place's own, the ranks say where it appears first."""
    return pack(rank(f if first is None else first), np.clip(f, 0, 1) ** .8, .5 if grain is None else np.clip(.5 + .2 * grain, 0, 1), 1)


def make(kind):
    k, rng = KINDS[kind], np.random.default_rng(sum(map(ord, kind)))
    name = kind.split("_", 1)[-1]
    if kind == "cumulus_humilis": return cumulus(rng, k, 90, 700, 1.9, 1500, 1.0, ragged=.3)
    if kind == "cumulus_mediocris": return cumulus(rng, k, 130, 1300, 1.8, 1300, 1.2)
    if kind == "cumulus_congestus": return cumulus(rng, k, 300, 3000, 1.7, 700, 1.5)
    if kind == "cumulus_fractus": return cumulus(rng, k, 50, 420, 1.7, 1500, 1.2, firm=.15, ragged=1.1)
    if kind == "cumulus_radiatus": return cumulus(rng, k, 150, 900, 1.7, 2600, .8, streets=9)
    if kind == "stratocumulus": return lumps(rng, k, 1500)
    if kind == "stratocumulus_undulatus": return lumps(rng, k, 1100, bands=17)
    if kind == "stratocumulus_open": return lumps(rng, k, 9000, open_=True)
    if kind == "stratus": return pack(rank(noise(rng, -1.6, 1, 200)), np.clip(.75 + .12 * noise(rng, -1.6, 2, 100), .3, 1), .1)
    if kind == "nimbostratus": return pack(rank(noise(rng, -1.8, 1, 60)), np.clip(.85 + .08 * noise(rng, -1.8, 1, 60), .5, 1), .1)
    if name == "calvus" or kind == "cumulonimbus":
        many = 9 if kind == "cumulonimbus" else 14
        at = places(rng, many)
        for _ in range(60):  # apart from each other
            d = (at[:, None] - at[None] + .5) % 1 - .5
            r = np.linalg.norm(d, axis=-1) + np.eye(many)
            at = (at + (d / r[..., None] ** 3 * 2e-5).clip(-.01, .01).sum(1)) % 1
        size = rng.uniform(.55, 1, many)
        towers = np.concatenate([(at[:, None] + rng.normal(0, 1, (many, 26, 2)) * (size * 2600 / k["period"])[:, None, None]).reshape(-1, 2), places(rng, 160)])
        r = np.concatenate([(size[:, None] * rng.uniform(.35, 1, (many, 26)) * 3300).ravel(), rng.uniform(300, 900, 160)]) / k["period"]
        w = [noise(rng, -1.5, 6, 300) * .004 for _ in range(2)]
        d, i = cells(towers, w, 14)
        hill = np.clip(1 - (d / r[i]) ** 2, 0, 1) * (r[i] * k["period"] / 3300) ** .6
        f = np.sqrt((hill ** 2).sum(-1))
        # The anvil spreads with the wind above, to -x of the map as the threads do.
        a = np.zeros((N, N), np.float32)
        for (x, y), s in zip(at, size):
            dx, dy = (X - x + .5) % 1 - .5, (Y - y + .5) % 1 - .5
            along = (-dx * k["period"] / 1000 + 4 * s)
            half = 6.5 * s + .28 * np.clip(along, 0, None)
            a = np.maximum(a, s * np.clip(1.25 - np.hypot(np.where(along > 0, along / (24 * s), along / (7 * s)), dy * k["period"] / 1000 / half) ** 2, 0, 1))
        a = np.clip(a * 1.1 + .10 * noise(rng, -1.3, 4, 300, stretch=5) * (a > .02), 0, 1) if kind == "cumulonimbus" else 0
        near = rank(f + .002 * np.exp(-d[..., 0] / r[i[..., 0]]))
# A dome of a tower is about as high as it is wide; only the large ones reach the top.
        high = (np.clip(1 - (d / r[i]) ** 2, 0, 1) ** .4 * np.clip(r[i] * k["period"] / 2300, .06, 1)).max(-1)
        return pack(near, np.clip(high, .05, 1), 1, a)
    if kind == "altocumulus": return lumps(rng, k, 420, relief=.8)
    if kind == "altocumulus_floccus": return cumulus(rng, k, 90, 330, 1.2, 4500, 1.6, firm=.3, ragged=.9)
    if kind == "altocumulus_castellanus": return cumulus(rng, k, 110, 450, 1.3, 3200, .9, streets=11, firm=.9)
    if kind == "altocumulus_undulatus": return lumps(rng, k, 380, bands=36, relief=.8)
    if kind == "altocumulus_lenticularis":
        f = np.zeros((N, N), np.float32)
        for x, y in places(rng, 16):
            s = rng.uniform(.5, 1)
            dx, dy = (X - x + .5) % 1 - .5 + .02 * np.cos(2 * np.pi * (Y - y)) - .02, (Y - y + .5) % 1 - .5
            f = np.maximum(f, s * np.clip(1 - np.hypot(dx / (.022 * s), dy / (.085 * s)) ** 2, 0, 1))
        return pack(rank(cv2.GaussianBlur(np.pad(f, 64, mode="wrap"), (0, 0), 5)[64:-64, 64:-64] + 1e-3 * noise(rng, -2, 1, 20)), np.clip(f, .05, 1) ** .6, 0)
    if kind == "altostratus": return pack(rank(noise(rng, -1.8, 1, 60, stretch=2)), np.clip(.75 + .12 * noise(rng, -1.7, 1, 120, stretch=3), .3, 1), 0)
    if kind == "cirrus_fibratus": return sheet(feathers(rng, 6, .3, .30, .28, .10))
    if kind == "cirrus_uncinus": return sheet(feathers(rng, 9, .5, .16, .22, .08, bend=9, veil=.15, group=1.4))
    if kind == "cirrus_spissatus":
        f = np.clip(noise(rng, -1.7, 2, 300, stretch=2.2) - .5, 0, None)
        return sheet(feathers(rng, 5, -.4, .10, .6, .15, veil=.55, group=2))
    if kind == "cirrocumulus":
        # Grains nearly everywhere, ripples only here and there.
        grains, ripples = (lumps(rng, k, 190, bands=b, relief=.9)[..., 1] / 255. for b in (0, 58))
        share = np.clip(.15 + .6 * noise(rng, -2, 1, 12), 0, .8)
        r = warped(grains * (1 - share) + ripples * share, .02 * noise(rng, -2, 1, 24), .02 * noise(rng, -2, 1, 24))
        patch = np.clip(.5 + .45 * noise(rng, -1.5, 1, 30), 0, 1.4)
        return sheet(patch * (.12 + .88 * r), 3 * (r - .5), patch + .15 * r + 1e-3 * noise(rng, -1, 20, 300))
    if kind == "cirrostratus": return sheet(np.clip(.6 + .16 * noise(rng, -1.7, 1, 80, stretch=5) + .25 * feathers(rng, 5, 0, .35, .3, .05, veil=.5, group=1), .05, 1))
    if kind == "contrails":
        f = np.zeros((N, N), np.float32)
        for i in range(9):
            old, turn, at = rng.random() ** 1.5, rng.choice([.3, .45, 1.9, -.7]) + rng.normal(0, .06), rng.random(2)
            along, off = ((X - at[0] + .5) % 1 - .5) * np.cos(turn) + ((Y - at[1] + .5) % 1 - .5) * np.sin(turn), -((X - at[0] + .5) % 1 - .5) * np.sin(turn) + ((Y - at[1] + .5) % 1 - .5) * np.cos(turn)
            wide = (60 + 1900 * old) / k["period"]
            off = off + noise(rng, -1.8, 4, 60) * .002 * old
            f = np.maximum(f, (1 - .75 * old) * np.exp(-(off / np.maximum(wide, .6 / N)) ** 2) * np.clip((.42 - np.abs(along)) / .08, 0, 1) * np.clip(1 + .4 * old * noise(rng, -1.2, 10, 300), 0, 2))
        return sheet(f + 1e-3 * noise(rng, -2, 1, 20))
    raise SystemExit(f"clouds: there is no kind {kind}; there are {' '.join(KINDS)}")


# Low and middle clouds: which computed air (les.py), how many copies of it lie over each other so that the sky can be covered more, whether they may be
# turned (not when wind made streets), how much water is taken away (g/kg), layers of the file.
AIRS = {"cumulus_humilis": ("cumulus_humilis", 3, True, 0, 63), "cumulus_mediocris": ("cumulus_mediocris", 3, True, 0, 127), "cumulus_congestus": ("cumulus_congestus", 3, True, 0, 127),
        "cumulus_fractus": ("cumulus_humilis", 4, True, .22, 63), "cumulus_radiatus": ("cumulus_radiatus", 2, False, 0, 63), "stratocumulus": ("stratocumulus", 1, True, 0, 63),
        "stratocumulus_undulatus": ("stratocumulus_undulatus", 1, False, 0, 63), "stratocumulus_open": ("stratocumulus_open", 2, True, 0, 63),
        "cumulonimbus": ("cumulonimbus", 2, False, 0, 127), "cumulonimbus_calvus": ("cumulonimbus_calvus", 2, False, 0, 127), "altocumulus": ("altocumulus", 1, True, 0, 63),
        "altocumulus_floccus": ("altocumulus_floccus", 2, True, 0, 63), "altocumulus_undulatus": ("altocumulus_undulatus", 1, False, 0, 63),
        "altocumulus_castellanus": ("altocumulus_castellanus", 2, False, 0, 63)}
CLEAR = .4  # of 1: the value at the edge of a cloud. Above it the root of the water, 3 g/kg at 1; below it that of what is missing, 2 g/kg at 0.


def coded(s):
    return np.where(s > 0, CLEAR + (1 - CLEAR) * np.sqrt(np.clip(s, 0, 3) / 3), CLEAR - CLEAR * np.sqrt(np.clip(-s, 0, 2) / 2)).astype(np.float32)


def order(cover):
    """From how much stands over each place: which share of the sky is covered when this cloud comes in. Clouds that touch part where they are thinnest."""
    n = len(cover)
    pad = n // 4
    big = np.pad(cover, pad, mode="wrap")
    soft = cv2.GaussianBlur(big, (0, 0), n / 90)
    top = (soft == cv2.dilate(soft, np.ones((3, 3), np.uint8))) & (soft > .02)
    seeds = cv2.connectedComponents(top.astype(np.uint8))[1]
    basin = cv2.watershed(cv2.cvtColor(255 - (np.sqrt(np.clip(soft / np.percentile(soft, 99.5), 0, 1)) * 255).astype(np.uint8), cv2.COLOR_GRAY2BGR), seeds.astype(np.int32))
    basin = cv2.dilate(np.maximum(basin, 0).astype(np.float32), np.ones((3, 3), np.uint8)).astype(np.int32)[pad:-pad, pad:-pad]
    # A cloud across the edge of the map has one number on both sides.
    same = {}
    def root(i):
        while i in same: i = same[i]
        return i
    for a, b in ((basin[0], basin[-1]), (basin[:, 0], basin[:, -1])):
        for i, j in zip(a, b):
            i, j = root(i), root(j)
            if i != j: same[max(i, j)] = min(i, j)
    basin = np.vectorize(root, otypes=[np.int32])(np.arange(basin.max() + 1))[basin]
    covered = np.bincount(basin.ravel(), (cover > 1).ravel().astype(float), basin.max() + 1)
    turn = np.random.default_rng(3).permutation(len(covered))
    share = np.zeros(len(covered))
    share[turn] = np.cumsum(covered[turn]) / cover.size
    return share[basin].astype(np.float32), covered.sum() / cover.size


def volume(kind, airs):
    """A field of clouds that was computed, as a flat picture of 8 x 8 or 8 x 16 squares: first the order, then the layers from below."""
    air, copies, turns, less, layers = AIRS[kind]
    d = np.load(airs / f"{air}.npz")
    s, dx, dz, rho = d["s"].astype(np.float32) - less, float(d["dx"]), float(d["dz"]), d["rho"][:, None, None]
    rng = np.random.default_rng(sum(map(ord, kind)))
    n = s.shape[1]
    whole = s.copy()
    for i in range(1, copies):
        c = np.roll(s, tuple(rng.integers(0, n, 2)), (1, 2))
        if turns: c = np.rot90(c, i, (1, 2))
        whole = np.maximum(whole, c[:, ::-1] if i % 2 else c)
    water = np.clip(whole, 0, None) * rho
    each = (water > .01).mean((1, 2))
    low, high = np.flatnonzero(each > max(2e-5, .02 * each.max() if low_only(kind) else 0))[[0, -1]]
    low, high = max(low - 1, 0), min(high + 2, len(s) - 1)
    depth = .15 * water.sum(0) * dz
    first, most = order(depth)
    at = np.linspace(low, high, layers)
    k = np.clip(at.astype(int), 0, len(s) - 2)
    v = coded(whole)
    v = v[k] + (v[k + 1] - v[k]) * (at - k)[:, None, None]
    tiles = np.concatenate([first[None], v])
    print(f"clouds: {kind}: period {n * dx:.0f}, thick {(high - low) * dz:.0f}, base {float(d['bottom']) + (low + .5) * dz:.0f}, covers up to {most:.2f}", flush=True)
    return tiles


def squares(tiles):
    return (np.clip(np.concatenate([np.concatenate(list(tiles[r:r + 8]), 1) for r in range(0, len(tiles), 8)]), 0, 1) * 255 + .5).astype(np.uint8)


def layer(kind):
    """Sheets, and the lenses behind mountains: air that is lifted as a whole hardly turns over, and waves of all lengths say where it is thicker."""
    rng = np.random.default_rng(sum(map(ord, kind)))
    n, layers = 512, 63
    h = (np.arange(layers) + .5) / layers
    small = lambda f: cv2.resize(f, (n, n), interpolation=cv2.INTER_AREA)
    wave = lambda *a, **k: small(noise(rng, *a, **k))
    if kind == "altocumulus_lenticularis":
        water, where = np.full((layers, n, n), -1.5, np.float32), np.zeros((n, n), np.float32)
        y, x = np.meshgrid((np.arange(n) + .5) / n, (np.arange(n) + .5) / n, indexing="ij")
        for px, py in places(rng, 15):
            size, bend = rng.uniform(.5, 1), rng.uniform(-.25, .25)
            dy = (y - py + .5) % 1 - .5
            dx = (x - px + .5) % 1 - .5 + bend * dy + 1.6 * dy ** 2 / size
            r = np.hypot(dx / (.026 * size), dy / (.075 * size)) ** 2
            r = r + .10 * wave(-2, 2, 14)
            where = np.maximum(where, np.clip(1.6 - r, 0, None) * 40)
            for step in range(rng.integers(1, 4)):  # plates over each other
                mid, thick = .22 + .24 * step, (.13 - .02 * step) * size
                f = 1 - r * (1 + .25 * step) - ((h[:, None, None] - mid - .05 * (1 - r)) / thick) ** 2
                water = np.maximum(water, .45 * np.minimum(f, 1))
        return np.concatenate([order(where)[0][None], coded(water)])
    top, foot, most, rough = {"stratus": (.92, .22, .35, .12), "nimbostratus": (.97, .10, .5, .05), "altostratus": (.95, .15, .12, .08)}[kind]
    much = wave(-1.6, 2, 60, stretch=1.6)
    under = np.clip(foot + rough * (wave(-1.5, 3, 90) * .7 + wave(-1.2, 20, 200) * .3), .02, .6)
    over = np.clip(top - rough * .5 * np.abs(wave(-1.4, 4, 120)), .5, .98)
    f = np.minimum((h[:, None, None] - under) / .12, (over - h[:, None, None]) / .06)
    water = np.where(f > 0, most * (1 + .25 * much) * np.clip(f, 0, 1), np.clip(f, -1, 0) * .8)
    return np.concatenate([rank(-wave(-1.7, 1, 40))[None], coded(water.astype(np.float32))])


def low_only(kind):
    return kind.startswith("cumulus_fractus")


def volume_noise(folder):
    """T_CloudShape: 128^3, red billows (Perlin made round by Worley), green and blue finer Worley; T_CloudEdge: 32^3, three octaves of Worley.
    As flat pictures of 16 x 8 and 8 x 4 slices."""
    rng = np.random.default_rng(11)

    def worley(n, many):
        g = np.stack(np.meshgrid(*[np.arange(many)] * 3, indexing="ij"), -1).reshape(-1, 3)
        p = ((g + rng.random(g.shape)) / many) % 1
        q = (np.stack(np.meshgrid(*[np.arange(n)] * 3, indexing="ij"), -1).reshape(-1, 3) + .5) / n
        d = cKDTree(p, boxsize=1).query(q, workers=3)[0].reshape(n, n, n) * many
        return np.clip(1 - d / 1.05, 0, 1)

    def perlin(n, low, high, slope):
        k = np.sqrt(sum(q ** 2 for q in np.meshgrid(*[np.fft.fftfreq(n) * n] * 3, indexing="ij")))
        with np.errstate(divide="ignore"):
            a = np.where((k >= low) & (k <= high), k ** (slope - 1), 0)
        f = np.fft.ifftn(np.fft.fftn(rng.standard_normal((n, n, n))) * a).real
        return np.clip(.5 + f / f.std() / 5, 0, 1)

    even = lambda f: np.clip((f - np.percentile(f, .5)) / np.ptp(np.percentile(f, [.5, 99.5])), 0, 1)

    def flat(channels, across, path):
        v = np.stack([even(c) for c in channels], -1)
        n = len(v)
        rows = [np.concatenate(list(v[r * across:(r + 1) * across]), 1) for r in range(n // across)]
        out = (np.concatenate(rows, 0) * 255 + .5).astype(np.uint8)
        cv2.imwrite(str(path), np.dstack([out[..., ::-1], np.full(out.shape[:2], 255, np.uint8)]))

    folder.mkdir(parents=True, exist_ok=True)
    w = {m: worley(128, m) for m in (4, 8, 16, 32)}
    billow = .625 * w[4] + .25 * w[8] + .125 * w[16]
    p = perlin(128, 3, 48, -1.5)
    flat([np.clip(billow + p * (1 - billow) * .55, 0, 1), .625 * w[8] + .25 * w[16] + .125 * w[32], .7 * w[16] + .3 * w[32]], 16, folder / "T_CloudShape.png")
    e = {m: worley(32, m) for m in (2, 4, 8, 12)}
    flat([.625 * e[2] + .25 * e[4] + .125 * e[8], .7 * e[4] + .3 * e[8], .6 * e[8] + .4 * e[12]], 8, folder / "T_CloudEdge.png")


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("kinds", nargs="*")
    a.add_argument("--out", type=Path, default=ROOT / "assets/skies")
    a.add_argument("--noise", type=Path)
    a.add_argument("--airs", type=Path, default=ROOT / "build/les", help="what les.py computed")
    a = a.parse_args()
    if a.noise:
        return volume_noise(a.noise)
    a.out.mkdir(parents=True, exist_ok=True)
    for kind in a.kinds or KINDS:
        if KINDS[kind]["level"] < 2:
            cv2.imwrite(str(a.out / f"{kind}.png"), squares(volume(kind, a.airs) if kind in AIRS else layer(kind)), [cv2.IMWRITE_PNG_COMPRESSION, 7])
            continue
        fineness(2048 if kind.startswith("cirr") or kind == "contrails" else 1024)
        cv2.imwrite(str(a.out / f"{kind}.png"), cv2.cvtColor(make(kind), cv2.COLOR_RGBA2BGRA), [cv2.IMWRITE_PNG_COMPRESSION, 9])
        print("clouds:", kind, flush=True)


if __name__ == "__main__":
    main()

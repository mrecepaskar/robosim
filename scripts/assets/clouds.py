#!/usr/bin/env python3
"""The cloud library: one file for each kind of cloud, that repeats at its edges.

usage: clouds.py [KIND...] [--out FOLDER] [--airs FOLDER]   makes assets/skies/KIND.png; src/cloud_kinds.inc describes them
       clouds.py --noise FOLDER                             makes the three-dimensional noise that M_Clouds frays them with

Low and middle clouds are volumes, most of them computed by les.py, whose files are read from --airs. The file is a grey picture of 8 squares a row:
first the order in which places come in as the share of the sky grows, then 63 or 127 layers from below; see coded().
High clouds of ice are thin sheets, one map of four channels:
  red    ranks: with a share c of the sky covered, all places above 1 - c are;  green  how thick, of the most;  blue  grains and ripples;  alpha  unused (1)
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


def pack(red, green=None, blue=None, alpha=None):
    one = np.ones((N, N), np.float32)
    c = [np.broadcast_to(np.asarray(q if q is not None else d, np.float32), (N, N)) for q, d in ((red, one), (green, one), (blue, one), (alpha, one * 0))]
    return np.clip(np.stack(c, -1) * 255 + .5, 0, 255).astype(np.uint8)


def lumps(rng, k, across, bands=0, relief=.6):
    """Cells of convection in a sheet; with `bands` waves a period they line up in rolls."""
    at = places(rng, int((k["period"] / across) ** 2))
    for _ in range(2):  # evenly, as convection does
        d, i = cells(at, near=1)
        m = [np.bincount(i.ravel(), ((c - at[i[..., 0], a] + .5) % 1 - .5).ravel(), len(at)) for a, c in enumerate((X, Y))]
        at = (at + np.stack(m, 1) / np.maximum(np.bincount(i.ravel(), minlength=len(at)), 1)[:, None]) % 1
    w = [(noise(rng, -1.6, 4, 200) * .22 + noise(rng, -1.2, k["period"] / across, N / 2) * .16) * across / k["period"] for _ in range(2)]
    d, i = cells(at, w, 2)
    wall = np.clip((d[..., 1] - d[..., 0]) / (across / k["period"]) * 1.2, 0, 1)  # 0 between two cells, 1 in the middle
    f = wall ** .7
    if bands:
        f = f * .45 + .55 * (.5 + .5 * warped(np.cos(2 * np.pi * (Y * bands)).astype(np.float32), 0, noise(rng, -1.9, 1, 40) * .55 / bands))
    big = noise(rng, -1.7, 1, 8)
    g = f + .3 * noise(rng, -1.4, 20, 400) + .28 * big
    return pack(rank(g), np.clip(1 - relief + relief * f + .1 * big, .15, 1), .55)


def fallen(rng, heads, length, swirl, bend=0.0, fade=1.0, low=2, high=40):
    """Ice that falls out of `heads` and is drawn out by the wind, which is another one at each height: every place holds what came past it, `length`
    periods long. `swirl`: how far eddies push it aside; `bend`: how much its way turns (hooks)."""
    a, b = (noise(rng, -2.1, low, high) for _ in range(2))
    steps = 9
    way = 2.0 ** -steps * length
    dx, dy = way * (1 + .35 * a), way * swirl * b + 0 * a
    all_ = heads.copy()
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
AIRS = {"cumulus_humilis": ("cumulus_humilis@30", 3, True, 0, 63), "cumulus_mediocris": ("cumulus_mediocris@30", 3, True, 0, 63), "cumulus_congestus": ("cumulus_congestus@45", 2, True, 0, 127),
        "cumulus_fractus": ("cumulus_humilis@30", 3, True, .08, 63), "cumulus_radiatus": ("cumulus_radiatus@40", 2, False, 0, 63), "stratocumulus": ("stratocumulus@35", 1, True, 0, 63), "stratus": ("stratus@40", 1, True, .05, 63),
        "stratocumulus_undulatus": ("stratocumulus_undulatus@35", 1, False, 0, 63), "stratocumulus_cells": ("stratocumulus_cells@81", 1, True, 0, 63),
        "cumulonimbus": ("cumulonimbus@35", 1, False, 0, 127), "cumulonimbus_calvus": ("cumulonimbus@25", 1, False, 0, 127), "altocumulus": ("altocumulus@15", 1, True, .07, 63),
        "altocumulus_floccus": ("altocumulus_castellanus@10", 1, True, .05, 63), "altocumulus_undulatus": ("altocumulus_undulatus@10", 1, False, .1, 63),
        "altocumulus_castellanus": ("altocumulus_castellanus@20", 2, False, 0, 63)}
MELT, SOFT = .8, .2  # as in M_Clouds
CLEAR = .4  # of 1: the value at the edge of a cloud. Above it the root of the water, 3 g/kg at 1; below it that of what is missing, 2 g/kg at 0.


def coded(s):
    return np.where(s > 0, CLEAR + (1 - CLEAR) * np.sqrt(np.clip(s, 0, 3) / 3), CLEAR - CLEAR * np.sqrt(np.clip(-s, 0, 2) / 2)).astype(np.float32)


def order(v, depth, rng, across, torn=0):
    """Which share of the sky is covered when the cloud over a place comes in. v: coded water, layers first; depth: optical, seen from below.
    Clouds melt where they are thin, and in whole regions; nothing is cut out, for that would leave walls. M_Clouds takes MELT away from v, softly, over SOFT."""
    n = v.shape[1]
    pad = n // 4
    soft = lambda f, r: cv2.GaussianBlur(np.pad(f.astype(np.float32), pad, mode="wrap"), (0, 0), r)[pad:-pad, pad:-pad]
    f = np.log(soft(depth, across) + .3)
    big = cv2.resize(noise(rng, -1.7, 1, 9), (n, n), interpolation=cv2.INTER_AREA)
    g = -(f - f.mean()) / f.std() - .7 * big
    if torn:  # a sheet has ragged rims
        g += torn * cv2.resize(noise(rng, -1.25, 9, 200), (n, n), interpolation=cv2.INTER_AREA)
    g = rank(g)
    top = v.max(0) - CLEAR
    at = np.linspace(-SOFT, 1, 80)
    for _ in range(4):  # until a share asked for is the share seen
        seen = np.array([(top - MELT * np.clip((g - t) / SOFT, 0, 1) > .02).mean() for t in at])
        most = seen[-1]
        g = np.interp(g, at, np.maximum.accumulate(seen + np.arange(80) * 1e-6)).astype(np.float32)
    return g, most


def volume(kind, airs):
    """A field of clouds that was computed, as a flat picture of 8 x 8 or 8 x 16 squares: first the order, then the layers from below."""
    air, copies, turns, less, layers = AIRS[kind]
    air, minute = air.split("@")
    found = {int(p.stem.rsplit("_", 1)[1]): p for p in airs.glob(f"{air}_*.npz") if p.stem.rsplit("_", 1)[0] == air}
    if not found:
        raise SystemExit(f"clouds: {airs} has no air for {kind}; run scripts/assets/les.py {air} --out {airs}")
    d = np.load(found[min(found, key=lambda m: abs(m - int(minute)))])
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
    at = np.linspace(low, high, layers)
    k = np.clip(at.astype(int), 0, len(s) - 2)
    ice = np.clip((float(d["bottom"]) + np.arange(len(s)) * dz - 5500) / 3500, 0, 1)
    if ice.max() > 0 and kind.startswith("cumulonimbus"):
        # What has frozen far up is few large crystals: they hide much less than droplets do, and falling they blur the anvil.
        whole = np.where(whole > 0, whole * (1 - .9 * ice)[:, None, None], whole)
        v = coded(whole)
        for i in range(len(v) - 2, -1, -1):
            if ice[i] > 0:
                f = cv2.GaussianBlur(np.pad(v[i], 16, mode="wrap"), (0, 0), .5 + 2.5 * ice[i])[16:-16, 16:-16]
                v[i] = np.maximum(f, np.where(v[i + 1] > CLEAR, v[i + 1] - 4e-4 * dz, 0))
    else:
        v = coded(whole)
    v = v[k] + (v[k + 1] - v[k]) * (at - k)[:, None, None]
    first, most = order(v, depth, rng, (45 if kind in ("altocumulus", "altocumulus_undulatus") else 250) / dx, .4 if kind.startswith("strat") else 0)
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
        v = coded(water)
        return np.concatenate([order(v, where, rng, 3)[0][None], v])
    top, foot, most, rough = {"nimbostratus": (.97, .10, .5, .05), "altostratus": (.95, .15, .12, .08)}[kind]
    much = wave(-1.6, 2, 60, stretch=1.6)
    under = np.clip(foot + rough * (wave(-1.5, 3, 90) * .7 + wave(-1.2, 20, 200) * .3), .02, .6)
    over = np.clip(top - rough * .5 * np.abs(wave(-1.4, 4, 120)), .5, .98)
    f = np.minimum((h[:, None, None] - under) / .12, (over - h[:, None, None]) / .06)
    water = np.where(f > 0, most * (1 + .25 * much) * np.clip(f, 0, 1), np.clip(f, -1, 0) * .8)
    v = coded(water.astype(np.float32))
    return np.concatenate([order(v, np.clip(water, 0, None).sum(0), rng, 4)[0][None], v])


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

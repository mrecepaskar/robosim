#!/usr/bin/env python3
"""Trees by numbers: any species of species.py at any age, in the open or in a forest, through the whole year.
usage: trees.py                              the library: every species young, grown and old
       trees.py SPECIES ...                  only these
       trees.py SPECIES --age 140 [--height 21] [--crowd 0.6] [--seed 5] --name my_tree
It writes models to assets/models. How they look in which month is told by robosim:weather season="10.5"."""
import argparse
import pickle
import sys
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

import cv2
import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt, gaussian_filter, map_coordinates
from scipy.spatial import cKDTree

import grow
import leaves
from gltf import CACHE, Part
from species import SPECIES

OUT = Path(__file__).resolve().parents[2] / "assets/models"
BAKED = CACHE / "baked" / "trees"
CREDIT = "Grown by scripts/assets/trees.py of robosim; bark from polyhaven.com, CC0"
SHEET, CELL, TILES = 2048, 512, 3
# The sheet: nine sprays, and below them two whole boughs for trees seen from afar.
FAR = [(1, 3), (2, 3)]
# name: share of the years after which it is full-grown, how crowded it stands
KINDS = {"young": (.22, 0.0), "": (1.0, 0.0), "old": (2.2, 0.0), "pole": (.45, 1.0), "forest": (1.1, 1.0), "forest2": (.85, .75)}
SHADE, STEPS = 64, 31  # added to v: the root of how much of the sky a spray sees, 0 to 31, see RobosimWorld.cpp
UP = grow.UP
unit = grow.unit


def reaches(s):
    """Metres that one picture of a twig shows."""
    return 1.15 if s.get("weep", 0) > .8 else .95 if s.get("needle", {}).get("kind") == "pine" else max(.62, 2.4 * s.get("size", 0))


def sized(name, age, crowd=0.0, height=None, seed=1):
    """What a tree of so many years looks like in numbers, for grow.py: it grows with a height between 8.5 and 19 and is scaled then."""
    s = SPECIES[name]
    f = age / s["years"]
    share = lambda k: (1 - np.exp(-k * f)) / (1 - np.exp(-k))
    rng = np.random.default_rng([seed, int(age), len(name), *name.encode()])
    high = height or s["height"] * share(3.0) * (1 + .04 * crowd) * rng.uniform(.95, 1.05)
    wide = s["width"] * share(2.0) * (1 - (.12 if s.get("whorl") else .28) * crowd) * rng.uniform(.93, 1.07) * (high / (s["height"] * share(3.0)) if height else 1)
    thick = s["trunk"] * (f ** .85 if f < 1 else 1 + .55 * np.log(f)) * (1 - .32 * crowd)
    base = s["base"] * min(1, .45 + .55 * f) + (.0 if not crowd else crowd * max(0, (.50 if "pine" in name else .33) - s["base"]) * min(1, .55 + .45 * f))
    grown = np.clip(high, 8.5, 19)
    k = high / grown
    out = {**s, "height": grown, "width": max(wide / k, 1.0), "base": max(base * grown, .12), "trunk": thick / 2 / k, "scale": k, "seed": seed, "real": high, "age": age}
    conical = s.get("whorl") or (s.get("young") == "cone" and f < .42)
    if conical:
        out["whorls"] = s["whorls"] * grown / min(s["height"], 19) * 1.05 if f >= .42 else s["whorls"] * 1.15
        out["angle"], out["cone"] = s["whorl_angle"], True
        out.pop("plates", None)
    else:
        old = np.clip((f - 1) / 1.2, 0, 1)
        young = np.clip(1 - f / .8, 0, 1)
        out["angle"] = tuple(a * (1 - .22 * young - .12 * crowd) + 6 * old for a in s["angle"])
        out["leader"] = float(np.clip(s["leader"] + .22 * young + .14 * crowd - .14 * old, .35, .97))
        out["bumps"] = s.get("bumps", 1.0 if "needle" in s and s["needle"]["kind"] == "scale" else 1.4 if "needle" in s else 2.0)
        out["stray"] = (.45 if "needle" in s else .75) * (1 - .55 * crowd)
        out["limbs"] = max(6, int(s["limbs"] * (1 - .25 * young)))
        out["gaps"] = s.get("gaps", -.55 if "needle" in s else -.30) + .22 * old
        out["widest"] = min(.75, s["widest"] + .12 * crowd)
        if "plates" in s:
            out["plates"] = s["plates"] / k
            if f < .6:
                out.pop("plates")
    volume = 4 / 3 * np.pi * (out["width"] / 2) ** 2 * (out["height"] - out["base"]) / 2
    out["room"] = max(s["room"] * min(1, (out["width"] / 7) ** .5), (volume / 4300) ** (1 / 3))
    out["reach"] = reaches(s)
    out["long"] = max(1.72 * out["room"] * k * s["spray"] / .75, .52 * min(1, high / 6) ** .5)     # of a spray, real metres
    return out


def ragged(p, parent, r, leafy, seen, near):
    """Points that need sprays although the room between the boughs is there: a branch that one sees must not end as a bare spike.
    leafy: points with sprays; seen: how thick a branch is where its wood ends; near: how far from there the next spray may be."""
    next_ = np.full(len(p), -1)
    for i in np.argsort(r[1:], kind="stable") + 1:         # the thickest child is written last
        next_[parent[i]] = i
    ends = np.flatnonzero((r > seen) & (next_ >= 0) & (r[next_] <= seen))
    far, _ = cKDTree(p[leafy]).query(p[ends])
    out = []
    for i in ends[far > near]:
        while next_[i] >= 0:
            i = next_[i]
            out.append(i)
    # Thin twigs in the gaps and below the crown: as few sprays as leave none of them bare.
    tips = np.flatnonzero(next_ < 0)
    far = cKDTree(p[np.concatenate([leafy, np.array(out, int)])]).query(p[tips])[0]
    while len(tips) and far.max() > 1.7 * near:
        i = far.argmax()
        out.append(tips[i])
        far = np.minimum(far, np.linalg.norm(p[tips] - p[tips[i]], axis=1))
    return np.setdiff1d(np.array(out, int), leafy)


def curtains(s, p, rng, begin):
    """Long thin shoots of a weeping tree, which hang in tresses from its outer twigs: points, the number of the one above each, and how far below its
    twig each hangs. They end at unequal heights, so that one sees the trunk between them."""
    size, step = s["scale"], .62 * s["long"] / s["scale"]
    far = np.hypot(*p[begin, :2].T)
    begin = begin[(far > .04 * s["width"]) & (p[begin, 2] > .36 * s["height"])]
    heads = np.empty((0, 3))
    order = rng.permutation(begin)
    for i in order[np.argsort(-p[order, 2] - rng.uniform(0, 3, len(order)))]:      # the highest first: no bare twigs look out of the top
        room = s.get("apart", .85) * np.clip(1.9 - 1.5 * p[i, 2] / s["height"], .5, 1)
        if not len(heads) or np.linalg.norm((heads - p[i]) * [1, 1, .45], axis=1).min() > room / size:
            heads = np.vstack([heads, p[i]])
    more, whose, hang = [], [], []
    for head in heads:
        out = unit(head * [1, 1, 0] + 1e-6)
        low = (.21 + .13 * grow.lumps(np.random.default_rng([s["seed"], 5]), head[None] * [1, 1, 0], .22 * s["width"])[0]) * s["height"]
        for _ in range(rng.integers(1, 4)):                 # a tress of a few
            at, before, swing = head + (rng.normal(0, .10, 3) * [1, 1, .5] + .18 * UP) / size, -1, rng.uniform(.25, .8)
            end = max(low + rng.normal(0, .06) * s["height"], .9 / size)
            for k in range(int(min((at[2] - end) / step, rng.uniform(3.0, 6.5) / size / step)) + 1):
                more.append(at)
                whose.append(before)
                hang.append(head[2] - at[2])
                before = len(more) - 1
                at = at + step * unit(out * swing * .55 ** k + [*rng.normal(0, .035, 2), -1])
    return np.array(more), np.array(whose), np.maximum(hang, 0)


def crown(s, p, parent, r, rng, own=0.0135, hangs=None):
    """Sprays on all thin branches, 6 points and 4 triangles each, in the scale of the skeleton. hangs: of curtains(), how far each point hangs."""
    way = unit(p - p[np.maximum(parent, 0)])
    thin = np.flatnonzero((r < own) & (p[:, 2] > s["base"] * .8))
    ends = np.bincount(np.maximum(parent[1:], 0), minlength=len(p)) == 0
    if hangs is not None:
        thin, dice = np.arange(len(p)), np.zeros((len(p), 2))
    elif "needle" not in s:  # boughs of a metre, with room between them that one sees into
        thin = thin[grow.lumps(rng, p[thin] * s["scale"], .75) + .7 * grow.lumps(rng, p[thin] * s["scale"], 2.2) > -.10]
        dice = rng.random((len(p), 2))
        thin = thin[ends[thin] | (p[thin, 2] >= s["height"] - 2) | (dice[thin].min(1) <= s["leafy"])]     # only these get sprays
        sure = ragged(p, parent, r, thin, own / 1.5, .55 * s["long"] / s["scale"])
        thin = np.concatenate([thin, sure])
        dice[sure] = 0
    middle = np.array([0, 0, s["base"] + .42 * (s["height"] - s["base"])])
    size = np.array([s["width"] / 2, s["width"] / 2, (s["height"] - s["base"]) / 2])
    size = np.maximum(size, .35 * size.max())
    kind = s.get("needle", {}).get("kind")
    flat, brush, weep = kind in ("fir", "spruce", "cedar") or s.get("flat"), kind == "pine", s.get("weep", 0)
    long_ = s["long"] / s["scale"]
    side_ = int(np.clip(round(s["long"] / s["reach"]), 1, 3))
    out_p, out_n, out_uv = [], [], []
    for i in thin:
        for k in range((2 if ends[i] else 1) + (0 if brush else 1) if hangs is None else 1):
            if not ends[i] and (rng.random() if "needle" in s else dice[i, k]) > s["leafy"] and p[i][2] < s["height"] - 2:
                continue
            tip = ends[i] and k == 0
            side = unit(np.cross(way[i], UP) * rng.choice([-1, 1]) + rng.normal(0, .35, 3))
            if s.get("cone") or kind in ("fir", "spruce"):  # flat fans, and twigs that hang between them
                hanging = k == (2 if ends[i] else 1)
                to = unit(way[i] + (side * .55 if not ends[i] else side * .3 * k) + [0, 0, rng.normal(-.05, .08) + (.25 if brush else 0)])
                roll = rng.normal(0, .48) + (rng.choice([-1, 1]) * rng.uniform(.8, 1.35) if hanging else 0)
            elif flat:
                to = unit(way[i] * [1, 1, .25] * (1.2 if tip else .5) + side * [1, 1, .3] * (.3 if tip else 1) + [0, 0, rng.normal(.02, .08)])
                roll = rng.normal(0, .5)
            else:
                to = unit(way[i] * (1.3 if tip else .45) + side * (.25 if tip else 1) + [0, 0, rng.normal(.02, .16) + (.45 if brush else 0)])
                roll = rng.normal(0, .55) + (rng.choice([-1, 1]) * .9 if k else 0)
            if hangs is not None:
                to, roll = unit(way[i] * [1, 1, 0] * (parent[i] >= 0) + [*rng.normal(0, .05, 2), -1]), rng.uniform(-1.5, 1.5)
            elif weep:
                to = unit(to * [1, 1, .4] * (1.05 - weep * .72) - UP * weep * rng.uniform(.6, 1.1))
            across = unit(np.cross(to, UP) + 1e-6)
            across = np.cos(roll) * across + np.sin(roll) * np.cross(across, to)
            face = np.cross(across, to)
            if face[2] < 0:
                face, across = -face, -across
            long = long_ * rng.uniform(.85, 1.25) * (np.clip((s["height"] + .8 - p[i][2]) / 3.5, .85, 1) if s.get("cone") else 1) * (1 + .5 * weep)
            slim = .72 if kind in ("fir", "spruce") else 1     # a frond, not a leaf
            if hangs is not None:
                long, slim = long_ * rng.uniform(.95, 1.15), .5
            hang = rng.uniform(.08, .26) * long * (1 - .6 * bool(brush or weep)) * (hangs is None)
            c, d = rng.integers(TILES - side_ + 1, size=2)
            flip = rng.random() < .5
            out = unit((p[i] + to * long / 2 - middle) / size ** 2 * size.mean())
            for t in (0, .5, 1):
                spine = p[i] - to * .02 + to * long * t * (1 - .06 * t) - UP * hang * t ** 2
                for x in (0, 1):
                    out_p.append(spine + across * long * slim * (.3 if hangs is not None and parent[i] < 0 and not t else 1) * (x - .5) - UP * .05 * long * (min(1, 2 * t) if "fall" in s else 1))
                    # The crown takes the light as a body, each spray a little its own way.
                    out_n.append(unit(.62 * out + .38 * unit(face - to * (t - .5) * .6 + across * (x - .5) * .6) + .18 * UP))
                    u = 1 - x if flip else x
                    if hangs is not None:                   # the shoots fill the middle half of their picture
                        u = .25 + .5 * u
                    deep = 0 if hangs is None else 1 + round(4 * s["scale"] * (hangs[i] - to[2] * long * t))     # quarters of a metre: RobosimWorld.cpp reads them
                    out_uv.append((deep + (c + side_ * (.004 + .992 * u)) * CELL / SHEET, (d + side_ * (.998 - .994 * t)) * CELL / SHEET))
    many = len(out_p) // 6
    f = np.array([[0, 1, 3], [0, 3, 2], [2, 3, 5], [2, 5, 4]])
    return Part("", np.array(out_p), np.array(out_n), np.array(out_uv), (f[None] + 6 * np.arange(many)[:, None, None]).reshape(-1, 3))


def light(top, stem, crowd, *more):
    """What a crown does to its own light: each spray looks where the leaves around it leave room, and knows how much sky comes through to it.

    The leaves are counted in cells of a third of a metre. In a forest others stand all around, as dense as this one."""
    cards = top.p.reshape(-1, 6, 3)
    many = len(cards)
    middle = cards.mean(1)
    area = np.linalg.norm(cards[:, 1] - cards[:, 0], axis=1) * np.linalg.norm(cards[:, 4] - cards[:, 0], axis=1) * .55
    high = max(top.p[:, 2].max(), stem.p[:, 2].max())
    cell = float(np.clip(high / 70, .12, .33))
    lo, hi = top.p.min(0) - 2, top.p.max(0) + 2
    shape = np.ceil((hi - lo) / cell).astype(int) + 1
    leaves_ = np.zeros(shape, np.float32)
    a, b = [v.ravel() for v in np.meshgrid([.17, .5, .83], [.17, .5, .83])]
    spots = (cards[:, None, 0] + (cards[:, None, 1] - cards[:, None, 0]) * a[None, :, None] + (cards[:, None, 4] - cards[:, None, 0]) * b[None, :, None]).reshape(-1, 3)
    np.add.at(leaves_, tuple(np.round((spots - lo) / cell).astype(int).clip(0, shape - 1).T), np.repeat(area / 9, 9))
    leaves_ /= cell ** 3                                    # square metres in a cubic metre
    seen = gaussian_filter(leaves_, .16 / cell)
    if crowd:                                               # the neighbours, a little lower
        x, y = [lo[k] + cell * np.arange(shape[k]) for k in (0, 1)]
        out = np.hypot(x[:, None], y[None]) > np.percentile(np.hypot(*top.p[:, :2].T), 93)
        z = lo[2] + cell * np.arange(shape[2])
        there = (z > np.percentile(top.p[:, 2], 4)) & (z < .84 * high)
        seen = np.where(out[:, :, None] & there[None, None], np.maximum(seen, .55 * crowd), seen)
    # Sky from 18 directions, more of it from above.
    k = np.arange(18)
    up = np.sqrt((k + .5) / 18)
    turn = k * 2.39996
    ways = np.column_stack([np.sqrt(1 - up ** 2) * np.cos(turn), np.sqrt(1 - up ** 2) * np.sin(turn), up])
    def open_(places, reach):
        steps = np.concatenate([np.arange(.22, 2, .22), np.arange(2, reach, .6)])
        wide, sky = np.gradient(steps), np.zeros(len(places))
        for way in ways:
            at = (places[:, None] + way * steps[None, :, None] - lo) / cell
            deep = map_coordinates(seen, at.reshape(-1, 3).T, order=1, mode="constant" if not crowd else "nearest").reshape(len(places), -1) @ wide
            sky += np.exp(-.55 * deep) / len(ways)
        return sky
    sky = open_(middle, 9)
    most = max(np.percentile(sky, 97), .25)
    sky = np.clip(sky / most, 0, 1)
    for part in (stem, *more):      # the wood below knows it too, in sixteen steps of 128: RobosimWorld.cpp reads them
        spots, which = np.unique(np.round(part.p / .4).astype(int), axis=0, return_inverse=True)
        bare = np.clip(open_(spots * .4, max(9, .8 * high)) / most, 0, 1)[which.ravel()]
        part.uv = part.uv - np.floor(part.uv.min(0)) + np.column_stack([np.zeros(len(bare)), 128 * (1 + np.round(bare ** .5 * 15))])
    # A bough of half a metre to two metres has a bright and a dark side.
    slope = sum(share * np.stack(np.gradient(gaussian_filter(leaves_, size / cell)), -1) * size for size, share in ((.35, .9), (.9, 1.0)))
    at = (middle - lo) / cell
    out = -np.column_stack([map_coordinates(slope[..., i], at.T, order=1) for i in range(3)])
    size = np.linalg.norm(out, axis=1, keepdims=True)
    out = out / np.maximum(size, 1e-6) * np.clip(size / np.percentile(size, 40), 0, 1)
    n = top.n.reshape(-1, 6, 3)
    own = unit(np.cross(cards[:, 1] - cards[:, 0], cards[:, 4] - cards[:, 0]))
    own *= np.where((own * (out + .3 * UP)).sum(1, keepdims=True) < 0, -1, 1)
    top.n = domed(cards, unit(.62 * out[:, None] + .80 * own[:, None] + .12 * n + .10 * UP), .35).reshape(-1, 3)
    top.uv = top.uv + np.column_stack([np.zeros(len(top.uv)), np.repeat(SHADE + np.round(sky ** .5 * STEPS), 6)])
    return sky


def leaning(p, rng, much):
    """In a forest hardly a trunk is plumb: it leans to where there was light, and turned up again when there was light elsewhere."""
    turn, high = rng.uniform(0, 6.28, 2), p[:, 2].max()
    z = np.maximum(p[:, 2], 0)
    out = lambda a: np.array([np.cos(a), np.sin(a), 0])
    return p + much * (rng.uniform(.03, .07) * z[:, None] * out(turn[0]) + rng.uniform(.012, .022) * high * np.sin(z / high * rng.uniform(4, 6.5))[:, None] * out(turn[1]))


def tree(name, age, crowd=0.0, height=None, seed=1):
    """Wood near and far, crown; metres, standing on the origin; and what sized() says."""
    s = sized(name, age, crowd, height, seed)
    rng = np.random.default_rng(seed)
    p, parent = grow.conifer(s, rng) if s.get("cone") else grow.skeleton(s, rng)
    p = leaning(p, np.random.default_rng([seed, 41]), 0 if not crowd else .35 if s.get("needle", {}).get("kind") in ("fir", "spruce") else 1)
    r = grow.thickness(parent, s["trunk"], .0045 / s["scale"] ** .5)
    p, lines = grow.chains(p, parent, r)
    s["tile"] = s["bark"][1] / s["scale"]
    k = s["scale"] ** .5
    # What loses its leaves shows all its branches in winter: without the thin ones the twigs would float in the air.
    near = grow.wood(s, p, r, lines, rng, (.012 if s.get("cone") else .004 if "fall" in s else .009) / k, (16, 3), 2, .0085 / k if "fall" in s else 0)
    far = grow.wood(s, p, r, lines, rng, .018 / k, (7, 3), 1)
    if "fall" in s:
        s["mid"] = grow.wood(s, p, r, lines, rng, .0055 / k, (9, 3), 1, .0085 / k)
        s["mid"].p = s["mid"].p * s["scale"]
    if s.get("weep", 0) > .8:
        p_, parent_, hangs = curtains(s, p, rng, np.flatnonzero(r < max(.0135 / k, 1.6 * .0045 / k)))
        top = crown(s, p_, parent_, np.zeros(len(p_)), rng, hangs=hangs)
    else:
        top = crown(s, p, parent, r, rng, max(.0135 / k, 1.6 * .0045 / k))
    for part in (near, far, top):
        part.p = part.p * s["scale"]
    light(top, near, crowd, far, *([s["mid"]] if "mid" in s else []))
    if s.get("bare"):
        s["far"] = [boughs(p * s["scale"], [*lines, *lines], top, rng, .45 * s["long"], 1, wider) for wider in (1.25, 1.35)]
    elif name.startswith("dead") and s.get("cone"):   # boughs without needles are no closed surfaces: from afar they are fewer and larger ones of the same twigs
        s["far"] = [sparse(top, .5, 1.36), sparse(top, .29, 1.75)]
    elif s.get("cone"):
        s["far"] = [boughs(p * s["scale"], lines, top, rng, .55 * s["long"], *how) for how in ((1, 1.3), (.85, 1.6))]
    return near, far, top, s


def boughs(p, lines, top, rng, twig, share, wider):
    """The crown of a conifer from afar: each branch that leaves the stem is one picture of a whole bough along its curve, and a narrow one that
    hangs from it. So one sees from above the star that it is, with dark between its rays, and not a ball."""
    stem = {0, *max(lines, key=lambda one: p[one[1][-1]][2] - p[one[1][0]][2])[1]}
    middle, highest = top.p.reshape(-1, 6, 3).mean(1), top.p[:, 2].max()
    near = cKDTree(middle)
    normal, shade = top.n.reshape(-1, 6, 3)[:, 0], np.floor(top.uv.reshape(-1, 6, 2)[:, 0, 1])
    out_p, out_n, out_uv = [], [], []
    for start, line in lines:
        if start not in stem or line[0] in stem or rng.random() > share:
            continue
        way = p[[start, *line]]
        if len(way) < 3:
            way = np.array([way[0], way.mean(0), way[-1]])
        long = np.linalg.norm(np.diff(way, axis=0), axis=1).sum()
        spine = np.array([way[0], way[len(way) // 2], way[-1] + unit(way[-1] - way[-2]) * 2.8 * twig])     # as far as the sprays at its tip reach
        spine[2, 2] = min(spine[2, 2], highest)
        to = unit(spine[2] - spine[0])
        flat = unit(np.cross(to, UP) + 1e-6)
        _, close = near.query(spine + [0, 0, .05], k=5)
        n, sky = unit(normal[close].mean(1)), int(np.clip(round(shade[close].mean()), SHADE, SHADE + STEPS))
        cell = FAR[int(long > 2.3)]
        # Twigs hang to both sides of a bough like a roof, and below it like a curtain: seen from the side it hides the stem.
        for roll, wide in ((rng.normal(.5, .12), .85), (rng.normal(-.5, .12), .85), (rng.choice([-1, 1]) * rng.uniform(1.15, 1.5), .6)):
            across = np.cos(roll) * flat + np.sin(roll) * np.cross(flat, to)
            face = unit(np.cross(across, to))
            face = face if face[2] >= 0 else -face
            width = (.48 * long + .7 * twig * min(1, .25 + (highest - spine[2, 2]) / 3)) * wide * wider     # and the tip of the tree is thin
            flip = rng.random() < .5
            for i, t in enumerate((0, .5, 1)):
                for x in (0, 1):
                    out_p.append(spine[i] + across * width * (x - .5) - UP * .07 * width * (.5 if wide == 1 else 3 * t * (1 - t)))
                    out_n.append(unit(.75 * n[i] + .35 * face + .35 * across * (x - .5)))
                    u = 1 - x if flip else x
                    out_uv.append(((cell[0] + .004 + .992 * u) * CELL / SHEET, sky + (cell[1] + .998 - .994 * t) * CELL / SHEET))
    many = len(out_p) // 6
    return Part("", np.array(out_p), np.array(out_n), np.array(out_uv), (top.index[:4] + 6 * np.arange(many)[:, None, None]).reshape(-1, 3))


# ---- pictures ----

def sprays(name):
    """Nine twigs of a species: the pictures of leaves.spray in one, 1536 pixels wide."""
    s = SPECIES[name]
    rng = np.random.default_rng([7, *name.encode()])
    scans = [leaves.leaf(rng, **s["leaf"]) for _ in range(4)] if "leaf" in s else []
    reach = reaches(s)
    n = CELL * TILES
    if scans:   # where leaves would cover the whole twig some are missing: from afar such a twig looks like a single huge leaf
        full = np.mean([(leaves.spray(np.random.default_rng(k), s, scans, CELL // 2, reach)["a"] > .5).mean() for k in (1, 2)])
        s = dict(s, keep=float(np.log(1 - .34) / np.log(1 - max(full, .34))))
    out = {}
    for k in range(TILES * TILES):
        one = bare(s, 100 + k, reach, .4) if s.get("bare") else leaves.spray(rng, s, scans, CELL, reach)
        for key, v in one.items():
            out.setdefault(key, np.zeros((n, n, *v.shape[2:]), np.float32))[k // TILES * CELL:(k // TILES + 1) * CELL, k % TILES * CELL:(k % TILES + 1) * CELL] = v
    y, x = np.mgrid[0:CELL, 0:CELL] / CELL
    rim = np.hypot((x - .5) / .42, (y - .62) / .55) ** 1.5   # what is inside lies in the shade of the rest, new growth is at the tips
    solid = out["a"] > .5
    rgb = out["rgb"] = out["rgb"] * np.tile(np.clip((.42 if "needle" in s else .62) + (.95 if "needle" in s else .55) * rim, 0, 1.6), (TILES, TILES))[..., None]
    print(f"{name}: {solid.mean():.0%} covered", flush=True)
    out["rgb"] = rgb * (np.dot(s["colour"], [.3, .6, .1]) / (rgb[solid].mean(0) @ [.3, .6, .1])) if solid.any() else rgb
    return out


def bark(name, which="bark"):
    """The images of the bark in the colour of the species."""
    kind, _, tint = SPECIES[name]["bark"]
    tint = SPECIES[name].get("bark_high", tint) if which == "bark_high" else tint
    maps = dict(grow.bark(kind))
    file = BAKED / f"{name}_{which}.jpg"
    rgb = np.asarray(Image.open(maps["color"]).convert("RGB").resize((1024, 1024), Image.LANCZOS), float) / 255
    Image.fromarray((np.clip(rgb ** 2.2 * tint, 0, 1) ** (1 / 2.2) * 255).astype(np.uint8)).save(file, quality=88)
    maps["color"] = file
    return maps


def facing(p, share):
    """Sprays, six corners each, turned towards an eye in the south. Those of a crown lie flat, and a flat picture seen from its edge is a line;
    real leaves stand out of the plane of their twig on all sides."""
    q = p.reshape(-1, 6, 3)
    middle = q.mean(1, keepdims=True)
    q = q - middle
    m = np.cross(q[:, 1] - q[:, 0], q[:, 2] - q[:, 0])
    m /= np.maximum(np.linalg.norm(m, axis=1, keepdims=True), 1e-9)
    m = np.where(m[:, 1:2] > 0, -m, m)
    axis = np.cross(m, [0, -1, 0])
    sine = np.linalg.norm(axis, axis=1, keepdims=True)
    axis = (axis / np.maximum(sine, 1e-9))[:, None]
    angle = (share * np.arctan2(sine, -m[:, 1:2]))[:, None]
    q = q * np.cos(angle) + np.cross(np.broadcast_to(axis, q.shape), q) * np.sin(angle) + axis * (axis * q).sum(2, keepdims=True) * (1 - np.cos(angle))
    return (q + middle).reshape(-1, 3)


def cluster(sheet, wide, seed, kind):
    """A whole bough in one picture, as it looks from afar: `wide` times as large as a spray, CELL x CELL pixels. It begins below in the middle.
    kind: "fan" for the flat boughs of firs, else ("tufts": closer) a loose crowd of twigs that all reach outward. Light at the tips, dark within."""
    rng, n = np.random.default_rng(seed), 2 * CELL
    flat = lambda v: v if v.ndim == 3 else v[..., None]
    layers = [(("rgb", "id", "vein"), sheet["a"]), (("wood",), sheet["wood_a"]), (("bloom",), sheet["bloom_a"])]
    data = [np.dstack([flat(sheet[k]) for k in keys] + [cover]).astype(np.float32) for keys, cover in layers]
    out = [np.zeros((n, n, d.shape[2]), np.float32) for d in data]
    own = n / wide
    spots = []                                              # place, heading, size, how far out
    if kind == "fan":
        thin = np.clip((sheet["a"] > .5).mean() / .17, .6, 1)    # the thinner the twigs, the closer they stand: the bough is as full as with others
        last = .97 - 1 / wide                               # the tip of the bough is in the picture, too
        for t in np.arange(.02, last, .30 * thin / wide):
            spots.append((np.array([rng.normal(0, .01), t]), rng.normal(0, .1), 1, t))
            for v in (-1, 1):
                long = (.47 - .38 * t / last) * rng.uniform(.7, 1.1) * min(1, .55 + 2.2 * t)
                angle = v * rng.normal(.98, .1)
                for u in np.arange(.36 / wide, max(long - .5 / wide, .37 / wide), .36 * thin / wide):
                    spots.append((np.array([0, t]) + u * np.array([np.sin(angle), np.cos(angle)]), angle * rng.uniform(.75, 1.05), .85, .25 + .55 * t / last + 1.1 * u))
    elif kind == "curtain":     # shoots side by side, that hang down from the edge of the picture
        for _ in range(int(9 * wide ** 1.5)):
            y = rng.uniform(0, 1) ** 1.3
            spots.append((np.array([rng.uniform(-.44, .44), .02 + y * (.94 - .8 / wide)]), rng.normal(0, .04), .8, rng.uniform(.3, 1)))
    else:
        # Many small twigs at random: large ones, or such that keep away from each other, are blots and polka dots from afar.
        cover = (sheet["a"] > .5).mean()                  # many thin twigs, few that are full of broad leaves
        for _ in range(max(3, int(2.6 * np.clip(.52 / cover, 1.1, 3.0) * (1.7 if kind == "tufts" else 1) * wide ** 2))):
            turn, far = rng.uniform(-1.5, 1.5), np.sqrt(rng.random())
            at = np.array([(.5 - .50 / wide) * far * np.sin(turn), .02 + (.98 - .85 / wide) * far * np.cos(turn) ** .5])
            spots.append((at, turn * .6 + rng.normal(0, .5), np.clip(.40 * np.exp(rng.normal(0, .25)), .25, .7), far + rng.uniform(-.3, .3)))
    spots.sort(key=lambda s: s[3] + rng.normal(0, .12))
    for (x, y), turn, size, far in spots:
        size = size * own / CELL
        c, d = rng.integers(TILES, size=2)
        cos, sin = np.cos(turn) * size, np.sin(turn) * size
        x, y = n * (.5 + x), n * (.985 - y)                 # there the foot of the twig comes to lie
        move = np.array([[cos, -sin, x - cos * CELL / 2 + sin * CELL * .98], [sin, cos, y - sin * CELL / 2 - cos * CELL * .98]])
        light = (.26 + 1.1 * np.clip(far, 0, 1)) * np.exp(rng.normal(0, .24))
        for to, v in zip(out, data):
            if v.shape[2] == 4 and not v[..., 3].any():
                continue
            one = cv2.warpAffine(v[d * CELL:(d + 1) * CELL, c * CELL:(c + 1) * CELL], move, (n, n), flags=cv2.INTER_NEAREST)
            on = one[..., -1] > .4
            keep = one[on]
            keep[:, :1 if v is data[1] else 3] *= light
            to[on] = keep
    two = lambda v: v.reshape(CELL, 2, CELL, 2, -1)
    cover = [two(o[..., -1:]).mean((1, 3))[..., 0] for o in out]
    mean = lambda o: two(o[..., :-1] * o[..., -1:]).sum((1, 3)) / np.maximum(two(o[..., -1:]).sum((1, 3)), 1e-3)
    green, wood, flower = map(mean, out)
    ids = np.where(out[0][::2, ::2, -1] > .4, out[0][::2, ::2, 3], 0)
    shown = cover[0] > .5
    rgb = green[..., :3] * sheet["rgb"][sheet["a"] > .5].mean() / max(green[..., :3][shown].mean(), 1e-4)
    return dict(rgb=rgb, a=cover[0], id=ids, vein=green[..., 4], wood=wood[..., 0], wood_a=np.minimum(cover[1] * 1.5, 1), bloom=flower, bloom_a=cover[2])


def bare(s, seed, long, fine=1.0):
    """A bough without needles in one picture, `long` metres from its foot below to its tip: a limb, side twigs that sink towards their ends, twiglets on these.
    One sees through it. fine: how long its twiglets are and how thick its wood, against those of a whole bough."""
    rng, n = np.random.default_rng(seed), 4 * CELL
    light, cover = np.zeros((n, n), np.float32), np.zeros((n, n), np.uint8)
    metre = n * .96 / long

    def line(at, to, thick, bright):
        width = max(fine * thick * metre, 5)                 # what is thinner than a pixel would vanish from afar
        way = np.round(np.array([at, to]) * [n, -n] + [n / 2, n * .985]).astype(np.int32)
        for picture, v in ((light, bright), (cover, 1)):
            cv2.line(picture, tuple(map(int, way[0])), tuple(map(int, way[1])), v, int(round(width)))

    bend = rng.normal(0, .05)
    spine = lambda t: np.array([bend * np.sin(2.6 * t), t * .96 * room])
    apart, room = .050 * fine ** .4 / long, .5 + .5 * fine ** .15    # twiglets at the tip and the sides stay within the picture
    for t in np.arange(.04, .97, apart):
        for v in (-1, 1):
            if rng.random() < .16:                           # broken off
                continue
            reach = (.40 * room * (1 - t) ** .8 + .05) * min(1, .45 + 2.4 * t) * rng.uniform(.45, 1.1)
            angle, at = v * rng.normal(1.08, .16), spine(t + rng.uniform(0, apart))
            bright = rng.uniform(.65, 1.25)
            steps_ = max(2, int(reach * long / (.10 * fine ** .6)))
            for k in range(steps_):
                angle += v * rng.normal(-.05, .09)
                to = at + reach / steps_ * np.array([np.sin(angle), np.cos(angle)])
                line(at, to, .011 * (1 - .6 * k / steps_), bright)
                for w in (-1, 1, -1, 1):
                    if rng.random() < .85:
                        turn = angle + w * rng.uniform(.5, 1.0)
                        line(to, to + rng.uniform(.05, .16) * fine / long * np.array([np.sin(turn), np.cos(turn)]), .004, bright * rng.uniform(.8, 1.15))
                at = to
    for t in np.arange(0, 1, .02):
        line(spine(t), spine(t + .02), (.040 * (1 - t) + .008) * fine ** .7, .95)
    small = lambda v: v.reshape(CELL, 4, CELL, 4).mean((1, 3))
    a = small(cover.astype(np.float32))
    rgb = (small(light) / np.maximum(a, 1e-3))[..., None] * np.array(s["colour"])
    none = np.zeros((CELL, CELL), np.float32)
    return dict(rgb=rgb, a=np.minimum(a * 1.5, 1), id=none, vein=none, wood=none, wood_a=none, bloom=np.zeros((CELL, CELL, 3), np.float32), bloom_a=none)


def upper(part, start):
    """A part in two: below a height, which is not the same all around, and above it."""
    p = part.p[part.index].mean(1)
    high = p[:, 2] > start * (1 + .12 * np.sin(3 * np.arctan2(p[:, 1], p[:, 0]) + p[:, 2]))
    return [Part("", part.p, part.n, part.uv, part.index[m]) for m in (~high, high)]


BOUGHS = (2.3, 4.2)    # sprays along a short and a long bough of a conifer
CLUSTERS = (1.8, 2.5)  # how much wider the sprays of the two far levels are


def domed(p, n, share):
    """Normals of sprays, six corners each, that lean outward from the middle of each: a bough is a cushion with a light and a dark side."""
    out = p - p.mean(1, keepdims=True)
    return unit(n + share * out / np.maximum(np.linalg.norm(out, axis=2, keepdims=True), 1e-9))


def fewer(top, share, level):
    """Some of the sprays, those larger and with the picture of a whole branch, so that leaves stay as large as they are."""
    wider, cell = CLUSTERS[level], FAR[level]
    order = np.random.default_rng(2).permutation(len(top.p) // 6)
    pick = np.sort(order[:max(8, int(len(order) * share))])
    uv = top.uv.reshape(-1, 6, 2)[pick]
    shade, hangs = np.floor(uv[:, :1, 1:]), np.floor(uv[..., :1])
    uv = uv - hangs * [1, 0]
    lo, hi = uv.min(1, keepdims=True), uv.max(1, keepdims=True)
    uv = (np.array(cell) + .004 + .992 * (uv - lo) / (hi - lo)) * CELL / SHEET + shade * [0, 1] + hangs * [1, 0]
    p, n = top.p.reshape(-1, 6, 3)[pick], top.n.reshape(-1, 6, 3)[pick]
    middle = p.mean(1, keepdims=True)
    out = middle - top.p.mean(0)  # they do not reach out of the crown
    p = middle - out * [.07, .07, .03] * (wider - 1) / 1.3 + (p - middle) * wider
    n = domed(p, n, .55)
    return Part("", p.reshape(-1, 3), n.reshape(-1, 3), uv.reshape(-1, 2), (top.index[:4] + 6 * np.arange(len(pick))[:, None, None]).reshape(-1, 3))


def pictured(s):
    """How many sprays wide the two pictures of boughs are. The surfaces that show them are large, and larger still in the levels made of them:
    a picture of too few twigs would have leaves as long as an arm there, and a crown would look like a lettuce."""
    if s.get("needle", {}).get("kind") in ("fir", "spruce"):
        return 3.2, 6.0
    return BOUGHS if s.get("whorl") else (3.6, 5.8)


def sparse(part, share, wider):
    """A crown for some hundred metres: a few of the sprays of a far one, larger in the same measure. A picture of a whole tree would be
    cheaper, but it takes the light in another way: one would see it change."""
    p, n = part.p.reshape(-1, 6, 3), part.n.reshape(-1, 6, 3)
    pick = np.sort(np.random.default_rng(3).permutation(len(p))[:max(8, int(len(p) * share))])
    p, n, uv = p[pick], n[pick], part.uv.reshape(-1, 6, 2)[pick]
    middle = p.mean(1, keepdims=True)
    out = middle - part.p.mean(0)
    p = middle - out * [.10, .10, .04] + (p - middle) * wider
    return Part("", p.reshape(-1, 3), n.reshape(-1, 3), uv.reshape(-1, 2), (part.index[:4] + 6 * np.arange(len(pick))[:, None, None]).reshape(-1, 3))


def steps(name, high, stem, crowns, mid=None):
    """From how many metres on a tree is drawn how: [(metres, mesh)] of its wood and of its crown."""
    k, needles = float(np.clip(high / 14, .55, 1.7)), "needle" in SPECIES[name]
    if SPECIES[name].get("bare"):    # thin boughs, larger than they are, would look like leaves
        light = sparse(crowns[1], .5, 1.2)
        far = sparse(light, .45, 1.3)
        return {"stem": [(round(75 * k), stem), (round(330 * k), None)],
                "crown": [(round(48 * k), crowns[0]), (round(74 * k), crowns[1]), (round(122 * k), light), (round(330 * k), far), (round(750 * k), sparse(far, .5, 1.3))]}
    light = sparse(crowns[1], *((.5, 1.3) if SPECIES[name].get("whorl") else (.36, 1.5)))
    far = sparse(light, .45, 1.75)
    return {"stem": [*([(round(34 * k), mid)] if mid else []), (round((75 if mid or "dead" in name else 24) * k), stem), (round((210 if needles else 165) * k), None)],
            "crown": [(round(46 * k), crowns[0]), (round(74 * k), crowns[1]), (round(122 * k), light), (round(330 * k), far), (round(750 * k), sparse(far, .5, 1.4))]}


def write_sheet(name, folder, file, sheet, clusters):
    """The pictures of a species with those of its boughs, and the file that tells its year."""
    s = SPECIES[name]
    whole_ = {}
    for key in ("rgb", "a", "id", "vein", "wood", "wood_a", "bloom", "bloom_a"):
        v = sheet[key]
        big = whole_[key] = np.zeros((SHEET, SHEET, *v.shape[2:]), np.float32)
        big[:v.shape[0], :v.shape[1]] = v
        for (x, y), one in zip(FAR, clusters):
            big[y * CELL:(y + 1) * CELL, x * CELL:(x + 1) * CELL] = one[key]
    byte = lambda v: (np.clip(v, 0, 1) * 255 + .5).astype(np.uint8)
    if sheet["seasonal"]:  # twigs and trunks are in the other picture: they neither turn nor fall
        whole_["a"] = whole_["a"] * (whole_["id"] > 0)
    spread = lambda v, a: v[tuple(distance_transform_edt(a < .4, return_distances=False, return_indices=True))]
    save = lambda rgb, a, path, size=SHEET: Image.fromarray(np.dstack([byte(rgb), byte(a * 1.1)]), "RGBA").resize((size, size), Image.BOX).save(path)
    save(spread(whole_["rgb"], whole_["a"]) ** (1 / 2.2), whole_["a"], folder / f"{file}.png")
    (folder / f"{file}.png.season").unlink(missing_ok=True)
    if sheet["seasonal"] or "bloom" in s:
        more = np.dstack([whole_["id"], whole_["vein"], whole_["wood"] * .5])
        save(spread(more, np.maximum(whole_["a"], whole_["wood_a"])), whole_["wood_a"], folder / f"{file}_season.png")
        pair = lambda v: " ".join(f"{x:g}" for x in v)
        text = [f"picture {file}_season.png", f"twig {pair(sheet['twig'])}", f"late {s.get('late', 0):g}"]
        if sheet["seasonal"]:
            text += [f"out {pair(s['out'])}", f"turn {pair(s['turn'])}", f"fall {pair(s['fall'])}", "autumn " + "  ".join(pair(c) for c in s["autumn"])]
        if "bloom" in s:
            save(spread(whole_["bloom"], whole_["bloom_a"]) ** (1 / 2.2), whole_["bloom_a"], folder / f"{file}_bloom.png", SHEET // 2)
            text.append(f"bloom {file}_bloom.png {pair(s['bloom']['time'])}")
        (folder / f"{file}.png.season").write_text("\n".join(text) + "\n")


def bake(name, kinds=None, file=None, height=None, seed=None):
    """{kind: ({part: (Part, maps)}, height, radius of the trunk, levels)} of a species. kinds: {name: (age in years, crowd)}."""
    s = SPECIES[name]
    kinds = kinds or {k: (f * s["years"], crowd) for k, (f, crowd) in KINDS.items()}
    file = file or name
    BAKED.mkdir(parents=True, exist_ok=True)
    kept = BAKED / f"{file}.pickle"
    newest = max((Path(__file__).parent / f).stat().st_mtime for f in ("trees.py", "leaves.py", "grow.py", "species.py"))
    if kept.exists() and kept.stat().st_mtime > newest and seed is None:
        return pickle.loads(kept.read_bytes())
    sheet = sprays(name)
    maps = bark(name)
    colour = np.asarray(Image.open(maps["color"]).convert("RGB").resize((512, 512)), float) / 255
    # Seen from far, twigs and trunk are one colour: mostly that of the bark.
    twig, skin = np.array(s.get("twig", (.10, .08, .055))), (colour ** 2.2).mean((0, 1))
    sheet["needles"], sheet["seasonal"], sheet["twig"] = "needle" in s, "fall" in s, twig + s.get("skin", .6) * (skin * (twig.sum() / skin.sum()) - twig)
    out = {}
    for number, (kind, (age, crowd)) in enumerate(kinds.items()):
        near, far, top, now = tree(name, age, crowd, height, (seed or 11) + number)
        high = max(top.p[:, 2].max(), near.p[:, 2].max())
        levels = steps(name, high, far, now["far"] if "far" in now else [fewer(top, .55, 0), fewer(top, .33, 1)], now.get("mid"))
        out[kind] = ({"stem": (near, maps), "crown": (top, {"color": BAKED / f"{file}_sheet.png"})}, float(high), now["trunk"] * now["scale"], levels)
        if "bark_high" in s:
            low, thin = upper(near, .42 * high)
            out[kind][0].update(stem=(low, maps), upper=(thin, bark(name, "bark_high")))
            both = [(metres, upper(part, .42 * high) if part else (None, None)) for metres, part in levels["stem"]]
            levels.update(stem=[(metres, parts[0]) for metres, parts in both], upper=[(metres, parts[1]) for metres, parts in both])
        print(f"  {file} {kind or 'grown'}: {age:.0f} years, {high:.1f} m, trunk {2 * out[kind][2]:.2f} m, {len(near.index)} + {len(top.index)} triangles", flush=True)
    write_sheet(name, BAKED, f"{file}_sheet", sheet, [bare(s, 5 + k, 1.9 + 1.7 * k) if s.get("bare") else cluster(sheet, wide, 5 + k, "fan" if s.get("needle", {}).get("kind") in ("fir", "spruce") else "tufts" if s.get("needle", {}).get("kind") == "cedar" else "curtain" if s.get("weep", 0) > .8 else "") for k, wide in enumerate(pictured(s))])
    kept.write_bytes(pickle.dumps(out))
    return out


def models(name, kinds=None, file=None, height=None, seed=None, only=("", "young", "old")):
    """Writes tree_NAME, whose images the others of its species use, tree_NAME_young ...; returns their parts with these images."""
    import re

    import plants
    file = file or name
    baked = bake(name, kinds, file, height, seed)
    main, ready = f"tree_{file}", {}
    for kind in sorted(baked, key=len):
        parts, high, radius, levels = baked[kind]
        if ready:
            parts = {part: (shape, ready[""][0][part][1]) for part, (shape, _) in parts.items()}
        if kind in only:
            model = main + (f"_{kind}" if kind else "")
            plants.scatter(OUT, model, {"tree": (parts, [(0, 0, 0, 0, 1)], levels)}, CREDIT, [(0, 0, 0, radius, high * .6)], tones={"crown": SPECIES[name].get("tone", (1, 1, 1))})
            if not ready:
                text = (OUT / main / "model.sdf").read_text()
                parts = {part: (shape, re.search(rf'<visual name="tree_{part}">.*?(<material>.*?</material>)', text)[1]) for part, (shape, _) in parts.items()}
                for more in BAKED.glob(f"{file}_sheet*"):
                    (OUT / main / "textures" / more.name).write_bytes(more.read_bytes())
        ready[kind] = (parts, high, radius, levels)
    return ready


def shapes(name):
    """Makes the shapes that stand() takes, and keeps them; returns them."""
    s = SPECIES[name]
    # Half as old: the size of most trees beside a road or a field.
    return bake(name), bake(name, {"mid": (.36 * s["years"], 0.0), "mid2": (.52 * s["years"], .25)}, f"{name}_mid")


def stand(name, at, high, rng, crowded=None, most=3):
    """Trees of a species for a world of its own images: at x y z, about `high` metres each; crowded: those within a wood; of `most` shapes.
    ({label: (parts, rows, levels)}, {label: about}, {label_part: tone}, radius and height of every trunk)"""
    s = SPECIES[name]
    grown, mid = shapes(name)
    baked = {k: v for k, v in grown.items() if k not in ("forest", "forest2", "pole") or crowded is not None} | mid
    names = list(baked)
    tall = np.array([baked[k][1] for k in names])
    dense = np.array([k in ("forest", "forest2", "pole") for k in names])
    # The shape whose own height is near: a large tree made small would have the leaves of a bush.
    odds = np.exp(-(np.log(np.asarray(high)[:, None] / tall) / .28) ** 2) + 1e-9
    if crowded is not None:
        odds *= np.where(dense == np.asarray(crowded)[:, None], 1, .04)
    odds /= odds.sum(1, keepdims=True)
    odds[:, np.argsort(-odds.sum(0))[min(most, 1 + len(odds) // 12):]] = 0
    which = (odds.cumsum(1) / odds.sum(1, keepdims=True) < rng.random(len(odds))[:, None]).sum(1).clip(0, len(names) - 1)
    rows = np.column_stack([at, rng.uniform(0, 2 * np.pi, len(at)), high / tall[which]])
    leaf, wood = {"color": BAKED / f"{name}_sheet.png"}, None
    kinds, about, tones, trunks = {}, {}, {}, np.zeros((len(at), 2))
    for i, k in enumerate(names):
        m = which == i
        if not m.any():
            continue
        parts, natural, radius, levels = baked[k]
        # These worlds are wide: most of their trees are more than a kilometre off, a dozen pixels high.
        metres, last = levels["crown"][-1]
        light = sparse(last, .36, 1.6)
        levels = {**levels, "crown": [*levels["crown"], (round(1.4 * metres), light), (round(2.6 * metres), sparse(light, .45, 1.45))]}
        label = f"{name}_{k or 'grown'}"
        wood = wood or parts["stem"][1]
        kinds[label] = ({part: (shape, leaf if part == "crown" else wood if part == "stem" else maps) for part, (shape, maps) in parts.items()}, rows[m], levels)
        flat = parts["crown"][0].p[:, :2]
        about[label] = dict(species=name, height=natural, crown=2 * np.percentile(np.hypot(*(flat - np.median(flat, axis=0)).T), 90), trunk=2 * radius)
        tones[f"{label}_crown"] = s.get("tone", (1, 1, 1))
        trunks[m] = np.column_stack([radius * rows[m, 4], high[m]])
    return kinds, about, tones, trunks


def one(name):
    models(name)
    return name


if __name__ == "__main__":
    ask = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ask.add_argument("species", nargs="*")
    ask.add_argument("--age", type=float, help="years")
    ask.add_argument("--height", type=float, help="metres, when it is not that of its age")
    ask.add_argument("--crowd", type=float, default=0, help="0 in the open, 1 in a dense forest: a high and narrow crown")
    ask.add_argument("--seed", type=int, default=1, help="another number, another tree")
    ask.add_argument("--name", help="of the model, tree_NAME")
    ask.add_argument("--jobs", type=int, default=3)
    want = ask.parse_args()
    for chosen in want.species:
        if chosen not in SPECIES:
            sys.exit(f"{chosen}: not one of {' '.join(SPECIES)}")
    if want.age:
        chosen = want.species[0]
        models(chosen, {"": (want.age, want.crowd)}, want.name or f"{chosen}_{want.age:.0f}", want.height, want.seed)
    else:
        with ProcessPoolExecutor(want.jobs) as pool:  # it tells when one is killed for want of memory; a Pool would wait for ever
            for done in as_completed([pool.submit(one, name) for name in want.species or SPECIES]):
                print("done", done.result(), flush=True)

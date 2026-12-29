#!/usr/bin/env python3
"""Trees by numbers: any species of species.py at any age, in the open or in a forest, through the whole year.
usage: trees.py                              the library: every species young, grown and old
       trees.py SPECIES ...                  only these
       trees.py SPECIES --age 140 [--height 21] [--crowd 0.6] [--seed 5] --name my_tree
It writes models to assets/models. How they look in which month is told by robosim:weather season="10.5"."""
import argparse
import pickle
import sys
from multiprocessing import Pool
from pathlib import Path

import cv2
import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt

import grow
import leaves
from gltf import CACHE, Part
from species import SPECIES

OUT = Path(__file__).resolve().parents[2] / "assets/models"
BAKED = CACHE / "baked" / "trees"
CREDIT = "Grown by scripts/assets/trees.py of robosim; bark from polyhaven.com, CC0"
SHEET, CELL, TILES = 2048, 512, 3
# The sheet: nine sprays, and beside and below them seven cells for whole trees seen from far away.
FAR = [(3, 0), (3, 1), (3, 2), (3, 3), (0, 3), (1, 3), (2, 3)]
# name: share of the years after which it is full-grown, how crowded it stands
KINDS = {"young": (.22, 0.0), "": (1.0, 0.0), "old": (2.2, 0.0), "pole": (.45, 1.0), "forest": (1.1, 1.0)}
STAR = 4.0  # added to u: M_Foliage and M_Season show only the card that faces the eye
UP = grow.UP
unit = grow.unit


def reaches(s):
    """Metres that one picture of a twig shows."""
    return .95 if s.get("needle", {}).get("kind") == "pine" else max(.62, 2.4 * s.get("size", 0))


def sized(name, age, crowd=0.0, height=None, seed=1):
    """What a tree of so many years looks like in numbers, for grow.py: it grows with a height between 8.5 and 19 and is scaled then."""
    s = SPECIES[name]
    f = age / s["years"]
    share = lambda k: (1 - np.exp(-k * f)) / (1 - np.exp(-k))
    rng = np.random.default_rng([seed, int(age), len(name), *name.encode()])
    high = height or s["height"] * share(3.0) * (1 + .04 * crowd) * rng.uniform(.95, 1.05)
    wide = s["width"] * share(2.0) * (1 - .45 * crowd) * rng.uniform(.93, 1.07) * (high / (s["height"] * share(3.0)) if height else 1)
    thick = s["trunk"] * (f ** .85 if f < 1 else 1 + .55 * np.log(f)) * (1 - .32 * crowd)
    base = s["base"] * min(1, .45 + .55 * f) + (.0 if not crowd else crowd * max(0, .50 - s["base"]) * min(1, .55 + .45 * f))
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
        out["bumps"] = s.get("bumps", 1.0 if "needle" in s and s["needle"]["kind"] == "scale" else 1.4)
        out["stray"] = (.45 if "needle" in s else .75) * (1 - .55 * crowd)
        out["limbs"] = max(6, int(s["limbs"] * (1 - .25 * young)))
        out["gaps"] = s.get("gaps", -.55) + .22 * old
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


def crown(s, p, parent, r, rng, own=0.0135):
    """Sprays on all thin branches, 6 points and 4 triangles each, in the scale of the skeleton."""
    way = unit(p - p[np.maximum(parent, 0)])
    thin = np.flatnonzero((r < own) & (p[:, 2] > s["base"] * .8))
    ends = np.bincount(parent[1:], minlength=len(p)) == 0
    middle = np.array([0, 0, s["base"] + .42 * (s["height"] - s["base"])])
    size = np.array([s["width"] / 2, s["width"] / 2, (s["height"] - s["base"]) / 2])
    size = np.maximum(size, .35 * size.max())
    kind = s.get("needle", {}).get("kind")
    flat, brush, weep = kind in ("fir", "spruce", "cedar") or s.get("flat"), kind == "pine", s.get("weep", 0)
    long_ = s["long"] / s["scale"]
    side_ = int(np.clip(round(s["long"] / s["reach"]), 1, 3))
    out_p, out_n, out_uv = [], [], []
    for i in thin:
        for k in range((2 if ends[i] else 1) + (0 if brush else 1)):
            if not ends[i] and rng.random() > s["leafy"] and p[i][2] < s["height"] - 2:
                continue
            tip = ends[i] and k == 0
            side = unit(np.cross(way[i], UP) * rng.choice([-1, 1]) + rng.normal(0, .35, 3))
            if s.get("cone") or kind in ("fir", "spruce"):  # flat fans, and twigs that hang between them
                hanging = k == (2 if ends[i] else 1)
                to = unit(way[i] + (side * .55 if not ends[i] else side * .3 * k) + [0, 0, rng.normal(-.05, .08) + (.25 if brush else 0)])
                roll = rng.normal(0, .30) + (rng.choice([-1, 1]) * rng.uniform(.8, 1.35) if hanging else 0)
            elif flat:
                to = unit(way[i] * [1, 1, .25] * (1.2 if tip else .5) + side * [1, 1, .3] * (.3 if tip else 1) + [0, 0, rng.normal(.02, .08)])
                roll = rng.normal(0, .28)
            else:
                to = unit(way[i] * (1.3 if tip else .45) + side * (.25 if tip else 1) + [0, 0, rng.normal(.02, .16) + (.45 if brush else 0)])
                roll = rng.normal(0, .55) + (rng.choice([-1, 1]) * .9 if k else 0)
            if weep:
                to = unit(to * [1, 1, .4] * (1.05 - weep * .72) - UP * weep * rng.uniform(.6, 1.1))
            across = unit(np.cross(to, UP) + 1e-6)
            across = np.cos(roll) * across + np.sin(roll) * np.cross(across, to)
            face = np.cross(across, to)
            if face[2] < 0:
                face, across = -face, -across
            long = long_ * rng.uniform(.85, 1.25) * (np.clip((s["height"] + .8 - p[i][2]) / 3.5, .4, 1) if s.get("cone") else 1) * (1 + .5 * weep)
            hang = rng.uniform(.08, .26) * long * (1 - .6 * bool(brush or weep))
            c, d = rng.integers(TILES - side_ + 1, size=2)
            flip = rng.random() < .5
            out = unit((p[i] + to * long / 2 - middle) / size ** 2 * size.mean())
            for t in (0, .5, 1):
                spine = p[i] - to * .02 + to * long * t * (1 - .06 * t) - UP * hang * t ** 2
                for x in (0, 1):
                    out_p.append(spine + across * long * (x - .5) - UP * .05 * long)
                    # The crown takes the light as a body, each spray a little its own way.
                    out_n.append(unit(.62 * out + .38 * unit(face - to * (t - .5) * .6 + across * (x - .5) * .6) + .18 * UP))
                    u = 1 - x if flip else x
                    out_uv.append(((c + side_ * (.004 + .992 * u)) * CELL / SHEET, (d + side_ * (.998 - .994 * t)) * CELL / SHEET))
    many = len(out_p) // 6
    f = np.array([[0, 1, 3], [0, 3, 2], [2, 3, 5], [2, 5, 4]])
    return Part("", np.array(out_p), np.array(out_n), np.array(out_uv), (f[None] + 6 * np.arange(many)[:, None, None]).reshape(-1, 3))


def tree(name, age, crowd=0.0, height=None, seed=1):
    """Wood near and far, crown; metres, standing on the origin; and what sized() says."""
    s = sized(name, age, crowd, height, seed)
    rng = np.random.default_rng(seed)
    p, parent = grow.conifer(s, rng) if s.get("cone") else grow.skeleton(s, rng)
    r = grow.thickness(parent, s["trunk"], .0045 / s["scale"] ** .5)
    p, lines = grow.chains(p, parent, r)
    s["tile"] = s["bark"][1] / s["scale"]
    k = s["scale"] ** .5
    near = grow.wood(s, p, r, lines, rng, (.012 if s.get("cone") else .009) / k, (16, 3), 2)
    far = grow.wood(s, p, r, lines, rng, .018 / k, (7, 3), 1)
    top = crown(s, p, parent, r, rng, max(.0135 / k, 1.6 * .0045 / k))
    for part in (near, far, top):
        part.p = part.p * s["scale"]
    return near, far, top, s


# ---- pictures ----

def sprays(name):
    """Nine twigs of a species: the pictures of leaves.spray in one, 1536 pixels wide."""
    s = SPECIES[name]
    rng = np.random.default_rng([7, *name.encode()])
    scans = [leaves.leaf(rng, **s["leaf"]) for _ in range(4)] if "leaf" in s else []
    reach = reaches(s)
    n = CELL * TILES
    out = {}
    for k in range(TILES * TILES):
        one = leaves.spray(rng, s, scans, CELL, reach)
        for key, v in one.items():
            out.setdefault(key, np.zeros((n, n, *v.shape[2:]), np.float32))[k // TILES * CELL:(k // TILES + 1) * CELL, k % TILES * CELL:(k % TILES + 1) * CELL] = v
    solid = out["a"] > .5
    rgb = out["rgb"]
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


def whole(top, stem, sheet, trunk, seed=1):
    """A tree seen from the south, with all that sheet knows of its twigs, CELL x CELL pixels; how far it reaches to the sides, how high."""
    rng = np.random.default_rng(seed)
    high = max(top.p[:, 2].max(), stem.p[:, 2].max())
    reach = max(np.abs(top.p[:, :2]).max(), np.abs(stem.p[:, :2]).max())
    n = 2 * CELL
    green, wood, bloom = (leaves.Layer(n, k) for k in (5, 1, 3))
    size = sheet["a"].shape[0]
    for part, crowned in ((stem, False), (top, True)):
        p, uv = part.p[part.index], part.uv[part.index]
        area = np.linalg.norm(np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]), axis=1) / 2
        light = np.clip(.62 + .55 * part.n[part.index].mean(1)[:, 2], .3, 1.2) ** 1.6 * (np.repeat(rng.uniform(.68, 1.2, len(p) // 4 + 1), 4)[:len(p)] if crowned else 1)
        many = int(min(area.sum() / (high / n * 2 * reach / n) * 1.3, 9e6))
        while many > 0:
            count = min(many, 2000000)
            many -= count
            i = rng.choice(len(p), count, p=area / area.sum())
            a, b = np.sqrt(rng.random(count)), rng.random(count)
            w = np.stack([1 - a, a * (1 - b), a * b], 1)[:, :, None]
            at, t = (p[i] * w).sum(1), (uv[i] * w).sum(1)
            x = ((at[:, 0] + reach) / (2 * reach) * (n - 1)).astype(int)
            y = ((high - at[:, 2]) / high * (n - 1)).astype(int)
            lit = light[i]
            ok = at[:, 2] >= 0
            put = lambda layer, which, v: layer.put(np.clip(x[which], 4, n - 5), np.clip(y[which], 4, n - 1), -at[which, 1], v)
            if not crowned:
                shine = trunk[(t[:, 1] % 1 * len(trunk)).astype(int) % len(trunk), (t[:, 0] % 1 * len(trunk)).astype(int) % len(trunk)]
                put(wood, ok, (shine * .75)[ok, None])
                continue
            row, column = np.clip((t[:, 1] * SHEET).astype(int), 0, size - 1), np.clip((t[:, 0] * SHEET).astype(int), 0, size - 1)
            leaf, twig, flower = (ok & (sheet[key][row, column] > .33) for key in ("a", "wood_a", "bloom_a"))
            leaf_only = leaf & (sheet["id"][row, column] > 0) | (leaf & (not sheet["seasonal"]))
            put(green, leaf_only, np.column_stack([sheet["rgb"][row, column] * lit[:, None], sheet["id"][row, column], sheet["vein"][row, column]])[leaf_only])
            put(wood, twig, (sheet["wood"][row, column] * lit)[twig, None])
            put(bloom, flower, (sheet["bloom"][row, column] * lit[:, None])[flower])
    g, w, f = green.solid(), wood.solid(), bloom.solid()
    front = g & (green.top >= np.where(w, wood.top, -np.inf))
    deep = np.where(front, green.top, np.where(w, wood.top, 0)) / reach
    shade = .6 + .4 * np.clip(deep + .6, 0, 1)      # less light on what is far inside or behind
    rgb = np.where(front[:, None], green.v[:, :3], wood.v * sheet["twig"] * 2) * shade[:, None]
    two = lambda v: v.reshape(CELL, 2, CELL, 2, -1)
    mean = lambda v, m: two(v * m[:, None]).sum((1, 3)) / np.maximum(two(m.astype(float)).sum((1, 3)), 1e-3)
    cover = lambda m: two(m.astype(float)).mean((1, 3))[..., 0]
    ids = np.where(front, green.v[:, 3], 0).reshape(n, n)[::2, ::2]
    out = dict(rgb=mean(rgb, g | w), a=cover(g | w), id=ids, vein=mean(green.v[:, 4:5], g)[..., 0], wood=mean(wood.v, w)[..., 0], wood_a=cover(w) * .8, bloom=mean(bloom.v, f), bloom_a=cover(f))
    shown = out["a"] > .5
    out["rgb"] *= .95 * sheet["rgb"][sheet["a"] > .5].mean() / max(out["rgb"][shown].mean(), 1e-4) if front.any() else 1
    return out, reach, high


def star(reach, high, cell):
    """Two pictures crossed twice: what is left of a tree far away."""
    p, n, uv, f = [], [], [], []
    for k in range(4):
        angle = k * np.pi / 4
        along = np.array([np.cos(angle), np.sin(angle), 0])
        for x in (-1, 0, 1):
            for z in (0, 1):
                p.append(along * x * reach + [0, 0, z * high])
                out = along * x * .8 + [0, 0, .35 + .35 * z] + np.array([-along[1], along[0], 0]) * .1
                n.append(out / np.linalg.norm(out))
                a = (x + 1) / 2
                a = 1 - a if k % 2 else a
                uv.append([STAR + (cell[0] + .006 + .988 * a) * CELL / SHEET, (cell[1] + .004 + .994 * (1 - z)) * CELL / SHEET])
        b = 6 * k
        f += [[b, b + 2, b + 3], [b, b + 3, b + 1], [b + 2, b + 4, b + 5], [b + 2, b + 5, b + 3]]
    return Part("", np.array(p), np.array(n), np.array(uv), np.array(f))


def cluster(sheet, wide, seed):
    """Many twigs in one picture, as a branch looks from afar: `wide` times as large as one, CELL x CELL pixels, ragged at its edge."""
    rng, n = np.random.default_rng(seed), 2 * CELL
    flat = lambda v: v if v.ndim == 3 else v[..., None]
    solid = sheet["a"], sheet["wood_a"], sheet["bloom_a"]
    layers = [(("rgb", "id", "vein"), solid[0]), (("wood",), solid[1]), (("bloom",), solid[2])]
    data = [np.dstack([flat(sheet[k]) for k in keys] + [cover]).astype(np.float32) for keys, cover in layers]
    out = [np.zeros((n, n, d.shape[2]), np.float32) for d in data]
    own = n / wide
    many = int(3.4 * wide ** 2)
    for i in range(many):
        far = np.sqrt(rng.random()) ** .8 * (.5 - .40 / wide)          # fewer towards the edge
        turn = rng.uniform(0, 2 * np.pi)
        x, y = n * (.5 + far * np.cos(turn)), n * (.5 + far * np.sin(turn))
        lean, size = np.degrees(rng.normal(0, .75)), own / CELL * rng.uniform(.75, 1.1)
        c, d = rng.integers(TILES, size=2)
        move = cv2.getRotationMatrix2D((CELL / 2, CELL / 2), lean, size)
        move[:, 2] += (x - CELL / 2, y - CELL / 2)
        light = (.50 + .62 * i / many) * rng.uniform(.8, 1.2)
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
    return dict(rgb=green[..., :3], a=cover[0], id=ids, vein=green[..., 4], wood=wood[..., 0], wood_a=np.minimum(cover[1] * 1.5, 1), bloom=flower, bloom_a=cover[2])


def upper(part, start):
    """A part in two: below a height, which is not the same all around, and above it."""
    p = part.p[part.index].mean(1)
    high = p[:, 2] > start * (1 + .12 * np.sin(3 * np.arctan2(p[:, 1], p[:, 0]) + p[:, 2]))
    return [Part("", part.p, part.n, part.uv, part.index[m]) for m in (~high, high)]


CLUSTERS = (2.3, 3.4)  # how much wider the sprays of the two far levels are


def fewer(top, share, level):
    """Some of the sprays, those larger and with the picture of a whole branch, so that leaves stay as large as they are."""
    wider, cell = CLUSTERS[level], FAR[5 + level]
    order = np.random.default_rng(2).permutation(len(top.p) // 6)
    pick = np.sort(order[:max(8, int(len(order) * share))])
    uv = top.uv.reshape(-1, 6, 2)[pick]
    lo, hi = uv.min(1, keepdims=True), uv.max(1, keepdims=True)
    uv = (np.array(cell) + .004 + .992 * (uv - lo) / (hi - lo)) * CELL / SHEET
    p, n = top.p.reshape(-1, 6, 3)[pick], top.n.reshape(-1, 6, 3)[pick]
    middle = p.mean(1, keepdims=True)
    # A branch takes the light more as the crown does than a single spray, and does not reach out of it.
    out = middle - top.p.mean(0)
    n = n + .9 * out / np.maximum(np.linalg.norm(out, axis=2, keepdims=True), 1e-6)
    n /= np.linalg.norm(n, axis=2, keepdims=True)
    p = middle - out * [.07, .07, .03] * (wider - 1) / 1.3 + (p - middle) * wider
    return Part("", p.reshape(-1, 3), n.reshape(-1, 3), uv.reshape(-1, 2), (top.index[:4] + 6 * np.arange(len(pick))[:, None, None]).reshape(-1, 3))


def write_sheet(name, folder, file, sheet, stars, clusters):
    """The pictures of a species with those of its trees, and the file that tells its year."""
    s = SPECIES[name]
    whole_ = {}
    for key in ("rgb", "a", "id", "vein", "wood", "wood_a", "bloom", "bloom_a"):
        v = sheet[key]
        big = whole_[key] = np.zeros((SHEET, SHEET, *v.shape[2:]), np.float32)
        big[:v.shape[0], :v.shape[1]] = v
        for (x, y), one in zip([*FAR[:len(stars)], *FAR[5:]], [*stars, *clusters]):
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
    sheet["seasonal"], sheet["twig"] = "fall" in s, twig + s.get("skin", .6) * (skin * (twig.sum() / skin.sum()) - twig)
    trunk = (colour ** 2.2 @ [.3, .6, .1]) / (sheet["twig"] @ [.3, .6, .1]) / 2
    out, stars = {}, []
    for number, (kind, (age, crowd)) in enumerate(kinds.items()):
        near, far, top, now = tree(name, age, crowd, height, (seed or 11) + number)
        picture, reach, high = whole(top, near, sheet, trunk)
        stars.append(picture)
        k = float(np.clip(high / 14, .55, 1.7))
        levels = {"stem": [(round(28 * k), far), (round(210 * k), None)],
                  "crown": [(round(38 * k), fewer(top, .32, 0)), (round(100 * k), fewer(top, .15, 1)), (round(210 * k), star(reach, high, FAR[number]))]}
        out[kind] = ({"stem": (near, maps), "crown": (top, {"color": BAKED / f"{file}_sheet.png"})}, float(high), now["trunk"] * now["scale"], levels)
        if "bark_high" in s:
            (low, thin), (low_far, thin_far) = upper(near, .42 * high), upper(far, .42 * high)
            out[kind][0].update(stem=(low, maps), upper=(thin, bark(name, "bark_high")))
            levels.update(stem=[(levels["stem"][0][0], low_far), levels["stem"][1]], upper=[(levels["stem"][0][0], thin_far), levels["stem"][1]])
        print(f"  {file} {kind or 'grown'}: {age:.0f} years, {high:.1f} m, trunk {2 * out[kind][2]:.2f} m, {len(near.index)} + {len(top.index)} triangles", flush=True)
    write_sheet(name, BAKED, f"{file}_sheet", sheet, stars, [cluster(sheet, wide, 5 + k) for k, wide in enumerate(CLUSTERS)])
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
            plants.scatter(OUT, model, {"tree": (parts, [(0, 0, 0, 0, 1)], levels)}, CREDIT, [(0, 0, 0, radius, high * .6)])
            if not ready:
                text = (OUT / main / "model.sdf").read_text()
                parts = {part: (shape, re.search(rf'<visual name="tree_{part}">.*?(<material>.*?</material>)', text)[1]) for part, (shape, _) in parts.items()}
                for more in BAKED.glob(f"{file}_sheet*"):
                    (OUT / main / "textures" / more.name).write_bytes(more.read_bytes())
        ready[kind] = (parts, high, radius, levels)
    return ready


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
        with Pool(want.jobs) as pool:
            for done in pool.imap_unordered(one, want.species or SPECIES, 1):
                print("done", done, flush=True)

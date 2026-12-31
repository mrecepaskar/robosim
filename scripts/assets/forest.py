#!/usr/bin/env python3
"""Makes worlds/forest_NAME.sdf: a forest of Turkey on hills of 2.5 km, from the trees of species.py.

usage: forest.py [NAME…] [--season autumn|1..12.99] [--age 0..1] [--density 1] [--glades 0.1] [--relief METRES] [--seed N] [--as NAME]

Its stands differ in age as real ones do: thickets of poles, grown forest and old trees with room around them. Broad trees grow at
the edges of glades and of the road, bushes and seedlings below. The origin is a glade beside the road, flat enough to take off."""
import argparse
import re

import cv2
import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt, gaussian_filter, map_coordinates
from scipy.spatial import cKDTree

import grow
import trees
from beyond import beyond, outside, stands
from build import CREDIT, OUT, noise
from gltf import CACHE, ModelWriter, Part, merge
from ground import landscape
import turf
from plants import scatter, small
from species import FORESTS, SPECIES
from world import World

POINTS, STEP = 1025, 2.5
MIDDLE = POINTS // 2
# image and its size in metres, colours (linear-looking BGR) of the floor, of glades and of the road, image of the steep places
FLOORS = {
    "dry": ("forest_leaves_04", 2.2, (39, 60, 78), (62, 88, 97), (76, 100, 120), "rock_face_03"),
    "leaves": ("dry_decay_leaves", 2.2, (37, 57, 70), (56, 88, 80), (62, 82, 98), "aerial_rocks_02"),
    "moss": ("forrest_ground_01", 2.2, (25, 56, 56), (54, 88, 78), (58, 74, 86), "aerial_rocks_02"),
    "grass": ("leafy_grass", 2.4, (32, 62, 58), (56, 92, 84), (68, 90, 104), "aerial_rocks_02"),
    "rock": ("rocky_trail", 2.4, (62, 78, 88), (58, 86, 90), (84, 100, 112), "rock_face_03"),
}
# relief in metres, latitude, longitude and height above the sea, a stream or none
PLACES = {
    "turkish_pine": (230, 36.95, 30.45, 420, False), "black_pine": (190, 39.55, 29.45, 1350, False), "scots_pine": (130, 40.33, 42.60, 2150, False),
    "cedar": (330, 36.60, 30.02, 1650, False), "black_sea": (340, 41.05, 41.10, 1050, False), "oak": (120, 41.80, 27.60, 480, False),
    "river": (110, 37.30, 31.20, 260, True), "sweetgum": (90, 36.98, 28.65, 30, True),
}
THICKET, GROWN, OLD = range(3)


EYE = (-17, -13)  # of a world just opened, see worlds.json


def ready(name):
    """All ages of a species, with the images of its model in the library, which is made when it is missing."""
    main = OUT / f"tree_{name}"
    if not (main / "model.sdf").exists():
        return trees.models(name)
    text = (main / "model.sdf").read_text()
    material = {part: re.search(rf'<visual name="tree_{part}">.*?(<material>.*?</material>)', text)[1] for part in re.findall(r'<visual name="tree_(\w+)">', text)}
    return {kind: ({part: (shape, material[part]) for part, (shape, _) in parts.items()}, high, radius, levels)
            for kind, (parts, high, radius, levels) in trees.bake(name).items()}


def grid(apart, rng):
    """Places in metres about `apart` from each other, over the whole land."""
    half = STEP * (MIDDLE - 3)
    x, y = np.meshgrid(np.arange(-half, half, apart), np.arange(-half, half, apart * .87))
    x = x + (np.arange(len(x)) % 2)[:, None] * apart / 2
    at = np.stack([x, y], -1).reshape(-1, 2)
    return np.clip(at + rng.normal(0, .24, at.shape) * apart, -half, half)


def deadwood(rng):
    """Six shapes of what lies on the floor of a forest, along x: two twigs, two limbs, two thin trunks; and how long they are."""
    out = []
    for long, thick, arms in ((1.1, .011, 7), (1.6, .015, 9), (2.6, .04, 7), (3.4, .055, 6), (5.0, .075, 5), (6.5, .10, 4)):
        t = np.linspace(-.5, .5, 7)
        bend = lambda much, n: np.cumsum(rng.normal(0, much, n)) * long / n
        line = np.column_stack([t * long, bend(.10, 7), np.abs(bend(.05, 7)) + .5 * thick])
        pieces = [(line, thick * np.linspace(1, .45, 7), 6 if thick > .03 else 4)]
        for _ in range(arms):      # side twigs, most of them flat on the ground
            k, side = rng.integers(1, 6), rng.choice((-1, 1))
            reach, turn = long * rng.uniform(.10, .34) * (.6 if thick > .06 else 1), rng.uniform(.4, 1.1)
            tip = line[k] + reach * np.array([np.cos(turn), side * np.sin(turn), 0])
            tip[2] = max(rng.normal(.10, .12) * reach, .01)
            middle = (line[k] + tip) / 2 + rng.normal(0, .06, 3) * reach
            pieces.append((np.array([line[k], middle, tip]), thick * np.array([.5, .35, .15]), 4 if thick > .03 else 3))
        made, base = [], 0
        for points, radii, sides in pieces:
            one = grow.tube(points, radii, sides, .5, rng)
            made.append((*one[:3], one[3] + base))
            base += len(one[0])
        whole = Part("", *[np.concatenate([m[i] for m in made]) for i in range(4)])
        whole.uv = whole.uv - np.floor(whole.uv.min(0)) + [0, 128 * (1 + 7)]     # half as much light as in the open, see light() in trees.py
        out.append((whole, long))
    return out


def rotten(title, maps):
    """The bark of what has lain on the damp floor for years: as dark and brown as the leaves around it, whatever the tree was."""
    picture = np.asarray(Image.open(maps["color"]).convert("RGB"), float) / 255
    picture = picture ** 2.2
    grey = picture.mean(2, keepdims=True)
    picture = (.4 * picture / picture.mean((0, 1)) + .6 * grey / grey.mean()) * (.052, .042, .031)
    file = CACHE / "baked" / f"{title}_deadwood.jpg"
    file.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray((np.clip(picture, 0, 1) ** (1 / 2.2) * 255).astype(np.uint8)).save(file, quality=88)
    return dict(maps, color=file)


def rivals(at, wide, tall, share, rng):
    """Which trees have a place in the sun. Crowns touch, they do not grow through each other: of two that would, the taller one wins.
    share: how much of the two radii has to lie between the stems."""
    near = cKDTree(at)
    lives = np.ones(len(at), bool)
    order = np.argsort(-tall * np.exp(rng.normal(0, .12, len(at))))
    rank = np.empty(len(at), int)
    rank[order] = np.arange(len(at))
    pairs = near.query_pairs(share.max() * wide.max(), output_type="ndarray")
    apart = np.hypot(*(at[pairs[:, 0]] - at[pairs[:, 1]]).T)
    pairs = pairs[apart < np.minimum(*share[pairs].T) * wide[pairs].sum(1) / 2]
    strong = np.where(rank[pairs[:, 0]] < rank[pairs[:, 1]], pairs[:, 0], pairs[:, 1])
    weak = pairs.sum(1) - strong
    by = np.argsort(rank[strong], kind="stable")
    for a, b in zip(strong[by].tolist(), weak[by].tolist()):     # the strongest first: whoever has lost already takes nobody's light
        if lives[a]:
            lives[b] = False
    return lives


def forest(name, title=None, season=None, age=.5, density=1.0, glades=.10, relief=None, seed=1):
    f, (high, *place, stream) = FORESTS[name], PLACES[name]
    high = high if relief is None else relief
    title = title or f"forest_{name}"
    own = 10 * seed + list(FORESTS).index(name)  # no two forests lie on the same hills
    rng = np.random.default_rng(own)
    n = lambda metres, k: noise((POINTS, POINTS), metres / STEP, metres / STEP, 100 * own + k)
    yy, xx = np.mgrid[0:POINTS, 0:POINTS]
    x, y = (xx - MIDDLE) * STEP, (MIDDLE - yy) * STEP
    away = np.hypot(x, y)

    # ---- the land: ridges and valleys, a rim that hides the end of the world ----
    ridge = 1 - abs(2 * n(330, 1) - 1)
    land = .55 * n(420, 2) + .33 * ridge + .10 * n(110, 3)
    rim = np.clip((np.maximum(abs(x), abs(y)) / (STEP * MIDDLE) - .58) / .42, 0, 1) ** 1.6
    if stream:  # a valley along x, whose floor is level
        bed = 46 * np.sin(x / 170) + 18 * np.sin(x / 61 + 1) + 62
        off = abs(y - bed) / np.sqrt(1 + (46 / 170 * np.cos(x / 170) + 18 / 61 * np.cos(x / 61 + 1)) ** 2)
        # No bank is a line drawn with a ruler: the stream swings from side to side, is wide here and narrow there, and has coves and spits.
        swing = 34 * (n(80, 40) - .5)
        off = abs((y - bed) * off / np.maximum(abs(y - bed), 1e-6) - swing) * (1 + .9 * (n(45, 41) - .5)) + 9 * (n(13, 42) - .5)
        off = np.maximum(off, 0)
        side = np.clip((off - 45) / 420, 0, 1) ** 1.3
        ground = high * side * (.35 + land) + 140 * rim * np.clip(off / 260, 0, 1) + 1.6 * n(40, 4) * np.clip(off / 25, 0, 1)
        ground -= 2.6 * np.exp(-(off / 11) ** 4)
    else:
        off = np.full(away.shape, 1e9)
        ground = high * (land - land[MIDDLE, MIDDLE]) + max(.75 * high, 150) * rim + 1.4 * n(24, 4)
    level = ground[MIDDLE, MIDDLE]
    flat = np.clip((away - 26) / 120, 0, 1)
    flat = flat * flat * (3 - 2 * flat)
    if stream:
        flat = np.maximum(flat, np.exp(-(off / 22) ** 4))
    ground = level + (ground - level) * flat
    # The road follows the land where it is easy: a line that bends, cut a little into the slope.
    line = -24 + 34 * np.sin(x / 210) - 34 * np.sin(0) + 15 * np.sin(x / 83)
    road = abs(y - line)
    under_road = gaussian_filter(ground, 5)
    share = np.clip(1 - (road - 3) / 7, 0, 1)
    ground = ground * (1 - share) + under_road * share
    ground = gaussian_filter(ground, .6)
    # A steep side is no smooth board: ribs and gullies.
    steep = np.clip((np.degrees(np.arctan(np.hypot(*np.gradient(ground, STEP)))) - 38) / 16, 0, 1) * np.clip((road - 12) / 20, 0, 1) * np.clip((off - 12) / 20, 0, 1)
    ground += gaussian_filter(steep, 2) * (9 * (n(22, 23) - .5) + 4 * (n(9, 24) - .5))
    ground -= ground[MIDDLE, MIDDLE]
    slope = np.degrees(np.arctan(np.hypot(*np.gradient(ground, STEP))))

    # ---- where what grows ----
    open_ = n(75, 5) + .35 * n(26, 6)
    glade = open_ > np.quantile(open_, 1 - glades)
    glade |= away < 42 + 9 * np.sin(3 * np.arctan2(y, x)) + 14 * (n(14, 7) - .5)
    free = glade | (road < 4.5) | (off < 13)
    cliff = slope + 18 * (n(16, 17) - .5) > (56 if f["floor"] == "rock" else 67)      # where there is soil, trees hold on to very steep sides
    edge = distance_transform_edt(~free) * STEP
    old = n(130, 8) + .25 * n(30, 9) + (age - .5)
    lowest, highest = np.quantile(old - (age - .5), [.20, .84])
    stage = np.where(old < lowest, THICKET, np.where(old > highest, OLD, GROWN))
    cell = lambda at: (np.clip(np.round(MIDDLE - at[:, 1] / STEP).astype(int), 0, POINTS - 1), np.clip(np.round(MIDDLE + at[:, 0] / STEP).astype(int), 0, POINTS - 1))
    rise = lambda at: map_coordinates(ground, [MIDDLE - at[:, 1] / STEP, MIDDLE + at[:, 0] / STEP], order=1, mode="nearest")

    def choose(shares, at, k):
        r, c = cell(at)
        return np.array(list(shares))[stands(shares, *([n(metres, first + 40 * k + i)[r, c] for i in range(len(shares))] for metres, first in ((80, 100), (32, 120))), rng)]

    rows = {}  # (species, kind): x y z yaw scale

    def plant(at, species, kind, scale):
        z = rise(at) - .08 * scale
        for s in np.unique(species):
            for k in np.unique(kind[species == s]):
                m = (species == s) & (kind == k)
                those = np.column_stack([at[m], z[m], rng.uniform(0, 6.28, m.sum()), scale[m]])
                # Nothing between the vehicle and the eye that looks at a world just opened.
                along = np.clip(those[:, :2] @ np.array(EYE) / np.dot(EYE, EYE), 0, 1)[:, None] * EYE
                rows.setdefault((s, k), []).append(those[np.hypot(*(those[:, :2] - along).T) > 5])

    far = lambda at, near=750, least=.42: np.clip(1.08 - (np.hypot(*at.T) - near) / 700, least, 1)
    all_ = []
    for which, apart in ((THICKET, .62), (GROWN, 1.0), (OLD, 1.25)):
        at = grid(f["apart"] * .9 * apart / density ** .5, rng)
        r, c = cell(at)
        ok = (stage[r, c] == which) & ~free[r, c] & ~cliff[r, c] & (rng.random(len(at)) < far(at) * (.95 if which != THICKET else .9))
        at, r, c = at[ok], r[ok], c[ok]
        border = (edge[r, c] < 6) & (rng.random(len(at)) < .7)
        dice = rng.random(len(at))
        kind = {THICKET: np.where(dice < .82, "pole", "young"), GROWN: np.where(dice < .46, "forest", np.where(dice < .84, "forest2", "pole")), OLD: np.where(dice < .12, "old", np.where(dice < .64, "forest", "forest2"))}[which]
        kind = np.where(border & (which != THICKET), "", kind)
        size = rng.normal(1, .15, len(at)).clip(.58, 1.38) * (.88 + .24 * n(60, 11)[r, c])
        thin = far(at)  # those that stand for more are a little larger
        species = choose(f["trees"], at, 0)
        # Old trees die, not poles: they stand tall over the young wood that takes their place.
        kind = np.where((np.char.find(species, "dead") >= 0) & np.isin(kind, ("pole", "young")), np.where(dice < .5, "forest", "forest2"), kind)
        all_.append((at, species, kind, size * (1 + .16 * (1 - thin)), np.full(len(at), .62 if which == THICKET else .76)))
    at, species, kind, size, share = map(np.concatenate, zip(*all_))
    shapes = {}

    def crowns(species, kind, size):
        wide, tall = np.zeros(len(size)), np.zeros(len(size))
        for s in np.unique(species):
            for k in np.unique(kind[species == s]):
                if (s, k) not in shapes:
                    for one, (parts, high_, *_) in ready(s).items():
                        flat = parts["crown"][0].p[:, :2]
                        shapes[s, one] = 2 * np.percentile(np.hypot(*(flat - np.median(flat, axis=0)).T), 90), high_
                m = (species == s) & (kind == k)
                wide[m], tall[m] = np.array(shapes[s, k])[:, None] * size[m]
        return wide, tall

    wide, tall = crowns(species, kind, size)
    lives = rivals(at, wide, tall, share, rng)
    plant(at[lives], species[lives], kind[lives], size[lives])
    # Where a gap is left younger ones come up, lower than the others; and some hold out in the shade.
    lost = ~lives & (np.char.find(species, "dead") < 0)
    kind, size = np.where(lost, "pole", kind), np.where(lost, size * rng.uniform(.62, .95, len(at)), size)
    young, low = crowns(species[lost], kind[lost], size[lost])
    wide[lost], tall[lost] = young, low
    tall[lives] += 1000
    both = np.flatnonzero(lives | lost)
    fills = both[rivals(at[both], wide[both], tall[both], np.where(lives, share, .62)[both], rng)]
    fills = fills[~lives[fills]]
    plant(at[fills], species[fills], kind[fills], size[fills])
    lost[fills] = False      # they stand already: twice at one place, two trunks and crowns would be in each other
    below = np.flatnonzero(lost & (rng.random(len(at)) < .06))
    plant(at[below], species[below], kind[below], size[below] * .65)
    # Bushes and seedlings: many in the light, few in the dark of a thicket.
    at = grid(4.6, rng)
    r, c = cell(at)
    light = np.where(free[r, c], .07 + .55 * (n(28, 18)[r, c] > .58), np.where(edge[r, c] < 9, .55, np.where(stage[r, c] == THICKET, .04, np.where(stage[r, c] == OLD, .42, .30))))
    ok = (rng.random(len(at)) < light * np.clip(1.3 - np.hypot(*at.T) / 1100, .12, 1)) & (road[r, c] > 4.5) & (off[r, c] > 12) & (np.hypot(*at.T) > 17) & ~cliff[r, c]
    at = at[ok]
    seedling = rng.random(len(at)) < .32
    species = np.where(seedling, choose(f["trees"], at, 0), choose(f["under"], at, 1))
    tall = np.array([SPECIES[s]["height"] if np.isscalar(SPECIES[s].get("height", 0)) else 12 for s in species], float)
    plant(at, species, np.where((tall < 7) & (rng.random(len(at)) < .5), "", "young"), rng.uniform(.35, 1.0, len(at)) * np.where(seedling, .8, 1))

    # ---- its colours from above ----
    image, size, floor, grass, earth, rock = FLOORS[f["floor"]]
    wide = lambda a: cv2.resize(a.astype(np.float32), (2048, 2048), interpolation=cv2.INTER_LINEAR)
    # Light falls in from the side: grass and herbs go on below the first trees, some metres here, hardly any there.
    big = np.clip(1 - (wide(edge) - 11 * wide(n(15, 25)) ** 1.5) / 3.5, 0, 1)
    patches = wide(n(22, 12) * .6 + n(8, 13) * .4)[..., None]
    colour = np.array(floor, float) * (.72 + .56 * patches)
    lawn = np.clip(cv2.GaussianBlur(big, (0, 0), 2.2) * 1.5 - .35 + .5 * (patches[..., 0] - .5), 0, 1)[..., None]
    colour += (np.array(grass) * (.78 + .44 * wide(n(12, 14))[..., None]) - colour) * lawn
    dry = np.clip(1.6 * (.6 * wide(n(17, 21)) + .4 * wide(n(5, 22))) - .55, 0, 1)[..., None] * lawn
    colour += (np.array(grass) * (1.32, 1.26, 1.44) - colour) * dry * .8      # straw, not orange
    track, bank = wide(np.minimum(road, 99)), wide(np.minimum(off, 99))
    ruts = np.clip(1.6 - abs(track - 1.0) / .75, 0, 1) * .55 + np.clip(2.6 - track, 0, 1) * .45
    colour += (np.array(earth) * (.86 + .28 * patches) - colour) * ruts[..., None]
    colour += (np.array((78, 92, 100)) * (.7 + .6 * wide(n(5, 15))[..., None]) - colour) * np.clip((13.5 - bank) / 3, 0, 1)[..., None]
    # Where leaves fall the picture is transparent: the material strews them there in autumn, and grain and moss all year.
    shed = sum(share for s, share in f["trees"].items() if "fall" in SPECIES[s])
    under = np.clip(cv2.GaussianBlur(big, (0, 0), 3) * -1.1 + 1, .3, 1)[..., None] * (1 - ruts[..., None]) * np.clip((bank[..., None] - 12) / 6, 0, 1)
    tufts = np.random.default_rng(5).normal(0, 1, (2048, 2048)).astype(np.float32)    # grass of two seasons, herbs, molehills
    tufts = .10 * tufts + .55 * cv2.GaussianBlur(tufts, (0, 0), 1.6) + .8 * cv2.GaussianBlur(tufts, (0, 0), 4)
    colour = colour * np.exp(.55 * tufts[..., None] * (.3 + .7 * lawn))
    colour = colour * (1 - .50 * under)      # little of the sky reaches the floor of a forest
    colour = np.dstack([np.clip(colour, 0, 255), 255 * (1 - under * (.76 + .24 * min(1, shed * 1.3)))])
    zero = landscape(f"{title}_ground", ground, STEP, (MIDDLE, MIDDLE), colour, [(image, size, 0), (rock, 10, 43)], CREDIT)
    assert abs(zero) < 1e-6
    hills = beyond(title, f["trees"], grass, ground, STEP, high, 100 * own + 70)

    # ---- the trees ----
    w = World(title, "forest.py", CREDIT, place, sun=(.62, .42, -.60))
    w.text = w.text.replace('sky="few_clouds"/>', 'sky="few_clouds"/>\n    <robosim:wind speed="3" direction="250" turbulence="1" gust="2"/>')     # a breeze that moves the leaves
    if season:
        w.text = w.text.replace('sky="few_clouds"', f'sky="few_clouds" season="{season}"')
    w.put(f"{title}_ground")
    w.put(f"{title}_beyond")
    kinds, trunks, count, about = {}, [], 0, {}

    def tell(label, species, kind, high, radius):    # what stands there, in metres, as a forester would measure it: the trunk as wide as at the height of a breast
        wide, _ = crowns(np.array([species]), np.array([kind]), np.ones(1))
        about[label] = dict(species=species, height=high, crown=wide[0], trunk=2 * radius)
    for s in sorted({s for s, _ in rows}):
        made = ready(s)
        for (_, k), some in sorted((key, v) for key, v in rows.items() if key[0] == s):
            some = np.concatenate(some)
            parts, tallness, radius, levels = made[k]
            kinds[f"{s}_{k or 'grown'}"] = (parts, some, levels)
            tell(f"{s}_{k or 'grown'}", s, k, tallness, radius)
            close = some[(np.hypot(some[:, 0], some[:, 1]) < 170) & (radius * some[:, 4] > .05)]
            trunks += [(a, b, z - .4, radius * q * .85, tallness * q * .7) for a, b, z, _, q in close]
            count += len(some)
    # On the hills behind the land, from 1 km off: crowns of few, large sprays.
    for s, some in outside(f["trees"], STEP * MIDDLE, f["apart"], *hills, np.random.default_rng(100 * own + 58)):
        parts, high_, radius, levels = ready(s)["forest"]
        tell(f"{s}_beyond", s, "forest", high_, radius)
        plain = trees.sparse(levels["crown"][-1][1], .5, 1.4)
        kinds[f"{s}_beyond"] = ({"crown": (plain, parts["crown"][1])}, some, {})
        count += len(some)
    trunks = sorted(trunks, key=lambda one: np.hypot(*one[:2]))[:2000]  # more of them slow the physics down
    scatter(OUT, f"{title}_trees", kinds, CREDIT, trunks, about=about)
    w.put(f"{title}_trees")

    # ---- what covers the floor where people and drones start ----
    plants_ = {}
    ferns = [g["all"] for g in small("fern_02", [f"fern_02_{k}" for k in "abcd"]).values()]
    high = {"dry": .75, "rock": .6}.get(f["floor"], 1.0)
    tufts_, maps_ = turf.patches(turf.picture(f["floor"], np.array(grass[::-1]) * (1.12 + .25 * (f["floor"] == "dry"))), high)
    for i, (near, far) in enumerate(tufts_):
        at = np.clip(rng.normal(0, 42, (16000, 2)), -150, 150)
        r, c = cell(at)
        ok = (rng.random(len(at)) < np.where(free[r, c], .95, {"grass": .34, "moss": .32, "leaves": .20}.get(f["floor"], .08))) & (road[r, c] > 2.2) & (off[r, c] > 12)
        at = at[ok]
        plants_[f"grass{i}"] = ({"all": (near, maps_)}, np.column_stack([at, rise(at), rng.uniform(0, 6.28, len(at)), rng.uniform(.6, 1.15, len(at))]), {"all": [(20, far), (60, None)]})
    # Tufts that fall at random leave holes, and the smooth ground in them looks like a pond with duckweed: each hole gets one, fewer far out.
    own_rng = np.random.default_rng(100 * own + 57)
    x, y = np.meshgrid(np.arange(-130, 130, .9), np.arange(-130, 130, .9))
    at = np.column_stack([x.ravel(), y.ravel()]) + own_rng.uniform(-.2, .2, (x.size, 2))
    r, c = cell(at)
    stand = np.vstack([plants_[f"grass{i}"][1][:, :2] for i in range(len(tufts_))])
    ok = free[r, c] & (road[r, c] > 2.2) & (off[r, c] > 12) & (own_rng.random(len(at)) < np.clip((130 - np.hypot(*at.T)) / 60, 0, 1)) & (cKDTree(stand).query(at)[0] > .5)
    for i, more in enumerate(np.array_split(own_rng.permutation(at[ok]), len(tufts_))):
        shape, rows_, far = plants_[f"grass{i}"]
        plants_[f"grass{i}"] = (shape, np.vstack([rows_, np.column_stack([more, rise(more), own_rng.uniform(0, 6.28, len(more)), own_rng.uniform(.8, 1.15, len(more))])]), far)
    if f["floor"] in ("moss", "leaves", "grass"):
        for i, (shape, maps) in enumerate(ferns):
            at = np.clip(rng.normal(0, 100, (24000, 2)), -260, 260)
            r, c = cell(at)
            ok = (rng.random(len(at)) < np.clip(6 * (n(18, 16)[r, c] - .40), .07, 1) * (.8 if f["floor"] == "moss" else .65)) & ~free[r, c]
            at = at[ok]
            plants_[f"fern{i}"] = ({"all": (shape, maps)}, np.column_stack([at, rise(at), rng.uniform(0, 6.28, len(at)), rng.uniform(.7, 1.5, len(at))]), {"all": [(70, None)]})
    # What the crowns let fall: twigs, limbs and thin trunks. They lie along the slope, so that both ends touch the ground.
    down, right = np.gradient(ground, STEP)
    lying = rotten(title, trees.bark(max(f["trees"], key=f["trees"].get)))
    for i, (shape, long) in enumerate(deadwood(np.random.default_rng(100 * own + 31))):
        at = np.clip(rng.normal(0, 85, ((20000, 5200, 420)[i // 2], 2)), -240, 240)
        r, c = cell(at)
        level = np.degrees(np.arctan(np.hypot(down, right)))[r, c]
        ok = ~free[r, c] & ~cliff[r, c] & (road[r, c] > 6) & (level < 40) & (rng.random(len(at)) < .15 + .85 * (n(24, 32)[r, c] > .5))
        at, r, c = at[ok], r[ok], c[ok]
        yaw = np.where(level[ok] < 6, rng.uniform(0, 6.28, len(at)), np.arctan2(right[r, c], down[r, c]) + rng.normal(0, np.where(level[ok] < 15, .7, .45)) + np.pi * rng.integers(0, 2, len(at)))
        plants_[f"deadwood{i}"] = ({"stem": (shape, lying)}, np.column_stack([at, rise(at) - .01, yaw, rng.uniform(.6, 1.3, len(at))]), {"stem": [((28, 60, 110)[i // 2], None)]})
    scatter(OUT, f"{title}_floor", plants_, CREDIT)
    w.put(f"{title}_floor")
    # Rocks, fallen trunks and stumps.
    stones = {"dry": ("rock_low", "rock_block"), "rock": ("rock_flat", "rock_wide", "rock_round", "rock_low", "rock_large")}.get(f["floor"], ("rock_moss", "rocks_moss"))
    for things, many, reach in ((stones, 46 if f["floor"] == "rock" else 16, 190), (("log_small", "log_dry", "stump_moss", "stump_cut"), 26, 150)):
        at = rng.uniform(-reach, reach, (many, 2))
        r, c = cell(at)
        z = rise(at)
        for i in np.nonzero((road[r, c] > 6) & (np.hypot(*at.T) > 20) & (off[r, c] > 13))[0]:
            w.put(things[rng.integers(len(things))], *at[i].round(2), rng.uniform(0, 6.28), z[i] - .05)
    if stream:  # water lies level in its bed
        a = np.arange(-STEP * (MIDDLE - 2), STEP * (MIDDLE - 2), 6.0)
        b = 46 * np.sin(a / 170) + 18 * np.sin(a / 61 + 1) + 62
        d = np.gradient(b, a)
        side = np.column_stack([-d, np.ones_like(d)]) / np.hypot(d, 1)[:, None] * 40
        z = float(np.median(ground[off < 4])) + 1.1
        p = np.concatenate([np.column_stack([a, b]) - side, np.column_stack([a, b]) + side])
        p = np.column_stack([p, np.full(len(p), z)])
        k, i = len(a), np.arange(len(a) - 1)
        index = np.concatenate([np.column_stack([i, i + 1, i + k + 1]), np.column_stack([i, i + k + 1, i + k])])
        # One sees the gravel where it is shallow, and a green dark where it is deep.
        deep = np.clip((z - ground) / 1.0, 0, 1)
        deep = cv2.resize(np.clip(deep + .7 * (n(9, 43) - .5) * (deep > 0), 0, 1).astype(np.float32), (2048, 2048), interpolation=cv2.INTER_CUBIC)[..., None]
        tone = np.array((.062, .058, .040)) * (1 - deep) + np.array((.014, .022, .015)) * deep
        water = ModelWriter(OUT, f"{title}_water")
        picture = CACHE / "baked" / f"{title}_water.png"
        picture.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(picture), (np.clip(tone[..., ::-1], 0, 1) ** (1 / 2.2) * 255).astype(np.uint8))
        whole = STEP * (POINTS - 1)
        uv = np.column_stack([.5 + p[:, 0] / whole, .5 - p[:, 1] / whole])
        water.add("water", [Part("", p, np.tile([0, 0, 1.0], (len(p), 1)), uv, index)], {"color": picture}, roughness=.06)
        water.save(CREDIT)
        w.put(f"{title}_water")
    w.save()
    print(f"{title}: {count} trees and bushes of {len({s for s, _ in rows})} species in {len(kinds)} shapes, {len(trunks)} trunks to hit, {ground.min():.0f} to {ground.max():.0f} m", flush=True)


if __name__ == "__main__":
    ask = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ask.add_argument("forests", nargs="*")
    ask.add_argument("--season", help="spring, summer, autumn, winter or a month with its share, such as 10.6")
    ask.add_argument("--age", type=float, default=.5, help="0 mostly thickets, 1 mostly old trees")
    ask.add_argument("--density", type=float, default=1, help="trees for each that stands there by nature")
    ask.add_argument("--glades", type=float, default=.10, help="share of the land without trees")
    ask.add_argument("--relief", type=float, help="metres between valleys and ridges")
    ask.add_argument("--seed", type=int, default=1, help="another number, another forest")
    ask.add_argument("--as", dest="title", help="name of the world")
    want = ask.parse_args()
    for chosen in want.forests:
        if chosen not in FORESTS:
            ask.error(f"{chosen}: not one of {' '.join(FORESTS)}")
    for chosen in want.forests or FORESTS:
        forest(chosen, want.title, want.season, want.age, want.density, want.glades, want.relief, want.seed)

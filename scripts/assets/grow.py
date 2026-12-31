"""Grows trees. The limbs of broadleaf trees follow the habit of the species and their finer branches grow towards free
space (space colonisation, Runions et al. 2007); conifers put a whorl of branches around their stem every year.
Every branch is as thick as those it carries together. The leaves are scans, the needles drawn, put together to sprays. usage: grow.py [SPECIES ...]   shows how large they become"""
import io
import json
import sys
import zipfile

import numpy as np
from PIL import Image
from scipy.ndimage import binary_erosion, distance_transform_edt, label
from scipy.spatial import cKDTree

from gltf import API, CACHE, Part, get

# height and width of the crown in metres, where it begins, where it is widest (0 below, 1 on top), radius of the trunk;
# limbs: how many, their angle to the trunk below and on top, how far up the trunk itself goes on;
# room: how much space each twig wants; spray: the length of the leafy twigs; leafy: how many of them there are;
# leaf: the scan, where its tip points in the image (quarter turns), its length in metres without the stalk, two at a node?, colour
SPECIES = {
    "linden": dict(height=11.0, width=7.4, base=2.3, widest=0.36, trunk=0.17, limbs=17, angle=(68, 24), leader=0.86,
                   droop=0.10, bark="bark_brown_02", tile=1.0, leaf=("LeafSet023", 1, 0.075, False, (0.098, 0.138, 0.044)), room=0.4, spray=0.7, leafy=0.75, seed=4),
    "maple": dict(height=10.0, width=7.6, base=2.4, widest=0.46, trunk=0.16, limbs=13, angle=(58, 22), leader=0.72,
                  droop=0.02, bark="bark_willow_02", tile=1.3, leaf=("LeafSet010", 0, 0.115, True, (0.080, 0.120, 0.036)), room=0.50, spray=0.85, leafy=0.7, seed=7),
    "hornbeam": dict(height=8.2, width=5.6, base=2.1, widest=0.42, trunk=0.12, limbs=18, angle=(46, 14), leader=0.62,
                     droop=0.0, bark="japanese_hackberry_bark", tile=1.5, leaf=("LeafSet014", 0, 0.085, False, (0.080, 0.118, 0.040)), room=0.36, spray=0.6, leafy=0.75, seed=11),
    "oak": dict(height=14.0, width=13.0, base=2.6, widest=0.34, trunk=0.32, limbs=15, angle=(80, 30), leader=0.74,
                droop=0.03, bark="jolcham_oak_bark_01", tile=1.0, leaf=("LeafSet016", 0, 0.105, False, (0.068, 0.098, 0.034)), room=0.62, spray=1.0, leafy=0.7, seed=3),
    "maple_autumn": dict(height=10.5, width=7.8, base=2.4, widest=0.46, trunk=0.17, limbs=13, angle=(58, 22), leader=0.72,
                         droop=0.02, bark="bark_willow_02", tile=1.3, leaf=("LeafSet010", 0, 0.115, True, (0.330, 0.105, 0.014)), room=0.52, spray=0.85, leafy=0.7, seed=21),
    "birch": dict(height=13.0, width=5.6, base=3.0, widest=0.34, trunk=0.13, limbs=20, angle=(52, 20), leader=0.90,
                  droop=0.16, bark="birch", tile=1.0, leaf=("LeafSet024", 0, 0.055, False, (0.092, 0.140, 0.040)), room=0.42, spray=0.65, leafy=0.65, seed=6),
    "poplar": dict(height=17.0, width=3.2, base=1.4, widest=0.40, trunk=0.20, limbs=34, angle=(28, 12), leader=0.95,
                   droop=-0.25, bark="bark_brown_01", tile=1.2, leaf=("LeafSet004", 0, 0.070, False, (0.070, 0.118, 0.036)), room=0.34, spray=0.6, leafy=0.75, seed=8),
    "willow": dict(height=9.5, width=9.5, base=2.0, widest=0.52, trunk=0.28, limbs=14, angle=(62, 30), leader=0.70,
                   droop=0.55, bark="bark_willow", tile=1.2, leaf=("LeafSet013", 0, 0.095, False, (0.105, 0.148, 0.046)), room=0.42, spray=0.95, leafy=0.8, seed=14),
    "olive": dict(height=5.2, width=5.2, base=1.1, widest=0.45, trunk=0.20, limbs=9, angle=(62, 28), leader=0.55,
                  droop=0.0, bark="tree_bark_03", tile=0.9, leaf=("LeafSet022", 0, 0.052, True, (0.100, 0.128, 0.070)), room=0.26, spray=0.55, leafy=1.0, seed=17),
    "cypress": dict(height=10.0, width=1.9, base=0.35, widest=0.30, trunk=0.13, limbs=40, angle=(24, 10), leader=0.96,
                    droop=-0.30, bark="chinese_cedar_bark", tile=1.0, leaf=("LeafSet019", 1, 0.24, False, (0.022, 0.046, 0.020)), room=0.20, spray=0.5, leafy=1.0, seed=19),
    # shrink: grown larger first, because the steps of the branches are those of trees
    "bush": dict(height=5.0, width=6.6, base=0.25, widest=0.42, trunk=0.07, limbs=20, angle=(80, 25), leader=0.4,
                 droop=0.0, bark="bark_brown_01", tile=1.0, leaf=("LeafSet014", 0, 0.125, False, (0.062, 0.104, 0.032)), room=0.32, spray=0.75, leafy=1.0, seed=23, shrink=0.36),
    # Conifers. whorls: metres between them; angle: of the branches to the stem below and on top; leaf: length of a needle, colour.
    "spruce": dict(height=16.0, width=6.4, base=0.9, trunk=0.20, whorls=0.44, angle=(104, 48), room=0, spray=0.80, leafy=0.75,
                   bark="pine_bark", tile=1.4, needle=(0.019, (0.030, 0.052, 0.022)), seed=5),
    "fir_large": dict(height=19.0, width=6.6, base=3.0, trunk=0.26, whorls=0.50, angle=(98, 58), room=0, spray=0.90, leafy=0.7,
                      bark="chinese_hackberry_bark", tile=1.6, needle=(0.024, (0.026, 0.050, 0.027)), seed=9),
    "fir_slim": dict(height=17.0, width=4.4, base=6.0, trunk=0.17, whorls=0.46, angle=(108, 55), room=0, spray=0.80, leafy=0.7,
                     bark="chinese_hackberry_bark", tile=1.6, needle=(0.022, (0.028, 0.050, 0.025)), seed=12),
}
STEP = 0.24
UP = np.array([0, 0, 1.0])


def unit(v):
    return v / np.maximum(np.linalg.norm(v, axis=-1, keepdims=True), 1e-9)


def wander(rng, n, size, smooth=5):
    """A line that strays gently: n steps in three directions."""
    k = np.ones(smooth) / smooth
    return np.stack([np.convolve(rng.normal(0, size, n + smooth), k, "same")[:n] for _ in range(3)], 1)


def crown_radius(s, z):
    """How far the crown reaches at a height."""
    t = np.clip((z - s["base"]) / (s["height"] - s["base"]), 0, 1)
    a = s["widest"]
    below, above = np.clip(t / a, 0, 1), np.clip((t - a) / (1 - a), 0, 1)
    return s["width"] / 2 * np.where(t < a, s.get("foot", 0.42) + (1 - s.get("foot", 0.42)) * np.sin(below * np.pi / 2) ** 0.8, np.clip(1 - above ** s.get("roof", 2.1), 0, 1) ** s.get("round", 0.5))


def lumps(rng, p, size):
    """Smooth noise from -1 to 1 in space: crowns have bulges and gaps."""
    waves, phase = rng.normal(0, 1, (24, 3)) / size, rng.uniform(0, 6.28, 24)
    return np.sin(p @ waves.T + phase).sum(1) / np.sqrt(24)


def skeleton(s, rng):
    """Points and the number of the one each grew from."""
    p, parent = [np.array([0, 0, -0.35])], [-1]
    top = s["base"] + s["leader"] * (s["height"] - s["base"])
    n = int(top / STEP) + 1
    stray = wander(rng, n, 0.035 * s.get("stray", 1))
    heading = np.array([0, 0, 1.0])
    for i in range(n):
        heading = unit(heading + stray[i] * (1 + 2 * i / n) + 0.10 * UP - 0.02 * np.append(p[-1][:2], 0))
        p.append(p[-1] + heading * STEP), parent.append(len(p) - 2)
    trunk = np.array(p)
    turn = rng.uniform(0, 6.28)
    for k in range(s["limbs"]):
        t = (k + rng.uniform(0.0, 0.7)) / s["limbs"]
        z = s["base"] * 0.98 + t * 0.93 * (top - s["base"])
        turn += 2.4 + rng.normal(0, 0.25)
        a = np.radians(s["angle"][0] + (s["angle"][1] - s["angle"][0]) * t + rng.normal(0, 5))
        at = int(np.abs(trunk[:, 2] - z).argmin())
        heading = np.array([np.cos(turn) * np.sin(a), np.sin(turn) * np.sin(a), np.cos(a)])
        stray, here, last = wander(rng, 60, 0.10), trunk[at], at
        length = 0
        for i in range(60):
            # Limbs leave steeply, bend outward under their weight and turn up again to the light.
            lift = 0.05 - 0.09 * np.exp(-((length - 1.4) / 0.9) ** 2)
            heading = unit(heading + stray[i] + lift * UP)
            here = here + heading * STEP
            length += STEP
            if np.hypot(*here[:2]) > 0.80 * crown_radius(s, here[2]) or here[2] > s["height"] * 0.94:
                break
            p.append(here), parent.append(last)
            last = len(p) - 1
    p, parent = np.array(p), np.array(parent)

    # Free space in the crown calls the twigs.
    volume = 4 / 3 * np.pi * (s["width"] / 2) ** 2 * (s["height"] - s["base"]) / 2
    many = int(volume * 85)
    c = np.column_stack([rng.uniform(-1, 1, (many, 2)) * s["width"] * 0.56, rng.uniform(s["base"] * 0.85, s["height"], many)])
    edge = crown_radius(s, c[:, 2]) * (0.94 + s.get("bumps", 1) * (0.20 * lumps(rng, c, 0.24 * s["width"]) + 0.10 * lumps(rng, c, 0.10 * s["width"])))
    far = np.hypot(c[:, 0], c[:, 1]) / np.maximum(edge, 1e-3)
    c = c[(far < 1) & (rng.random(many) < 0.25 + 0.75 * far ** 1.5) & (lumps(rng, c, s.get("clump", 0.11) * s["width"]) > s.get("gaps", -0.55))]
    if "plates" in s:  # old cedars carry their twigs in flat tables, one above the other
        level = c[:, 2] / s["plates"] + 0.35 * lumps(rng, c * [1, 1, 0], 0.5 * s["width"])
        c = c[level % 1 < 0.30]
    way = unit(p - p[np.maximum(parent, 0)])
    way[0] = UP
    children = np.bincount(parent[1:], minlength=len(p))
    for _ in range(70):
        d, near = cKDTree(p).query(c, distance_upper_bound=3.2)
        free = (d > s["room"]) & np.isfinite(d)
        c, near = c[free], near[free]
        if not len(c):
            break
        pull = np.zeros((len(p), 3))
        np.add.at(pull, near, unit(c - p[near]))
        grow = np.flatnonzero((np.linalg.norm(pull, axis=1) > 0.2) & (children < 3) & (p[:, 2] > s["base"] * 0.8))
        if not len(grow):
            break
        heading = unit(unit(pull[grow]) + 0.55 * way[grow] + (0.12 - s["droop"]) * UP + rng.normal(0, 0.12, (len(grow), 3)))
        new = p[grow] + heading * STEP
        d, _ = cKDTree(p).query(new)
        ok = d > 0.55 * STEP
        if not ok.any():
            break
        children[grow[ok]] += 1
        p, parent = np.concatenate([p, new[ok]]), np.concatenate([parent, grow[ok]])
        way, children = np.concatenate([way, heading[ok]]), np.concatenate([children, np.zeros(ok.sum(), int)])
    return p, parent


def conifer(s, rng):
    """The same for a tree with one stem and whorls of branches."""
    n = int((s["height"] + 0.35) / STEP)
    sway = np.cumsum(wander(rng, n + 1, 0.010, 9)[:, :2], 0) * 0.5
    p = [np.array([*(sway[i] * (i / n)), -0.35 + i * STEP]) for i in range(n + 1)]
    parent = list(range(-1, n))

    def branch(at, heading, long, bend):
        """Grows a line of points and tells which they are."""
        mine, here, count = [at], p[at], max(1, int(round(long / STEP)))
        stray = wander(rng, count, 0.05, 3)
        for i in range(count):
            heading = unit(heading + stray[i] + bend(i / count) * UP)
            here = here + heading * STEP * min(1, long / STEP)
            p.append(here), parent.append(mine[-1])
            mine.append(len(p) - 1)
        return mine

    z, turn = s["base"], rng.uniform(0, 6.28)
    while z < s["height"] - 0.35:
        t = (z - s["base"]) / (s["height"] - s["base"])
        many = int(rng.integers(5, 8)) if t < 0.85 else int(rng.integers(3, 5))
        for k in range(many):
            turn += 2 * np.pi / many + rng.normal(0, 0.22)
            here = z + (rng.uniform(-0.5, 0.5) if k % 2 else rng.normal(0, 0.05)) * s["whorls"]
            at = int(np.clip(round((here + 0.35) / STEP), 2, n - 1))
            # The lowest branches have died back a little, the longest are above them.
            long = s["width"] / 2 * (1 - t) ** 0.85 * min(1, 0.72 + 2.4 * t) * rng.uniform(0.72, 1.12) + 0.2
            a = np.radians(s["angle"][0] + (s["angle"][1] - s["angle"][0]) * t ** 0.8 + rng.normal(0, 5))
            heading = np.array([np.cos(turn) * np.sin(a), np.sin(turn) * np.sin(a), np.cos(a)])
            # Branches hang under their weight, and their tips rise again.
            line = branch(at, heading, long, lambda u: -0.05 * (1 - t) + 0.16 * u * u)
            side = rng.choice([-1, 1])
            for i in range(1, len(line) - 1):
                way = unit(p[line[i]] - p[line[i - 1]])
                flat = unit(np.cross(way, UP))
                left = long * (1 - i / len(line))
                if left > 0.35:
                    branch(line[i], unit(way * 0.75 + flat * side - 0.12 * UP), 0.48 * left * rng.uniform(0.7, 1.2), lambda u: -0.03)
                side = -side
        z += s["whorls"] * (1 - 0.35 * t)
    return np.array(p), np.array(parent)


def thickness(parent, trunk, tip=0.0045):
    """da Vinci: the branches after a fork are together as thick as the one before it."""
    def radii(power):
        r = np.zeros(len(parent))
        for i in range(len(parent) - 1, 0, -1):  # children come after their parents
            r[i] = max(r[i], tip ** power)
            r[parent[i]] += r[i]
        return r ** (1 / power)

    low, high = 1.5, 5.0
    for _ in range(30):
        middle = (low + high) / 2
        low, high = (middle, high) if radii(middle)[1] > trunk else (low, middle)
    return radii(high)


def chains(p, parent, r):
    """Lines of points from where a branch begins to its tip; at a fork the thicker one goes on."""
    follow = np.full(len(p), -1)
    for i in np.argsort(r, kind="stable"):  # the last one written is the thickest
        if parent[i] >= 0:
            follow[parent[i]] = i
    for _ in range(4):  # what grew in steps becomes a curve
        inner = np.flatnonzero((parent >= 0) & (follow >= 0))
        q = p.copy()
        q[inner] = 0.5 * p[inner] + 0.25 * (p[parent[inner]] + p[follow[inner]])
        p = q
    out = []
    for i in range(1, len(p)):
        if parent[i] == 0 or follow[parent[i]] != i:
            line = [i]
            while follow[line[-1]] >= 0:
                line.append(follow[line[-1]])
            out.append((parent[i], line))
    return p, out


def curve(points, values, fine):
    """More points on a smooth line through the given ones (Catmull and Rom)."""
    q = np.concatenate([[2 * points[0] - points[1]], points, [2 * points[-1] - points[-2]]])
    t = np.arange(fine)[:, None] / fine
    a, b, c, d = q[:-3, None], q[1:-2, None], q[2:-1, None], q[3:, None]
    line = 0.5 * (2 * b + (c - a) * t + (2 * a - 5 * b + 4 * c - d) * t ** 2 + (3 * b - a - 3 * c + d) * t ** 3)
    more = values[:-1, None] + (values[1:] - values[:-1])[:, None] * t[None, :, 0]
    return np.concatenate([line.reshape(-1, 3), points[-1:]]), np.concatenate([more.ravel(), values[-1:]])


def tube(line, r, sides, tile, rng, foot=False):
    """A branch with bark: the image goes around it a whole number of times."""
    along = unit(np.gradient(line, axis=0))
    side = unit(np.cross(along[0], [0.31, 0.95, 0.05]))
    rows, k = [], sides + 1
    a = np.linspace(0, 2 * np.pi, k)
    long = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(line, axis=0), axis=1))])
    around = max(1, round(2 * np.pi * r.max() / tile))
    height = long / (2 * np.pi * r.max() / around if around == 1 and r.max() < 0.08 else tile)
    start = rng.random(2)
    phase = rng.uniform(0, 6.28, 3)
    p, n, uv = [], [], []
    for i in range(len(line)):
        side = unit(side - along[i] * (side @ along[i]))
        other = np.cross(along[i], side)
        ring = np.cos(a)[:, None] * side + np.sin(a)[:, None] * other
        wide = np.full(k, r[i])
        if foot:  # the roots spread at the ground, and no trunk is quite round
            high = max(line[i][2] + 0.1, 0) / max(r.max(), 0.02)     # in radii of the trunk: a thick one flares higher up
            ribs = np.sin(4 * a + phase[2]) + 0.6 * np.sin(3 * a + phase[1] + 0.1 * high)
            wide = wide * (1 + 0.06 * np.sin(2 * a + phase[0] + line[i][2]) + 0.035 * np.sin(3 * a + phase[1] - 0.8 * line[i][2])
                           + 0.025 * np.sin(2.9 * line[i][2] + phase[2]) + np.exp(-high / 5) * (0.16 + 0.07 * ribs) + np.exp(-high / 1.4) * (0.50 + 0.26 * ribs))
        p.append(line[i] + ring * wide[:, None]), n.append(ring)
        uv.append(np.column_stack([a / (2 * np.pi) * around + start[0], np.full(k, start[1] - height[i])]))
    i, rows = np.arange(sides), []
    for j in range(len(line) - 1):
        rows.append(np.concatenate([np.stack([i, i + 1, i + k + 1], 1), np.stack([i, i + k + 1, i + k], 1)]) + j * k)
    return np.concatenate(p), np.concatenate(n), np.concatenate(uv), np.concatenate(rows)


def wood(s, p, r, lines, rng, thinnest, sides, fine, slim=0):
    """All branches thicker than so much. Those thinner than `slim` have half as many bends: a tree has some thousand of them."""
    out, base = [], 0
    for start, line in lines:
        keep = [i for i in line if r[i] > thinnest]
        if len(keep) < min(2, len(line)):
            continue
        foot = start == 0
        points, radii = p[keep], r[keep].copy()
        if not foot:
            # A branch begins inside the one that carries it, a little thicker there.
            points = np.concatenate([p[[start]], points])
            radii = np.concatenate([[min(radii[0] * 1.45, r[start] * 0.9)], radii])
        else:
            points, radii = np.concatenate([p[[0]], points]), np.concatenate([[radii[0]], radii])
        k = fine if radii.max() > 0.02 else max(1, fine // 2)
        points, radii = curve(points, radii, k)
        if slim:
            i = np.arange(len(points))
            some = (radii >= slim) | (i % (2 * k) == 0) | (i == len(i) - 1)
            points, radii = points[some], radii[some]
        radii[-1] *= 0.3
        count = max(sides[1], min(sides[0], int(round(4 + 70 * radii.max()))))
        one = tube(points, radii, count, s["tile"], rng, foot)
        out.append((*one[:3], one[3] + base))
        base += len(one[0])
    return Part("", *[np.concatenate([o[i] for o in out]) for i in range(4)])


def scan(name):
    """The images of a leaf set of ambientCG (CC0): colour, holes."""
    folder = CACHE / "ambientcg"
    file = get(f"https://ambientcg.com/get?file={name}_2K-JPG.zip", folder / f"{name}.zip")
    with zipfile.ZipFile(file) as z:
        return [Image.open(io.BytesIO(z.read(f"{name}_2K-JPG_{kind}.jpg"))).convert(mode) for kind, mode in (("Color", "RGB"), ("Opacity", "L"), ("NormalGL", "RGB"))]


def leaves(name, turns):
    """Single leaves, tip up: (colour in linear light, holes) and where the stalk begins."""
    color, holes, normal = scan(name)
    color, holes, normal = np.asarray(color), np.asarray(holes), np.asarray(normal)
    mark, n = label(holes > 128)
    out = []
    for i in range(1, n + 1):
        y, x = np.nonzero(mark == i)
        if len(y) < 40000:
            continue
        box = np.s_[y.min():y.max() + 1, x.min():x.max() + 1]
        solid = binary_erosion(mark[box] == i, iterations=3)  # the rim shows the table of the scanner
        # The light of the scan's own relief gives the veins.
        relief = np.asarray(normal[box], float) / 127.5 - 1
        shade = np.clip(0.80 + 0.30 * relief[..., 2] + 0.35 * (relief[..., 0] * 0.5 + relief[..., 1] * 0.5), 0.5, 1.4)
        rgb = (color[box] / 255.0) ** 2.2 * shade[..., None]
        rgb, solid = np.rot90(rgb, turns), np.rot90(solid, turns)
        h, w = solid.shape
        small = Image.fromarray((np.clip(rgb, 0, 1) ** (1 / 2.2) * 255).astype(np.uint8)).resize((round(w * 300 / h), 300), Image.LANCZOS)
        mask = Image.fromarray(solid.astype(np.uint8) * 255).resize(small.size, Image.BOX)
        rgb, solid = (np.asarray(small) / 255.0) ** 2.2, np.asarray(mask) > 110
        foot = np.nonzero(solid[-6:].any(0))[0].mean()
        # The blade alone, without the stalk, has the length of the species.
        wide = solid.sum(1)
        blade = np.nonzero(wide > 0.12 * wide.max())[0]
        out.append((rgb, solid, foot, blade[-1] - blade[0] + 1))
    return out


def spray(rng, scans, length, paired, cell, reach, needles=False):
    """A twig with its leaves, seen from above: colour (linear) and holes of cell x cell pixels. It begins below in the middle."""
    stems, spots = [], []

    def shoot(at, heading, long, gap, lift):
        n = max(3, int(long / 0.012))
        bend = np.cumsum(rng.normal(0, 0.035, n)) * 0.35
        angle = heading + bend
        line = at + np.cumsum(np.column_stack([np.sin(angle), np.cos(angle), np.full(n, lift)]) * (long / n), 0)
        stems.append((line, np.linspace(0.0028 if long > 0.3 else 0.0017, 0.0010, n)))
        side, where = rng.choice([-1, 1]), 0.18 * long
        while where < long:
            i = min(int(where / long * n), n - 1)
            for v in ((-1, 1) if paired else (side,)):
                spots.append((line[i], angle[i] + v * rng.normal(0.95, 0.22) * (1.15 - 0.55 * where / long)))
            side, where = -side, where + gap * rng.uniform(0.75, 1.25)
        spots.append((line[-1], angle[-1] + rng.normal(0, 0.15)))
        return line, angle

    gap = length * (1.9 if paired else 0.50)
    main, angle = shoot(np.array([0, 0, 0.0]), rng.normal(0, 0.05), reach * 0.84, gap, 0)
    v = rng.choice([-1, 1])
    for t in np.arange(0.06, 0.93, 0.075) if needles else np.arange(0.12, 0.80, 0.105 if not paired else 0.17):
        i = int(t * len(main))
        if needles:
            for u in (-1, 1):
                own = reach * (0.46 - 0.40 * t) * rng.uniform(0.7, 1.15)
                twig, turned = shoot(main[i], angle[i] + u * rng.normal(0.95, 0.10), own, 1, rng.normal(-0.05, 0.12))
                for w in np.arange(0.25, 0.8, 0.22) if own > 0.12 else ():
                    j = int(w * len(twig))
                    shoot(twig[j], turned[j] + rng.choice([-1, 1]) * rng.normal(0.8, 0.1), own * 0.45 * (1.1 - w), 1, rng.normal(0, 0.1))
            continue
        for u in ((-1, 1) if paired else (v,)):
            shoot(main[i], angle[i] + u * rng.normal(0.80, 0.10), reach * (0.50 - 0.36 * t) * rng.uniform(0.75, 1.1), gap, rng.normal(0, 0.14))
        v = -v

    fine = 2 * cell
    scale = fine / (reach * 1.04)
    at, color = [], []
    if needles:
        spots = []
        for line, r in stems:
            long = np.linalg.norm(np.diff(line, axis=0), axis=1).sum()
            many = int(long / 0.0011)
            t = np.sort(rng.uniform(0, len(line) - 1.001, many))
            i = t.astype(int)
            foot = line[i] + (line[i + 1] - line[i]) * (t - i)[:, None]
            way = unit(line[i + 1] - line[i])
            angle = rng.uniform(0, 2 * np.pi, many)  # around the twig, most of them to its sides
            out = np.column_stack([way[:, 1], -way[:, 0], np.zeros(many)]) * np.cos(angle)[:, None] + UP * (0.55 * np.sin(angle) + 0.1)[:, None]
            needle = unit(out + way * rng.uniform(0.35, 0.8, many)[:, None]) * (length * rng.uniform(0.75, 1.1, many) * np.clip((len(line) - t) / 5, 0.5, 1))[:, None]
            along, across = np.meshgrid(np.linspace(0, 1, max(8, int(length * scale * 1.5))), np.linspace(-1, 1, 5))
            wide = unit(np.cross(needle, UP))
            points = foot[:, None] + needle[:, None] * along.ravel()[None, :, None] + wide[:, None] * (across * (1 - along ** 3) * 0.0009).ravel()[None, :, None]
            tone = rng.uniform(0.75, 1.2, many) * (1 + 0.5 * np.clip((t / len(line) - 0.7) / 0.3, 0, 1))  # this year's needles are lighter
            shade = (0.75 + 0.35 * along.ravel()) * (1 - 0.25 * np.abs(across.ravel()))
            at.append(points.reshape(-1, 3)), color.append((tone[:, None, None] * shade[None, :, None] * np.array([1, 1.7, 0.7]) * 0.05).reshape(-1, 3))
    for line, r in stems:
        for a, b in zip(np.linspace(0, len(line) - 1.001, len(line) * 14), rng.random(len(line) * 14)):
            i = int(a)
            q = line[i] + (line[i + 1] - line[i]) * (a - i)
            across = np.linspace(-1, 1, 12)
            d = line[i + 1] - line[i]
            d = np.array([d[1], -d[0], 0]) / (np.hypot(d[0], d[1]) + 1e-9)
            at.append(q + across[:, None] * d * r[i])
            color.append(np.outer(1.0 - 0.5 * np.abs(across), [0.095, 0.075, 0.045]))
    for q, heading in spots:
        rgb, solid, foot, blade = scans[rng.integers(len(scans))]
        size = length * np.clip(rng.normal(1, 0.14), 0.6, 1.3) / blade
        h, w = solid.shape
        over = max(1, int(np.ceil(size * scale * 1.5)))  # no holes between the points
        y, x = np.nonzero(solid)
        if over > 1:
            o = (np.arange(over) + 0.5) / over - 0.5
            y, x = [(v[:, None] + g.ravel()).ravel() for v, g in zip((y, x), np.meshgrid(o, o, indexing="ij"))]
        u, t = (x - foot) * size, (h - y) * size
        u0 = u
        long = h * size
        # Leaves are not flat: folded along the middle, the tip hangs, and each turns its own way.
        z = np.abs(u) * rng.uniform(0.05, 0.35) - rng.uniform(0.1, 0.6) * t ** 2 / long
        tilt, roll = rng.normal(0, 0.38), rng.normal(0, 0.42)
        t, z = t * np.cos(tilt) - z * np.sin(tilt), t * np.sin(tilt) + z * np.cos(tilt)
        u, z = u * np.cos(roll) - z * np.sin(roll), u * np.sin(roll) + z * np.cos(roll)
        c, d = np.cos(heading), np.sin(heading)
        at.append(q + np.column_stack([u * c + t * d, -u * d + t * c, z + 0.004]))
        yi, xi = np.clip(np.round(y).astype(int), 0, h - 1), np.clip(np.round(x).astype(int), 0, w - 1)
        # Each leaf stands in its own light, and one half of it in another than the other: else a spray looks like one large leaf.
        light = (0.80 + 0.40 * np.clip(np.sin(tilt + 0.5) * np.cos(roll), -0.4, 1)) * np.exp(rng.uniform(-0.62, 0.38))
        light = light * (1 + rng.choice([-1, 1]) * rng.uniform(0.06, 0.24) * np.sign(u0))[:, None]
        hue = np.array([rng.normal(1, 0.06), 1, rng.normal(1, 0.05)])
        color.append(rgb[yi, xi] * light * hue)
    at, color = np.concatenate(at), np.concatenate(color)
    x, y = ((at[:, 0] + reach * 0.52) * scale).astype(int), (fine - 1 - (at[:, 1] + reach * 0.01) * scale).astype(int)
    ok = (x >= 4) & (x < fine - 4) & (y >= 4) & (y < fine)
    x, y, z, color = x[ok], y[ok], at[ok, 2], color[ok]
    order = np.argsort(z)
    x, y, z, color = x[order], y[order], z[order], color[order]
    picture, top = np.zeros((fine, fine, 3)), np.full((fine, fine), -np.inf)
    picture[y, x], top[y, x] = color, z
    solid = np.isfinite(top)
    # Leaves throw shadows on those below them.
    deep = np.where(solid, top, -1)
    shadow = np.zeros((fine, fine))
    for k in (4, 9, 15, 22):
        shadow += np.clip((np.roll(deep, (k, k // 2), (0, 1)) - deep - 0.004) / 0.012, 0, 1) * solid
    picture *= (1 - (0.13 if needles else 0.20) * shadow)[..., None]
    a = solid.reshape(cell, 2, cell, 2).mean((1, 3))
    rgb = (picture * solid[..., None]).reshape(cell, 2, cell, 2, 3).mean((1, 3)) / np.maximum(a, 1e-3)[..., None]
    return rgb, a


def foliage(s, size, tiles=3, reach=0.62):
    """The image with tiles x tiles sprays."""
    needles = "needle" in s
    name, turns, length, paired, wanted = ("needles", 0, s["needle"][0], False, s["needle"][1]) if needles else s["leaf"]
    rng = np.random.default_rng(s["seed"])
    scans, cell = [] if needles else leaves(name, turns), size // tiles
    rgb, a = np.zeros((size, size, 3)), np.zeros((size, size))
    for k in range(tiles * tiles):
        box = np.s_[k // tiles * cell:(k // tiles + 1) * cell, k % tiles * cell:(k % tiles + 1) * cell]
        rgb[box], a[box] = spray(rng, scans, length, paired, cell, reach, needles)
    # The scans were lit differently: give each species its own colour.
    solid = a > 0.5
    rgb = rgb * (np.array(wanted) / rgb[solid].mean(0))
    print(f"{name}: {solid.mean():.0%} covered", flush=True)
    rgb = rgb[tuple(distance_transform_edt(a < 0.4, return_distances=False, return_indices=True))]
    return Image.fromarray(np.dstack([np.clip(rgb, 0, 1) ** (1 / 2.2) * 255, np.clip(a * 1.1, 0, 1) * 255]).astype(np.uint8), "RGBA")


def crown(s, p, parent, r, rng, tiles=3):
    """Sprays on all thin branches, 6 points and 4 triangles each."""
    way = unit(p - p[np.maximum(parent, 0)])
    thin = np.flatnonzero((r < 0.0135) & (p[:, 2] > s["base"] * 0.8))
    ends = np.bincount(parent[1:], minlength=len(p)) == 0
    middle = np.array([0, 0, s["base"] + 0.42 * (s["height"] - s["base"])])
    size = np.array([s["width"] / 2, s["width"] / 2, (s["height"] - s["base"]) / 2])
    out_p, out_n, out_uv = [], [], []
    for i in thin:
        for k in range((2 if ends[i] else 1) + 1):
            if not ends[i] and rng.random() > s["leafy"] and p[i][2] < s["height"] - 2:
                continue
            side = unit(np.cross(way[i], UP) * rng.choice([-1, 1]) + rng.normal(0, 0.35, 3))
            to = unit(way[i] * (1.3 if ends[i] and k == 0 else 0.45) + side * (0.25 if ends[i] and k == 0 else 1) + [0, 0, rng.normal(0.02, 0.16)])
            across = unit(np.cross(to, UP))
            if "needle" in s:  # flat fans, one above the other, and twigs that hang between them
                hanging = k == (2 if ends[i] else 1)
                to = unit(way[i] + (side * 0.55 if not ends[i] else side * 0.3 * k) + [0, 0, rng.normal(-0.05, 0.08)])
                across = unit(np.cross(to, UP) + 1e-6)
                roll = rng.normal(0, 0.30) + (rng.choice([-1, 1]) * rng.uniform(0.8, 1.35) if hanging else 0)
            else:
                roll = rng.normal(0, 0.55) + (rng.choice([-1, 1]) * 0.9 if k else 0)
            across = np.cos(roll) * across + np.sin(roll) * np.cross(across, to)
            face = np.cross(across, to)
            if face[2] < 0:
                face, across = -face, -across
            long = s["spray"] * rng.uniform(0.85, 1.25) * (np.clip((s["height"] + 0.8 - p[i][2]) / 3.5, 0.4, 1) if "needle" in s else 1)
            wide, hang = long, rng.uniform(0.08, 0.26) * long
            c = rng.integers(tiles * tiles)
            flip = rng.random() < 0.5
            out = unit((p[i] + to * long / 2 - middle) / size ** 2 * size.mean())
            for t in (0, 0.5, 1):
                spine = p[i] - to * 0.02 + to * long * t * (1 - 0.06 * t) - UP * hang * t ** 2
                for x in (0, 1):
                    out_p.append(spine + across * wide * (x - 0.5) - UP * 0.05 * long)
                    # The crown takes the light as a body, each spray a little its own way.
                    out_n.append(unit(0.62 * out + 0.38 * unit(face - to * (t - 0.5) * 0.6 + across * (x - 0.5) * 0.6) + 0.18 * UP))
                    u = 1 - x if flip else x
                    out_uv.append(((c % tiles + 0.004 + 0.992 * u) / tiles, (c // tiles + 0.998 - 0.994 * t) / tiles))
    many = len(out_p) // 6
    f = np.array([[0, 1, 3], [0, 3, 2], [2, 3, 5], [2, 5, 4]])
    return Part("", np.array(out_p), np.array(out_n), np.array(out_uv), (f[None] + 6 * np.arange(many)[:, None, None]).reshape(-1, 3))


def bark(name, size="1k"):
    """Colour and relief of a bark of Poly Haven."""
    if name == "birch":
        return birch(size)
    folder = CACHE / f"{name}_{size}"
    listing = json.loads(get(API + name, folder / "files.json").read_text())
    maps = {}
    for ours, theirs in (("color", "Diffuse"), ("normal", "nor_gl"), ("rough", "Rough")):
        url = listing[theirs][size]["jpg"]["url"]
        maps[ours] = get(url, folder / "textures" / url.rsplit("/", 1)[1])
    return maps


def birch(size):
    """White, with dark lines across and black scars: painted on the relief of another bark."""
    from scipy.ndimage import gaussian_filter
    maps = bark("sakura_bark", size)
    file = CACHE / "baked" / "birch_bark.jpg"
    file.parent.mkdir(exist_ok=True)
    rng, n = np.random.default_rng(4), 1024
    grey = np.asarray(Image.open(maps["color"]).convert("L").resize((n, n)), float) / 255
    base = 0.80 + 0.35 * (grey - grey.mean()) + 0.05 * gaussian_filter(rng.normal(size=(n, n)), (3, 60), mode="wrap") * 12
    lines = gaussian_filter((rng.random((n, n)) > 0.99955).astype(float), (1.3, 26), mode="wrap")
    scars = gaussian_filter((rng.random((n, n)) > 0.999985).astype(float), (13, 30), mode="wrap")
    dark = np.clip(lines / lines.max() * 1.6, 0, 1) * 0.75 + np.clip(scars / scars.max() * 2.2 - 0.3, 0, 1) * 0.95
    rgb = np.clip(base[..., None] * np.array([0.97, 0.94, 0.88]), 0, 1) * (1 - np.clip(dark, 0, 1)[..., None]) + np.array([0.10, 0.085, 0.075]) * np.clip(dark, 0, 1)[..., None]
    Image.fromarray((np.clip(rgb, 0, 1) * 255).astype(np.uint8)).save(file, quality=92)
    return {**maps, "color": file}


def grow(name, size=3072):
    """Trunk and branches, simpler ones for the distance, the crown, its image, the maps of the bark, the radius of the trunk."""
    s = SPECIES[name]
    rng = np.random.default_rng(s["seed"])
    p, parent = conifer(s, rng) if "needle" in s else skeleton(s, rng)
    r = thickness(parent, s["trunk"])
    p, lines = chains(p, parent, r)
    near = wood(s, p, r, lines, rng, 0.012 if "needle" in s else 0.008, (16, 3), 2)
    far = wood(s, p, r, lines, rng, 0.016, (7, 3), 1)
    top = crown(s, p, parent, r, rng)
    for part in (near, far, top):
        part.p = part.p * s.get("shrink", 1)
    return near, far, top, foliage(s, size), bark(s["bark"]), s["trunk"] * s.get("shrink", 1)


if __name__ == "__main__":
    for chosen in sys.argv[1:] or SPECIES:
        near, far, top, _, _, _ = grow(chosen, 768)
        print(chosen, "branches", len(near.index), "far", len(far.index), "crown", len(top.index), "triangles", top.p.max(0).round(1), flush=True)

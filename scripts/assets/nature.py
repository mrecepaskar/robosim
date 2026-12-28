"""Nature of the library: trees, bushes, hedges, meadows, fields, and rocks that were scanned; and scanned things for gardens and streets.

Scans: polyhaven.com, leaves: ambientcg.com, both CC0. The trees are grown by grow.py."""
import json
import re

import numpy as np
from PIL import Image, ImageDraw, ImageFilter
from scipy.spatial import ConvexHull

import plants
import trees
from build import by_material
from gltf import CACHE, Gltf, ModelWriter, Part, merge, write_obj
from kit import OUT, Kit, box, config
from simple import simplify
from species import SPECIES

THINGS = {}
CREDIT = "Made from scans and images of polyhaven.com and ambientcg.com, which are CC0"


class Made:
    """A model that is written already; save() tells the library about it."""

    def __init__(self, name, title, group):
        self.name, self.title, self.group = name, title, group
        self.solids = re.findall("<collision", (OUT / name / "model.sdf").read_text())

    def save(self):
        folder, triangles, lo, hi = OUT / self.name, 0, np.full(3, 1e9), np.full(3, -1e9)
        for uri in re.findall(r"<visual.*?<uri>model://[^/]*/meshes/(.*?)</uri>", (folder / "model.sdf").read_text()):
            text = (folder / "meshes" / uri).read_text()
            p = np.array([line.split()[1:4] for line in text.splitlines() if line.startswith("v ")], float)
            rows = np.array([[0, 0, 0, 0, 1.0]])
            if (folder / "meshes" / f"{uri}.instances").is_file():
                rows = np.loadtxt(folder / "meshes" / f"{uri}.instances", ndmin=2)
            r = np.abs(p[:, :2]).max()
            flat = np.array([p[:, 0].min(), p[:, 1].min()]), np.array([p[:, 0].max(), p[:, 1].max()])
            if len(rows) > 1:
                flat = np.array([-r, -r]) * .8, np.array([r, r]) * .8
            lo = np.minimum(lo, [*(rows[:, :2].min(0) + flat[0]), (rows[:, 2] + p[:, 2].min() * rows[:, 4]).min()])
            hi = np.maximum(hi, [*(rows[:, :2].max(0) + flat[1]), (rows[:, 2] + p[:, 2].max() * rows[:, 4]).max()])
            triangles += len(re.findall(r"^f ", text, re.M)) * len(rows)
        config(folder, self.name, self.title)
        (folder / "library.json").write_text(json.dumps({"title": self.title, "group": self.group, "size": [round(float(v), 2) for v in hi - lo], "triangles": int(triangles)}) + "\n")
        return triangles


def clear(name):
    for part in ("meshes", "textures"):
        if (OUT / name / part).is_dir():
            [f.unlink() for f in (OUT / name / part).iterdir()]


# ---- trees and bushes ----

TREES = {"linden": "Linden, 11 m", "maple": "Maple, 10 m", "maple_autumn": "Maple in autumn, 10 m", "hornbeam": "Hornbeam, 8 m", "oak": "Oak, 14 m", "poplar": "Poplar, 17 m",
         "willow": "Willow, 10 m", "spruce": "Spruce, 16 m", "fir_large": "Fir, 19 m", "fir_slim": "Slim fir, 17 m", "bush": "Bush, 2 m"}


def grown(name):
    plants.tree(name)
    return Made(f"tree_{name}", TREES[name], "Trees")


for _n in TREES:
    THINGS[f"tree_{_n}"] = lambda n=_n: grown(n)


def species(name):
    """The trees of species.py, at three ages; the first carries the images of all."""
    called = name.replace("_", " ").capitalize()
    made = {}
    for age, (_, high, _, _) in sorted(trees.models(name).items()):
        if age in ("", "young", "old"):
            made[age] = Made(f"tree_{name}" + (f"_{age}" if age else ""), f"{called}, {age + ', ' if age else ''}{high:.0f} m", "Trees")
    for age in ("young", "old"):
        made[age].save()
    return made[""]


for _n in SPECIES:
    THINGS[f"tree_{_n}"] = lambda n=_n: species(n)


def frond(length, rng, leaflets=46, droop=1.0, wide=.42):
    """A leaf of a palm: a rib that bends down, and narrow leaflets on both sides, each two triangles that taper."""
    t = np.linspace(0, 1, leaflets)
    rise = np.radians(48)
    angle = rise - droop * 1.75 * t ** 1.25
    step = length / (leaflets - 1)
    x, z = np.append(0, np.cumsum(np.cos(angle[:-1]) * step)), np.append(0, np.cumsum(np.sin(angle[:-1]) * step))
    p, n, uv, f = [], [], [], []
    for i in range(3, leaflets):
        long = wide * length * .5 * np.sin(np.pi * (.12 + .86 * t[i])) ** .7 * rng.uniform(.9, 1.1)
        along, up = np.array([np.cos(angle[i]), 0, np.sin(angle[i])]), np.array([-np.sin(angle[i]), 0, np.cos(angle[i])])
        for s in (-1, 1):
            way = along * .55 + np.array([0, s * .8, 0]) + up * rng.uniform(-.02, .30)
            way /= np.linalg.norm(way)
            root, w = np.array([x[i], 0, z[i]]), along * .021 * length / 3
            bend = root + way * long * .55 - np.array([0, 0, .03 * long])
            tip = root + way * long - np.array([0, 0, .30 * long * (.6 + droop * .5)])
            normal = np.cross(w, way) * s
            normal = normal / np.linalg.norm(normal) * (1 if normal[2] > 0 else -1)
            b = len(p)
            p += [root - w * .6, root + w * .6, bend - w, bend + w, tip]
            n += [normal * .5 + np.array([0, 0, .6])] * 5
            uv += [[.02, .5], [.02, .6], [.5, .5], [.5, .6], [.98, .55]]
            f += [[b, b + 1, b + 3], [b, b + 3, b + 2], [b + 2, b + 3, b + 4]]
    n = np.array(n)
    leaf = Part("", np.array(p), n / np.linalg.norm(n, axis=1)[:, None], np.array(uv), np.array(f))
    from kit import cone
    rib = merge([cone((x[a], 0, z[a]), (x[b], 0, z[b]), .035 * length / 3 * (1.05 - t[a]), .035 * length / 3 * (1.05 - t[b]), 5, False) for a, b in zip(range(0, leaflets - 5, 5), range(5, leaflets, 5))])
    return leaf, rib


def palm(name, title, high, length, count):
    from grow import bark
    from kit import tilted, turned
    clear(name)
    rng = np.random.default_rng(3)
    zs = np.arange(-.3, high, .11)
    lean = lambda z: np.array([.35 * (max(z, 0) / high) ** 1.8, 0, 0])
    rings = []
    for i, (a, b) in enumerate(zip(zs, zs[1:])):
        r = .21 + .12 * np.exp(-max(a, 0) / .5) - .05 * max(a, 0) / high
        q = turned([(r * 1.0, 0), (r * 1.13, .085), (r * .98, .11)], sides=14, smooth=60)
        rings.append(Part("", q.p + lean(a) + [0, 0, a], q.n, q.uv / 1.0 + [0, a], q.index))
    top = lean(high) + [0, 0, high - .15]
    leaves, ribs, dead = [], [], []
    for i in range(count):
        t = i / count
        leaf, rib = frond(length * rng.uniform(.88, 1.08), rng, droop=.55 + .75 * t + rng.uniform(-.08, .08))
        tip = lambda q: tilted(tilted(q, 44 * (t - .35), (0, 1, 0)), np.degrees(i * 2.399), (0, 0, 1)).moved(tuple(top))
        leaves.append(tip(leaf)), ribs.append(tip(rib))
    for i in range(int(count * .45)):  # dry leaves hang down along the stem
        leaf, rib = frond(length * .62, rng, 26, 1.25)
        tip = lambda q: tilted(tilted(q, 74, (0, 1, 0)), i * 360 / (count * .45), (0, 0, 1)).moved(tuple(top - [0, 0, .12]))
        dead += [tip(leaf), tip(rib)]
    w = ModelWriter(OUT, name)
    w.add("stem", rings, bark("palm_tree_bark"), roughness=.9)
    # A leaf image: stripes along it. Its colour sits in the picture, so that the foliage material lights it from both sides.
    v, u = np.mgrid[0:128, 0:256]
    for label, colour, parts in (("leaf", (.088, .150, .040), leaves + ribs), ("dry", (.30, .21, .11), dead)):
        shade = .85 + .22 * np.sin(v * .9) + .1 * u / 256
        rgba = np.concatenate([np.clip(np.array(colour) * shade[..., None], 0, 1) ** (1 / 2.2) * 255, np.full((128, 256, 1), 255.0)], 2).astype(np.uint8)
        rgba[:2, :2, 3] = 0  # with holes it is foliage
        file = CACHE / "baked" / f"palm_{label}.png"
        file.parent.mkdir(exist_ok=True)
        Image.fromarray(rgba, "RGBA").save(file)
        w.add(label, parts, {"color": file}, roughness=.6)
    w.collisions.append(f'<collision name="stem"><pose>{lean(high)[0] / 3:.2f} 0 {high / 2:.2f} 0 {np.arctan2(lean(high)[0], high):.3f} 0</pose><geometry><cylinder><radius>0.24</radius><length>{high:.2f}</length></cylinder></geometry></collision>')
    w.save(CREDIT)
    return Made(name, title, "Trees")


def bushes():
    """Several bushes, whose images are those of tree_bush."""
    parts, high, radius, levels = plants.tree("bush")
    clear("bushes_8")
    rng = np.random.default_rng(6)
    rows = [(1.75 * i - 3.2 + rng.uniform(-.3, .3), rng.uniform(-.7, .7), 0, rng.uniform(0, 6.28), rng.uniform(.7, 1.2)) for i in range(5)]
    plants.scatter(OUT, "bushes_8", {"bush": (parts, rows, levels)}, CREDIT, boxes=[((x - .5 * k, y - .5 * k, 0), (x + .5 * k, y + .5 * k, 1.3 * k)) for x, y, _, _, k in rows])
    return Made("bushes_8", "Row of bushes, 8 m along x", "Plants")


THINGS["tree_palm"] = lambda: palm("tree_palm", "Date palm, 11 m", 8.0, 3.7, 34)
THINGS["tree_palm_small"] = lambda: palm("tree_palm_small", "Young palm, 4 m", 1.9, 2.7, 24)


def hedge(name, title, long, wide, high, seed=1):
    """Clipped: sprays of hornbeam on the surface of a box, a dark core behind them."""
    parts, *_ = plants.bake("bush")
    crown, maps = parts["crown"]
    clear(name)
    rng = np.random.default_rng(seed)
    sprays = crown.p.reshape(-1, 6, 3)
    uv, tri = crown.uv.reshape(-1, 6, 2), crown.index[:4]
    p, n, t = [], [], []
    for corner, u, v, out in (((-long / 2, -wide / 2, 0), (long, 0, 0), (0, 0, high), (0, -1, 0)), ((-long / 2, wide / 2, 0), (long, 0, 0), (0, 0, high), (0, 1, 0)), ((-long / 2, -wide / 2, high), (long, 0, 0), (0, wide, 0), (0, 0, 1)),
                              ((-long / 2, -wide / 2, 0), (0, wide, 0), (0, 0, high), (-1, 0, 0)), ((long / 2, -wide / 2, 0), (0, wide, 0), (0, 0, high), (1, 0, 0))):
        corner, u, v, out = (np.array(a, float) for a in (corner, u, v, out))
        many = int(np.linalg.norm(u) * np.linalg.norm(v) * 95)
        for a, b in rng.random((many, 2)):
            k = rng.integers(len(sprays))
            s = sprays[k] - sprays[k].mean(0)
            # Laid against the surface, a little lifted.
            size = np.abs(s).max() * 2
            normal = np.cross(s[1] - s[0], s[2] - s[0])
            normal /= np.linalg.norm(normal) + 1e-9
            aim = out + rng.normal(0, .38, 3)
            aim /= np.linalg.norm(aim)
            axis, c = np.cross(normal, aim), normal @ aim
            m = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
            r = np.eye(3) + m + m @ m / (1 + c + 1e-6)
            q = s @ r.T * (.34 / size) + corner + u * a + v * b + out * rng.uniform(-.05, .01)
            p.append(q), n.append(np.tile(out * .8 + aim * .35 + [0, 0, .15], (6, 1))), t.append(uv[k])
    n = np.concatenate(n)
    f = (tri + 6 * np.arange(len(p))[:, None, None]).reshape(-1, 3)
    whole = Part("", np.concatenate(p), n / np.linalg.norm(n, axis=1)[:, None], np.concatenate(t), f)
    keep = np.sort(rng.permutation(len(p))[:len(p) // 4])
    q = np.array(p)[keep]
    few = Part("", (q.mean(1, keepdims=True) + (q - q.mean(1, keepdims=True)) * 1.9).reshape(-1, 3), whole.n.reshape(-1, 6, 3)[keep].reshape(-1, 3), np.array(t)[keep].reshape(-1, 2), (tri + 6 * np.arange(len(keep))[:, None, None]).reshape(-1, 3))
    w = ModelWriter(OUT, name)
    w.add("leaves", [whole], maps, roughness=.8)
    write_obj(w.folder / "meshes" / "leaves_far.obj", [few])
    (w.folder / "meshes/leaves.obj.levels").write_text("35 leaves_far.obj\n")
    w.add("core", [box((-long / 2 + .07, -wide / 2 + .07, 0), (long / 2 - .07, wide / 2 - .07, high - .07))], None, diffuse=(.022, .034, .012), roughness=1)
    w.box((-long / 2, -wide / 2, 0), (long / 2, wide / 2, high))
    w.save(CREDIT)
    return Made(name, title, "Plants")


THINGS["hedge_4"] = lambda: hedge("hedge_4", "Clipped hedge, 4 m along x, 1.5 m high", 4, .7, 1.5)
THINGS["hedge_low"] = lambda: hedge("hedge_low", "Low hedge, 4 m along x, 0.6 m high", 4, .45, .6, 2)


# ---- meadows and fields ----

def spread(wide, deep, gap, rng, shake=.42):
    x, y = np.meshgrid(np.arange(-wide / 2 + gap / 2, wide / 2, gap), np.arange(-deep / 2 + gap / 2, deep / 2, gap))
    return np.column_stack([x.ravel(), y.ravel()]) + rng.uniform(-shake * gap, shake * gap, (x.size, 2))


def few(parts, share, wider, taller=1.0):
    return merge([Part(q.material, (q.p - q.p.mean(0) * [1, 1, 0]) * [wider, wider, taller] + q.p.mean(0) * [1, 1, 0], q.n, q.uv, q.index) for q in parts[:max(1, int(len(parts) * share))]])


def lawn(name, title, wide, high, gap, tufts, kinds=("tall_a", "tall_b", "tall_c"), flowers=(), ends=(18, 70), seed=1, tint=None, group="Plants", floor=None):
    """Patches of real tufts, many copies; flowers: (asset, nodes, how many a square metre, scale)."""
    clear(name)
    rng = np.random.default_rng(seed)
    grass = [g["all"] for g in plants.small("grass_medium_01", [f"grass_medium_01_{k}_LOD0" for k in kinds]).values()]
    image, all_kinds = grass[0][1], {}
    if tint:
        file = CACHE / "baked" / f"{name}_grass.png"
        rgba = np.asarray(Image.open(image["color"]).convert("RGBA")).astype(float)
        light = (rgba[..., :3] / 255) ** 2.2
        grey = light.mean(-1, keepdims=True)
        light = grey / grey[rgba[..., 3] > 100].mean() * np.array(tint) * .9 + light * .1
        Image.fromarray(np.concatenate([np.clip(light, 0, 1) ** (1 / 2.2) * 255, rgba[..., 3:]], -1).astype(np.uint8), "RGBA").save(file)
        image = {"color": file}
    spots = spread(wide, wide, gap, rng)
    which = rng.integers(4, size=len(spots))
    for i in range(4):
        patch = []
        for k in range(tufts):
            q = grass[k % len(grass)][0].moved((0, 0, 0), rng.uniform(0, 6.28))
            q.p = q.p * [1, 1, high] * rng.uniform(.75, 1.15)
            patch.append(q.moved((*rng.uniform(-gap * .55, gap * .55, 2), -.02)))
        m = which == i
        rows = np.column_stack([spots[m], np.zeros(m.sum()), rng.uniform(0, 6.28, m.sum()), rng.uniform(.8, 1.15, m.sum())])
        all_kinds[f"patch{i}"] = ({"all": (merge(patch), image)}, rows, {"all": [(ends[0], few(patch, .3, 2.0, 1.1)), (ends[1], None)]})
    for asset, nodes, share, scale in flowers:
        for label, made in plants.small(asset, nodes).items():
            many = max(1, int(wide * wide * share / len(nodes)))
            q, maps = made["all"]
            q = simplify(q, 1400, False) if len(q.index) > 2500 else q
            rows = np.column_stack([rng.uniform(-wide / 2, wide / 2, (many, 2)), np.zeros(many), rng.uniform(0, 6.28, many), scale * rng.uniform(.8, 1.2, many)])
            all_kinds[label.lower()] = ({"all": (q, maps)}, rows, {"all": [(45, None)]})
    plants.scatter(OUT, name, all_kinds, CREDIT)
    if floor:
        ground(name, wide, floor)
    return Made(name, title, group)


THINGS["grass_10"] = lambda: lawn("grass_10", "Lawn, 10 by 10 m, 8 cm high", 10, .38, .7, 30, ends=(26, 90), tint=(.075, .118, .030), floor="grass")
THINGS["grass_tall_10"] = lambda: lawn("grass_tall_10", "High grass, 10 by 10 m", 10, 1.35, .7, 24, ends=(30, 110), seed=2, tint=(.080, .115, .034))
THINGS["grass_dry_10"] = lambda: lawn("grass_dry_10", "Dry grass, 10 by 10 m", 10, 1.0, .7, 22, ends=(30, 100), seed=3, tint=(.36, .27, .13))
THINGS["meadow_10"] = lambda: lawn("meadow_10", "Meadow with flowers, 10 by 10 m", 10, .85, .8, 20, flowers=(("dandelion_01", ["dandelion_01_c_LOD0", "dandelion_01_d_LOD0", "dandelion_01_e_LOD0"], 1.6, 1.2), ("flower_gazania", ["flower_gazania_e_LOD0", "flower_gazania_f_LOD0"], .9, 1.3)), ends=(28, 100), seed=4, tint=(.085, .122, .034), floor="grass")


def drawn(name, paint, size):
    """An image with holes that a function draws, four times as large first."""
    file = CACHE / "baked" / f"{name}.png"
    file.parent.mkdir(exist_ok=True)
    w, h = size
    im = Image.new("RGBA", (w * 3, h * 3), (0, 0, 0, 0))
    paint(ImageDraw.Draw(im), w * 3, h * 3, np.random.default_rng(11))
    rgba = np.asarray(im.resize(size, Image.LANCZOS)).astype(float)
    a = rgba[..., 3:] / 255
    mean = (rgba[..., :3] * a).sum((0, 1)) / a.sum()  # the holes take the mean colour, so that no dark rim appears
    Image.fromarray(np.concatenate([np.where(a > .35, rgba[..., :3], mean), rgba[..., 3:]], -1).astype(np.uint8), "RGBA").save(file)
    return {"color": file}


def card(wide, high, turn, at=(0, 0, 0), lean=0.0, u=(0, 1)):
    """An upright picture that is lit like the ground."""
    c, s = np.cos(turn), np.sin(turn)
    p = [(x * c - lean * z * s, x * s + lean * z * c, z) for x, z in ((-wide / 2, 0), (wide / 2, 0), (wide / 2, high), (-wide / 2, high))]
    n = np.tile([-s * .25, c * .25, .93], (4, 1))
    return Part("", np.array(p) + np.array(at), n / np.linalg.norm(n, axis=1)[:, None], np.array([[u[0], 1.0], [u[1], 1], [u[1], 0], [u[0], 0]]), np.array([[0, 1, 2], [0, 2, 3]]))


def wheat(d, w, h, rng):
    for i in range(26):
        x, top, bend = rng.uniform(.06, .94) * w, rng.uniform(.10, .30) * h, rng.uniform(-.05, .05) * w
        c = tuple(int(v * rng.uniform(.82, 1.1)) for v in (206, 164, 88))
        line = [(x + bend * t ** 2, h - (h - top) * t) for t in np.linspace(0, 1, 12)]
        d.line(line, c, max(5, int(w * .006)))
        ex, ey = line[-1]
        for k in range(9):  # the ear, grain by grain, with its hairs
            y, r = ey + h * .012 * k, w * .0085
            for s in (-1, 1):
                d.ellipse((ex + s * r * .8 - r, y - r * 1.8, ex + s * r * .8 + r, y + r * 1.8), tuple(int(v * rng.uniform(.9, 1.15)) for v in (212, 160, 76))), d.line([(ex + s * r, y), (ex + s * r * 4.5, y - h * .075)], (224, 186, 110), 4)
        if i % 2:
            y0, s = rng.uniform(.45, .8) * h, rng.choice([-1, 1])
            d.line([(x, y0), (x + s * w * .05, y0 - h * .09), (x + s * w * .10, y0 - h * .02)], (190, 156, 90), 9, "curve")


def reed(d, w, h, rng):
    for i in range(20):
        x, top, bend = rng.uniform(.1, .9) * w, rng.uniform(.03, .4) * h, rng.uniform(-.14, .14) * w
        c = tuple(int(v * rng.uniform(.8, 1.15)) for v in (112, 128, 58))
        line = [(x + bend * t ** 2, h - (h - top) * t) for t in np.linspace(0, 1, 14)]
        for (a, b), t in zip(zip(line, line[1:]), np.linspace(1, .15, 13)):
            d.line([a, b], c, max(3, int(w * .020 * t)))
        if i % 4 == 0:
            ex, ey = line[-1]
            d.rounded_rectangle((ex - w * .013, ey - h * .02, ex + w * .013, ey + h * .09), int(w * .012), (92, 56, 28)), d.line([(ex, ey - h * .06), (ex, ey)], (150, 130, 70), 6)


def field(name, title, image, wide, gap, high, cards, row, soil, seed=1, group="Farm"):
    """A crop on cards that stand in all directions; row: metres between the rows."""
    clear(name)
    rng = np.random.default_rng(seed)
    tuft = [card(1.0, high * rng.uniform(.88, 1.08), k * np.pi / cards + rng.uniform(-.2, .2), (*rng.uniform(-gap * .35, gap * .35, 2), 0), rng.uniform(-.08, .08), (0, 1) if k % 2 else (1, 0)) for k in range(cards)]
    x, y = np.meshgrid(np.arange(-wide / 2 + gap / 2, wide / 2, gap), np.arange(-wide / 2 + row / 2, wide / 2, row))
    spots = np.column_stack([x.ravel(), y.ravel()]) + rng.uniform(-.06, .06, (x.size, 2))
    rows = np.column_stack([spots, np.zeros(len(spots)), rng.integers(2, size=len(spots)) * np.pi + rng.uniform(-.3, .3, len(spots)), rng.uniform(.88, 1.1, len(spots))])
    plants.scatter(OUT, name, {"crop": ({"all": (merge(tuft), image)}, rows, {"all": [(40, few(tuft, .5, 1.3)), (260, None)]})}, CREDIT)
    if soil:
        ground(name, wide, soil)
    return Made(name, title, group)


def ground(name, wide, soil):
    """A thin layer of a surface below what grows."""
    from kit import shared, tile
    q = box((-wide / 2, -wide / 2, 0), (wide / 2, wide / 2, .02), "c")
    write_obj(OUT / name / "meshes/soil.obj", [Part("", q.p, q.n, q.uv / tile(soil), q.index)])
    file = OUT / name / "model.sdf"
    file.write_text(file.read_text().replace("</link>", f'<visual name="soil"><geometry><mesh><uri>model://{name}/meshes/soil.obj</uri></mesh></geometry>{shared(soil)}</visual>\n    </link>'))


THINGS["wheat_20"] = lambda: field("wheat_20", "Field of ripe wheat, 20 by 20 m", drawn("wheat", wheat, (512, 512)), 20, .62, .95, 4, .55, "soil")
THINGS["reeds_5"] = lambda: field("reeds_5", "Reeds and bulrushes, 5 by 5 m", drawn("reed", reed, (512, 768)), 5, .55, 2.1, 4, .55, None, 2, "Plants")


def corn():
    """Real stems with leaves that hang over: 60 cm apart in the row."""
    from kit import cone
    name = "corn_20"
    clear(name)
    rng = np.random.default_rng(5)
    v, u = np.mgrid[0:128, 0:256]
    shade = .8 + .25 * np.abs(np.sin(v * .2)) + .25 * np.exp(-((v - 64) / 5.0) ** 2)
    rgba = np.concatenate([np.clip(np.array((.080, .155, .036)) * shade[..., None], 0, 1) ** (1 / 2.2) * 255, np.full((128, 256, 1), 255.0)], 2).astype(np.uint8)
    half = np.abs(v - 64) / 64 > np.sin(np.pi * np.clip(.06 + .94 * (1 - u / 256.0), 0, 1) ** .55) ** .6 * .98
    rgba[half, 3] = 0
    leaf_file, tassel = CACHE / "baked/corn_leaf.png", CACHE / "baked/corn_stem.png"
    Image.fromarray(rgba, "RGBA").save(leaf_file)
    kinds = {}
    for variant in range(3):
        parts, high = [], rng.uniform(2.05, 2.3)
        for i in range(11):
            z, turn = .22 + i * (high - .45) / 11, i * np.pi + rng.uniform(-.35, .35)
            long, wide_ = .82 * np.sin(np.pi * (.25 + .6 * i / 11)) * rng.uniform(.9, 1.1), .095
            t = np.linspace(0, 1, 7)
            x, h = long * (t - .18 * t ** 3) * .82, z + long * (.75 * t - 1.05 * t ** 2.2)
            p = np.array([(a * np.cos(turn) - s * wide_ / 2 * np.sin(turn), a * np.sin(turn) + s * wide_ / 2 * np.cos(turn), b) for a, b in zip(x, h) for s in (-1, 1)])
            f = [q for k in range(6) for q in ([2 * k, 2 * k + 2, 2 * k + 3], [2 * k, 2 * k + 3, 2 * k + 1])]
            parts.append(Part("", p, np.tile([0, 0, 1.0], (14, 1)), np.array([(a, b) for a in t for b in (0, 1)]), np.array(f)))
        stem = [cone((0, 0, 0), (0, 0, high), .016, .008, 6, False)] + [cone((0, 0, high - .02), (.11 * np.cos(a), .11 * np.sin(a), high + .26), .005, .003, 4, False) for a in np.arange(5) * 1.256] + [cone((0, 0, high), (0, 0, high + .34), .005, .003, 4, False), cone((.02, 0, 1.0), (.07, 0, 1.25), .028, .018, 8)]
        n = 20 // .7
        xs, ys = np.meshgrid(-10 + .1 + np.arange(int(19.9 / .24)) * .24, -10 + .35 + np.arange(int(n)) * .7)
        spots = np.column_stack([xs.ravel(), ys.ravel()]) + rng.uniform(-.03, .03, (xs.size, 2))
        spots = spots[np.arange(len(spots)) % 3 == variant]
        rows = np.column_stack([spots, np.zeros(len(spots)), rng.uniform(0, 6.28, len(spots)), rng.uniform(.86, 1.08, len(spots))])
        kinds[f"corn{variant}"] = ({"leaves": (merge(parts), {"color": leaf_file})}, rows, {"leaves": [(45, few(parts, .55, 1.5)), (220, None)]})
        rgba2 = np.tile(np.array([112, 128, 60, 255], np.uint8), (16, 16, 1))
        Image.fromarray(rgba2, "RGBA").convert("RGB").save(tassel)
        kinds[f"stem{variant}"] = ({"stem": (merge(stem), {"color": tassel})}, rows, {"stem": [(70, None)]})
    plants.scatter(OUT, name, kinds, CREDIT)
    ground(name, 20, "soil")
    return Made(name, "Field of maize, 20 by 20 m, 2.4 m high", "Farm")


THINGS["corn_20"] = corn


def plants_of(name, title, asset, nodes, wide, count, scale=1.0, triangles=3000, seed=1, ends=60):
    """A group of scanned plants."""
    clear(name)
    rng = np.random.default_rng(seed)
    kinds = {}
    for i, (label, made) in enumerate(plants.small(asset, nodes).items()):
        q, maps = made["all"]
        q = simplify(q, triangles, False)
        m = max(1, count // len(nodes))
        rows = np.column_stack([rng.uniform(-wide / 2, wide / 2, (m, 2)) if wide else np.zeros((m, 2)), np.zeros(m), rng.uniform(0, 6.28, m), scale * rng.uniform(.8, 1.2, m)])
        kinds[f"p{i}"] = ({"all": (q, maps)}, rows, {"all": [(ends, None)]})
    plants.scatter(OUT, name, kinds, CREDIT)
    return Made(name, title, "Plants")


THINGS["bushes_8"] = lambda: bushes()
THINGS["ferns_3"] = lambda: plants_of("ferns_3", "Ferns on 3 by 3 m", "fern_02", ["fern_02_a", "fern_02_b", "fern_02_c", "fern_02_d"], 3, 14, 1.0, 2500)
THINGS["nettles_3"] = lambda: plants_of("nettles_3", "Nettles on 3 by 3 m", "nettle_plant", ["nettle_plant_tall_a_LOD0", "nettle_plant_medium_a_LOD0", "nettle_plant_small_a_LOD0"], 2.6, 30, 1.0, 2200)
THINGS["flower_bed"] = lambda: plants_of("flower_bed", "Flowers on 2 by 2 m", "flower_gazania", ["flower_gazania_h_LOD0", "flower_gazania_g_LOD0", "flower_gazania_f_LOD0", "flower_gazania_e_LOD0"], 1.8, 44, 1.2, 1800)
THINGS["rooibos_group"] = lambda: plants_of("rooibos_group", "Low bushes of a steppe on 6 by 6 m", "wild_rooibos_bush", ["wild_rooibos_bush_a", "wild_rooibos_bush_b", "wild_rooibos_bush_c"], 5, 9, 1.3, 5000, ends=120)


# ---- rocks and scanned things ----

def hull(parts, points=60):
    """A closed skin around it with few corners, for collisions."""
    p = np.concatenate([q.p for q in parts])
    way = np.random.default_rng(1).normal(size=(points * 4, 3))
    p = p[np.unique((p @ way.T).argmax(0))]
    h = ConvexHull(p)
    t = p[h.simplices]
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    wrong = (n * h.equations[:, :3]).sum(1) < 0
    t[wrong] = t[wrong][:, ::-1]
    return Part("", t.reshape(-1, 3), np.repeat(h.equations[:, :3], 3, 0), np.zeros((len(t) * 3, 2)), np.arange(len(t) * 3).reshape(-1, 3))


def scanned(name, title, group, asset, nodes=None, triangles=9000, far=(60, 900), size="1k", sink=0.0, scale=1.0, mass=0, hard=False, solid="hull", spots=None, turn=0.0):
    """A scan with fewer triangles. sink: metres that lie in the ground; spots: places of the nodes, of (node, x, y, yaw, scale)."""
    clear(name)
    g = Gltf(asset, size)
    children = {c for n in g.doc["nodes"] for c in n.get("children", [])}
    names = nodes or [n for i, n in enumerate(g.names()) if i not in children]
    if spots:
        parts = []
        for node, x, y, yaw, k in spots:
            q = [Part(r.material, r.p * k, r.n, r.uv, r.index) for r in g.parts(node)]
            c = np.concatenate([r.p for r in q])
            parts += [r.moved((-c[:, 0].mean(), -c[:, 1].mean(), -np.quantile(c[:, 2], .02) - sink)).moved((x, y, 0), yaw) for r in q]
    else:
        parts = [q for n in names for q in g.parts(n, keep_place=True)]
        c = np.concatenate([q.p for q in parts]) * scale
        shift = (-(c[:, 0].min() + c[:, 0].max()) / 2, -(c[:, 1].min() + c[:, 1].max()) / 2, -c[:, 2].min() - sink)
        parts = [Part(q.material, q.p * scale, q.n, q.uv, q.index).moved(shift).moved((0, 0, 0), turn) for q in parts]
    total = sum(len(q.index) for q in parts)
    w = ModelWriter(OUT, name)
    for i, (material, group_) in enumerate(by_material(parts).items()):
        whole = merge(group_)
        share = len(whole.index) / total
        near = simplify(whole, max(60, int(triangles * share)), hard)
        label = re.sub(r"\W", "_", material.lower())
        w.add(label, [near], g.maps(material))
        if far and len(near.index) > far[1] * share * 1.5:
            write_obj(w.folder / "meshes" / f"{label}_far.obj", [simplify(near, max(40, int(far[1] * share)), hard)])
            (w.folder / "meshes" / f"{label}.obj.levels").write_text(f"{far[0]} {label}_far.obj\n")
    bodies = [parts] if not spots else [[q] for q in parts]
    if solid == "box":
        c = np.concatenate([q.p for q in parts])
        w.box(c.min(0), c.max(0))
    else:
        for i, body in enumerate(bodies):
            write_obj(w.folder / "meshes" / f"hull{i}.obj", [hull(body)])
            w.collisions.append(f'<collision name="c{i}"><geometry><mesh><uri>model://{name}/meshes/hull{i}.obj</uri></mesh></geometry></collision>')
    w.save(CREDIT)
    if mass:
        c = np.concatenate([q.p for q in parts])
        s, m = np.ptp(c, axis=0), (c.min(0) + c.max(0)) / 2
        i = mass / 12 * np.array([s[1] ** 2 + s[2] ** 2, s[0] ** 2 + s[2] ** 2, s[0] ** 2 + s[1] ** 2])
        file = OUT / name / "model.sdf"
        file.write_text(file.read_text().replace("<static>true</static>", "<static>false</static>").replace('<link name="link">', f'<link name="link">\n      <inertial><pose>{m[0]:.3f} {m[1]:.3f} {m[2]:.3f} 0 0 0</pose><mass>{mass}</mass><inertia><ixx>{i[0]:.4f}</ixx><iyy>{i[1]:.4f}</iyy><izz>{i[2]:.4f}</izz></inertia></inertial>'))
    return Made(name, title, group)


def rocky(name, *a, **k):
    THINGS[name] = lambda: scanned(name, *a, **k)


rocky("rock_flat", "Boulder of 2.5 m, flat", "Rocks", "namaqualand_boulder_02", triangles=12000, size="2k", sink=.08)
rocky("rock_wide", "Boulder of 3 m", "Rocks", "namaqualand_boulder_03", triangles=12000, size="2k", sink=.10)
rocky("rock_round", "Round boulder of 2.5 m", "Rocks", "namaqualand_boulder_04", triangles=12000, size="2k", sink=.10)
rocky("rock_low", "Boulder of 1.4 m", "Rocks", "namaqualand_boulder_05", triangles=7000, sink=.04)
rocky("rock_block", "Boulder of 1.2 m", "Rocks", "namaqualand_boulder_06", triangles=7000, sink=.04)
rocky("rock_moss", "Mossy boulder of 1.8 m", "Rocks", "boulder_01", triangles=9000, sink=.05)
rocky("rock_large", "Boulder of 5 m, 3.8 m high", "Rocks", "namaqualand_boulder_04", triangles=14000, size="2k", sink=.25, scale=2.05, turn=1.1, far=(120, 1500))
rocky("rock_wall", "Face of a cliff, 8 m wide, 5 m high", "Rocks", "rock_face_01", triangles=20000, size="2k", sink=.5, scale=1.6, far=(120, 2500))
rocky("rock_needle", "Rock of 5 m that stands upright", "Rocks", "rock_face_02", triangles=20000, size="2k", sink=.4, scale=2.0, far=(120, 2500))
rocky("cliff", "Cliff of 8 m, 5 m high", "Rocks", "namaqualand_cliff_01", triangles=26000, size="2k", sink=.2, far=(150, 3000))
_set1, _set2 = [f"rock_moss_set_01_rock{i:02d}" for i in range(1, 7)], [f"rock_moss_set_02_rock{i:02d}" for i in range(7, 14)]
rocky("rocks_moss", "Seven mossy rocks on 6 m", "Rocks", "rock_moss_set_01", triangles=22000, size="2k", sink=.08, far=(80, 2600),
      spots=[(_set1[0], 0, 0, .3, 1), (_set1[1], 2.0, .6, 1.4, .8), (_set1[2], -1.6, 1.1, 2.0, .9), (_set1[3], -1.9, -1.2, .8, .7), (_set1[4], .9, -1.9, 4.0, .6), (_set1[5], 2.6, -1.3, 5.2, .7), (_set1[2], .4, 2.1, 3.3, .6)])
rocky("rocks_row", "Rocks in a row of 8 m, as beside a stream", "Rocks", "rock_moss_set_02", triangles=22000, size="2k", sink=.06, far=(80, 2600),
      spots=[(n, -3.4 + 1.13 * i, .35 * np.sin(i * 2.1), i * 1.7, .9 + .15 * np.cos(i * 1.3)) for i, n in enumerate(_set2)])


def stones(name, title, wide, count, sizes, seed=1):
    """Many stones of one scan, each lying otherwise."""
    from kit import tilted
    clear(name)
    rng = np.random.default_rng(seed)
    g, kinds = Gltf("rock_07", "1k"), {}
    q = simplify(merge(g.parts("rock_07")), 700, False)
    q = Part("", q.p - (q.p.min(0) + q.p.max(0)) / 2, q.n, q.uv, q.index)
    for i in range(3):
        r = tilted(tilted(q, 70 * i, (1, 0, 0)), 50 * i, (0, 1, 0))
        r = Part("", r.p / np.ptp(r.p, axis=0).max() - [0, 0, 0], r.n, r.uv, r.index)
        r.p[:, 2] -= r.p[:, 2].min() + .15 * np.ptp(r.p[:, 2])
        m = count // 3
        rows = np.column_stack([rng.uniform(-wide / 2, wide / 2, (m, 2)), np.zeros(m), rng.uniform(0, 6.28, m), sizes[0] * (sizes[1] / sizes[0]) ** rng.random(m) ** 2.2])
        kinds[f"stone{i}"] = ({"all": (r, g.maps(g.parts("rock_07")[0].material))}, rows, {"all": [(25, simplify(r, 90, False)), (110, None)]})
    plants.scatter(OUT, name, kinds, CREDIT)
    return Made(name, title, "Rocks")


THINGS["stones_10"] = lambda: stones("stones_10", "Loose stones on 10 by 10 m", 10, 330, (.05, .45))
THINGS["rubble_4"] = lambda: stones("rubble_4", "Rubble on 4 by 4 m", 4, 420, (.06, .38), 2)

rocky("stump_moss", "Stump of a tree with roots", "Trees", "tree_stump_01", triangles=9000, sink=.03)
rocky("stump_cut", "Stump of a felled tree", "Trees", "tree_stump_02", triangles=9000, sink=.03)
rocky("log_dry", "Dry trunk of 4 m on the ground", "Trees", "dead_tree_trunk_02", triangles=12000, sink=.04)
rocky("log_small", "Fallen trunk of 3 m", "Trees", "dead_tree_trunk", triangles=9000, sink=.03)

_hydrant = ["fire_hydrant", "fire_hydrant_cap_01", "fire_hydrant_cap_02", "fire_hydrant_cap_03", "fire_hydrant_chain"]
rocky("fire_hydrant", "Fire hydrant", "Street", "fire_hydrant", _hydrant, triangles=12000)
rocky("picnic_table", "Picnic table of wood", "Garden", "wooden_picnic_table", hard=True, solid="box")
rocky("garden_table", "Garden table with two chairs", "Garden", "outdoor_table_chair_set_01", hard=True, solid="box")
rocky("garden_chair", "Plastic chair", "Garden", "plastic_monobloc_chair_01", hard=True, solid="box", mass=2.6)
rocky("trash_can", "Metal trash can", "Street", "metal_trash_can", ["metal_trash_can", "metal_trash_can_lid", "metal_trash_can_handle_left", "metal_trash_can_handle_right"], hard=True, mass=8)
rocky("manhole_cover", "Manhole cover", "Street", "water_manhole_cover", hard=True, solid="box")
rocky("generator", "Portable generator", "Work", "portable_generator", triangles=14000, hard=True, solid="box", mass=45)
rocky("compressor", "Old compressor on wheels", "Work", "old_military_compressor", triangles=18000, hard=True, solid="box", mass=480)
rocky("cardboard_box", "Cardboard box", "Work", "cardboard_box_01", triangles=2500, hard=True, solid="box", mass=1.2)
rocky("crate_plastic", "Plastic crate", "Work", "plastic_crate_03", triangles=9000, hard=True, solid="box", mass=1.5)
rocky("street_lamp_old", "Old street lamp of 4 m", "Street", "street_lamp_01", triangles=12000, hard=True, solid="box")
rocky("potted_plant", "Plant in a pot", "Garden", "potted_plant_02", ["potted_plant_02_pot", "potted_plant_02_leaves", "potted_plant_02_dirt"], triangles=14000, solid="box", mass=9)
rocky("wet_floor_sign", "Sign: slippery floor", "Work", "WetFloorSign_01", solid="box", mass=.9)
rocky("ladder", "Folding ladder of wood", "Work", "wooden_ladder", hard=True, solid="box", mass=6)
rocky("quiver_tree", "Quiver tree, 2.7 m", "Trees", "quiver_tree_01", triangles=26000, size="2k", far=(60, 5000))

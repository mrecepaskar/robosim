#!/usr/bin/env python3
"""Makes the vehicles of the model library, assets/models/car_*, out of models that their authors gave away under CC BY 4.0
(names and links in CARS, in NOTICE and in the models), and robosim_car, one of them that drives. usage: cars.py [NAME ...]

Every car becomes at most four meshes: the paint, the glass, everything else on one sheet of images, and what needs images
that repeat. x is forward, the wheels stand on z = 0, one metre is one metre."""
import io
import json
import re
import struct
import sys
from pathlib import Path

import numpy as np
from PIL import Image

import chassis
from gltf import CACHE, Gltf, ModelWriter, Part, get, matrix, merge, write_obj
from simple import simplify

OUT = Path(__file__).resolve().parents[2] / "assets/models"
STORE = "https://huggingface.co/datasets/allenai/objaverse/resolve/main/"
DZ, UF = "Daniel Zhabotinsky", "Unity Fan"
# name: file, author, title, length in metres, which way it looks in the file, materials that are paint, colour, kilograms
CARS = {
    "saloon": ("7fd6e157", DZ, "Generic sedan 2010", 4.50, "-x", ["solar_body"], (0.55, 0.56, 0.58), 1250),
    "suv": ("2866efdf", DZ, "Generic SUV", 4.32, "-x", ["dust_body"], (0.62, 0.62, 0.60), 1300),
    "hatchback": ("055ff8a2", DZ, "Modern Hatchback", 4.05, "-x", ["MODERNHATCH_body"], None, 1100),
    "coupe": ("22abe528", DZ, "'07 Generic Coupe", 4.35, "-y", ["body"], (0.02, 0.02, 0.022), 1250),
    "compact": ("122a22d2", DZ, "City Compact '95", 3.86, "-x", ["body"], (0.03, 0.12, 0.14), 950),
    "pickup": ("ca196284", DZ, "Generic Japan pickup", 5.0, "-x", None, (0.01, 0.10, 0.25), 1700),
    "box_truck": ("3be03b6a", DZ, "Light Commercial Truck '07", 6.2, "-x", ["BODY"], (0.73, 0.73, 0.73), 2600),
    "saloon_80s": ("5c17c582", DZ, "Japanese sedan '86", 4.35, "-x", None, (0.35, 0.01, 0.01), 1000),
    "estate_80s": ("aa0becb6", DZ, "'80s Generic USA Station wagon", 5.01, "-x", None, (0.01, 0.10, 0.13), 1500),
    "ambulance": ("2856dd3c", DZ, "Old Ambulance van", 5.4, "-x", None, None, 2600),
    "luxury": ("bf29aca0", "ministephen", "Gourami - Luxury Saloon", 5.15, "+y", ["Paint"], (0.05, 0.05, 0.055), 1900),
}


def files():
    """Where each model lies in the store: its number begins with ours."""
    import gzip
    paths = json.loads(gzip.decompress(get(STORE + "object-paths.json.gz", CACHE / "objaverse/paths.json.gz").read_bytes()))
    return {k[:8]: (k, v) for k, v in paths.items()}


class Glb(Gltf):
    """All triangles of a .glb file, z up, with the name of their node."""

    def __init__(self, file):
        raw = Path(file).read_bytes()
        n = struct.unpack("<I", raw[12:16])[0]
        self.doc, self.buffers = json.loads(raw[20:20 + n]), [raw[28 + n:]]

    def image(self, slot):
        if not slot:
            return None
        source = self.doc["images"][self.doc["textures"][slot["index"]]["source"]]
        view = self.doc["bufferViews"][source["bufferView"]]
        start = view.get("byteOffset", 0)
        return Image.open(io.BytesIO(self.buffers[0][start:start + view["byteLength"]]))

    def all(self):
        out = []

        def visit(i, m):
            node = self.doc["nodes"][i]
            m = m @ matrix(node)
            for prim in self.doc["meshes"][node["mesh"]]["primitives"] if "mesh" in node else []:
                if prim.get("mode", 4) != 4 or "material" not in prim:
                    continue
                at = prim["attributes"]
                p = self.accessor(at["POSITION"]).astype(float) @ m[:3, :3].T + m[:3, 3]
                index = self.accessor(prim["indices"]).reshape(-1, 3).astype(int) if "indices" in prim else np.arange(len(p)).reshape(-1, 3)
                n = self.accessor(at["NORMAL"]).astype(float) @ np.linalg.inv(m[:3, :3])
                n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-9)
                if np.linalg.det(m[:3, :3]) < 0:
                    index = index[:, ::-1]
                up = lambda v: np.stack([v[:, 0], -v[:, 2], v[:, 1]], 1)
                q = Part(self.doc["materials"][prim["material"]]["name"], up(p), up(n),
                         self.accessor(at["TEXCOORD_0"]).astype(float) if "TEXCOORD_0" in at else np.zeros((len(p), 2)), index)
                q.node = node.get("name", "")
                out.append(q)
            for child in node.get("children", []):
                visit(child, m)

        for root in self.doc["scenes"][self.doc.get("scene", 0)]["nodes"]:
            visit(root, np.eye(4))
        return out


def some(part, keep):
    """The triangles of a part that are wanted, without the points that nobody uses then."""
    index = part.index[keep]
    used, back = np.unique(index, return_inverse=True)
    return Part(part.material, part.p[used], part.n[used], part.uv[used], back.reshape(-1, 3))


class Look:
    """A material of the file: colour, roughness and metalness, each a number or an image."""

    def __init__(self, g, material):
        self.m = next(x for x in g.doc["materials"] if x["name"] == material)
        pbr = self.m.get("pbrMetallicRoughness", {})
        self.color = np.array(pbr.get("baseColorFactor", [1, 1, 1, 1]), float)
        self.rough, self.metal = pbr.get("roughnessFactor", 1.0), pbr.get("metallicFactor", 1.0)
        self.color_map, self.rm_map = g.image(pbr.get("baseColorTexture")), g.image(pbr.get("metallicRoughnessTexture"))
        self.normal_map = g.image(self.m.get("normalTexture"))
        self.clear = self.m.get("alphaMode") == "BLEND"

    def sheets(self, size, wheel=False):
        """Colour (as in a file), and occlusion, roughness, metalness; normals. The white of a wheel is its rim: aluminium."""
        linear = np.ones((size, size, 3)) * self.color[:3]
        if self.color_map:
            linear = linear * (np.asarray(self.color_map.convert("RGB").resize((size, size), Image.LANCZOS)) / 255.0) ** 2.2
        rm = np.ones((size, size, 3)) * [1, self.rough, self.metal]
        if self.rm_map:
            rm = rm * (np.asarray(self.rm_map.convert("RGB").resize((size, size), Image.LANCZOS)) / 255.0)
            rm[..., 0] = 1
        if wheel:
            rim = np.clip((linear.min(2) - 0.12) / 0.2, 0, 1) * (np.ptp(linear, axis=2) < 0.15 * linear.max(2) + 0.02)
            linear = linear * (1 - 0.45 * rim[..., None])
            rm[..., 1], rm[..., 2] = rm[..., 1] * (1 - rim) + 0.38 * rim, np.maximum(rm[..., 2], 0.7 * rim)
        normal = np.asarray(self.normal_map.convert("RGB").resize((size, size), Image.LANCZOS)) if self.normal_map else np.full((size, size, 3), (128, 128, 255))
        return linear.clip(0, 1) ** (1 / 2.2) * 255, rm.clip(0, 1) * 255, normal


def atlas(g, parts, wheels=(), side=2048):
    """Puts the images of all materials on one sheet. Returns the part and (colour, arm, normal), and what does not fit on it."""
    rest, tiled = {}, []
    for q in parts:
        t = q.uv[q.index]
        base = np.floor(t.min(1) + 1e-4)
        inside = (t - base[:, None]).max((1, 2)) <= 1.001
        look = Look(g, q.material)
        plain = not (look.color_map or look.rm_map or look.normal_map)
        if not plain and not inside.all():
            tiled.append(some(q, ~inside))
        keep = np.ones(len(t), bool) if plain else inside
        if keep.any():
            t = (t - base[:, None])[keep].clip(0, 1) if not plain else np.full((keep.sum(), 3, 2), 0.5)
            i = q.index[keep]
            one = Part(q.material, q.p[i].reshape(-1, 3), q.n[i].reshape(-1, 3), t.reshape(-1, 2), np.arange(i.size).reshape(-1, 3))
            one.turns = q.node.startswith("wheel")
            rest.setdefault(q.material, []).append(one)
    sizes = {}
    for m in rest:
        look = Look(g, m)
        sizes[m] = max([i.size[0] for i in (look.color_map, look.rm_map, look.normal_map) if i] or [32])
        sizes[m] = int(np.clip(2 ** round(np.log2(sizes[m])), 32, 1024))
    # The largest first, each at the first free corner.
    while True:
        free, place = np.ones((side // 32, side // 32), bool), {}
        for m in sorted(sizes, key=lambda k: -sizes[k]):
            n = sizes[m] // 32
            for y in range(0, side // 32 - n + 1, n):
                for x in range(0, side // 32 - n + 1, n):
                    if m not in place and free[y:y + n, x:x + n].all():
                        free[y:y + n, x:x + n], place[m] = False, (x * 32, y * 32)
        if len(place) == len(sizes):
            break
        sizes = {m: max(32, s // 2) for m, s in sizes.items()}
    sheets, out = [np.zeros((side, side, 3), np.uint8) for _ in range(3)], []
    for m, (x, y) in place.items():
        n = sizes[m]
        for sheet, image in zip(sheets, Look(g, m).sheets(n, m in wheels)):
            sheet[y:y + n, x:x + n] = image
        for q in rest[m]:
            edge = 1.5 / n  # the smaller copies of the sheet must not mix the neighbours too soon
            q.uv = (np.array([x, y]) + (edge + q.uv * (1 - 2 * edge)) * n) / side
            out.append(q)
    out.sort(key=lambda q: q.turns)  # the wheels last, for those who want them on their own
    whole = merge(out) if out else None
    if whole:
        whole.still = sum(len(q.index) for q in out if not q.turns)
    return whole, [Image.fromarray(s) for s in sheets], tiled


def load(name):
    """The parts of a car, as they lie in the library: {"paint": Part, "glass": Part, "rest": Part, "tiled": [...]}, images."""
    number, author, title, length, front, paints, colour, mass = CARS[name]
    uid, path = files()[number]
    g = Glb(get(STORE + path, CACHE / f"objaverse/{uid}.glb"))
    parts = [q for q in g.all() if not (name == "luxury" and (q.material.startswith("Floor") or q.material in ("Background", "Logo")))]
    p = np.concatenate([q.p[q.index].reshape(-1, 3) for q in parts])
    lo, hi = p.min(0), p.max(0)
    turn = {"+x": 0, "-x": np.pi, "+y": -np.pi / 2, "-y": np.pi / 2}[front]
    scale = length / (hi - lo)["xy".index(front[1])]
    for q in parts:
        q.p = (q.p - [(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]]) * scale
    turned = []
    for q in parts:
        r = q.moved(turn=turn)
        r.node = q.node
        turned.append(r)
    return g, turned, uid


TILTED = 0.35  # how much of what lies behind them the windows hide
LEVELS = ((25, 0.6), (60, 0.33), (140, 0.1))  # from so many metres on, that share of the triangles


def shape(name, folder):
    """[(name, Part, look)] of a car; its images are written into the folder. look: what ModelWriter.add takes, and finish."""
    g, parts, _ = load(name)
    paints, colour = CARS[name][5], CARS[name][6]
    kinds = {}
    for q in parts:
        look = Look(g, q.material)
        if q.node.startswith("wheel"):
            kind = "rest"
        elif paints is None and q.material.lower() in ("body", "bodycolor") or paints and q.material in paints:
            kind = "paint"
        elif q.material == "Glass":  # black, with nothing behind it
            kind = "panes"
        elif look.clear:
            kind = "lenses" if look.color_map and "light" in q.material.lower() else "glass"
        else:
            kind = "rest"
        kinds.setdefault(kind, []).append(q)
    out = []

    def keep(images, stem):
        folder.mkdir(parents=True, exist_ok=True)
        names = {"color": f"{stem}.jpg", "normal": f"{stem}_normal.jpg", "rough": f"{stem}_rough.png", "metal": f"{stem}_metal.png"}
        color, arm, normal = images
        color.save(folder / names["color"], quality=93)
        normal.resize([max(s // 2, 256) for s in normal.size], Image.LANCZOS).save(folder / names["normal"], quality=93)
        arm.getchannel(1).save(folder / names["rough"])
        arm.getchannel(2).save(folder / names["metal"])
        return names

    paint = merge(kinds["paint"])
    look = Look(g, kinds["paint"][0].material)
    if look.color_map and colour is None:
        out.append(("paint", paint, dict(maps=keep([Image.fromarray(np.asarray(i).astype(np.uint8)) for i in look.sheets(1024)], "paint"), finish="paint")))
    else:
        out.append(("paint", paint, dict(diffuse=colour, roughness=0.35, metalness=0.3, finish="paint")))
    if "glass" in kinds:
        out.append(("glass", merge(kinds["glass"]), dict(diffuse=(0.02, 0.025, 0.024), roughness=0.03, finish=f"glass {TILTED}")))
    if "panes" in kinds:
        out.append(("panes", merge(kinds["panes"]), dict(diffuse=(0.008, 0.009, 0.01), roughness=0.03)))
    if "lenses" in kinds:
        by = {}
        for q in kinds["lenses"]:
            by.setdefault(q.material, []).append(q)
        for k, (m, group) in enumerate(by.items()):
            images = [Image.fromarray(np.asarray(i).astype(np.uint8)) for i in Look(g, m).sheets(512)]
            out.append((f"lenses{k or ''}", merge(group), dict(maps={"color": keep(images, f"lenses{k or ''}")["color"]}, roughness=0.05, finish="glass 0.55")))
    sheet, images, tiled = atlas(g, kinds["rest"], {q.material for q in kinds["rest"] if q.node.startswith("wheel")})
    if sheet:
        wide, high = images[0].size  # half of it may be enough
        filled = np.asarray(images[0]).any(2)
        if not filled[high // 2:].any():
            high, sheet.uv = high // 2, sheet.uv * [1, 2]
        if not filled[:, wide // 2:].any():
            wide, sheet.uv = wide // 2, sheet.uv * [2, 1]
        images = [i.crop((0, 0, wide, high)) for i in images]
        out.append(("rest", sheet, dict(maps=keep(images, "rest"))))
    by = {}
    for q in tiled:
        by.setdefault(q.material, []).append(q)
    for k, (m, group) in enumerate(by.items()):
        images = [Image.fromarray(np.asarray(i).astype(np.uint8)) for i in Look(g, m).sheets(1024)]
        out.append((f"tiled{k or ''}", merge(group), dict(maps=keep(images, f"tiled{k or ''}"))))
    return out


def visual(model, mesh, look, textures):
    """The SDF of one mesh of a car, whose images lie in the model `textures`."""
    maps, colour = look.get("maps"), " ".join(f"{v:.3f}" for v in look.get("diffuse", (1, 1, 1)))
    metal = f"<roughness>{look.get('roughness', 0.5)}</roughness><metalness>{look.get('metalness', 0)}</metalness>"
    if maps:
        metal += "".join(f"<{tag}_map>model://{textures}/textures/{maps[k]}</{tag}_map>" for k, tag in
                         (("color", "albedo"), ("normal", "normal"), ("rough", "roughness"), ("metal", "metalness")) if k in maps)
    return (f'<visual name="{mesh}"><geometry><mesh><uri>model://{model}/meshes/{mesh}.obj</uri></mesh></geometry>'
            f"<material><ambient>{colour} 1</ambient><diffuse>{colour} 1</diffuse><pbr><metal>{metal}</metal></pbr></material></visual>")


def write(folder, mesh, part, look):
    """The mesh, simpler ones for the distance, and what its surface is."""
    folder.mkdir(parents=True, exist_ok=True)
    write_obj(folder / f"{mesh}.obj", [part])
    text = ""
    for k, (metres, share) in enumerate(LEVELS):
        write_obj(folder / f"{mesh}_far{k}.obj", [simplify(part, max(1500 if metres < 100 else 600, int(len(part.index) * share)), hard=False)])
        text += f"{metres} {mesh}_far{k}.obj\n"
    (folder / f"{mesh}.obj.levels").write_text(text)
    if "finish" in look:
        (folder / f"{mesh}.obj.finish").write_text(look["finish"] + "\n")


# What stands along a street: how often each car, and its colours; of those with None, only how light the paint is.
TONES = {"white": (0.80, 0.80, 0.78), "silver": (0.50, 0.51, 0.53), "grey": (0.16, 0.17, 0.18), "black": (0.012, 0.012, 0.014), "blue": (0.02, 0.05, 0.16),
         "red": (0.33, 0.012, 0.012), "green": (0.03, 0.09, 0.06), "sand": (0.42, 0.36, 0.27), "teal": (0.02, 0.12, 0.15)}
SHARES = {"white": 0.23, "silver": 0.18, "grey": 0.20, "black": 0.16, "blue": 0.09, "red": 0.07, "green": 0.02, "sand": 0.02, "teal": 0.02}
STREET = {"saloon": 0.24, "suv": 0.22, "hatchback": 0.20, "coupe": 0.09, "compact": 0.10, "saloon_80s": 0.04, "estate_80s": 0.03, "pickup": 0.04, "luxury": 0.04}


def park(w, rows, rng):
    """Puts cars of the library into a model, one at each of the rows (x y z yaw). Returns what each is."""
    from shutil import copyfile
    kinds = rng.choice(list(STREET), len(rows), p=np.array(list(STREET.values())) / sum(STREET.values()))
    shares = np.array([SHARES[t] for t in TONES]) / sum(SHARES.values())
    tone = rng.choice(len(TONES), len(rows), p=shares)
    for i in range(1, len(rows)):  # seldom two of the same one after the other
        for _ in range(3):
            if kinds[i] == kinds[i - 1]:
                kinds[i] = rng.choice(list(STREET), p=np.array(list(STREET.values())) / sum(STREET.values()))
            if tone[i] == tone[i - 1]:
                tone[i] = rng.choice(len(TONES), p=shares)
    tones = np.array(list(TONES.values()))[tone]
    for car in STREET:
        mine, source = np.where(kinds == car)[0], OUT / f"car_{car}"
        for visual_ in re.findall("<visual.*?</visual>", (source / "model.sdf").read_text()):
            mesh = re.search(r"/meshes/([^/]*)\.obj", visual_)[1]
            for file in (source / "meshes").glob(f"{mesh}[._]*"):
                if file.name.startswith((f"{mesh}.obj", f"{mesh}_far")):
                    copyfile(file, w.folder / "meshes" / f"{car}_{file.name}")
            levels = w.folder / "meshes" / f"{car}_{mesh}.obj.levels"
            levels.write_text(re.sub(rf"(?m) {mesh}_", f" {car}_{mesh}_", levels.read_text()))
            text = ""
            for i in mine:
                text += "%.2f %.2f %.2f %.4f 1" % tuple(rows[i][:4])
                if mesh == "paint":
                    text += " %.3f %.3f %.3f" % tuple(tones[i] if CARS[car][6] else np.full(3, 0.45 + 0.55 * tones[i].max()))
                text += "\n"
            (w.folder / "meshes" / f"{car}_{mesh}.obj.instances").write_text(text)
            visual_ = visual_.replace(f"model://car_{car}/meshes/{mesh}.obj", f"model://{w.name}/meshes/{car}_{mesh}.obj").replace(f'<visual name="{mesh}"', f'<visual name="{car}_{mesh}"')
            if mesh == "paint" and CARS[car][6]:  # each copy brings its own colour
                visual_ = re.sub(r"<(ambient|diffuse)>[^<]*<", r"<\1>1 1 1 1<", visual_)
            w.visuals.append(visual_)
    return kinds


def size(name):
    """Length, width and height of the box around a car of the library."""
    return [float(v) for v in re.search(r"<size>(.*?)</size>", (OUT / f"car_{name}" / "model.sdf").read_text())[1].split()]


def make(name):
    author, title = CARS[name][1:3]
    uid = files()[CARS[name][0]][0]
    w = ModelWriter(OUT, f"car_{name}")
    meshes = shape(name, w.folder / "textures")
    for mesh, part, look in meshes:
        write(w.folder / "meshes", mesh, part, look)
        w.visuals.append(visual(w.name, mesh, look, w.name))
    p = np.concatenate([q.p for _, q, _ in meshes])
    w.box(p.min(0) + [0, 0, 0.15], p.max(0))
    w.save(f'"{title}" by {author}, https://sketchfab.com/3d-models/{uid}, CC BY 4.0; changed: size, images on one sheet, simpler meshes for the distance')
    print(w.name, {m: len(q.index) for m, q, _ in meshes}, sum(f.stat().st_size for f in w.folder.rglob("*") if f.is_file()) // 1000, "kB", flush=True)


def drive(name="robosim_car", car="suv", colour=(0.33, 0.012, 0.012)):
    """A car of the library whose wheels turn: something that moves, is heard and is warm."""
    author, title, mass = CARS[car][1], CARS[car][2], CARS[car][7]
    uid = files()[CARS[car][0]][0]
    w = ModelWriter(OUT, name)
    meshes = {mesh: (part, look) for mesh, part, look in shape(car, w.folder / "textures")}
    rest, look = meshes["rest"]
    p = np.concatenate([q.p for q, _ in meshes.values()])
    turning = some(rest, np.arange(len(rest.index)) >= rest.still)
    meshes["rest"] = (some(rest, np.arange(len(rest.index)) < rest.still), look)
    paint, shine = meshes["paint"]
    shine["diffuse"] = colour
    middle = paint.p[paint.index].mean(1)
    front = turning.p[turning.index].mean(1)[:, 0] > 0
    wheel = turning.p[:, 2].max() / 2
    ends = [(turning.p[turning.index[k]][..., 0].max() + turning.p[turning.index[k]][..., 0].min()) / 2 for k in (front, ~front)]
    # The bonnet lies over the engine: what looks up before the windscreen.
    bonnet = (middle[:, 0] > ends[0] - 0.55) & (paint.n[paint.index].mean(1)[:, 2] > 0.5) & (middle[:, 2] > 0.7) & (middle[:, 2] < 1.15)
    meshes["paint"], meshes["bonnet"] = (some(paint, ~bonnet), shine), (some(paint, bonnet), shine)
    body, wheels = [], {}
    for mesh, (part, look_) in meshes.items():
        write(w.folder / "meshes", mesh, part, look_)
        body.append(visual(name, mesh, look_, name))
        if mesh == "bonnet":
            body[-1] = body[-1].replace("</visual>", '<robosim:warms by="engine" to="24" after="300" from="1"/></visual>')
    at = turning.p[turning.index].mean(1)
    wide = np.ptp(turning.p[turning.p[:, 1] > 0][:, 1])
    track = np.abs(turning.p[:, 1]).max() - wide / 2
    for end, x in zip(("front", "rear"), ends):
        for hand, s in (("left", 1), ("right", -1)):
            one = some(turning, (front if end == "front" else ~front) & (at[:, 1] * s > 0))
            one.p = one.p - [x, s * track, wheel]
            write(w.folder / "meshes", f"{end}_{hand}", one, look)
            wheels[f"{end}_{hand}"] = [visual(name, f"{end}_{hand}", look, name)]
    lo, hi = p.min(0), p.max(0)
    long, high = hi[0] - lo[0], hi[2]
    kg = mass - 130
    inertia = [round(kg / 12 * v) for v in ((1.7 ** 2 + 1.0), (long ** 2 + 1.0), (long ** 2 + 1.7 ** 2))]
    y = 0.96 * np.abs(paint.p[:, 1]).max()
    # The boxes begin above the wheels, so that these can steer.
    low = 2 * wheel + 0.05
    body += [chassis.box("cabin", (lo[0], -y, low), (ends[0] - 0.5, y, high)), chassis.box("nose", (ends[0] - 0.5, -y, low), (hi[0], y, 1.0))]
    chassis.write(w.folder, name, "cars.py", f'"{title}" by {author}, https://sketchfab.com/3d-models/{uid}, CC BY 4.0; changed: size, colour, images on one sheet, wheels that turn',
                  "A car that drives by itself along a route, or by the arrow keys", body, wheels, round(ends[0], 3), round(ends[1], 3), round(track, 3), round(wheel, 3),
                  kg, inertia, "0.1 0 0.62", round(wide, 3))
    print(name, {m: len(q.index) for m, (q, _) in meshes.items()}, "wheels", len(turning.index), "axles", np.round(ends, 2), "radius", round(wheel, 3), flush=True)


if __name__ == "__main__":
    for car in sys.argv[1:] or [*CARS, "robosim_car"]:
        drive() if car == "robosim_car" else make(car)

#!/usr/bin/env python3
"""Plants for the worlds: trees and small plants, and models that hold thousands of copies.
usage: plants.py [TREE ...]   makes the models assets/models/tree_*; the world builders do so too and use their images"""
import json
import pickle
import re
import sys
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt

from gltf import CACHE, Gltf, ModelWriter, Part, fetch, get, write_obj
from grow import SPECIES, grow


def views(crown, leaves, stem, bark, high, wide):
    """What the tree looks like from the south and from the east: two pictures, and the box they show."""
    rng = np.random.default_rng(1)
    images = [np.asarray(leaves), np.asarray(Image.open(bark).convert("RGBA").resize((512, 512)))]
    lo, hi = np.minimum(crown.p.min(0), stem.p.min(0)), np.maximum(crown.p.max(0), stem.p.max(0))
    lo[2] = 0
    reach = np.abs(np.concatenate([lo[:2], hi[:2]])).max()
    # From 190 m on a tree is not even 150 pixels high.
    h, w = 768, round(768 * wide / high)
    depth, color = np.full((2, h * w), -np.inf), np.zeros((2, h * w, 3), np.float32)
    for part, image, light in ((crown, images[0], 1.0), (stem, images[1], 0.3)):
        p, uv = part.p[part.index], part.uv[part.index]
        area = np.linalg.norm(np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]), axis=1) / 2
        # Bundles that look up are bright, those that look down lie in the shade, and no two are the same.
        lit = np.clip(0.62 + 0.55 * part.n[part.index].mean(1)[:, 2], 0.3, 1.2) * np.repeat(rng.uniform(0.68, 1.2, len(p) // 4 + 1), 4)[:len(p)]
        many = int(area.sum() / (hi[2] / h) ** 2 * 2.5)
        for count in [2000000] * (many // 2000000) + [many % 2000000]:
            i = rng.choice(len(p), count, p=area / area.sum())
            a, b = np.sqrt(rng.random(count)), rng.random(count)
            weight = np.stack([1 - a, a * (1 - b), a * b], 1)[:, :, None]
            at, t = (p[i] * weight).sum(1), (uv[i] * weight).sum(1)
            tall, across = image.shape[:2]
            rgba = image[(t[:, 1] % 1 * tall).astype(int) % tall, (t[:, 0] % 1 * across).astype(int) % across]
            solid = (rgba[:, 3] > 85) & (at[:, 2] >= 0)
            at, rgb = at[solid], rgba[solid, :3] * light * lit[i[solid], None]
            for k, (right, near) in enumerate(((at[:, 0], -at[:, 1]), (at[:, 1], at[:, 0]))):
                cell = ((hi[2] - at[:, 2]) / hi[2] * (h - 1)).astype(int) * w + ((right + reach) / (2 * reach) * (w - 1)).astype(int)
                front = near > depth[k][cell]
                cell, near, some = cell[front], near[front], rgb[front]
                order = np.argsort(near)  # the nearest one is written last
                depth[k][cell[order]], color[k][cell[order]] = near[order], some[order]
    out = []
    for k in range(2):
        a = np.isfinite(depth[k]).astype(float).reshape(h // 2, 2, w // 2, 2, 1)
        # Less light on what is far inside or behind.
        shade = 0.6 + 0.4 * np.clip(np.where(np.isfinite(depth[k]), depth[k], 0) / reach + 0.6, 0, 1)
        rgb = (color[k] * shade[:, None]).reshape(h // 2, 2, w // 2, 2, 3) * a
        a = a.mean((1, 3))
        rgb = rgb.mean((1, 3)) / np.maximum(a, 1e-3)
        # As bright on the whole as the leaves near by.
        rgb *= 0.92 * images[0][images[0][..., 3] > 128][:, :3].mean() / rgb[a[..., 0] > 0.5].mean()
        rgb = rgb[tuple(distance_transform_edt(a[..., 0] == 0, return_distances=False, return_indices=True))]
        a[:, [0, -1]] = a[[0]] = 0
        picture = np.concatenate([rgb.clip(0, 255), a * 255], -1).astype(np.uint8)
        out.append(np.asarray(Image.fromarray(picture, "RGBA").resize((wide, high), Image.BICUBIC)))
    return out, reach, hi[2]


def bake(name, size=4096):
    """{part: (Part, maps)} standing on the origin, its height, the radius of its trunk, and
    simpler parts for the distance: {part: [(metres, Part or None)]}."""
    folder = CACHE / "baked"
    folder.mkdir(parents=True, exist_ok=True)
    file, sheet = folder / f"{name}.pickle", folder / f"{name}_sheet.png"
    if not (file.exists() and sheet.exists()) or file.stat().st_mtime < (Path(__file__).parent / "grow.py").stat().st_mtime:
        s = size * 3 // 4
        stem, thin, crown, leaves, bark, radius = grow(name, s)
        # The image: the leaves, and beside them the whole tree from two sides.
        images, reach, top = views(crown, leaves, stem, bark["color"], s // 2, size // 4)
        whole = np.zeros((s, size, 4), np.uint8)
        whole[:, :s] = np.asarray(leaves)
        whole[:s // 2, s:], whole[s // 2:, s:] = images
        Image.fromarray(whole, "RGBA").save(sheet)
        crown.uv = crown.uv * [0.75, 1]
        p, n, uv, f = [], [], [], []
        for k in range(4):  # both pictures twice, as a star
            angle = k * np.pi / 4
            along = np.array([np.cos(angle), np.sin(angle), 0])
            v = (k // 2 % 2) * 0.5
            for x in (-1, 0, 1):
                for z in (0, 1):
                    p.append(along * x * reach + [0, 0, z * top])
                    out = along * x * 0.8 + [0, 0, 0.35 + 0.35 * z] + np.array([-along[1], along[0], 0]) * 0.1
                    n.append(out / np.linalg.norm(out))
                    uv.append([1.75 + 0.25 * (x + 1) / 2,  # one image further: M_Foliage shows only the card that faces the eye
                                v + 0.5 * (1 - z)])
            b = 6 * k
            f += [[b, b + 2, b + 3], [b, b + 3, b + 1], [b + 2, b + 4, b + 5], [b + 2, b + 5, b + 3]]
        star = Part("", np.array(p), np.array(n), np.array(uv), np.array(f))
        file.write_bytes(pickle.dumps((stem, thin, crown, star, bark, radius)))
    stem, thin, crown, star, bark, radius = pickle.loads(file.read_bytes())
    order = np.random.default_rng(2).permutation(len(crown.p) // 6)

    def fewer(share, wider, side):
        """Some of the sprays, 6 points each, and those larger. Each shows side x side sprays of the image, so that its leaves stay as large as they are."""
        pick = np.sort(order[:int(len(order) * share)])
        uv = crown.uv.reshape(-1, 6, 2)[pick] * [4, 3]
        cell = np.floor(uv.mean(1, keepdims=True))
        uv = (np.minimum(cell, 3 - side) + (uv - cell) * side) / [4, 3]
        p = crown.p.reshape(-1, 6, 3)[pick]
        middle = p.mean(1, keepdims=True)
        return Part("", (middle + (p - middle) * wider).reshape(-1, 3), crown.n.reshape(-1, 6, 3)[pick].reshape(-1, 3), uv.reshape(-1, 2),
                    (crown.index[:4] + 6 * np.arange(len(pick))[:, None, None]).reshape(-1, 3))

    return ({"stem": (stem, bark), "crown": (crown, {"color": sheet})}, crown.p[:, 2].max(), radius,
            {"stem": [(30, thin), (250, None)], "crown": [(45, fewer(0.30, 1.9, 2)), (120, fewer(0.14, 2.7, 3)), (250, star)]})


def tree(name):
    """The same, as a model of the library, assets/models/tree_NAME, whose images all worlds use."""
    import species  # another library: trees.py grows these, and a model of the same name would take their place
    if name in species.SPECIES:
        raise SystemExit(f"tree_{name} belongs to trees.py")
    parts, height, radius, levels = bake(name)
    out = Path(__file__).resolve().parents[2] / "assets/models"
    scatter(out, f"tree_{name}", {name: (parts, [(0, 0, 0, 0, 1)], levels)},
            "Made from bark and trees of polyhaven.com and leaves of ambientcg.com, which are CC0", [(0, 0, 0, radius, height * 0.6)])
    text = (out / f"tree_{name}/model.sdf").read_text()
    return ({part: (shape, re.search(rf'<visual name="{name}_{part}">.*?(<material>.*?</material>)', text)[1]) for part, (shape, _) in parts.items()},
            height, radius, levels)


def scatter(out, name, kinds, credit, trunks=(), boxes=(), tones={}, about={}):
    """A model of many copies. kinds: {label: ({part: (Part, maps)}, rows of x y z yaw scale, levels)};
    trunks: rows of x, y, z, radius, height, which things can hit; tones: {part: its colour is multiplied by this}.
    about: {label: {species, height, crown, trunk}} of trees, for the labels of training data, see docs/dataset.md."""
    for old in [*(Path(out) / name / "meshes").glob("*"), *(Path(out) / name / "textures").glob("*")]:
        old.unlink()  # what an earlier run made
    w = ModelWriter(out, name)
    for label, (parts, rows, levels) in kinds.items():
        if not len(rows):
            continue
        lines = "".join("%.2f %.2f %.2f %.2f %.3f\n" % tuple(r) for r in rows)
        for part, (shape, maps) in parts.items():
            w.add(f"{label}_{part}", [shape], maps, diffuse=tones.get(f"{label}_{part}", tones.get(part, (1, 1, 1))), roughness=0.8)
            if isinstance(maps, dict) and Path(f"{maps['color']}.season").exists():  # how these leaves look through the year, see trees.py
                year = Path(f"{maps['color']}.season")
                for more in (year, *(year.parent / line.split()[1] for line in year.read_text().splitlines() if line.startswith(("picture ", "bloom ")))):
                    (w.folder / "textures" / more.name).write_bytes(more.read_bytes())
            (w.folder / "meshes" / f"{label}_{part}.obj.instances").write_text(lines)
            names = []
            for k, (metres, simple) in enumerate(levels.get(part, [])):
                names.append(f"{metres} " + (f"{label}_{part}_far{k}.obj" if simple else "-"))
                if simple:
                    write_obj(w.folder / "meshes" / f"{label}_{part}_far{k}.obj", [simple])
            if names:
                (w.folder / "meshes" / f"{label}_{part}.obj.levels").write_text("\n".join(names) + "\n")
        if label in about:
            (w.folder / "meshes" / f"{label}_crown.obj.plant").write_text("".join(f"{k} {v if isinstance(v, str) else round(float(v), 3)}\n" for k, v in about[label].items()))
    for x, y, z, r, h in trunks:
        w.collisions.append(f'<collision name="c{len(w.collisions)}"><pose>{x:.2f} {y:.2f} {z + h / 2:.2f} 0 0 0</pose>'
                            f"<geometry><cylinder><radius>{r:.2f}</radius><length>{h:.2f}</length></cylinder></geometry></collision>")
    for lo, hi in boxes:
        w.box(lo, hi)
    w.save(credit)


def leaf_image(name, material, size="1k"):
    """The colour image of a leaf material with its holes, which glTF files of Poly Haven leave out."""
    folder = fetch(name, size)
    color = Image.open(Gltf(name, size).maps(material)["color"]).convert("RGB")
    listing = json.loads((folder / "files.json").read_text())
    kind = material.replace(name, "").strip("_")
    keys = [k for k in listing if k.lower() == (kind + "_alpha").strip("_").lower()] or [k for k in listing if k.lower() == "alpha"]
    if not keys:
        return color
    entry = listing[keys[0]][size]
    entry = entry.get("png") or entry.get("jpg")
    mask = Image.open(get(entry["url"], folder / "textures" / entry["url"].rsplit("/", 1)[1])).convert("L").resize(color.size)
    color.putalpha(mask)
    return color


def small(asset, nodes):
    """Small plants as they are, each standing on the origin: {label: {part: (Part, maps)}}."""
    g = Gltf(asset, "1k")
    out = {}
    for node in nodes:
        parts = g.parts(node)
        p = np.concatenate([q.p for q in parts])
        shift = [-p[:, 0].mean(), -p[:, 1].mean(), -p[:, 2].min() - 0.02]
        material = parts[0].material
        image = CACHE / "baked" / f"{asset}.png"
        image.parent.mkdir(exist_ok=True)
        if not image.exists():
            leaf_image(asset, material).save(image)
        moved = parts[0].moved(shift)
        # Small plants take the light of the ground they stand on.
        moved.n = moved.n * 0.25 + np.array([0, 0, 0.75])
        moved.n /= np.linalg.norm(moved.n, axis=1, keepdims=True)
        out[node] = {"all": (moved, {"color": image})}
    return out


if __name__ == "__main__":
    for chosen in sys.argv[1:] or SPECIES:
        parts, height, radius, _ = tree(chosen)
        print(chosen, f"{height:.1f} m high, trunk {radius:.2f} m, {sum(len(q.index) for q, _ in parts.values())} triangles", flush=True)

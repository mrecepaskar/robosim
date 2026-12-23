#!/usr/bin/env python3
"""Plants for the worlds: baked trees and small plants, and models that hold thousands of copies.
usage: plants.py [TREE ...]   bakes the trees into the cache; the world builders then use them"""
import pickle
import sys

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt

from gltf import CACHE, Gltf, ModelWriter, Part, write_obj
from trees import cards, leaf_image, trunk

# name: (asset, node, trunk material, bundled materials, tiles, pixels)
TREES = {
    "fir_large": ("fir_tree_01", "fir_tree_01_b_LOD0", "_trunk_b", ("_twig", "_bark", "_dead_branches"), 22, 4096),
    "fir_slim": ("fir_tree_01", "fir_tree_01_c_LOD0", "_trunk_c", ("_twig", "_bark", "_dead_branches"), 16, 2048),
    "spruce": ("fir_sapling_medium", "fir_sapling_medium_a_LOD0", "_branches", ("_twigs", "_branches", "_branches_dead"), 22, 4096),
    "broadleaf": ("jacaranda_tree", "jacaranda_tree_LOD0", "_trunk", ("_leaves", "_branches"), 24, 4096),
    "small_tree": ("tree_small_02", "tree_small_02_LOD0", "_trunk", ("_leaves", "_branches"), 16, 2048),
}


def views(crown, leaves, stem, bark, high, wide):
    """What the tree looks like from the south and from the east: two pictures, and the box they show."""
    rng = np.random.default_rng(1)
    images = [np.asarray(leaves), np.asarray(Image.open(bark).convert("RGBA").resize((512, 512)))]
    lo, hi = np.minimum(crown.p.min(0), stem.p.min(0)), np.maximum(crown.p.max(0), stem.p.max(0))
    lo[2] = 0
    reach = np.abs(np.concatenate([lo[:2], hi[:2]])).max()
    points, colors = [], []
    for part, image, light in ((crown, images[0], 1.0), (stem, images[1], 0.3)):
        p, uv = part.p[part.index], part.uv[part.index]
        area = np.linalg.norm(np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]), axis=1) / 2
        i = rng.choice(len(p), int(min(6e6, area.sum() / (hi[2] / (2 * high)) ** 2 * 2.5)), p=area / area.sum())
        a, b = np.sqrt(rng.random(len(i))), rng.random(len(i))
        w = np.stack([1 - a, a * (1 - b), a * b], 1)[:, :, None]
        at, t = (p[i] * w).sum(1), (uv[i] * w).sum(1)
        h, across = image.shape[:2]
        rgba = image[(t[:, 1] % 1 * h).astype(int) % h, (t[:, 0] % 1 * across).astype(int) % across]
        solid = rgba[:, 3] > 85
        points.append(at[solid]), colors.append(rgba[solid, :3] * light)
    at, color = np.concatenate(points), np.concatenate(colors)
    out = []
    for right, depth in ((at[:, 0], -at[:, 1]), (at[:, 1], at[:, 0])):
        order = np.argsort(depth)
        x = ((right[order] + reach) / (2 * reach) * (2 * wide - 1)).astype(int)
        y = ((hi[2] - at[order, 2]) / hi[2] * (2 * high - 1)).astype(int)
        ok = (y >= 0) & (y < 2 * high)
        tile = np.zeros((2 * high, 2 * wide, 4), np.float32)
        # Less light on what is far inside or behind.
        shade = 0.6 + 0.4 * np.clip(depth[order] / reach + 0.6, 0, 1)
        tile[y[ok], x[ok], :3] = (color[order] * shade[:, None])[ok]
        tile[y[ok], x[ok], 3] = 1
        a = tile[..., 3:].reshape(high, 2, wide, 2, 1).mean((1, 3))
        rgb = (tile[..., :3] * tile[..., 3:]).reshape(high, 2, wide, 2, 3).mean((1, 3)) / np.maximum(a, 1e-3)
        rgb = rgb[tuple(distance_transform_edt(a[..., 0] == 0, return_distances=False, return_indices=True))]
        a[:, [0, -1]] = a[[0]] = 0
        out.append(np.concatenate([rgb, a * 255], -1).astype(np.uint8))
    return out, reach, hi[2]


def tree(name):
    """{part: (Part, maps)} standing on the origin, its height, the radius of its trunk, and
    simpler parts for the distance: {part: [(metres, Part or None)]}."""
    folder = CACHE / "baked"
    folder.mkdir(parents=True, exist_ok=True)
    file, picture = folder / f"{name}.pickle", folder / f"{name}_leaves.png"
    asset, node, wood, bundled, tiles, size = TREES[name]
    g = Gltf(asset, "1k")
    bark = g.maps(asset + ("_bark" if asset == "fir_tree_01" else wood))
    if not (file.exists() and picture.exists()):
        parts = g.parts(node)
        crown, image = cards([([q for q in parts if q.material == asset + m], leaf_image(asset, asset + m)) for m in bundled], tiles, size, thin=0.55 if name == "broadleaf" else 1)
        stem, rings = trunk([q for q in parts if q.material == asset + wood], share=12 if wood in bundled else 22 if name == "broadleaf" else 60)
        shift = [-rings[0][0], -rings[0][1], 0]
        image.save(picture)
        file.write_bytes(pickle.dumps((stem.moved(shift), crown.moved(shift), float(rings[0][3]))))
    stem, crown, radius = pickle.loads(file.read_bytes())
    height = crown.p[:, 2].max()

    # Every card is 6 points. For the middle distance half of them do, a little larger.
    far, sheet = folder / f"{name}_far.pickle", folder / f"{name}_sheet.png"
    if not far.exists() or far.stat().st_mtime < file.stat().st_mtime:
        leaves = Image.open(picture)
        s = size * 3 // 4
        images, reach, top = views(crown, leaves, stem, bark["color"], s // 2, size // 4)
        whole = np.zeros((s, size, 4), np.uint8)
        whole[:, :s] = np.asarray(leaves.resize((s, s), Image.LANCZOS))
        whole[:s // 2, s:], whole[s // 2:, s:] = images
        Image.fromarray(whole, "RGBA").save(sheet)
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
                    uv.append([0.75 + 0.25 * (x + 1) / 2, v + 0.5 * (1 - z)])
            b = 6 * k
            f += [[b, b + 2, b + 3], [b, b + 3, b + 1], [b + 2, b + 4, b + 5], [b + 2, b + 5, b + 3]]
        far.write_bytes(pickle.dumps(Part("", np.array(p), np.array(n), np.array(uv), np.array(f))))
    star = pickle.loads(far.read_bytes())
    crown.uv = crown.uv * [0.75, 1]
    c = len(crown.p) // 6
    pick = np.sort(np.random.default_rng(2).choice(c, c * 3 // 5, replace=False))
    p = crown.p.reshape(c, 6, 3)[pick]
    middle = p.mean(1, keepdims=True)
    some = Part("", (middle + (p - middle) * 1.2).reshape(-1, 3), crown.n.reshape(c, 6, 3)[pick].reshape(-1, 3),
                crown.uv.reshape(c, 6, 2)[pick].reshape(-1, 2), (crown.index.reshape(c, 4, 3)[0][None] + 6 * np.arange(len(pick))[:, None, None]).reshape(-1, 3))
    rows, k = len(stem.p) // 15, 15
    r, s = np.arange(0, rows - 1, 2), np.arange(0, 14, 2)
    corner = (r[:, None] * k + s).reshape(-1)
    up = np.minimum(r + 2, rows - 1)[:, None] * k + s
    up = up.reshape(-1)
    thin = Part("", stem.p, stem.n, stem.uv, np.concatenate([np.stack([corner, corner + 2, up + 2], 1), np.stack([corner, up + 2, up], 1)]))
    return ({"stem": (stem, bark), "crown": (crown, {"color": sheet})}, height, radius,
            {"stem": [(45, thin), (190, None)], "crown": [(80, some), (190, star)]})


def scatter(out, name, kinds, credit, trunks=(), boxes=()):
    """A model of many copies. kinds: {label: ({part: (Part, maps)}, rows of x y z yaw scale, levels)};
    trunks: rows of x, y, z, radius, height, which things can hit."""
    w = ModelWriter(out, name)
    for label, (parts, rows, levels) in kinds.items():
        if not len(rows):
            continue
        lines = "".join("%.2f %.2f %.2f %.2f %.3f\n" % tuple(r) for r in rows)
        for part, (shape, maps) in parts.items():
            w.add(f"{label}_{part}", [shape], maps, roughness=0.8)
            (w.folder / "meshes" / f"{label}_{part}.obj.instances").write_text(lines)
            names = []
            for k, (metres, simple) in enumerate(levels.get(part, [])):
                names.append(f"{metres} " + (f"{label}_{part}_far{k}.obj" if simple else "-"))
                if simple:
                    write_obj(w.folder / "meshes" / f"{label}_{part}_far{k}.obj", [simple])
            if names:
                (w.folder / "meshes" / f"{label}_{part}.obj.levels").write_text("\n".join(names) + "\n")
    for x, y, z, r, h in trunks:
        w.collisions.append(f'<collision name="c{len(w.collisions)}"><pose>{x:.2f} {y:.2f} {z + h / 2:.2f} 0 0 0</pose>'
                            f"<geometry><cylinder><radius>{r:.2f}</radius><length>{h:.2f}</length></cylinder></geometry></collision>")
    for lo, hi in boxes:
        w.box(lo, hi)
    w.save(credit)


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
    for chosen in sys.argv[1:] or TREES:
        parts, height, radius, _ = tree(chosen)
        print(chosen, f"{height:.1f} m high, trunk {radius:.2f} m, {sum(len(q.index) for q, _ in parts.values())} triangles", flush=True)

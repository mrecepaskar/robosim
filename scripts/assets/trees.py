"""Turns a scanned tree of millions of triangles into a few hundred cards.
The twigs are gathered in flat bundles, and each bundle is drawn once, with its
own colours and holes, onto a rectangle."""
import numpy as np
from PIL import Image
from scipy.cluster.vq import kmeans2
from scipy.ndimage import distance_transform_edt

from gltf import Part


def triangles(parts):
    p = np.concatenate([q.p[q.index] for q in parts])
    uv = np.concatenate([q.uv[q.index] for q in parts])
    return p, uv


def trunk(parts, tile=1.2, sides=14, step=0.7, share=60):
    """A tube along the middle of the trunk."""
    points = np.concatenate([q.p for q in parts])
    low, high = points[:, 2].min(), points[:, 2].max()
    rings = []
    for z in np.arange(max(low, -0.3), high, step):
        near = points[np.abs(points[:, 2] - z) < step * 0.6]
        if len(near) < 8:
            continue
        middle = np.median(near[:, :2], 0)
        rings.append((*middle, z, np.percentile(np.linalg.norm(near[:, :2] - middle, axis=1), share)))
    rings = np.array(rings)
    rings[:, 3] = np.minimum.accumulate(np.maximum(rings[:, 3], 0.015))
    a = np.linspace(0, 2 * np.pi, sides + 1)
    ring = np.stack([np.cos(a), np.sin(a)], 1)
    p = np.concatenate([np.column_stack([c[:2] + ring * c[3], np.full(sides + 1, c[2])]) for c in rings])
    n = np.tile(np.column_stack([ring, np.zeros(sides + 1)]), (len(rings), 1))
    around = max(1, round(2 * np.pi * rings[0, 3] / tile))
    uv = np.concatenate([np.column_stack([a / (2 * np.pi) * around, np.full(sides + 1, -c[2] / tile)]) for c in rings])
    i, k = np.arange(sides), sides + 1
    faces = [np.concatenate([np.stack([i, i + 1, i + k + 1], 1), np.stack([i, i + k + 1, i + k], 1)]) + r * k for r in range(len(rings) - 1)]
    return Part("", p, n, uv, np.concatenate(faces)), rings


def cards(groups, tiles, size, seed=0, fluffy=0.75, thin=1.0):
    """groups: [(parts, colour image)]. Returns the cards and their image, tiles x tiles on size x size pixels."""
    rng = np.random.default_rng(seed)
    corner, color_uv, which = [], [], []
    for g, (parts, _) in enumerate(groups):
        p, uv = triangles(parts)
        corner.append(p), color_uv.append(uv), which.append(np.full(len(p), g))
    corner, color_uv, which = np.concatenate(corner), np.concatenate(color_uv), np.concatenate(which)
    if thin < 1:  # a dense crown pressed flat has no holes left
        some = (which > 0) | (rng.random(len(corner)) < thin)
        corner, color_uv, which = corner[some], color_uv[some], which[some]
    centre = corner.mean(1)
    some = centre[rng.choice(len(centre), min(60000, len(centre)), replace=False)]
    k = tiles * tiles
    means, _ = kmeans2(some, k, minit="++", seed=seed, iter=25)
    label = np.concatenate([((c[:, None] - means[None]) ** 2).sum(-1).argmin(1) for c in np.array_split(centre, len(centre) // 20000 + 1)])
    order = np.argsort(label, kind="stable")
    bounds = np.searchsorted(label[order], np.arange(k + 1))
    images = [np.asarray(i.convert("RGBA")) for _, i in groups]
    middle, top = np.median(centre[:, :2], 0), centre[:, 2].max()

    cell = size // tiles
    sheet = np.zeros((size, size, 4), np.uint8)
    p_out, n_out, uv_out, f_out = [], [], [], []
    for c in range(k):
        mine = order[bounds[c]:bounds[c + 1]]
        if len(mine) < 3:
            continue
        t = corner[mine]
        flat = t.reshape(-1, 3)
        origin = flat.mean(0)
        axes = np.linalg.svd(flat[rng.choice(len(flat), min(4000, len(flat)), replace=False)] - origin, full_matrices=False)[2]
        if axes[2][2] < 0:
            axes[2] = -axes[2]
        axes[1] = np.cross(axes[2], axes[0])
        q = (t - origin) @ axes.T
        lo, hi = np.percentile(q.reshape(-1, 3), 0.03, 0), np.percentile(q.reshape(-1, 3), 99.97, 0)
        # Enough random points on every triangle to fill the pixels, drawn from the back to the front.
        fine = 2 * (cell - 4)
        pixel = max(hi[0] - lo[0], hi[1] - lo[1]) / fine
        area = np.linalg.norm(np.cross(q[:, 1] - q[:, 0], q[:, 2] - q[:, 0]), axis=1) / 2
        times = np.minimum(np.ceil(area / pixel ** 2 * 1.6), 400).astype(int)
        i = np.repeat(np.arange(len(mine)), times)
        r1, r2 = np.sqrt(rng.random(len(i))), rng.random(len(i))
        w = np.stack([1 - r1, r1 * (1 - r2), r1 * r2], 1)[:, :, None]
        at, uv = (q[i] * w).sum(1), (color_uv[mine][i] * w).sum(1)
        rgba = np.zeros((len(i), 4), np.uint8)
        kind = which[mine][i]
        for g, image in enumerate(images):
            m = kind == g
            h, wide = image.shape[:2]
            rgba[m] = image[(uv[m, 1] % 1 * h).astype(int) % h, (uv[m, 0] % 1 * wide).astype(int) % wide]
        keep = rgba[:, 3] > 100
        at, rgba = at[keep], rgba[keep]
        back = np.argsort(at[:, 2])
        x = ((at[back, 0] - lo[0]) / (hi[0] - lo[0]) * fine).astype(int)
        y = ((hi[1] - at[back, 1]) / (hi[1] - lo[1]) * fine).astype(int)
        ok = (x >= 0) & (x < fine) & (y >= 0) & (y < fine)
        tile = np.zeros((fine, fine, 4), np.float32)
        # What lies deep in the bundle gets less light.
        light = 0.32 + 0.75 * np.clip((at[back, 2] - lo[2]) / max(hi[2] - lo[2], 1e-6), 0, 1)
        tile[y[ok], x[ok], :3] = (rgba[back][:, :3] * light[:, None])[ok]
        tile[y[ok], x[ok], 3] = 255
        a = tile[..., 3:] / 255
        a4 = a.reshape(fine // 2, 2, fine // 2, 2, 1).mean((1, 3))
        rgb = (tile[..., :3] * a).reshape(fine // 2, 2, fine // 2, 2, 3).mean((1, 3)) / np.maximum(a4, 1e-3)
        if not (a4 > 0).any():
            continue
        rgb = rgb[tuple(distance_transform_edt(a4[..., 0] == 0, return_distances=False, return_indices=True))]  # colour under the holes
        gx, gy = c % tiles * cell, c // tiles * cell
        full = np.concatenate([rgb, np.clip(a4 * 255 * 1.15, 0, 255)], -1)
        sheet[gy:gy + cell, gx:gx + cell] = np.pad(full, ((2, 2), (2, 2), (0, 0)), "edge").astype(np.uint8)
        sheet[gy:gy + cell, [gx, gx + 1, gx + cell - 2, gx + cell - 1], 3] = 0
        sheet[[gy, gy + 1, gy + cell - 2, gy + cell - 1], gx:gx + cell, 3] = 0
        # Two halves, bent a little like the bundle itself.
        columns = np.linspace(lo[0], hi[0], 3)
        base = len(p_out) and sum(len(v) for v in p_out)
        verts, uvs = [], []
        for j, cx in enumerate(columns):
            slab = q.reshape(-1, 3)
            near = slab[np.abs(slab[:, 0] - cx) < (hi[0] - lo[0]) / 4 + 1e-6]
            depth = np.median(near[:, 2]) if len(near) > 5 else 0
            for cy, v in ((lo[1], cell - 2), (hi[1], 2)):
                verts.append(origin + np.array([cx, cy, depth]) @ axes)
                uvs.append(((gx + 2 + (cell - 4) * j / 2) / size, (gy + v) / size))
        verts = np.array(verts)
        # Light falls on the crown as on a body, not on each card.
        out = np.column_stack([verts[:, :2] - middle, 0.35 * (verts[:, 2] - 0.55 * top)])
        out /= np.linalg.norm(out, axis=1, keepdims=True) + 1e-6
        n = fluffy * out + (1 - fluffy) * axes[2] + [0, 0, 0.35]
        p_out.append(verts), n_out.append(n / np.linalg.norm(n, axis=1, keepdims=True)), uv_out.append(np.array(uvs))
        f_out.append(np.array([[0, 2, 3], [0, 3, 1], [2, 4, 5], [2, 5, 3]]) + base)
    part = Part("", np.concatenate(p_out), np.concatenate(n_out), np.concatenate(uv_out), np.concatenate(f_out))
    return part, Image.fromarray(sheet, "RGBA")


def leaf_image(name, material, size="1k"):
    """The colour image of a leaf material with its holes, which glTF files of Poly Haven leave out."""
    import json

    from gltf import CACHE, Gltf, fetch, get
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

"""Fewer triangles for the same shape. Needs the package fast-simplification:
pip install --target ~/.cache/robosim-assets/python --no-deps fast-simplification"""
import sys

import numpy as np
from scipy.spatial import cKDTree

from gltf import CACHE, Part

sys.path.append(str(CACHE / "python"))
import fast_simplification  # noqa: E402


def simplify(part, triangles, hard=True):
    """hard: flat faces with sharp edges, as of buildings; otherwise the smooth normals stay."""
    if len(part.index) <= triangles:
        return part
    welded, back = np.unique(np.round(part.p, 4), axis=0, return_inverse=True)
    faces = back.reshape(-1)[part.index]
    good = (faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) & (faces[:, 0] != faces[:, 2])
    faces, source = faces[good], part.index[good]
    p, f = fast_simplification.simplify(welded.astype(np.float32), faces.astype(np.int32), target_count=triangles, agg=4)
    p = np.asarray(p, float)
    t = p[f]
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    area = np.linalg.norm(n, axis=1)
    t, n = t[area > 1e-9], n[area > 1e-9] / area[area > 1e-9, None]
    # Every new triangle takes the image from the old one it lies on.
    old = part.p[source]
    m = np.cross(old[:, 1] - old[:, 0], old[:, 2] - old[:, 0])
    size = np.linalg.norm(m, axis=1)
    old, m, uv, smooth = old[size > 1e-12], m[size > 1e-12] / size[size > 1e-12, None], part.uv[source][size > 1e-12], part.n[source][size > 1e-12]
    reach = np.ptp(part.p, axis=0).max()
    near = cKDTree(np.hstack([old.mean(1), m * reach * 0.2])).query(np.hstack([t.mean(1), n * reach * 0.2]))[1]
    a, e1, e2 = old[near, 0], old[near, 1] - old[near, 0], old[near, 2] - old[near, 0]
    d11, d12, d22 = (e1 * e1).sum(1), (e1 * e2).sum(1), (e2 * e2).sum(1)
    det = np.maximum(d11 * d22 - d12 * d12, 1e-14)
    out_uv, out_n = np.zeros((len(t), 3, 2)), np.repeat(n[:, None], 3, 1)
    for k in range(3):
        v = t[:, k] - a
        p1, p2 = (v * e1).sum(1), (v * e2).sum(1)
        u, w = (d22 * p1 - d12 * p2) / det, (d11 * p2 - d12 * p1) / det
        out_uv[:, k] = uv[near, 0] + u[:, None] * (uv[near, 1] - uv[near, 0]) + w[:, None] * (uv[near, 2] - uv[near, 0])
        if not hard:
            q = smooth[near] .mean(1)
            out_n[:, k] = q / np.maximum(np.linalg.norm(q, axis=1, keepdims=True), 1e-9)
    if not hard:  # one normal per point
        key = np.unique(np.round(t.reshape(-1, 3), 5), axis=0, return_inverse=True)[1].reshape(-1)
        total = np.zeros((key.max() + 1, 3))
        np.add.at(total, key, out_n.reshape(-1, 3))
        out_n = (total / np.maximum(np.linalg.norm(total, axis=1, keepdims=True), 1e-9))[key].reshape(-1, 3, 3)
    return Part(part.material, t.reshape(-1, 3), out_n.reshape(-1, 3), out_uv.reshape(-1, 2), np.arange(3 * len(t)).reshape(-1, 3))

"""Round shapes out of triangles, for the makers of vehicles."""
import numpy as np

from gltf import Part


def smooth(p, faces, hard=0.7):
    """Triangles with normals that are shared where the surface is round."""
    faces = np.array([f for f in faces if len({tuple(np.round(p[i], 6)) for i in f}) == 3])
    t = p[faces]
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    size = np.linalg.norm(n, axis=1)
    unit = n / np.maximum(size[:, None], 1e-12)
    key = np.unique(np.round(p, 5), axis=0, return_inverse=True)[1].reshape(-1)
    at = [[] for _ in range(key.max() + 1)]
    for i, f in enumerate(faces):
        for j in f:
            at[key[j]].append(i)
    out = np.zeros((len(faces), 3, 3))
    for i, f in enumerate(faces):
        for k, j in enumerate(f):
            near = [m for m in at[key[j]] if unit[m] @ unit[i] > hard]
            v = n[near].sum(0)
            out[i, k] = v / max(np.linalg.norm(v), 1e-12)
    return Part("", t.reshape(-1, 3), out.reshape(-1, 3), np.zeros((3 * len(faces), 2)), np.arange(3 * len(faces)).reshape(-1, 3))


def loft(sections, closed=True):
    """A skin over rings with the same number of points, with flat ends, facing outwards."""
    p = np.array(sections, float)
    rows, k = p.shape[:2]
    faces = []
    for i in range(rows - 1):
        for j in range(k if closed else k - 1):
            a, b, c, d = i * k + j, (i + 1) * k + j, (i + 1) * k + (j + 1) % k, i * k + (j + 1) % k
            faces += [[a, b, c], [a, c, d]]
    flat = p.reshape(-1, 3)
    q = np.vstack([flat, p[0].mean(0), p[-1].mean(0)])
    for j in range(k):
        faces += [[len(flat), j, (j + 1) % k], [len(flat) + 1, (rows - 1) * k + (j + 1) % k, (rows - 1) * k + j]]
    part = smooth(q, faces)
    if (part.n * (part.p - q.mean(0))).sum() < 0:
        part = smooth(q, [f[::-1] for f in faces])
    return part

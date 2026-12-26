"""Round shapes out of triangles, for the makers of vehicles."""
import numpy as np

from gltf import Part


def smooth(p, faces, hard=0.7):
    """Triangles with normals that are shared where the surface is round."""
    p = np.asarray(p, float)
    faces = np.asarray(faces)
    r = np.round(p, 6)[faces]
    faces = faces[~((r[:, 0] == r[:, 1]).all(1) | (r[:, 1] == r[:, 2]).all(1) | (r[:, 0] == r[:, 2]).all(1))]
    t = p[faces]
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    unit = n / np.maximum(np.linalg.norm(n, axis=1)[:, None], 1e-12)
    key = np.unique(np.round(p, 5), axis=0, return_inverse=True)[1].reshape(-1)[faces].reshape(-1)  # the place of each corner
    # All faces around each place, as a table that is filled up with a face without a size.
    order = np.argsort(key, kind="stable")
    count = np.bincount(key)
    start = np.concatenate([[0], np.cumsum(count)[:-1]])
    around = np.full((len(count), count.max()), len(faces))
    around[key[order], np.arange(len(key)) - start[key[order]]] = order // 3
    n1, unit1 = np.vstack([n, np.zeros(3)]), np.vstack([unit, np.zeros(3)])
    out = np.zeros((len(key), 3))
    for c in range(0, len(key), 100000):  # in pieces, for the memory
        k = np.arange(c, min(c + 100000, len(key)))
        near = around[key[k]]
        with_it = np.einsum("ijk,ik->ij", unit1[near], unit[k // 3]) > hard
        out[k] = np.einsum("ijk,ij->ik", n1[near], with_it)
    out /= np.maximum(np.linalg.norm(out, axis=1), 1e-12)[:, None]
    return Part("", t.reshape(-1, 3), out, np.zeros((3 * len(faces), 2)), np.arange(3 * len(faces)).reshape(-1, 3))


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

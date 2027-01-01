"""What the worlds of untouched land share: its picture from above, which ground lies where, and the stones on it."""
import re
from pathlib import Path

import cv2
import numpy as np
from scipy.ndimage import gaussian_filter

from erode import spread

A = np.array


def fbm(n, metres, widest, seed, finest=0.0, rough=.5):
    """Noise around 0 with a spread of about 1 whose lumps are `widest` metres wide, and smaller ones on them."""
    rng, out, high, total = np.random.default_rng(seed), np.zeros((n, n), np.float32), 1.0, 0.0
    while widest > max(finest, 2.2 * metres / n):
        cells = metres / widest
        out += high * spread(rng.normal(0, 1, [int(cells) + 5] * 2), n, 1 + rng.random(2), cells / (n - 1))
        total += high * high
        widest, high = widest / 2.03, high * rough
    return out / np.sqrt(total) * 1.5


def smooth(a, b, v):
    u = np.clip((v - a) / (b - a), 0, 1)
    return u * u * (3 - 2 * u)


def slope(h, metres):
    """In degrees."""
    d = np.gradient(h, metres / (len(h) - 1))
    return np.degrees(np.arctan(np.hypot(*d)))


def hollow(h, metres, wide):
    """How far a place lies below the land around it, in metres; above 0 in hollows."""
    return gaussian_filter(h, wide / (metres / (len(h) - 1)), mode="nearest") - h


def bands(high, palette, seed, thin=.25, thick=2.2, low=-60, top=400, spread=.10):
    """Colours of layers by height: many thin ones between few thick ones. palette: (from this height on, [colours])."""
    rng, z, edges, colours = np.random.default_rng(seed), low, [], []
    while z < top:
        these = [c for start, c in palette if start <= z] or [palette[0][1]]
        edges.append(z), colours.append(A(these[-1][rng.integers(len(these[-1]))]) * np.exp(rng.normal(0, spread)))
        z += rng.choice((thin, thick)) * rng.uniform(.5, 1.6)
    fine = np.arange(low, top, .05)
    table = gaussian_filter(A(colours)[np.searchsorted(edges, fine, "right") - 1], (1.6, 0))
    at = np.clip((high - low) / .05, 0, len(fine) - 1).astype(np.int32)
    return table[at].astype(np.float32)


def dusty(model):
    """Leaves of bushes that stand alone on dry ground are paler than those of a wood and more olive: dust, hairs and wax, and the warm light
    of the bare ground. In films of such land green is 1.4 to 1.8 times blue in a crown. Rough leaves are drawn so, see M_Foliage."""
    file = Path(model) / "model.sdf"
    text, count = re.subn(r"(_sheet\.png</albedo_map>)<roughness>0\.8<", r"\1<roughness>0.95<", file.read_text())
    if not count:
        raise SystemExit(f"{file}: no leaves found")
    file.write_text(text)


def crisp(share, fine, pixels, ragged=.22, soft=.16):
    """A share of a coarse map as a border in a fine picture: where stone ends and grass begins the eye sees a ragged line, no haze."""
    share = cv2.resize(np.float32(share), (pixels, pixels), interpolation=cv2.INTER_LINEAR)
    return smooth(.5 - soft, .5 + soft, share + ragged * fine * np.clip(4 * share * (1 - share), 0, 1))


def over(below, above, share):
    """One colour on another."""
    return below + (np.asarray(above, np.float32) - below) * np.asarray(share, np.float32)[..., None]


def picture(colour):
    """Light that comes back (0 to 1, red first) as a picture of OpenCV."""
    return (np.clip(colour, 0, 1) ** (1 / 2.2) * 255).round().astype(np.uint8)[..., ::-1]


def kept(name, make):
    """What `make` returns, a tuple of arrays, from the cache as long as its source and that of the erosion are the same."""
    import hashlib
    import inspect
    from pathlib import Path
    from gltf import CACHE
    key = hashlib.sha1((inspect.getsource(make) + Path(__file__).with_name("erode.cpp").read_text()).encode()).hexdigest()[:12]
    file = CACHE / "baked" / f"{name}_{key}.npz"
    if not file.exists():
        for old in file.parent.glob(f"{name}_????????????.npz"):
            old.unlink()
        np.savez(file, *make())
    with np.load(file) as f:
        return [f[k] for k in f.files]


def filled(h, metres, most=400, free=None):
    """Without the small pits, up to `most` square metres, that hard layers leave in worn land: what washes into them fills them in nature.
    free: where the ground may be hollow, such as the bed of a pool."""
    import heapq
    from scipy import ndimage
    n = len(h)
    z = h.ravel().tolist()
    seen = bytearray(n * n)
    queue = []
    for i in range(n):
        for k in (i, (n - 1) * n + i, i * n, i * n + n - 1):
            if not seen[k]:
                seen[k] = 1
                queue.append((z[k], k))
    heapq.heapify(queue)
    while queue:  # water comes in from the edge, the lowest way first (Barnes, 2014)
        high, k = heapq.heappop(queue)
        x = k % n
        for j in (k - n if k >= n else -1, k + n if k < n * (n - 1) else -1, k - 1 if x else -1, k + 1 if x < n - 1 else -1):
            if j >= 0 and not seen[j]:
                seen[j] = 1
                z[j] = max(z[j], high)
                heapq.heappush(queue, (z[j], j))
    up = np.array(z, np.float32).reshape(n, n) - h
    pits, count = ndimage.label(up > .02)
    if not count:
        return h
    each = np.arange(1, count + 1)
    fit = ndimage.sum_labels(up > 0, pits, each) * (metres / (n - 1)) ** 2 < most
    if free is not None:
        fit &= ndimage.maximum(free, pits, each) == 0
    fill = np.concatenate([[False], fit])[pits]
    h = np.where(fill, h + up, h).astype(np.float32)
    soft = gaussian_filter(np.float32(ndimage.binary_dilation(fill & (up > .3), iterations=2)), 1)
    return h * (1 - soft) + gaussian_filter(h, 1.2) * soft


def line(points, every=4.0):
    """A way through points without corners."""
    p = np.asarray(points, float)
    far = np.append(0, np.cumsum(np.hypot(*np.diff(p, axis=0).T)))
    v = np.linspace(0, far[-1], int(far[-1] / every))
    q = np.column_stack([np.interp(v, far, p[:, k]) for k in (0, 1)])
    return gaussian_filter(q, (.25 * far[-1] / len(points) / every, 0), mode="nearest")


def away(points, n, metres):
    """How far each place is from a line, in metres."""
    k = (n - 1) / metres
    ink = np.full((n, n), 255, np.uint8)
    cv2.polylines(ink, [np.round(np.column_stack([points[:, 0] + metres / 2, metres / 2 - points[:, 1]]) * k).astype(np.int32)], False, 0)
    return gaussian_filter(cv2.distanceTransform(ink, cv2.DIST_L2, 5) / k, 1.2)


def warped(h, metres, far, widest, seed, *more):
    """Pushed aside by up to some `far` metres, so that no valley keeps to the directions of the grid. Returns h and each of `more`."""
    from scipy.ndimage import map_coordinates
    n = len(h)
    k = n / metres
    u, v = (k * (far * fbm(n, metres, widest, seed + i, widest / 4) + .22 * far * fbm(n, metres, widest / 4, seed + 5 + i, widest / 16)) for i in (0, 1))
    at = np.mgrid[0:n, 0:n] + np.stack([v, u])
    return [map_coordinates(a, at, order=3 if i == 0 else 1, mode="nearest").astype(np.float32) for i, a in enumerate((h, *more))]


# ---- stones that lie on the ground as things ----

def block(seed, level):
    """A broken stone of about 1 m: a ball that flat breaks cut, standing in the ground. level: 3 near, 1 far."""
    from gltf import Part
    t = (1 + 5 ** .5) / 2
    p = A([(-1, t, 0), (1, t, 0), (-1, -t, 0), (1, -t, 0), (0, -1, t), (0, 1, t), (0, -1, -t), (0, 1, -t), (t, 0, -1), (t, 0, 1), (-t, 0, -1), (-t, 0, 1)], float)
    f = A([(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4), (11, 10, 2), (10, 7, 6), (7, 1, 8), (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8), (3, 8, 9), (4, 9, 5), (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1)])
    for _ in range(level):
        edges = np.sort(np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]]), 1)
        one, back = np.unique(edges, axis=0, return_inverse=True)
        back = back.ravel()
        m = len(p) + back.reshape(3, -1).T
        p = np.concatenate([p, p[one].mean(1)])
        f = np.concatenate([np.column_stack(c) for c in ((f[:, 0], m[:, 0], m[:, 2]), (f[:, 1], m[:, 1], m[:, 0]), (f[:, 2], m[:, 2], m[:, 1]), (m[:, 0], m[:, 1], m[:, 2]))])
    p /= np.linalg.norm(p, axis=1, keepdims=True)
    rng = np.random.default_rng(seed)
    cuts = rng.normal(0, 1, (11, 3))
    cuts /= np.linalg.norm(cuts, axis=1, keepdims=True)
    far = rng.uniform(.34, .60, 11)
    reach = np.min(np.where(p @ cuts.T > .05, far / np.maximum(p @ cuts.T, .05), 9), 1)
    lumps = sum(a * np.sin(p @ rng.normal(0, w, 3) + rng.uniform(0, 6)) for w, a in ((3, .05), (7, .03), (13, .014)))
    p = p * (np.minimum(reach, .78) * (1 + lumps))[:, None] * [1.0, rng.uniform(.65, .95), rng.uniform(.5, .8)]
    p[:, 2] += .18
    tri = p[f]
    flat = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    soft = np.zeros_like(p)
    for k in range(3):
        np.add.at(soft, f[:, k], flat)
    unit = lambda v: v / np.maximum(np.linalg.norm(v, axis=-1, keepdims=True), 1e-9)
    n = unit(.45 * unit(soft)[f] + .55 * unit(flat)[:, None])
    side = np.abs(flat).argmax(1)
    u = tri[..., [1, 0, 0]][np.arange(len(f)), :, side]
    v = tri[..., [2, 2, 1]][np.arange(len(f)), :, side]
    return Part("", tri.reshape(-1, 3), n.reshape(-1, 3), np.stack([u, v], -1).reshape(-1, 2) * .8 + seed * .37, np.arange(3 * len(f)).reshape(-1, 3))


def boulders(name, places, kinds, credit, image="rock_face_03", hard=.45):
    """A model of many stones. places: rows of x, y, z, metres across, number of the kind; kinds: a colour for each (light that comes back). Those wider than `hard` can be hit."""
    from PIL import Image
    from build import OUT
    from gltf import CACHE
    from ground import maps
    from plants import scatter
    rng, places = np.random.default_rng(7), np.asarray(places, float)
    found = maps(image)
    grey = np.asarray(Image.open(found["color"]).convert("L"), float)
    grey = np.clip(grey / gaussian_filter(grey, 160, mode="wrap"), .35, 1.8)
    made, which, all_ = {}, rng.integers(0, 4, len(places)), []
    shapes = [[block(10 * s + 3, level) for level in (3, 2, 1)] for s in range(4)]
    rough = [block(10 * s + 3, 0) for s in range(4)]        # twenty faces are enough to land on and to run into
    for k, colour in enumerate(kinds):
        file = CACHE / "baked" / f"{name}_{k}.jpg"
        Image.fromarray(picture(grey[..., None] * A(colour))[..., ::-1]).save(file, quality=90)
        for s in range(4):
            for c, (least, most, cut, last) in enumerate(((0, .35, 0, 90), (.35, .9, 30, 260), (.9, 99, 60, 1500))):
                m = (places[:, 4] == k) & (which == s) & (places[:, 3] >= least) & (places[:, 3] < most)
                if m.any():
                    rows = np.column_stack([places[m, :3], rng.uniform(0, 6.28, m.sum()), places[m, 3]])
                    near, mid, low = shapes[s]
                    levels = [(18, low), (last, None)] if c == 0 else [(cut * .5, mid), (cut * 2, low), (last, None)]
                    made[f"stone_{k}{s}{c}"] = ({"all": (near if c else mid, {"color": file, "normal": found["normal"]})}, rows, {"all": levels})
                    for r in rows[places[m, 3] >= hard]:
                        all_.append(rough[s].moved((0, 0, 0), r[3]).p[rough[s].index.reshape(-1)] * r[4] + r[:3])
    scatter(OUT, name, made, credit)
    if all_:
        places_, faces = np.unique(np.round(np.concatenate(all_), 2), axis=0, return_inverse=True)
        faces = faces.reshape(-1, 3) + 1
        faces = faces[(faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) & (faces[:, 0] != faces[:, 2])]
        (OUT / name / "meshes/hard.obj").write_text("o hard\n" + "".join("v %.2f %.2f %.2f\n" % tuple(v) for v in places_) + "".join("f %d %d %d\n" % tuple(t) for t in faces))
        sdf = OUT / name / "model.sdf"
        sdf.write_text(sdf.read_text().replace("</link>", f'<collision name="stones"><geometry><mesh><uri>model://{name}/meshes/hard.obj</uri></mesh></geometry></collision></link>', 1))
    return len(places), len(all_)


def strewn(photo, metres, places, kinds):
    """The stones in the picture of the ground too, each as wide as it is, so that they do not vanish where the things end."""
    n = len(photo)
    k = n / metres
    for colour, i in zip(kinds, range(len(kinds))):
        mine = places[places[:, 4] == i]
        cover = np.zeros((n, n), np.float32)
        u, v, r = (mine[:, 0] + metres / 2) * k, (metres / 2 - mine[:, 1]) * k, mine[:, 3] * .42 * k
        small = r < .8
        np.add.at(cover, (np.clip(v[small].astype(int), 0, n - 1), np.clip(u[small].astype(int), 0, n - 1)), 3.14 * r[small] ** 2)
        for a, b, c in zip(u[~small], v[~small], r[~small]):
            cv2.circle(cover, (int(a * 16), int(b * 16)), int(c * 16), 1, -1, cv2.LINE_AA, 4)
        photo = over(photo, A(colour) * .9, np.clip(cover, 0, 1))
    return photo

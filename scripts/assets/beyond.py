"""What one sees behind the end of a forest world: wooded hills up to the horizon, one light mesh that nothing can hit."""
import cv2
import numpy as np
from PIL import Image
from scipy.interpolate import LinearNDInterpolator
from scipy.ndimage import gaussian_filter, map_coordinates

from build import CREDIT, OUT, noise
from gltf import CACHE, ModelWriter, Part
from species import HOSTS, SPECIES

FAR, SIZE, TILE = 15000.0, 2048, 3200.0  # metres to the horizon, pixels and metres of the picture that repeats
OUTSIDE = 900.0     # metres on which trees stand on them


def stands(shares, wide, close, rng):
    """Which species grows where. A wood is no even mixture: each species has stands where it is common, with single trees of others among them, and
    trees die in groups in the stands of their kind, where some of them stay green: beetles go from tree to tree. wide, close: for each species a number from 0 to 1 at each place, alike over a stand and over a group."""
    names = list(shares)
    score = np.empty((len(names), len(wide[0])))
    for i, s in enumerate(names):
        host = next((names.index(h) for h in HOSTS.get(s, ()) if h in names), i)
        score[i] = 9 * (wide[host] - .5) + 27 * (.55 * wide[i] + .45 * close[i] - .5) if "dead" in s else 10 * (wide[i] - .5) + 2.5 * (close[i] - .5)
    score -= np.log(-np.log(rng.uniform(1e-9, 1, score.shape)))
    share = np.array(list(shares.values())) / sum(shares.values())
    bias = np.log(share)
    for _ in range(40):     # until each has its share of all
        got = np.bincount(np.argmax(score + bias[:, None], 0), minlength=len(names)) / score.shape[1]
        bias += .6 * np.log(share / np.maximum(got, 1e-5))
    return np.argmax(score + bias[:, None], 0)


def canopy(trees, meadow, seed):
    """Crowns from above, 1.6 m a pixel: each a small dome, lit from the south, in the green of its species; some glades. Its ends fit together.
    And when each turns in autumn, from 0 to 1."""
    rng = np.random.default_rng(seed)
    wrap = lambda size, k: cv2.normalize(gaussian_filter(np.random.default_rng(seed + k).normal(0, 1, (SIZE, SIZE)), size, mode="wrap"), None, 0, 1, cv2.NORM_MINMAX)
    names, metre = list(trees), SIZE / TILE
    many = int(TILE ** 2 / 38)
    at = rng.integers(0, SIZE, (many, 2))
    here = lambda size, k: [wrap(size, k + i)[at[:, 0], at[:, 1]] for i in range(len(names))]
    kind = stands(trees, here(34, 10), here(13, 40), rng)
    green = np.array([(.17, .14, .115) if "dead" in s else np.multiply(SPECIES[s]["colour"], SPECIES[s].get("tone", 1)) for s in names], float)[kind] * rng.lognormal(0, .28, (many, 1))
    radius = np.array([SPECIES[s]["width"] for s in names])[kind] * .5 * rng.uniform(.6, 1.0, many) * metre
    turns = np.where(np.array(["fall" in SPECIES[s] for s in names])[kind], rng.uniform(.02, .9, many), 1.0)     # what stays green turns last
    rank = np.full((SIZE, SIZE), .5)
    out, high = np.tile(green.mean(0) * .22, (SIZE, SIZE, 1)), np.zeros((SIZE, SIZE))
    own = rng.uniform(0, 5 * metre, many)
    for dy in range(-4, 5):
        for dx in range(-4, 5):
            far = np.hypot(dx, dy)
            on = np.nonzero(far <= radius + .3)[0]
            y, x = (at[on, 0] + dy) % SIZE, (at[on, 1] + dx) % SIZE
            top = own[on] + np.sqrt(np.maximum(radius[on] ** 2 - far ** 2, .1)) * 1.6
            order = np.argsort(top)
            on, y, x, top = on[order], y[order], x[order], top[order]
            here = top > high[y, x]
            on, y, x, top = on[here], y[here], x[here], top[here]
            high[y, x] = top
            light = np.clip(.72 + .42 * (dy - .3 * dx) / np.maximum(radius[on], 1), .25, 1.15)
            out[y, x], rank[y, x] = green[on] * light[:, None], turns[on]
    glade = np.clip((wrap(26, 1) + .5 * wrap(9, 2) - 1.02) * 14, 0, 1)[..., None]
    out = np.clip(out.mean(-1, keepdims=True) + 1.25 * (out - out.mean(-1, keepdims=True)), 0, 1) * .35   # crowns shade each other: from afar a wood is dark
    out = out + glade * (.8 * (np.array(meadow, float)[::-1] / 255) ** 2.2 - out)
    # Seen from the side a crown in a flat picture is a stroke of a brush. So far off crowns run into each other: their shade is in the colour.
    soft = lambda a: gaussian_filter(a, 2.0, mode="wrap")
    return soft(rank), np.dstack([soft(out[..., k]) for k in range(3)]), glade[..., 0]


def beyond(name, trees, meadow, ground, step, high, seed):
    """Writes the model NAME_beyond; ground: the heights of the land inside, rows from north to south, whose rim it goes on from.
    Returns how high these hills are at places (x, y), and how much of a glade is there, from 0 to 1."""
    half = step * (len(ground) // 2)
    rings, turns = np.geomspace(1, FAR / half, 70), np.linspace(0, 2 * np.pi, 361)
    way = np.stack([np.cos(turns), np.sin(turns)], 1)
    square = way / abs(way).max(1, keepdims=True)
    # The first rings are squares like the land, the last are circles.
    round_ = np.clip((rings - 1) / 3, 0, 1)[:, None, None]
    p = rings[:, None, None] * half * (square * (1 - round_) + way * round_)
    cell = 40.0
    n = int(2 * FAR / cell) + 9
    ridge = 1 - abs(2 * noise((n, n), 900 / cell, 900 / cell, seed + 1) - 1)
    land = .5 * noise((n, n), 1500 / cell, 1500 / cell, seed) + .35 * ridge + .15 * noise((n, n), 330 / cell, 330 / cell, seed + 2)
    look = lambda a, q, c: map_coordinates(a, [len(a) // 2 - q[..., 1] / c, len(a) // 2 + q[..., 0] / c], order=1, mode="nearest")
    edge = look(ground, square * (half - 2), step)
    away = (np.linalg.norm(p, axis=-1) - half) / 1000
    level = np.median(edge)
    t = np.clip(away / 1.1, 0, 1)
    t = t * t * (3 - 2 * t)
    tall = max(high, 170)
    z = (edge[None] - 1.5) * (1 - t) + t * (level - .7 * tall + 2.0 * tall * (look(land, p, cell) - .5) + .035 * tall * away)
    z[0] -= 4
    p = np.dstack([p, z])
    du, dv = np.gradient(p, axis=0), np.gradient(p, axis=1)
    up = np.cross(du, dv)
    up /= np.maximum(np.linalg.norm(up, axis=-1, keepdims=True), 1e-9)
    a, b = np.meshgrid(np.arange(len(rings) - 1), np.arange(len(turns) - 1), indexing="ij")
    i = (a * len(turns) + b).ravel()
    faces = np.concatenate([np.stack([i, i + len(turns), i + len(turns) + 1], 1), np.stack([i, i + len(turns) + 1, i + 1], 1)])
    file = CACHE / "baked" / f"{name}_beyond.jpg"
    rank, colour, glade = canopy(trees, meadow, seed)
    Image.fromarray((np.clip(colour, 0, 1) ** (1 / 2.2) * 255).astype(np.uint8)).save(file, quality=90)
    w = ModelWriter(OUT, f"{name}_beyond")
    w.add("hills", [Part("", p.reshape(-1, 3), up.reshape(-1, 3), p[..., :2].reshape(-1, 2) / TILE, faces)], {"color": file}, roughness=1.0)
    sheds = {s: share for s, share in trees.items() if "fall" in SPECIES[s] and "dead" not in s}
    if sum(sheds.values()) > .5:    # they turn and fall like the trees before them, see trees.write_sheet: the year of the most common one
        s, pair = SPECIES[max(sheds, key=sheds.get)], lambda v: " ".join(f"{x:g}" for x in v)
        whole = np.dstack([rank, np.zeros_like(rank), np.full_like(rank, .5), np.ones_like(rank)])
        Image.fromarray((whole * 255).astype(np.uint8), "RGBA").save(w.folder / "textures" / f"{file.stem}_season.png")
        (w.folder / "textures" / f"{file.name}.season").write_text("\n".join((
            f"picture {file.stem}_season.png", "twig 0.085 0.068 0.050", f"late {s.get('late', 0):g}", f"out {pair(s['out'])}", f"turn {pair(s['turn'])}",
            f"fall {pair(s['fall'])}", "autumn " + "  ".join(pair(c) for c in s["autumn"]))) + "\n")
    w.save(CREDIT)
    (w.folder / "meshes" / "hills.obj.plant").write_text("hills\n")      # their colour is crowns, see docs/dataset.md
    near = p[rings * half < half + 2 * OUTSIDE].reshape(-1, 3)
    rise = LinearNDInterpolator(near[:, :2], near[:, 2])
    return rise, lambda at: glade[np.floor(at[:, 1] / TILE % 1 * SIZE).astype(int) % SIZE, np.floor(at[:, 0] / TILE % 1 * SIZE).astype(int) % SIZE]


def outside(trees, half, apart, rise, glade, rng):
    """Trees on the first of those hills, so that the wood does not end in a painted slope: [(species, rows of x y z yaw scale)].
    They thin out with the distance, where the picture of the crowns below them takes over."""
    reach = half + OUTSIDE
    x, y = np.meshgrid(np.arange(-reach, reach, apart), np.arange(-reach, reach, apart * .87))
    at = np.column_stack([x.ravel(), y.ravel()])
    at += rng.normal(0, .28, at.shape) * apart
    away = abs(at).max(1) - half
    ok = (away > 1) & (away < OUTSIDE) & (rng.random(len(at)) < .36 - .18 * away / OUTSIDE) & (rng.random(len(at)) < (OUTSIDE - away) / 250)
    at = at[ok]
    at = at[glade(at) < .4]
    cell, n = 8.0, int(2 * (reach + 60) / 8.0)
    r, c = (np.clip(((at[:, k] + reach + 60) / cell).astype(int), 0, n - 1) for k in (1, 0))
    seeds = rng.integers(0, 2 ** 31, (2, len(trees)))
    fields = [[noise((n, n), metres / cell, metres / cell, int(s))[r, c] for s in some] for metres, some in zip((80, 32), seeds)]
    kind = stands(trees, *fields, rng)
    rows = np.column_stack([at, rise(at) - .4, rng.uniform(0, 6.28, len(at)), rng.normal(1.08, .15, len(at)).clip(.7, 1.45)])
    assert np.isfinite(rows).all()
    return [(s, rows[kind == i]) for i, s in enumerate(trees) if (kind == i).any()]

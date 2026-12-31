"""Crops, plant by plant: how a field looks from above, computed from what grows in it.

A crop is described by numbers (stage of growth, height, how many stems stand on a square metre, how green it still is).
From them stems, leaves and ears are set out in drilled rows, and a square piece of the field is seen from straight above:
colour, height and slope of every 2 mm. The piece can be laid side by side without a seam.

Stages are the BBCH numbers of cereals: 10 first leaf, 25 tillering, 31 stem grows, 39 last leaf, 55 the ear comes, 75 milk, 87 ripens, 92 ripe."""
from dataclasses import dataclass, replace

import numpy as np

# stage: height of the ears as a share of the full height, leaves that are alive on a stem, share of dead tissue, ear out (0..1)
CEREAL = np.array([[9, .02, .4, 0, 0], [12, .09, 2, 0, 0], [25, .20, 3.2, 0, 0], [31, .36, 4, .02, 0], [39, .68, 4.4, .03, 0], [51, .86, 4.4, .05, .3],
                   [59, 1, 4.2, .06, 1], [75, 1, 3.6, .15, 1], [83, .98, 3.4, .45, 1], [87, .96, 3.2, .82, 1], [92, .93, 3, 1, 1]], float)


@dataclass
class Crop:
    kind: str = "barley"      # barley, wheat
    stage: float = 59         # BBCH
    height: float = .95       # m, full grown
    stems: float = 520        # ears on a square metre
    row: float = .125         # m between the rows
    green: float = 1.0        # 0 pale for want of nitrogen .. 1 well fed
    seed: int = 1

    def now(self):
        return dict(zip(("tall", "leaves", "dead", "ear"), (np.interp(self.stage, CEREAL[:, 0], CEREAL[:, k]) for k in range(1, 5))))


# Reflectance, linear. Leaves: measured spectra of cereal canopies folded into red, green and blue.
LEAF, PALE, STEM = np.array([.066, .112, .026]), np.array([.140, .175, .040]), np.array([.085, .140, .050])
STRAW, DEAD, SOIL = np.array([.47, .34, .165]), np.array([.36, .25, .125]), np.array([.132, .099, .062])
EAR = {"barley": np.array([.135, .185, .070]), "wheat": np.array([.085, .140, .058])}
RIPE = {"barley": np.array([.56, .41, .20]), "wheat": np.array([.46, .30, .135])}


class Piece:
    """A square of ground seen from above, wrapped around at its edges."""

    def __init__(self, size, pixels):
        self.size, self.n = size, pixels
        self.z = np.zeros(pixels * pixels, np.float32)
        self.colour = np.zeros((pixels * pixels, 3), np.float32)
        self.normal = np.tile(np.array([0, 0, 1], np.float32), (pixels * pixels, 1))

    def put(self, p, n, c):
        """Points with normals and colours; the highest one on a pixel is seen."""
        i = np.floor(p[:, :2] / self.size * self.n).astype(np.int64) % self.n
        at = i[:, 1] * self.n + i[:, 0]
        seen = p[:, 2] > self.z[at]
        at, z, n, c = at[seen], p[seen, 2], n[seen], c[seen]
        order = np.argsort(z, kind="stable")
        at = at[order]
        self.z[at], self.colour[at], self.normal[at] = z[order], c[order], n[order]

    def blades(self, base, turn, lean, bend, length, width, colour, taper=1.0, tip=None, fold=.35, oval=False):
        """Strips that start at base (x, y, z), lean from the vertical and bend over towards their tip. oval: leaves widest in their middle."""
        step = self.size / self.n
        many = len(base)
        if not many:
            return
        nt, ns = int(np.max(length) / step * 1.25) + 2, int(np.max(width) / step * 1.3) + 2
        t = np.linspace(0, 1, nt, dtype=np.float32)
        s = np.linspace(-1, 1, ns, dtype=np.float32)
        for a in range(0, many, max(1, int(3e6 / (nt * ns)))):
            q = slice(a, a + max(1, int(3e6 / (nt * ns))))
            angle = lean[q, None] + bend[q, None] * t ** 1.6
            dr, dz = np.sin(angle), np.cos(angle)
            out = (np.cumsum(dr, 1) - dr) / nt * length[q, None]
            up = (np.cumsum(dz, 1) - dz) / nt * length[q, None]
            co, si = np.cos(turn[q, None]), np.sin(turn[q, None])
            half = width[q, None] / 2 * (np.sin(np.pi * np.clip(t, .02, .98) ** .8) ** .7 if oval else np.minimum(1, (1 - t ** 2.2) * 1.05) ** taper)
            x = base[q, 0, None, None] + (out * co)[..., None] - (half * si)[..., None] * s
            y = base[q, 1, None, None] + (out * si)[..., None] + (half * co)[..., None] * s
            z = base[q, 2, None, None] + up[..., None] + (half * fold)[..., None] * np.abs(s)
            # The upper side; a leaf is folded a little along its middle.
            nx, ny, nz = -dz * co, -dz * si, dr
            side = fold * np.sign(s)
            normal = np.stack([nx[..., None] + side * si[..., None], ny[..., None] - side * co[..., None], np.broadcast_to(nz[..., None], x.shape)], -1)
            normal *= np.where(normal[..., 2:] < 0, -1, 1)
            normal /= np.linalg.norm(normal, axis=-1, keepdims=True) + 1e-6
            c = np.broadcast_to(colour[q, None, None, :], (*x.shape, 3))
            if tip is not None:
                w = np.clip((t[None, :, None, None] - (1 - tip[q, None, None, None])) / .25, 0, 1)
                c = c * (1 - w) + DEAD.astype(np.float32) * w
            c = c * (1 + .22 * np.exp(-(s / .16) ** 2))[None, None, :, None]
            self.put(np.stack([x, y, z], -1).reshape(-1, 3).astype(np.float32), normal.reshape(-1, 3).astype(np.float32), c.reshape(-1, 3).astype(np.float32))

    def discs(self, centre, radius, colour, tilt=None, turn=None, middle=None, share=.35, lobes=0, dome=0.0, rough=0.0, squeeze=None):
        """Round things: flowers with `lobes` petals and a middle of another colour, heads that hang (tilt from the vertical, towards turn), stones (dome: their height by their radius)."""
        many, step = len(centre), self.size / self.n
        if not many:
            return
        tilt, turn = np.zeros(many) if tilt is None else tilt, np.zeros(many) if turn is None else turn
        order = np.argsort(radius)
        for a in range(0, many, 400):
            q = order[a:a + 400]
            nr = int(radius[q].max() / step * 1.2) + 2
            r, w = np.meshgrid(np.linspace(0, 1, nr), np.linspace(0, 2 * np.pi, min(6 * nr, 400), endpoint=False))
            r, w = r.ravel(), w.ravel()
            edge = 1 - (.32 * (.5 - .5 * np.cos(lobes * w)) if lobes else 0) * np.ones_like(w)
            own = 1 + rough * (np.sin(2 * w + 5 * turn[q, None]) + .7 * np.sin(3 * w + 9 * turn[q, None]) + .5 * np.sin(5 * w + 13 * turn[q, None]))
            x, y = r * edge * np.cos(w) * own, r * edge * np.sin(w) * own
            if squeeze is not None:
                y = y * squeeze[q, None]
            x, y = (x * radius[q, None], y * radius[q, None])
            z = dome * np.sqrt(np.clip(1 - r ** 2, 0, 1)) * radius[q, None]
            nz = np.sqrt(np.clip(1 - (dome > 0) * r ** 2 * .92, 0, 1)) * np.ones_like(x)
            nx, ny = (dome > 0) * r * np.cos(w) * np.ones_like(x), (dome > 0) * r * np.sin(w) * np.ones_like(x)
            c, s = np.cos(tilt[q, None]), np.sin(tilt[q, None])     # over towards x, then around
            x, z, nx, nz = x * c + z * s, z * c - x * s, nx * c + nz * s, nz * c - nx * s
            c, s = np.cos(turn[q, None]), np.sin(turn[q, None])
            x, y, nx, ny = x * c - y * s, x * s + y * c, nx * c - ny * s, nx * s + ny * c
            p = np.stack([x, y, z], -1) + centre[q, None]
            colours = np.broadcast_to(colour[q, None], p.shape)
            if middle is not None:
                colours = np.where((r < share)[None, :, None], middle[q, None] if np.ndim(middle) == 2 else middle, colours)
            normal = np.stack([nx, ny, nz], -1)
            normal *= np.where(normal[..., 2:] < 0, -1, 1)
            self.put(p.reshape(-1, 3).astype(np.float32), normal.reshape(-1, 3).astype(np.float32), colours.reshape(-1, 3).astype(np.float32))

    def image(self):
        n = self.n
        return self.colour.reshape(n, n, 3), self.z.reshape(n, n), self.normal.reshape(n, n, 3)


def waves(n, size, scale, rng):
    """Smooth noise without a seam, mean 0 and spread 1."""
    f = np.fft.fftfreq(n, size / n)
    r = np.hypot(*np.meshgrid(f, f))
    a = np.fft.ifft2(np.fft.fft2(rng.normal(size=(n, n))) * np.exp(-(r * scale) ** 2 * 4)).real
    return ((a - a.mean()) / a.std()).astype(np.float32)


def soil(piece, rng, row, clods=.012):
    n, size = piece.n, piece.size
    y = (np.arange(n) + .5) / n * size
    high = clods * (.5 * waves(n, size, .30, rng) + .55 * waves(n, size, .07, rng) + .5 * waves(n, size, .02, rng)) + .006 * np.cos(2 * np.pi * y / row)[:, None]
    high -= high.min()
    slope = np.gradient(high, size / n)
    normal = np.stack([-slope[1], -slope[0], np.ones_like(high)], -1)
    normal /= np.linalg.norm(normal, axis=-1, keepdims=True)
    light = 1 + .10 * waves(n, size, .5, rng) + .10 * waves(n, size, .02, rng)
    piece.z, piece.normal = high.ravel().astype(np.float32), normal.reshape(-1, 3).astype(np.float32)
    piece.colour = (SOIL * light[..., None]).reshape(-1, 3).astype(np.float32)


def cereal(crop, size=4.0, pixels=2048):
    """The piece of a field of barley or wheat."""
    rng = np.random.default_rng(crop.seed)
    piece, now = Piece(size, pixels), crop.now()
    soil(piece, rng, crop.row)
    piece.z *= .25      # the clods lie between the plants, not above them
    rows, many = round(size / crop.row), int(crop.stems * size * size)
    x = rng.uniform(0, size, many)
    y = (rng.integers(rows, size=many) + .5) * crop.row + rng.normal(0, .012 + .02 * min(1, crop.stage / 40), many)
    # The stand is never even: some plants are taller, some spots thinner.
    lift = waves(pixels, size, .55, rng)
    i, j = (np.clip(a / size * pixels, 0, pixels - 1).astype(int) for a in (y, x))
    high = crop.height * now["tall"] * (1 + .045 * lift[i, j] + rng.normal(0, .06, many))
    vigour = np.clip(crop.green + .10 * lift[i, j] + rng.normal(0, .12, many), 0, 1.15)[:, None]
    leaf = PALE * (1 - vigour) + LEAF * vigour
    shade = lambda k, d=.16: np.exp(rng.normal(0, d, (k, 1)))
    dead = np.clip(now["dead"] * 1.25 - .12 + rng.normal(0, .16, many), 0, 1)[:, None] if now["dead"] > .1 else np.zeros((many, 1))
    young = crop.stage < 31
    # Wind and weight give neighbours a common lean.
    way = rng.uniform(0, 6.28) + 1.1 * waves(pixels, size, .8, rng)[i, j] + rng.normal(0, .7, many)
    lean = np.abs(rng.normal(.06, .05, many))
    ground = np.column_stack([x, y, np.zeros(many)]).astype(np.float32)
    if not young:
        c = STEM * (1 - dead) + STRAW * dead
        piece.blades(ground, way, lean, np.full(many, .08), high, np.full(many, .0035), c * shade(many, .1), .1, fold=.0)
    top = ground + np.column_stack([np.sin(lean + .03) * np.cos(way), np.sin(lean + .03) * np.sin(way), np.cos(lean)]) * high[:, None]
    for k in range(int(np.ceil(now["leaves"]))):  # 0 is the last leaf, the upper one
        alive = rng.random(many) < now["leaves"] - k
        m = alive.sum()
        share = (.80 - .20 * k) if not young else .02 + .05 * k
        at = ground[alive] + (top - ground)[alive] * share
        old = np.clip(dead[alive] * 1.1 + (.10 * k if crop.stage > 39 else 0) + rng.normal(0, .08, (m, 1)), 0, 1)
        c = (leaf[alive] * (1 - old) + (DEAD * .85 + STRAW * .15) * old) * shade(m)
        long = (.21 if not young else .55 * crop.height * now["tall"] + .05) * rng.uniform(.65, 1.2, m) * (.8 if k == 0 and not young else 1.05)
        droop = 1.5 + 1.0 * old[:, 0]
        piece.blades(at.astype(np.float32), rng.uniform(0, 6.28, m), rng.uniform(.25, .75, m), rng.uniform(.5, 1.0, m) * droop, long, (.0125 if not young else .006) * rng.uniform(.75, 1.15, m),
                     c, .8, tip=np.clip(old[:, 0] * .5 + (.03 if crop.stage > 39 else 0), 0, 1), fold=.35)
    if now["ear"] > .05:
        out = rng.random(many) < now["ear"]
        m = out.sum()
        ripe = np.clip(dead[out] * 1.05, 0, 1)
        c = (EAR[crop.kind] * (1 - ripe) + RIPE[crop.kind] * ripe) * shade(m, .13)
        nod = (.25 + 1.5 * ripe[:, 0]) * rng.uniform(.5, 1.25, m) if crop.kind == "barley" else rng.uniform(.05, .45, m)
        piece.blades(top[out].astype(np.float32), way[out], lean[out] + .1, nod, np.full(m, .085) * rng.uniform(.8, 1.15, m), np.full(m, .010 if crop.kind == "barley" else .012), c, .4, fold=.0)
        if crop.kind == "barley":  # awns: a brush of hairs as long as the ear, they give the silky look
            for k in range(7):
                start = top[out] + rng.uniform(0, .05, (m, 1)) * [0, 0, 1]
                piece.blades(start.astype(np.float32), way[out] + rng.normal(0, .5, m), lean[out] + .15 + rng.uniform(0, .25, m), nod * 1.05, np.full(m, .19) * rng.uniform(.8, 1.1, m), np.full(m, .0022),
                             (c * .75 + (np.array([.22, .27, .11]) * (1 - ripe) + STRAW * 1.1 * ripe) * .35), .2, fold=.0)
    return piece


def straw(p, rng, many, long, high, shade=.18, colour=STRAW):
    """Loose straw that lies about, up to `high` above the ground."""
    size = p.size
    at = np.column_stack([rng.uniform(0, size, (many, 2)), rng.uniform(.004, high, many)]).astype(np.float32)
    p.blades(at, rng.uniform(0, 6.28, many), rng.uniform(1.35, 1.6, many), np.zeros(many), long * rng.uniform(.4, 1.2, many), np.full(many, .0045), colour * np.exp(rng.normal(0, shade, (many, 1))), .1, fold=.0)


def stubble(row=.125, high=.14, size=4.0, pixels=2048, seed=3, chaff=260, weeds=.03):
    """What a combine leaves: cut stems in their rows, chaff and a little green between them."""
    rng = np.random.default_rng(seed)
    p = Piece(size, pixels)
    soil(p, rng, row)
    p.z *= .3
    p.colour = p.colour * .75 + (DEAD * .25).astype(np.float32)
    straw(p, rng, int(chaff * size * size), .16, .03)
    many = int(420 * size * size)
    base = np.column_stack([rng.uniform(0, size, many), (rng.integers(round(size / row), size=many) + .5) * row + rng.normal(0, .016, many), np.zeros(many)]).astype(np.float32)
    p.blades(base, rng.uniform(0, 6.28, many), np.abs(rng.normal(.12, .16, many)), np.full(many, .1), high * rng.uniform(.6, 1.15, many), np.full(many, .0045), STRAW * 1.08 * np.exp(rng.normal(0, .2, (many, 1))), .1, fold=.0)
    green = int(weeds * 9000 * size * size / 16)
    spot = waves(pixels, size, .5, rng)
    x, y = rng.uniform(0, size, (2, green * 6))
    keep = spot[(y / size * pixels).astype(int) % pixels, (x / size * pixels).astype(int) % pixels] > .7
    x, y = x[keep], y[keep]
    p.blades(np.column_stack([x, y, np.zeros(len(x))]).astype(np.float32), rng.uniform(0, 6.28, len(x)), rng.uniform(.3, 1.1, len(x)), np.full(len(x), .7), rng.uniform(.05, .15, len(x)), np.full(len(x), .007), LEAF * 1.2 * np.exp(rng.normal(0, .2, (len(x), 1))), .8)
    return p


def heap(size=4.0, pixels=2048, seed=4):
    """Straw in a swath, seen close."""
    rng = np.random.default_rng(seed)
    p = Piece(size, pixels)
    p.z[:] = 0
    p.colour[:] = DEAD * .5
    bumps = waves(pixels, size, .18, rng)
    for k in range(4):
        many = int(900 * size * size)
        x, y = rng.uniform(0, size, (2, many))
        z = .03 + .02 * k + .025 * np.clip(bumps[(y / size * pixels).astype(int) % pixels, (x / size * pixels).astype(int) % pixels], -1.5, 2)
        p.blades(np.column_stack([x, y, np.maximum(z, .002)]).astype(np.float32), rng.uniform(0, 6.28, many), rng.uniform(1.2, 1.75, many), rng.uniform(-.3, .3, many), rng.uniform(.12, .42, many), np.full(many, .0045), STRAW * (1.0 + .04 * k) * np.exp(rng.normal(0, .2, (many, 1))), .1, fold=.0)
    return p


def bare(size=4.0, pixels=2048, seed=5, row=.125, clods=.03):
    p = Piece(size, pixels)
    soil(p, np.random.default_rng(seed), row, clods)
    return p


def closed(p):
    """How much of the sky the plants leave open to each spot, 0 to 1."""
    import cv2
    z, out = p.image()[1], np.ones((p.n, p.n), np.float32)
    for r in (.015, .04, .10, .22):
        k = int(r * p.n / p.size) | 1
        wide = cv2.blur(np.pad(z, k, "wrap"), (k, k))[k:-k, k:-k]
        out *= 1 - np.clip((wide - z) / (r * 2.6), 0, .75) * .72
    return out


def pictures(colour, z, normal, shade, size, pixels=1024):
    """Colour in sRGB, height (share of the highest), slope and shade as bytes, and the height in metres that 1 stands for."""
    import cv2
    n, top = len(z), max(float(np.percentile(z, 99.7)), 1e-3)
    # What is wider than an eighth of the piece would be recognised where it repeats; the ground's shader adds such differences itself.
    f = np.hypot(*np.meshgrid(*[np.fft.fftfreq(n, 4 / n)] * 2))
    keep = 1 - .85 * np.exp(-(f / 1.3) ** 4)
    keep[0, 0] = 1
    flat = lambda a: np.fft.ifft2(np.fft.fft2(a) * keep).real
    small = lambda a: cv2.resize(a.astype(np.float32), (pixels, pixels), interpolation=cv2.INTER_AREA)
    light = np.maximum(colour @ np.array([.3, .6, .1]), 1e-3)       # its light alone: evened out one by one, the colours would leave a cast
    c = small(colour * np.clip(flat(light) / light, 0, 3)[..., None])
    n = small(np.dstack([flat(normal[..., k]) for k in range(3)]))
    srgb = np.where(c < .0031308, 12.92 * c, 1.055 * np.clip(c, 1e-6, 1) ** (1 / 2.4) - .055)
    byte = lambda a: np.clip(np.round(a * 255), 0, 255).astype(np.uint8)
    # Row 0 of an image is its northern edge, y grows downwards in it as in Unreal.
    return byte(srgb), byte(small(np.clip(z / top, 0, 1))), byte(np.dstack([n[..., 0] * .5 + .5, n[..., 1] * .5 + .5, small(np.clip(flat(shade), 0, 1))])), top


def write(folder, name, images):
    """NAME_colour.jpg, NAME_height.jpg and NAME_shape.jpg (slope along x, along y, shade)."""
    from PIL import Image
    for kind, image in zip(("colour", "height", "shape"), images):
        Image.fromarray(image).save(f"{folder}/{name}_{kind}.jpg", quality=85 if kind == "height" else 90, subsampling=0)


def save(p, folder, name, pixels=1024):
    """Writes the three images of a piece. Returns the height in metres that 1 stands for."""
    colour, z, normal = p.image()
    *images, top = pictures(colour, z, normal, closed(p), p.size, pixels)
    write(folder, name, images)
    return top

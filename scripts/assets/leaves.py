"""Leaves, needles, flowers and fruit, drawn from the measures of each species, and the twigs that carry them.

A leaf is a picture with its tip up: light (1 is the mean), what is there, where its stalk begins, how long the blade is in
pixels, and how near each spot is to a vein. In autumn the veins stay green longest. No photo is needed for any of it."""
import numpy as np
from PIL import Image, ImageDraw
from scipy.ndimage import distance_transform_edt, gaussian_filter

UP = np.array([0, 0, 1.0])
HIGH = 300


def unit(v):
    return v / np.maximum(np.linalg.norm(v, axis=-1, keepdims=True), 1e-9)


# ---- one leaf ----

def outline(width, widest=.42, base=.6, tip=.9, teeth=None, lobes=None, heart=0.0, fine=400):
    """The right half of a blade, from its foot (0) to its tip (1). width: share of the length. teeth: how many, how deep; lobes: how many, how deep, how round."""
    t = np.linspace(0, 1, fine)
    half = np.where(t < widest, np.sin(np.pi / 2 * np.clip(t / widest, 0, 1)) ** base, np.cos(np.pi / 2 * np.clip((t - widest) / (1 - widest), 0, 1)) ** tip)
    if lobes:
        many, deep, round_ = lobes
        wave = (.5 - .5 * np.cos(2 * np.pi * (many * t ** .92 + .15))) ** round_
        half = half * (1 - deep * (1 - wave) * np.clip(t * 9, 0, 1) * np.clip((1 - t) * 7, 0, 1))
    if teeth:
        many, deep = teeth
        half = half * (1 - deep * ((many * t) % 1)) - deep * .15 * width * ((many * t) % 1)
    y = t - heart * np.sin(np.pi * np.clip(t / .22, 0, 1)) * (t < .22)
    return np.clip(half, 0, None) * width / 2, y


def blade(**shape):
    x, y = outline(**shape)
    return np.concatenate([np.column_stack([x, y]), np.column_stack([-x, y])[::-1]])


def turned(points, angle, at=(0, 0), size=1.0):
    c, s = np.cos(angle), np.sin(angle)
    return np.column_stack([points[:, 0] * c + points[:, 1] * s, -points[:, 0] * s + points[:, 1] * c]) * size + at


def parts_of(kind, **shape):
    """Polygons of a leaf, each with the line of its midrib: [(polygon, from, to)], and the lines of what carries them."""
    if kind == "simple":
        return [(blade(**shape), (0, 0), (0, 1))], []
    if kind == "hand":          # lobes that spread from one point: maple, plane, sweet gum, fig
        out = []
        for angle, long, one in shape["fingers"]:
            for side in ((-1, 1) if angle else (1,)):
                a = np.radians(angle) * side
                out.append((turned(blade(**one), a, size=long), (0, 0), (np.sin(a) * long, np.cos(a) * long)))
        return out, []
    if kind == "feather":       # leaflets along a rib: ash, walnut, robinia
        pairs, size, one, last = shape["pairs"], shape["size"], shape["leaflet"], shape.get("last", True)
        out = []
        for i in range(pairs):
            t = shape.get("free", .12) + (.93 - shape.get("free", .12)) * i / max(pairs - (0 if last else 1), 1)
            long = size * (1 - .35 * abs(2 * (i + .5) / pairs - 1) ** 1.6)
            for side in (-1, 1):
                a = side * np.radians(shape.get("angle", 62))
                foot = np.array([side * .012, t])
                out.append((turned(blade(**one), a, foot, long), foot, foot + long * np.array([np.sin(a), np.cos(a)])))
        if last:
            out.append((turned(blade(**one), 0, (0, .97), size), (0, .97), (0, .97 + size)))
        return out, [((0, 0), (0, .97))]
    if kind == "fan":           # leaflets from one point: horse chestnut
        out = []
        for angle, long in shape["fingers"]:
            for side in ((-1, 1) if angle else (1,)):
                a = np.radians(angle) * side
                out.append((turned(blade(**shape["leaflet"]), a, size=long), (0, 0), (np.sin(a) * long, np.cos(a) * long)))
        return out, []
    raise ValueError(kind)


def leaf(rng, kind="simple", stalk=.2, veins=8, slant=.75, gloss=.0, **shape):
    """A picture of one leaf. stalk: share of the length; veins: how many leave the midrib on each side; slant: how steeply."""
    polygons, ribs = parts_of(kind, **shape)
    points = np.concatenate([p for p, _, _ in polygons])
    low, high = points.min(0), points.max(0)
    low[1] = min(low[1], -stalk)
    long = high[1] - low[1]
    scale = HIGH / long
    wide = int(np.ceil((max(-low[0], high[0]) * 2 + .04) * scale)) | 1
    big = 3
    to = lambda p: [((x * scale + wide / 2) * big, (high[1] - y) * scale * big) for x, y in p]
    solid, light, near = np.zeros((HIGH, wide), bool), np.ones((HIGH, wide)), np.zeros((HIGH, wide))
    v, u = np.mgrid[0:HIGH, 0:wide]
    x, y = (u + .5 - wide / 2) / scale, high[1] - (v + .5) / scale
    for polygon, a, b in polygons:
        image = Image.new("L", (wide * big, HIGH * big))
        ImageDraw.Draw(image).polygon(to(polygon), fill=255)
        mask = np.asarray(image.resize((wide, HIGH), Image.BOX)) > 127
        a, b = np.array(a, float), np.array(b, float)
        size = np.linalg.norm(b - a)
        way = (b - a) / size
        s, t = ((x - a[0]) * way[1] - (y - a[1]) * way[0]) / size, ((x - a[0]) * way[0] + (y - a[1]) * way[1]) / size
        w = max(np.abs(turned(polygon - a, -np.arctan2(way[0], way[1])))[:, 0].max() / size, .02)
        rib = np.exp(-(s / .014) ** 2)
        gap = np.abs(((t - np.abs(s) * slant) * veins * 1.05) % 1 - .5) * 2  # 1 on a side vein
        thin = np.exp(-((1 - gap) / .16) ** 2) * (np.abs(s) < w)
        fresh = mask & ~solid
        own = 1 + .30 * rib + .16 * thin - .10 * np.clip(np.abs(s) / w, 0, 1) + .10 * np.sign(s) * rng.uniform(.4, 1)
        light[fresh] = (own * rng.uniform(.92, 1.08))[fresh]
        near[fresh] = np.clip(.55 * np.exp(-np.abs(s) / (.35 * w)) + .45 * gap ** 2, 0, 1)[fresh]
        solid |= mask
    for a, b in ribs + [((0, low[1]), (0, .01))]:
        line = (np.abs(x - a[0]) < .010) & (y > min(a[1], b[1])) & (y < max(a[1], b[1]))
        light[line & ~solid], near[line & ~solid] = 1.15, 1
        solid |= line
    blot = gaussian_filter(rng.normal(size=light.shape), 12)
    light = light * (1 + .09 * blot / blot.std()) * (1 + .03 * gaussian_filter(rng.normal(size=light.shape), 1) * 3)
    inside = distance_transform_edt(solid)
    light *= .90 + .10 * np.clip(inside / 4, 0, 1)
    foot = np.nonzero(solid[-6:].any(0))[0]
    return light, solid, foot.mean() if len(foot) else wide / 2, high[1] * scale, near


# ---- twigs ----

class Layer:
    """Points seen from above, the highest on each pixel."""

    def __init__(self, n, values):
        self.n, self.top, self.v = n, np.full(n * n, -np.inf, np.float32), np.zeros((n * n, values), np.float32)

    def put(self, x, y, z, v):
        ok = (x >= 4) & (x < self.n - 4) & (y >= 4) & (y < self.n)
        at, z, v = (y[ok] * self.n + x[ok]), z[ok].astype(np.float32), v[ok]
        up = z > self.top[at]
        at, z, v = at[up], z[up], v[up]
        order = np.argsort(z, kind="stable")
        self.top[at[order]], self.v[at[order]] = z[order], v[order]

    def solid(self):
        return np.isfinite(self.top)


class Twig:
    """A twig of `reach` metres seen from above; it begins below in the middle and points up in the picture.
    leaves: red green blue, number of the leaf, near a vein; bare: light of the wood; bloom: colour."""

    def __init__(self, rng, reach, cell, colour=(1, 1, 1)):
        self.rng, self.reach, self.fine, self.colour = rng, reach, 2 * cell, np.array(colour)
        self.scale = self.fine / (reach * 1.04)
        self.leaves, self.bare, self.bloom = Layer(self.fine, 5), Layer(self.fine, 1), Layer(self.fine, 3)
        self.lines = []
        self.deep = .215                 # how much each leaf above takes of the light
        self.under = ()                  # farther shadows, pixels

    def pixel(self, p):
        return ((p[:, 0] + self.reach * .52) * self.scale).astype(int), (self.fine - 1 - (p[:, 1] + self.reach * .01) * self.scale).astype(int)

    def shoot(self, at, heading, long, lift=0.0, thick=.0022, sway=.035):
        n = max(3, int(long / .010))
        angle = heading + np.cumsum(self.rng.normal(0, sway, n)) * .4
        line = np.array(at, float) + np.cumsum(np.column_stack([np.sin(angle), np.cos(angle), np.full(n, lift)]) * (long / n), 0)
        self.lines.append((line, angle, long, thick))
        drawn = np.vstack([np.array(at, float)[None], line])     # from the very place where it leaves the other
        angle_ = np.append(angle[:1], angle)
        fine = n * 14
        t = np.linspace(0, n - .001, fine)
        i = t.astype(int)
        q = drawn[i] + (drawn[np.minimum(i + 1, n)] - drawn[i]) * (t - i)[:, None]
        across = np.linspace(-1, 1, 9)
        side = np.column_stack([np.cos(angle_), -np.sin(angle_), np.zeros(n + 1)])[i]
        r = thick * (1 - .6 * t / n)
        p = (q[:, None] + side[:, None] * across[None, :, None] * r[:, None, None]).reshape(-1, 3)
        self.bare.put(*self.pixel(p), p[:, 2], np.tile((1.0 - .55 * np.abs(across + .2))[None] * 1.05, (fine, 1)).reshape(-1, 1))
        return line, angle

    def lay(self, layer, picture, at, heading, length, colour, number=0.0, tilt=.38, roll=.42, fold=.3, hang=.4):
        """One leaf (or petal) at a place. The stalk begins there."""
        rng = self.rng
        light, solid, foot, long, near = picture
        size = length / long
        h, w = solid.shape
        y, x = np.nonzero(solid)
        need = size * self.scale
        if need > .8:  # no holes between the points
            k = int(np.ceil(need * 1.4))
            o = (np.arange(k) + .5) / k - .5
            y, x = [(v[:, None] + g.ravel()).ravel() for v, g in zip((y, x), np.meshgrid(o, o, indexing="ij"))]
        elif need < .3:
            keep = rng.random(len(y)) < max(6 * need * need, .02)
            y, x = y[keep], x[keep]
        u, t = (x - foot) * size, (h - y) * size
        u0 = u
        z = np.abs(u) * rng.uniform(.05, fold) - rng.uniform(.1, hang) * t ** 2 / max(length, 1e-6)
        tilt, roll = rng.normal(0, tilt), rng.normal(0, roll)
        t, z = t * np.cos(tilt) - z * np.sin(tilt), t * np.sin(tilt) + z * np.cos(tilt)
        u, z = u * np.cos(roll) - z * np.sin(roll), u * np.sin(roll) + z * np.cos(roll)
        c, d = np.cos(heading), np.sin(heading)
        p = np.asarray(at) + np.column_stack([u * c + t * d, -u * d + t * c, z + .004])
        yi, xi = np.clip(np.round(y).astype(int), 0, h - 1), np.clip(np.round(x).astype(int), 0, w - 1)
        own = (.80 + .40 * np.clip(np.sin(tilt + .5) * np.cos(roll), -.4, 1)) * np.exp(rng.uniform(-.75, .42))
        shade = light[yi, xi] * own * (1 + rng.choice([-1, 1]) * rng.uniform(.05, .20) * np.sign(u0))
        rgb = shade[:, None] * np.array(colour)
        layer.put(*self.pixel(p), p[:, 2], np.column_stack([rgb, np.full(len(p), number), near[yi, xi]])[:, :layer.v.shape[1]])

    def ball(self, layer, at, radius, colour, number=.5):
        """A fruit or a cone, lit from above."""
        k = max(int(radius * self.scale * 3), 5)
        g = np.linspace(-1, 1, k)
        x, y = [v.ravel() for v in np.meshgrid(g, g)]
        ok = x * x + y * y < 1
        x, y = x[ok], y[ok]
        z = np.sqrt(1 - x * x - y * y)
        light = .45 + .6 * z + .35 * np.clip(z * .8 + .4 * y - .3 * x, 0, 1) ** 8
        p = np.asarray(at) + np.column_stack([x, y, z]) * radius
        layer.put(*self.pixel(p), p[:, 2], np.column_stack([light[:, None] * np.array(colour), np.full(len(x), number), np.zeros(len(x))])[:, :layer.v.shape[1]])

    def needles(self, line, long, many, forward=.6, flat=0.0, from_=0.0, wide=.0009, tone=(1, 1), curl=0.0, bunch=1, foot_=.72, tip=1.12, star=False, vary=.18):
        """many needles on a metre of a shoot. forward: how much they lean to its tip; flat: 0 all around, 1 in two rows; bunch: how many sit together;
        foot_, tip: light at both ends of a needle;
        star: a rosette on a shoot that points to the eye; vary: how unlike in light one needle is to the next."""
        rng, n = self.rng, len(line)
        length = np.linalg.norm(np.diff(line, axis=0), axis=1).sum()
        count = max(3, int(length * (1 - from_) * many / bunch))
        t = np.sort(rng.uniform(from_ * (n - 1), n - 1.001, count)).repeat(bunch)
        count *= bunch
        i = t.astype(int)
        foot = line[i] + (line[i + 1] - line[i]) * (t - i)[:, None]
        way = unit(line[i + 1] - line[i])
        angle = rng.uniform(0, 2 * np.pi, count)
        side = np.column_stack([way[:, 1], -way[:, 0], np.zeros(count)])
        out = side * np.cos(angle)[:, None] + UP * ((1 - flat) * np.sin(angle) * .8 + .1)[:, None]
        if star:
            out = np.column_stack([np.cos(angle), np.sin(angle), rng.uniform(0, .7, count)])
        if flat:
            out = unit(out + side * np.sign(np.cos(angle))[:, None] * flat)
        own = long * rng.uniform(.75, 1.1, count) * np.clip((n - t) / 4 + .5, .55, 1)
        needle = unit(out + way * (forward * rng.uniform(.6, 1.4, count))[:, None]) * own[:, None]
        steps = max(6, int(long * self.scale * 1.3))
        along, across = [v.ravel() for v in np.meshgrid(np.linspace(0, 1, steps), np.linspace(-1, 1, max(3, int(2 * wide * self.scale * 1.6))))]
        flat_ = unit(np.cross(needle, UP))
        p = foot[:, None] + needle[:, None] * along[None, :, None] + flat_[:, None] * (across * (1 - along ** 4) * wide)[None, :, None]
        p[..., 2] -= curl * long * along ** 2
        bright = np.exp(rng.normal(0, vary, count)) * (tone[0] + (tone[1] - tone[0]) * t / n)
        light = bright[:, None] * (foot_ + (tip - foot_) * along)[None] * (1 - .25 * np.abs(across))[None]
        p = p.reshape(-1, 3)
        self.leaves.put(*self.pixel(p), p[:, 2], np.column_stack([light.reshape(-1, 1) * self.colour, np.zeros((len(p), 2))]))

    def pictures(self, cell):
        """rgb and cover of leaves and wood, number, vein, light and cover of the wood alone, colour and cover of the flowers."""
        n, two = self.fine, lambda v: v.reshape(cell, 2, cell, 2, -1)
        green, wood, flower = self.leaves.solid(), self.bare.solid(), self.bloom.solid()
        front = green & (self.leaves.top >= np.where(wood, self.bare.top, -np.inf) - .003)
        rgb = np.where(front[:, None], self.leaves.v[:, :3], self.bare.v * np.array(WOOD))
        solid = green | wood
        # Leaves throw shadows on those below them.
        deep = np.where(solid, np.maximum(self.leaves.top, self.bare.top), -1).reshape(n, n)
        shadow = np.zeros((n, n))
        for k in (4, 9, 15, 22, *self.under):
            shadow += np.clip((np.roll(deep, (k, k // 2), (0, 1)) - deep - .004) / .012, 0, 1)
        rgb = rgb * np.maximum(1 - self.deep * np.clip(shadow, 0, 4), .10).ravel()[:, None]
        mean = lambda v, w: (two(v * w[:, None]).sum((1, 3))) / np.maximum(two(w.astype(float)).sum((1, 3)), 1e-3)
        cover = lambda w: two(w.astype(float)).mean((1, 3))[..., 0]
        # The number of a leaf must not be mixed with that of the next one.
        ids = np.where(front, self.leaves.v[:, 3], 0).reshape(n, n)[::2, ::2]
        return dict(rgb=mean(rgb, solid), a=cover(solid), id=ids, vein=mean(self.leaves.v[:, 4:5], front)[..., 0],
                    wood=mean(self.bare.v, wood)[..., 0], wood_a=cover(wood), bloom=mean(self.bloom.v, flower), bloom_a=cover(flower))


WOOD = (.075, .058, .036)
FLOWER = dict(rose=dict(petals=5, wide=.85, notch=.12), judas=dict(petals=4, wide=.55, notch=0), plain=dict(petals=5, wide=.7, notch=0))


def flower(petals=5, wide=.85, notch=.1):
    """A flower from above, like a leaf picture but centred."""
    n = 120
    v, u = np.mgrid[0:n, 0:n] / (n - 1) * 2 - 1
    r, a = np.hypot(u, v), np.arctan2(u, v)
    turn = np.abs((a / (2 * np.pi) * petals) % 1 - .5) * 2      # 1 between two petals
    edge = (1 - (1 - wide) * turn - .55 * turn ** 4) * (1 - notch * np.exp(-(turn / .2) ** 2))
    solid = r < edge
    light = .92 + .22 * r - .35 * np.exp(-(r / .16) ** 2) - .12 * turn
    return light, solid, n / 2, n * .5, np.zeros((n, n))


def spray(rng, s, scans, cell, reach):
    """A twig of species s with what grows on it. See trees.SPECIES for the numbers."""
    twig = Twig(rng, reach, cell, s["colour"])
    kind = s.get("needle", {}).get("kind")
    if kind:
        n = s["needle"]
        long = n["long"]
        start = np.zeros(3)
        if kind == "pine":      # needles stand in brushes at the ends of few stout shoots
            line, angle = twig.shoot(start, rng.normal(0, .05), reach * (.93 - long * .9 / reach), 0, .0045)
            ends = [(line, .85 * n["brush"])]
            v = rng.choice([-1, 1])
            for t in np.linspace(.16, .88, n.get("shoots", 5)):
                i = int(t * len(line))
                own = min(reach * (.52 - .30 * t), reach * .52 - long * .75) * rng.uniform(.75, 1.1)
                side, turn = twig.shoot(line[i], angle[i] + v * rng.normal(.85, .12), max(own, .06), rng.normal(.10, .12), .0035)[:2]
                ends.append((side, .85 * n["brush"]))
                for w in np.arange(.40, .85, max(.34, .15 / max(own, .06))):     # and theirs, each with its own brush
                    j = int(w * len(side))
                    ends.append((twig.shoot(side[j], turn[j] + rng.choice([-1, 1]) * rng.normal(.8, .15), max(own * .42 * rng.uniform(.7, 1.2), .04), rng.normal(.10, .15), .0025)[0], n["brush"] * .65))
                v = -v
            for one, brush in ends:
                length = np.linalg.norm(one[-1] - one[0])
                twig.needles(one, long, n["many"], n.get("forward", .8), from_=max(0, 1 - brush / max(length, .01)), wide=n.get("wide", .0007), curl=n.get("curl", .25), bunch=2, foot_=.22, tip=1.45)  # dark where they meet: from afar each brush still is one
        elif kind == "cedar":   # tufts on short shoots along flat branches
            shoots = [twig.shoot(start, rng.normal(0, .04), reach * .92, 0, .0035)[:2]]
            # Unequal ones with sky between them: a full and even fan looks from afar like one leaf as long as an arm.
            u = rng.choice([-1, 1])
            for t in np.arange(.07, .93, .072):
                line, angle = shoots[0]
                i = int(t * len(line))
                own = min(reach * (.50 - .30 * t), reach * .46) * np.clip(np.exp(rng.normal(-.25, .45)), .25, 1.15)
                side, turn = twig.shoot(line[i], angle[i] + u * rng.normal(.95, .20), own, rng.normal(0, .12), .002)[:2]
                shoots.append((side, turn))
                for w in (.42, .70) if own > .16 else ():
                    j = int(w * len(side))
                    shoots.append(twig.shoot(side[j], turn[j] + rng.choice([-1, 1]) * rng.normal(.85, .2), own * rng.uniform(.25, .5), rng.normal(0, .1), .0016)[:2])
                u = -u if rng.random() < .8 else u
            for line, angle in shoots:
                length = np.linalg.norm(np.diff(line, axis=0), axis=1).sum()
                for t in np.arange(.02, length, .014):
                    i = min(int(t / length * len(line)), len(line) - 1)
                    short = np.array([line[i] + UP * .0004 * k + [0, .0003 * k, 0] for k in range(4)])
                    twig.needles(short, long, 30 / .0012, .05, wide=.0012, star=True, foot_=.45, tip=1.3)
        elif kind == "scale":   # leaves like scales lie on twigs that branch again and again
            def cord(at, heading, own, level):
                line, angle = twig.shoot(at, heading, own, rng.normal(.02, .10), .0012, .05)
                twig.needles(line, n["long"], n["many"], 2.2, wide=.0008)
                if level:
                    side = rng.choice([-1, 1])
                    for t in np.arange(.10, .95, n["gap"] / own if own > .02 else 1):
                        i = int(t * len(line))
                        cord(line[i], angle[i] + side * rng.normal(.62, .12), own * (.62 - .42 * t) * rng.uniform(.7, 1.15), level - 1)
                        side = -side
            for v in (-1, 0, 1):
                cord(start, rng.normal(.30 * v, .05), reach * (.92 if not v else .72), 2)
        else:                   # spruce, fir, yew: along all twigs
            flat = 1.0 if kind == "fir" else 0.0
            lean, long = 1.25 if flat else .5, long * (.80 if flat else 1)
            # Dark where they stand on the shoot, light at their ends, no two alike: as one even green a twig looks near by like the lobed leaf of an oak.
            own_ = dict(wide=n.get("wide", .0009) * (.72 if flat else .85), foot_=.22 if flat else .34, tip=1.55, vary=.42 if flat else .34)
            many, twig.deep, twig.under = n["many"] * .72, .32 if flat else .24, (34, 52)
            # Nearly all needles are thinner than a pixel from some metres on. What one sees of a bough then are its shoots, each in its own light, and the dark between them.
            def tones(low, high):
                k = np.exp(rng.normal(0, .55 if flat else .38))
                return low * k, high * k
            line, angle = twig.shoot(start, rng.normal(0, .04), reach * .90, 0, .0032)
            twig.needles(line, long, many, lean, flat, **own_, tone=(.40 if flat else .60, 1.25))
            for t in np.arange(.06, .93, .105 if flat else .095):
                i = int(t * len(line))
                for u in (-1, 1):
                    own = reach * (.47 - .36 * t) * rng.uniform(.55, 1.12)
                    side, turn = twig.shoot(line[i], angle[i] + u * rng.normal(.82, .09), own, rng.normal(-.05, .10), .0018)
                    twig.needles(side, long, many * .85, lean, flat, **own_, tone=tones(.30 if flat else .45, 1.75))
                    for w in (np.arange(.28, .85, .22) if flat else np.arange(.25, .8, .2)) if own > .11 else ():
                        j = int(w * len(side))
                        for q in (-1, 1):
                            last, _ = twig.shoot(side[j], turn[j] + q * rng.normal(.8, .1), own * .40 * (1.1 - w), rng.normal(0, .08), .0014)
                            twig.needles(last, long * .95, many, lean, flat, **own_, tone=tones(.60, 1.60))
        for _ in range(rng.poisson(s.get("cones", (0,))[0])):
            line, *_ = twig.lines[rng.integers(min(len(twig.lines), 8))]
            for k in range(6):
                at = line[int(len(line) * .7)] + np.array([0, .3 * s["cones"][1] * (k - 3) * .5, .012])
                twig.ball(twig.leaves, at, s["cones"][1] * (.52 - .05 * abs(k - 2)), np.array(s["cones"][2]) * (.5 if s["cones"][1] > .02 else 1))
        return twig.pictures(cell)

    length, paired = s["size"], s.get("paired", False)
    gap = s.get("gap", 1.9 if paired else .50) * length
    spread, dense = s.get("spread", .95), s.get("dense", 1.0)
    spots, nodes = [], []

    def shoot(at, heading, long, lift, thick=.0016):
        line, angle = twig.shoot(at, heading, long, lift, thick)
        side, where = rng.choice([-1, 1]), (.16 if s.get("weep", 0) <= .8 else .03) * long
        n = len(line)
        while where < long:
            i = min(int(where / long * n), n - 1)
            nodes.append((line[i], angle[i]))
            for v in ((-1, 1) if paired else (side,)):
                spots.append((line[i], angle[i] + v * rng.normal(spread, .22) * (1.15 - .55 * where / long)))
            side, where = -side, where + gap * rng.uniform(.75, 1.25) / dense
        spots.append((line[-1], angle[-1] + rng.normal(0, .15)))
        return line, angle

    hanging = s.get("weep", 0) > .8
    if hanging:     # some thin shoots side by side in the middle half of the picture; the crown hangs it upside down
        main, angle = shoot(np.zeros(3), 0, reach * .95 - .6 * length, 0, .0016)
        for x in np.linspace(-.19, .19, s.get("shoots", 7)):
            shoot(np.array([(x + rng.normal(0, .015)) * reach, 0, rng.normal(0, .01)]), rng.normal(0, .025), reach * rng.uniform(.62, .98) - .6 * length, 0, .0013)
    else:
        main, angle = shoot(np.zeros(3), rng.normal(0, .05), reach * .95 - .6 * length, 0, .0030)
    v = rng.choice([-1, 1])
    for t in np.arange(.10, .84, s.get("twigs", .105 if not paired else .16)) if not hanging else ():
        i = int(t * len(main))
        for u in ((-1, 1) if paired else (v,)):
            own = min(reach * (.50 - .34 * t), reach * .5 - .45 * length) * rng.uniform(.75, 1.1)
            if own > .03:
                shoot(main[i], angle[i] + u * rng.normal(.80, .10), own, rng.normal(0, .14))
        v = -v
    if "fall" in s and not hanging:     # in winter one sees how much finer a twig goes on; its leaves stand where they stood
        twig.rng, own_rng = np.random.default_rng(len(twig.lines) * 1000 + int(1e6 * abs(main[-1][0])) % 1000), rng
        for line, angle, long, _ in list(twig.lines):
            side = twig.rng.choice([-1, 1])
            for w in np.arange(.14, .97, .038 / long):
                j = int(w * len(line))
                own = min(.62 * long, .30 * reach) * (1.05 - w) ** .7 * twig.rng.uniform(.35, 1)
                if own > .012:
                    small, turn = twig.shoot(line[j], angle[j] + side * twig.rng.normal(.85, .18), own, twig.rng.normal(.05, .16), .0012, .09)
                    if own > .07:
                        k = len(small) // 2
                        twig.shoot(small[k], turn[k] - side * twig.rng.normal(.8, .2), own * .4, 0, .0010, .09)
                side = -side
        twig.rng = own_rng
    if s.get("keep", 1) < 1:
        spots = [one for one in spots if rng.random() < s["keep"]]
    colour, under = np.array(s["colour"]), s.get("under")
    number = rng.permutation(len(spots)) / max(len(spots) - 1, 1) * .96 + .04
    for (at, heading), one in zip(spots, number):
        own = colour * np.array([rng.normal(1, .07), 1, rng.normal(1, .06)])
        if under and rng.random() < under[1]:
            own = np.array(under[0])
        twig.lay(twig.leaves, scans[rng.integers(len(scans))], at, heading, length * np.clip(rng.normal(1, .15), .6, 1.35), own, one,
                 s.get("tilt", .38), s.get("roll", .42), hang=s.get("hang", .6))
    for _ in range(rng.poisson(s["fruit"][0]) if "fruit" in s else 0):
        at, _ = nodes[rng.integers(len(nodes))]
        for _ in range(s["fruit"][3] if len(s["fruit"]) > 3 else 1):
            twig.ball(twig.leaves, at + rng.normal(0, s["fruit"][1] * (.9 if len(s["fruit"]) > 3 else .2), 3) + UP * .02, s["fruit"][1] * rng.uniform(.85, 1.1), s["fruit"][2], 1.0)
    if "bloom" in s:
        b = s["bloom"]
        petals = flower(**FLOWER[b.get("form", "rose")])
        places = nodes if b.get("along") else spots
        for at, heading in places:
            if rng.random() > b["share"]:
                continue
            many = rng.poisson(b["many"]) + 1
            for k in range(many):
                if "spike" in b:   # upright candles or hanging chains
                    t = (k + rng.random()) / many
                    go = at + np.array([np.sin(heading), np.cos(heading), 0]) * b["spike"] * t * .9
                    where = go + rng.normal(0, b["spike"] * .13 * (1.05 - t), 3)
                else:
                    where = at + rng.normal(0, b["size"] * (.55 + .16 * many ** .5), 3) * [1, 1, .6]
                tone = np.array(b["colour"]) * rng.uniform(.82, 1.1)
                twig.lay(twig.bloom, petals, where + UP * .012, rng.uniform(0, 6.28), b["size"] * .5 * rng.uniform(.8, 1.15), tone, 0, .5, .5, .1, .1)
    return twig.pictures(cell)

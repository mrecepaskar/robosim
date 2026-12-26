"""Parts that many aircraft share, in millimetres: x forwards, y left, z up. A `Craft` gathers them by what they are made of."""
import numpy as np

from aeroplane import plate, rod, round_part, skin
from build import lathe
from gltf import Part, merge
from shapes import loft

UP, OUT = np.array([0, 0, 1.0]), np.array([1.0, 0, 0])

# What things are made of: colour, roughness, how metallic, a finish for the painter (docs/models.md).
LOOKS = {
    "white": ((.82, .82, .80), .28, 0, None), "gloss_white": ((.86, .86, .85), .16, 0, "paint"), "grey": ((.33, .34, .35), .45, 0, None), "light_grey": ((.55, .56, .57), .42, 0, None),
    "dark": ((.045, .047, .05), .5, 0, None), "graphite": ((.085, .09, .095), .48, 0, None), "black": ((.012, .012, .013), .45, 0, None), "rubber": ((.02, .02, .02), .9, 0, None),
    "carbon": ((.028, .029, .031), .32, 0, None), "metal": ((.62, .63, .65), .32, 1, None), "dark_metal": ((.12, .12, .13), .38, .9, None), "brass": ((.72, .52, .22), .3, 1, None),
    "copper": ((.72, .33, .15), .35, 1, None), "red": ((.55, .02, .02), .35, 0, None), "orange": ((.85, .23, .02), .4, 0, None), "yellow": ((.85, .58, .03), .4, 0, None), "blue": ((.03, .12, .42), .35, 0, None),
    "green": ((.05, .28, .09), .45, 0, None), "board": ((.012, .06, .035), .4, 0, None), "black_board": ((.015, .016, .018), .35, 0, None), "gold": ((.83, .62, .25), .25, 1, None),
    "glass": ((.01, .012, .016), .04, 0, None), "foam": ((.80, .80, .78), .85, 0, None), "foam_grey": ((.20, .21, .22), .85, 0, None), "sky": ((.30, .36, .42), .5, 0, None), "tan": ((.45, .38, .27), .5, 0, None),
    "prop": ((.05, .052, .055), .4, 0, None), "prop_grey": ((.24, .245, .25), .42, 0, None), "tank": ((.72, .74, .72), .35, 0, None), "purple": ((.23, .04, .38), .35, 0, None),
    "red_light": ((.9, .02, .01), .3, 0, None), "green_light": ((.01, .8, .05), .3, 0, None), "white_light": ((.95, .95, .9), .3, 0, None),
}
GLOW = {"red_light": "1 0.05 0.02 9000 1", "green_light": "0.05 1 0.15 7000 1", "white_light": "1 0.96 0.9 9000 1"}


def turned_to(part, axis, at=(0, 0, 0), roll=0.0):
    """What was made along z, turned so that z points along `axis`, and put there."""
    w = np.array(axis, float) / np.linalg.norm(axis)
    u = np.cross(UP, w) if abs(w[2]) < .999 else np.array([1.0, 0, 0])
    u /= np.linalg.norm(u)
    v = np.cross(w, u)
    c, s = np.cos(roll), np.sin(roll)
    r = np.column_stack([c * u + s * v, -s * u + c * v, w])
    return Part("", part.p @ r.T + np.array(at, float), part.n @ r.T, part.uv, part.index)


def mirrored(part):
    """The same on the other side (y to -y)."""
    f = np.array([1, -1, 1.0])
    return Part("", part.p * f, part.n * f, part.uv, part.index[:, ::-1])


def scaled(part, k):
    k = np.broadcast_to(np.array(k, float), 3)
    n = part.n / k
    return Part("", part.p * k, n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12), part.uv, part.index if k.prod() > 0 else part.index[:, ::-1])


def oval(half_width, low, high, power=2.4, count=36, below=None):
    """A ring in y and z between two heights: 2 is an ellipse, 8 nearly a box. `below`: another power for the lower half."""
    a = np.linspace(0, 2 * np.pi, count + 1)[:-1]
    c, s = np.cos(a), np.sin(a)
    q = np.where(s >= 0, power, below or power)
    return np.column_stack([half_width * np.sign(c) * np.abs(c) ** (2 / q), (low + high) / 2 + (high - low) / 2 * np.sign(s) * np.abs(s) ** (2 / q)])


def body(stations, count=36):
    """A skin along x through ovals: (x, half width, low, high, power[, power below])."""
    return loft([np.column_stack([np.full(count, st[0]), oval(*st[1:5], count=count, below=st[5] if len(st) > 5 else None)]) for st in stations])


def smooth_stations(stations, count=40):
    """More ovals in between, along soft curves."""
    s = np.array([list(st) + [st[4]] * (6 - len(st)) for st in stations], float)
    t = np.concatenate([[0], np.cumsum(np.maximum(np.linalg.norm(np.diff(s[:, :4], axis=0), axis=1), 1e-6))])
    at = np.unique(np.concatenate([t, np.linspace(0, t[-1], count)]))
    slope = np.zeros_like(s)
    d = np.diff(s, axis=0) / np.diff(t)[:, None]
    slope[0], slope[-1] = d[0], d[-1]
    if len(s) > 2:  # no overshoot
        flat = d[:-1] * d[1:] <= 0
        slope[1:-1] = np.where(flat, 0, 2 * d[:-1] * d[1:] / np.where(flat, 1, d[:-1] + d[1:]))
    i = np.clip(np.searchsorted(t, at, "right") - 1, 0, len(t) - 2)
    h = (t[i + 1] - t[i])[:, None]
    u = ((at - t[i])[:, None]) / h
    return [tuple(v) for v in (2 * u ** 3 - 3 * u ** 2 + 1) * s[i] + (u ** 3 - 2 * u ** 2 + u) * h * slope[i] + (3 * u ** 2 - 2 * u ** 3) * s[i + 1] + (u ** 3 - u ** 2) * h * slope[i + 1]]


def pill(centre, size, power=6, edge=None, axis="x"):
    """A box with soft edges."""
    a, b, c = np.array(size, float) / 2
    e = min(edge if edge is not None else min(a, b, c) * .35, a)
    rows = [(x, k) for x, k in ((-a, 1 - e / min(b, c)), (-a + .3 * e, 1 - .3 * e / min(b, c)), (-a + e, 1), (a - e, 1), (a - .3 * e, 1 - .3 * e / min(b, c)), (a, 1 - e / min(b, c)))]
    q = loft([np.column_stack([np.full(28, x), oval(b * k + (1 - k) * 0, -c * k, c * k, power, 28)]) for x, k in rows])
    order = {"x": [0, 1, 2], "y": [1, 0, 2], "z": [2, 1, 0]}[axis]
    flip = -1 if axis != "x" else 1
    q = Part("", q.p[:, order], q.n[:, order], q.uv, q.index[:, ::flip])
    return q.moved(centre)


def arm(points, sizes, power=2.6, count=20):
    """A limb through points with (width, height) at each; its width lies flat."""
    p = np.array(points, float)
    along = np.gradient(p, axis=0)
    rings = []
    for q, d, (w, h) in zip(p, along, sizes):
        d = d / np.linalg.norm(d)
        side = np.cross(UP, d) if abs(d[2]) < .97 else np.array([0, 1.0, 0])
        side /= np.linalg.norm(side)
        top = np.cross(d, side)
        o = oval(w / 2, -h / 2, h / 2, power, count)
        rings.append(q + o[:, :1] * side + o[:, 1:] * top)
    return loft(rings)


def tube(a, b, radius, sides=20):
    return rod(a, b, radius, sides)


def turned(profile, at=(0, 0, 0), axis=UP, sides=32, roll=0.0):
    """A turned part: (radius, height) from the bottom up, on the outside."""
    return [turned_to(q, axis, at, roll) for q in lathe(profile, 1, sides)]


def section(chord, thick=.1, camber=.04, count=11):
    """An airfoil: x from the leading edge back, z up."""
    t = (1 - np.cos(np.linspace(0, np.pi, count))) / 2
    half = 5 * thick * (.2969 * np.sqrt(t) - .126 * t - .3516 * t ** 2 + .2843 * t ** 3 - .1036 * t ** 4)
    mean = np.where(t < .4, camber / .16 * (.8 * t - t ** 2), camber / .36 * (.2 + .8 * t - t ** 2))
    return np.concatenate([np.column_stack([t, mean + half])[::-1], np.column_stack([t, mean - half])[1:]]) * chord


def propeller(diameter, pitch, blades=2, chord=.1, hub=.10, turn=1, shape="slim", swept=.0, thick=None):
    """Blades that turn about z, counter-clockwise from above with turn = 1; `chord` is the widest one as a share of the diameter."""
    shapes = {"slim": ([0, .12, .3, .5, .75, .92, 1], [.45, .62, 1, .92, .66, .45, .16]), "wide": ([0, .15, .35, .6, .85, .96, 1], [.6, .8, 1, .97, .82, .62, .25]),
              "racing": ([0, .15, .4, .7, .9, 1], [.55, .8, 1, .95, .8, .5])}
    at, wide = shapes[shape]
    rows = []
    for r in np.concatenate([np.linspace(hub, .9, 15), [.94, .97, .99, 1.0]]):
        c = np.interp(r, at, wide) * chord * diameter
        beta = np.arctan(pitch / (np.pi * r * diameter)) if r > .05 else .8
        beta = min(beta, .75)
        o = section(c, thick or np.interp(r, [hub, .35, 1], [.2, .11, .08]))
        o = o - [c * .35, 0]
        x = -o[:, 0] * np.cos(beta) - o[:, 1] * np.sin(beta)  # the leading edge goes to where it turns
        z = -o[:, 0] * np.sin(beta) + o[:, 1] * np.cos(beta)
        back = -swept * diameter * max(r - .6, 0) ** 2
        rows.append(np.column_stack([np.full(len(o), r * diameter / 2), x + back, z]))
    one = loft(rows)
    out = [one.moved(turn=2 * np.pi * i / blades) for i in range(blades)]
    return out if turn > 0 else [mirrored(q) for q in out]


def motor(craft, at, radius, height, axis=UP, bell="dark_metal", base="black", arms=12, shaft=True):
    """An outrunner that stands at `at`: a base, coils, and a bell with slots of air above them. The bell is returned apart, for the part that turns."""
    r, h = radius, height
    craft.add(base, turned([(0, 0), (r * .92, 0), (r * .92, h * .14), (r * .45, h * .2), (0, h * .2)], at, axis, 28))
    craft.add("dark_metal", turned([(r * .5, h * .18), (r * .5, h * .72)], at, axis, 20))
    for i in range(arms):
        a = 2 * np.pi * i / arms
        craft.add("copper", turned_to(pill((r * .68 * np.cos(a), r * .68 * np.sin(a), h * .42), (r * .3, r * .26, h * .42), 3).moved(), axis, at))
    top = [(r, h * .22), (r, h * .78), (r * .92, h * .88), (r * .4, h * .96), (r * .3, h), (0, h)]
    inside = [(r * .9, h * .8), (r * .9, h * .22), (r, h * .22)]
    if shaft:
        top = top[:-1] + [(r * .12, h), (r * .12, h * 1.35), (0, h * 1.35)]
    craft.add(bell, turned(inside + top[1:], at, axis, 32))


def lens(craft, at, radius, axis=OUT, depth=.5, ring="dark_metal", glass="glass"):
    """A lens that looks along `axis`, with its glass a little inside."""
    r, d = radius, radius * depth
    craft.add(ring, turned([(r, -d), (r, d * .9), (r * .93, d), (r * .84, d), (r * .8, d * .35), (r * .62, d * .1)], at, axis, 28))
    craft.add(glass, turned([(r * .8, d * .36), (r * .55, d * .55), (r * .25, d * .66), (0, d * .68)], at, axis, 24))


class Craft:
    def __init__(self):
        self.groups = {}

    def add(self, look, parts):
        self.groups.setdefault(look, []).extend([parts] if isinstance(parts, Part) else parts)

    def both(self, look, parts):
        """On the left as given, and on the right."""
        parts = [parts] if isinstance(parts, Part) else list(parts)
        self.add(look, parts + [mirrored(q) for q in parts])

    def points(self):
        return np.concatenate([q.p for g in self.groups.values() for q in g])

    def visuals(self, frame, prefix="", about=None):
        """Writes a mesh for each look and gives their SDF. `frame`: aeroplane.Frame."""
        out = []
        for look, parts in self.groups.items():
            colour, rough, metal, finish = LOOKS[look]
            name = prefix + look
            out.append(frame.visual(name, [merge(parts)], about, colour, rough, metal, finish))
            if look in GLOW:
                (frame.folder / "meshes" / f"{name}.obj.glow").write_text(GLOW[look] + "\n")
        return out

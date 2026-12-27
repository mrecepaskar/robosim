"""Streets of the library: pieces of road that fit together, lamps, signs, fences, and what stands on a pavement.

Pieces of road join at the middle of the carriageway; it is 7 m wide with 2 m of pavement on both sides, its top 3 cm above the ground."""
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from gltf import Part, merge
from kit import Kit, arc, ball, beam, box, cone, face, flat, path, picture_face, poster, prism, rounded, tilted, turned

THINGS = {}
TOP, WALK, HALF, SIDE = .03, .15, 3.5, 2.0  # heights of road and pavement; half the road, width of a pavement
BOLD = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"


def thing(f):
    THINGS[f.__name__] = f
    return f


def named(name, **more):
    def keep(f):
        THINGS[name] = lambda: f(name, **more)
        return f
    return keep


# ---- roads ----

def ahead(points):
    p = np.array(points, float)
    d = np.gradient(p, axis=0) if len(p) > 2 else np.tile(p[1] - p[0], (2, 1))
    d /= np.linalg.norm(d, axis=1)[:, None]
    return p, d, np.append(0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1)))


def ribbon(points, a, b, shift=0.0):
    """The surface between two lines beside a path: (metres to the left, height) each; seen from above when a is the right one."""
    p, d, along = ahead(points)
    left = np.column_stack([-d[:, 1], d[:, 0]])
    rows = [np.column_stack([p + left * off, np.full(len(p), z)]) for off, z in (a, b)]
    across = np.hypot(b[0] - a[0], b[1] - a[1])
    n = np.column_stack([left * -(b[1] - a[1]), np.full(len(p), b[0] - a[0])]) / across
    m = len(p)
    i = np.arange(m - 1)
    return Part("", np.concatenate(rows), np.concatenate([n, n]), np.concatenate([np.column_stack([along, np.full(m, -a[0] - shift)]), np.column_stack([along, np.full(m, -a[0] - across - shift)])]),
                np.concatenate([np.stack([i, i + 1, i + m + 1], 1), np.stack([i, i + m + 1, i + m], 1)]))


def pavement(k, points, side, wide=SIDE, solid=True):
    """Curb and pavement beside a line, which is the edge of the road; side: 1 left, -1 right."""
    s = side
    order = lambda a, b: (a, b) if s > 0 else (b, a)
    k.add("curb", ribbon(points, *order((0, TOP - .05), (s * .001, WALK))), ribbon(points, *order((0, WALK), (s * .14, WALK))))
    k.add("paving", ribbon(points, *order((s * .14, WALK), (s * wide, WALK))), ribbon(points, *order((s * wide, WALK), (s * (wide + .001), -.3))))
    if solid:
        blocks(k, points, s * wide / 2, wide, WALK)


def blocks(k, points, off, wide, top, longest=3.0):
    p, d, along = ahead(points)
    n = max(1, len(p) - 1 if len(p) > 2 else 1)
    for a, b in zip(p[:-1], p[1:]):
        t = (b - a) / np.linalg.norm(b - a)
        m, long = (a + b) / 2 + np.array([-t[1], t[0]]) * off, np.linalg.norm(b - a) * (1.0 if n == 1 else 1.15)
        k.solids.append(f"<pose>{m[0]:.3f} {m[1]:.3f} {top - .15:.3f} 0 0 {np.arctan2(t[1], t[0]):.4f}</pose><geometry><box><size>{long:.3f} {wide:.3f} .3</size></box></geometry>")


def stripe(k, points, off, wide=.12, colour="line_white", dash=None, gap=None, start=0.0):
    p, d, along = ahead(points)
    at = lambda s: np.array([np.interp(s, along, p[:, 0]), np.interp(s, along, p[:, 1])])
    spans = [(0, along[-1])] if not dash else [(s, min(s + dash, along[-1])) for s in np.arange(start, along[-1] - .05, dash + gap)]
    for a, b in spans:
        q = [at(s) for s in np.linspace(a, b, max(2, int(np.ceil((b - a) / 1.0)) + 1 if len(p) > 2 else 2))]
        if len(p) > 2:  # the middle line decides where the stripes beside a bend point to
            t = np.array([(np.interp(s, along, d[:, 0]), np.interp(s, along, d[:, 1])) for s in np.linspace(a, b, len(q))])
            left = np.column_stack([-t[:, 1], t[:, 0]]) / np.linalg.norm(t, axis=1)[:, None]
            q = np.array(q)
            k.add(colour, merge([face((*(q[i] + left[i] * (off - wide / 2)), TOP + .004), (*(q[i + 1] + left[i + 1] * (off - wide / 2)), TOP + .004), (*(q[i + 1] + left[i + 1] * (off + wide / 2)), TOP + .004), (*(q[i] + left[i] * (off + wide / 2)), TOP + .004)) for i in range(len(q) - 1)]))
        else:
            k.add(colour, ribbon(q, (off - wide / 2, TOP + .004), (off + wide / 2, TOP + .004)))


def road(k, points, walks=True, lines=True, half=HALF):
    k.add("asphalt", ribbon(points, (-half, TOP), (half, TOP)))
    blocks(k, points, 0, 2 * half, TOP)
    if walks:
        for s in (-1, 1):
            p, d, _ = ahead(points)
            pavement(k, p + np.column_stack([-d[:, 1], d[:, 0]]) * s * half, s)
    else:
        for s in (-1, 1):
            k.add("asphalt", ribbon(points, *(((half, TOP), (half + .4, -.3)) if s > 0 else ((-half - .4, -.3), (-half, TOP)))))
    if lines:
        stripe(k, points, 0, .12, dash=3.0, gap=3.0, start=1.5)
        for s in (-1, 1):
            stripe(k, points, s * (half - .3), .12)


def zebra(k, x, y0, y1, wide=3.0, along=False):
    for v in np.arange(y0 + .35, y1 - .3, 1.0):
        lo, hi = ((x - wide / 2, v), (x + wide / 2, min(v + .5, y1 - .05)))
        q = [(lo[0], lo[1]), (hi[0], lo[1]), (hi[0], hi[1]), (lo[0], hi[1])]
        k.add("line_white", face(*((b, a, TOP + .004) for a, b in q[::-1])) if along else face(*((a, b, TOP + .004) for a, b in q)))


for _long in (10, 20, 40):
    @named(f"road_straight_{_long}", long=_long)
    def straight(name, long):
        k = Kit(name, f"Road, {long} m straight, with pavements", "Roads")
        road(k, [(-long / 2, 0), (long / 2, 0)])
        return k


def bend(radius, degrees, step=4):
    return [(radius * np.sin(v), radius * (1 - np.cos(v))) for v in np.radians(np.linspace(0, degrees, max(4, int(degrees / step)) + 1))]


@named("road_curve_90", radius=15, degrees=90)
@named("road_curve_45", radius=35, degrees=45)
def curve(name, radius, degrees):
    k = Kit(name, f"Road, bend of {degrees} degrees with a radius of {radius} m; begins at its origin", "Roads")
    road(k, bend(radius, degrees, 4 if radius < 20 else 2.5))
    return k


@thing
def road_crossing():
    k = Kit("road_crossing", "Road, 10 m, with a zebra crossing", "Roads")
    road(k, [(-5, 0), (5, 0)], lines=False)
    zebra(k, 0, -HALF, HALF, 3.4)
    for s in (-1, 1):
        k.add("line_white", box((s * 2.9 - .15, min(0, s * -HALF) + .1, TOP), (s * 2.9 + .15, max(0, s * -HALF) - .1, TOP + .005), "c"))
        k.add("line_white", box((min(s * 3.3, s * 5), -.06, TOP), (max(s * 3.3, s * 5), .06, TOP + .005), "c"))
    return k


def junction(name, title, ways):
    k = Kit(name, title, "Roads")
    r, reach = 5.0, 12.0
    e = HALF + r
    turn = lambda p, q: (p[0] * np.cos(q) - p[1] * np.sin(q), p[0] * np.sin(q) + p[1] * np.cos(q))
    outline = []
    for q in range(4):  # east, north, west, south; the corner after each
        a = q * np.pi / 2
        here, after = q in ways, (q + 1) % 4 in ways
        if here and after:
            edge = [(reach, HALF)] + [(e - r * np.sin(v), e - r * np.cos(v)) for v in np.radians(np.linspace(0, 90, 9))] + [(HALF, reach)]
        elif here:
            edge = [(reach, HALF), (HALF, HALF)]
        elif after:
            edge = [(HALF, HALF), (HALF, reach)]
        else:
            edge = [(HALF, HALF)]
        edge = [turn(p, a) for p in edge]
        if here:
            outline.append(turn((reach, -HALF), a))
        outline += edge
        if here and after:
            pavement(k, edge, -1)
        if not here:  # a pavement along the closed side
            side = [turn((HALF, -reach), a), turn((HALF, reach), a)]
            pavement(k, side, -1)
    k.add("asphalt", flat(outline, TOP))
    k.solid((-reach, -reach, -.3), (reach, reach, TOP)) if len(ways) == 4 else k.solid((-reach, -HALF, -.3) if 1 not in ways or 3 in ways else (-reach, -HALF, -.3), (reach, reach if 1 in ways else HALF, TOP))
    for q in ways:
        a = q * np.pi / 2
        put = lambda *pts: k.add("line_white", face(*((*turn(p, a), TOP + .004) for p in pts)))
        put((e + 3.0 - .2, 0.1), (e + 3.4 - .2, .1), (e + 3.4 - .2, HALF - .15), (e + 3.0 - .2, HALF - .15))
        for v in np.arange(-HALF + .3, HALF - .3, 1.0):
            put((e - .1, v), (e + 2.4, v), (e + 2.4, v + .5), (e - .1, v + .5))
    return k


THINGS["road_cross"] = lambda: junction("road_cross", "Crossroads of 24 m with zebra crossings", (0, 1, 2, 3))
THINGS["road_tee"] = lambda: junction("road_tee", "Junction of three roads, 24 m", (0, 1, 2))


@thing
def road_end():
    k = Kit("road_end", "End of a road with room to turn", "Roads")
    r = 8.0
    v0 = np.arcsin((HALF + 3) / (r + 3))
    x0 = r + 3
    c = np.cos(v0) * (r + 3)
    edge = [(-c - 4, -HALF)] + [(-c + 3 * np.sin(v), -HALF - 3 + 3 * np.cos(v)) for v in np.linspace(0, np.pi / 2 - v0, 6)] + [(r * np.cos(v), r * np.sin(v)) for v in np.linspace(np.pi + v0, 3 * np.pi - v0, 41)][1:-1]
    edge += [(p[0], -p[1]) for p in edge[: 7][::-1]]
    k.add("asphalt", flat(edge, TOP)), pavement(k, edge, -1)
    k.pillar(0, 0, -.3, TOP, r), k.solid((-c - 4, -HALF, -.3), (0, HALF, TOP))
    k.add("curb", turned([(2.0, TOP), (2.0, .2), (1.8, .2), (1.8, .1)], sides=40)), k.add("grass", turned([(1.8, .17), (0, .3)], sides=40)), k.pillar(0, 0, 0, .25, 2)
    return k


@thing
def roundabout():
    k = Kit("roundabout", "Roundabout of 34 m with four roads", "Roads", 3)
    r, i, c, reach = 13.0, 6.0, 5.0, 24.0
    # Four quarters: from road to road round a corner of radius c to the ring.
    far = np.sqrt((r + c) ** 2 - (HALF + c) ** 2)
    v0 = np.arcsin((HALF + c) / (r + c))
    outline = []
    for q in range(4):
        a = q * np.pi / 2
        first = [(reach, HALF)] + [(far - c * np.sin(v), HALF + c - c * np.cos(v)) for v in np.linspace(0, np.pi / 2 - v0, 7)]
        ring = [(r * np.cos(v), r * np.sin(v)) for v in np.linspace(v0, np.pi / 2 - v0, 9)]
        edge = first + ring[1:-1] + [(p[1], p[0]) for p in first[::-1]]
        edge = [(p[0] * np.cos(a) - p[1] * np.sin(a), p[0] * np.sin(a) + p[1] * np.cos(a)) for p in edge]
        outline += edge
        pavement(k, edge, -1)
        s, t = np.sin(a), np.cos(a)
        put = lambda x0, x1, y0, y1: k.add("line_white", face(*((x * t - y * s, x * s + y * t, TOP + .004) for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)))))
        for y in np.arange(.2, HALF - .3, .8):
            put(far - .3, far, y, y + .45)
        for x in np.arange(far + 1, reach - 1, 4):
            put(x, x + 2, -.06, .06)
        for y in np.arange(-HALF + .3, HALF - .3, 1.0):
            put(far + 4, far + 7, y, y + .5)
    k.add("asphalt", flat(outline, TOP)), k.pillar(0, 0, -.3, TOP, r), k.solid((-reach, -HALF, -.3), (reach, HALF, TOP)), k.solid((-HALF, -reach, -.3), (HALF, reach, TOP))
    k.add("curb", turned([(i, TOP), (i, .2), (i - .2, .22), (i - .2, .1)], sides=56)), k.add("cobbles", turned([(i - .2, .2), (i - 1.2, .24)], sides=56)), k.add("curb", turned([(i - 1.2, .24), (i - 1.2, .36), (i - 1.35, .36), (i - 1.35, .3)], sides=56))
    k.add("grass", turned([(i - 1.35, .33), (i - 3.5, .62), (0, .8)], sides=56, smooth=60)), k.pillar(0, 0, 0, .34, i - .1), k.pillar(0, 0, .3, .7, i - 3)
    return k


@thing
def highway_40():
    k = Kit("highway_40", "Motorway, 40 m: two lanes each way, hard shoulders, guard rails", "Roads", 4)
    long, half, mid = 20.0, 13.0, 1.6
    line = [(-long, 0), (long, 0)]
    road(k, line, False, False, half)
    for s in (-1, 1):
        y = lambda v: s * v
        stripe(k, line, y(mid + .5), .2), stripe(k, line, y(mid + .5 + 7.5), .2), stripe(k, line, y(mid + .5 + 3.75), .15, dash=4, gap=6, start=3)
        guard(k, -long, long, s * (half - .3), -s), guard(k, -long, long, s * (mid - .8), s)
    k.box("concrete", (-long, -.25, TOP), (long, .25, .3), skip="c", solid=True), k.box("concrete", (-long, -.12, .3), (long, .12, .95), skip="c", solid=True)
    return k


def guard(k, x0, x1, y, side):
    """A guard rail along x; side: where the traffic is."""
    w = [(0, .45), (.045, .49), (.045, .55), (0, .59), (0, .63), (.045, .67), (.045, .73), (0, .77)]
    for (a, za), (b, zb) in zip(w, w[1:]):
        q = [(x0, y + side * a, za), (x1, y + side * a, za), (x1, y + side * b, zb), (x0, y + side * b, zb)]
        k.add("zinc", face(*(q if side < 0 else q[::-1])), face(*[(p[0], p[1] - side * .004, p[2]) for p in (q[::-1] if side < 0 else q)]))
    for x in np.arange(x0 + 1, x1, 2.0):
        k.fine("zinc", box((x - .03, min(y - side * .14, y - side * .02), -.1), (x + .03, max(y - side * .14, y - side * .02), .75)))
        k.fine("lamp_amber", box((x - .04, y + side * .05 - .004, .59), (x + .04, y + side * .05 + .004, .64)))
    k.solid((x0, y - .06, 0), (x1, y + .06, .77))


@thing
def guard_rail():
    k = Kit("guard_rail", "Guard rail, 4 m", "Roads")
    guard(k, -2, 2, 0, -1)
    return k


@thing
def road_dirt():
    k = Kit("road_dirt", "Track of earth, 20 m", "Roads", 5)
    x, y = np.linspace(-10, 10, 41), np.array([-2.3, -1.9, -1.5, -1.1, -.8, -.5, -.2, .2, .5, .8, 1.1, 1.5, 1.9, 2.3])
    X, Y = np.meshgrid(x, y, indexing="ij")
    base = np.array([-.12, .0, .05, .03, -.0, .035, .07, .07, .035, .0, .03, .05, .0, -.12]) + .02
    ends = np.minimum(1, (10 - np.abs(x)) / 1.0)
    Z = base + (k.rng.normal(0, .009, X.shape) + .012 * np.sin(X * 1.7 + Y)) * ends[:, None]
    k.add("track", sheet(X, Y, Z)), k.solid((-10, -2, -.3), (10, 2, .03))
    return k


def sheet(X, Y, Z):
    """A surface over a grid."""
    p = np.stack([X, Y, Z], -1)
    n = np.cross(np.gradient(p, axis=0), np.gradient(p, axis=1))
    n /= np.linalg.norm(n, axis=-1, keepdims=True)
    a, b = X.shape
    i = (np.arange(a - 1)[:, None] * b + np.arange(b - 1)).reshape(-1)
    return Part("", p.reshape(-1, 3), n.reshape(-1, 3), np.column_stack([X.reshape(-1), -Y.reshape(-1)]), np.concatenate([np.stack([i, i + b, i + b + 1], 1), np.stack([i, i + b + 1, i + 1], 1)]))


@thing
def parking_lot():
    k = Kit("parking_lot", "Car park with 32 places", "Roads", 6)
    x, y = 20.0, 9.0
    k.box("asphalt", (-x - .4, -y - .4, -.3), (x + .4, y + .4, TOP), skip="c", solid=True)
    for s in (-1, 1):
        for i in range(17):
            k.add("line_white", box((-x + i * 2.5 - .05, min(s * y, s * (y - 5)), TOP), (-x + i * 2.5 + .05, max(s * y, s * (y - 5)), TOP + .005), "c"))
        for i in range(16):
            k.copy("stop", lambda: {"concrete": [box((-.85, -.08, 0), (.85, .08, .12))]}, (-x + (i + .5) * 2.5, s * (y - .55), TOP)), k.solid((-x + (i + .5) * 2.5 - .85, s * (y - .55) - .08, 0), (-x + (i + .5) * 2.5 + .85, s * (y - .55) + .08, .15))
    for a in (-12, 0, 12):
        for s in (-1, 1):
            q = [(a + s * -1.4, s * .9 - .07), (a + s * .8, s * .9 - .07), (a + s * .8, s * .9 + .07), (a + s * -1.4, s * .9 + .07)]
            k.add("line_white", face(*((*p, TOP + .004) for p in (q if s > 0 else q[::-1]))), face(*((*p, TOP + .004) for p in ((a + s * .8, s * .9 - .3 * s), (a + s * 1.5, s * .9), (a + s * .8, s * .9 + .3 * s)))))
    return k


@thing
def footpath():
    k = Kit("footpath", "Path of paving stones, 6 m", "Roads")
    k.box("cobbles", (-3, -.9, -.2), (3, .9, .04), skip="c", solid=True)
    for s in (-1, 1):
        k.box("curb", (-3, s * .9 - (.08 if s < 0 else 0), -.2), (3, s * .9 + (.08 if s > 0 else 0), .07), skip="c")
    return k


# ---- lamps ----

def mast(k, high, r0=.09, r1=.055, look="zinc", x=0.0, y=0.0):
    k.add(look, turned([(.0, 0), (.19, 0), (.19, .02), (r0 * 1.25, .03), (r0 * 1.25, .9), (r0, .95), (r1, high)], (x, y, 0), 16)), k.pillar(x, y, 0, high, r0)
    k.fine("dark_steel", *(cone((x + .14 * a, y + .14 * b, .02), (x + .14 * a, y + .14 * b, .06), .018, sides=6) for a in (-1, 1) for b in (-1, 1)))
    k.fine("dark_steel", box((x - .05, y - r0 * 1.27, .45), (x + .05, y - r0 * 1.2, .75)))


def head(k, x, y, z, way, candela=5000, reach=26, colour=(1, .82, .62)):
    """A flat LED lamp whose light falls down; way: +1 or -1 along y."""
    k.add("anthracite", rounded((x - .15, min(y, y + way * .62), z), (x + .15, max(y, y + way * .62), z + .09), .06))
    k.fine("dark_steel", *(box((x - .11 + i * .055, y + way * .2, z + .09), (x - .1 + i * .055, y + way * .5, z + .115)) for i in range(5)))
    lo, hi = sorted((y + way * .12, y + way * .56))
    k.light("lamp", box((x - .11, lo, z - .008), (x + .11, hi, z + .002), "C"), colour, 9000, candela, reach, (x, y + way * .34, z - .25))


@thing
def street_lamp():
    k = Kit("street_lamp", "Street lamp of 8 m; its arm reaches to -y", "Street")
    mast(k, 8.0), k.add("zinc", path([(0, 0, 7.8), (0, -.15, 8.12), (0, -.5, 8.3), (0, -1.5, 8.42)], .035, 10)), head(k, 0, -1.4, 8.38, -1)
    return k


@thing
def street_lamp_double():
    k = Kit("street_lamp_double", "Street lamp of 10 m with two arms, for the middle of a road", "Street")
    mast(k, 10.0, .11, .06)
    for s in (-1, 1):
        k.add("zinc", path([(0, 0, 9.7), (0, s * .2, 10.1), (0, s * .6, 10.3), (0, s * 1.9, 10.45)], .038, 10)), head(k, 0, s * 1.8, 10.4, s, 7000, 32)
    return k


@thing
def park_lamp():
    k = Kit("park_lamp", "Lamp of 3.6 m for parks and squares", "Street")
    k.add("black", turned([(0, 0), (.16, 0), (.16, .06), (.1, .12), (.07, .5), (.085, .55), (.05, .62), (.04, 3.0), (.07, 3.04), (.07, 3.1), (.03, 3.14), (.16, 3.2), (.16, 3.23), (0, 3.23)], sides=20)), k.pillar(0, 0, 0, 3.3, .06)
    k.add("black", turned([(.30, 3.66), (.31, 3.69), (.05, 3.86), (.03, 3.95), (0, 3.95)], sides=20), *(beam((.155 * np.cos(a), .155 * np.sin(a), 3.22), (.285 * np.cos(a), .285 * np.sin(a), 3.67), .016, .016) for a in np.radians((45, 135, 225, 315))))
    k.light("lamp", turned([(.0, 3.24), (.14, 3.24), (.26, 3.65), (0, 3.65)], sides=4, smooth=0), (1, .74, .45), 2500, 420, 16, (.45, 0, 3.1))
    return k


@thing
def bollard_lamp():
    k = Kit("bollard_lamp", "Bollard of 0.9 m that lights a path", "Street")
    k.add("anthracite", turned([(.08, 0), (.08, .72)], sides=20), turned([(.09, .84), (.09, .9), (0, .9)], sides=20)), k.pillar(0, 0, 0, .9, .08)
    k.light("lamp", turned([(.075, .72), (.075, .84)], sides=20), (1, .78, .5), 1500, 60, 6, (.3, 0, .7))
    return k


@thing
def flood_light():
    k = Kit("flood_light", "Mast of 16 m with six floodlights, for a pitch or an apron; they shine to -y", "Street")
    mast(k, 16.0, .2, .11), k.add("zinc", beam((-1.9, 0, 15.7), (1.9, 0, 15.7), .12, .12), beam((-1.9, 0, 14.7), (1.9, 0, 14.7), .12, .12))
    for i, (x, z) in enumerate((x, z) for z in (15.9, 14.9) for x in (-1.5, 0, 1.5)):
        put = lambda q: tilted(q, 35, (1, 0, 0), (x, 0, z))
        k.add("dark_steel", put(box((x - .45, -.14, z - .05), (x + .45, .1, z + .55)))), k.light("lamp", put(box((x - .41, -.15, z - .01), (x + .41, -.14, z + .51), "B")), (.95, .97, 1), 12000, 16000 if i in (0, 2) else 0, 60, (x, -2.0, z - .9))
    return k


# ---- signs ----

def plate(k, name, picture, shape, z, size, back="zinc", x=0.0, y=-.05):
    """A sign that looks to -y."""
    m = poster("sign_" + name, picture)
    o = np.array(shape, float)  # in units of its size, x to the right, z up, around its middle
    for way in (-1, 1):
        p = np.array([(x + size * a, y + (0 if way < 0 else .004), z + size * b) for a, b in o])
        n = np.tile([0, float(way), 0], (len(p), 1))
        uv = np.column_stack([o[:, 0] + .5, .5 - o[:, 1]])
        index = np.array([[0, i, i + 1] for i in range(1, len(p) - 1)])
        k.add(m if way < 0 else back, Part("", p, n, uv, index if way < 0 else index[:, ::-1]))


def ring(n, r=.5, start=0.0):
    return [(r * np.cos(v), r * np.sin(v)) for v in np.radians(start + np.arange(n) * 360 / n)]


def canvas(back):
    im = Image.new("RGB", (512, 512), back)
    return im, ImageDraw.Draw(im), lambda size: ImageFont.truetype(BOLD, size)


def walker(d, x, y, s, c):
    """A walking person, as on the signs."""
    q = lambda *p: [(x + a * s, y + b * s) for a, b in p]
    d.ellipse([*q((-.09, -.98))[0], *q((.09, -.80))[0]], c), d.polygon(q((-.10, -.77), (.12, -.77), (.14, -.38), (-.10, -.38)), c)
    d.line(q((-.02, -.40), (-.16, -.18), (-.30, .02)), c, int(s * .1), "curve"), d.line(q((.06, -.40), (.12, -.18), (.26, 0)), c, int(s * .1), "curve"), d.line(q((-.08, -.72), (-.24, -.50)), c, int(s * .07)), d.line(q((.1, -.72), (.27, -.52)), c, int(s * .07))


def art(name):
    red, blue, black, white = (190, 18, 28), (12, 72, 156), (18, 18, 18), (245, 245, 245)
    circle, square, tri, down, eight = ring(40), [(-.5, -.5), (.5, -.5), (.5, .5), (-.5, .5)], [(-.5, -.433), (.5, -.433), (0, .433)], [(-.5, .433), (0, -.433), (.5, .433)], ring(8, .54, 22.5)
    if name == "stop":
        im, d, f = canvas(white)
        d.polygon([(256 + 500 * a, 256 - 500 * b) for a, b in eight], red), d.text((256, 256), "DUR", white, f(170), anchor="mm")
        return im, eight
    if name == "no_entry":
        im, d, _ = canvas(white)
        d.ellipse((12, 12, 500, 500), red), d.rectangle((90, 216, 422, 296), white)
        return im, circle
    if name.startswith("speed"):
        im, d, f = canvas(red)
        d.ellipse((66, 66, 446, 446), white), d.text((256, 256), name[6:], black, f(210), anchor="mm")
        return im, circle
    if name == "roundabout_sign":
        im, d, _ = canvas(blue)
        for a in (0, 120, 240):
            d.arc((130, 130, 382, 382), a + 10, a + 95, white, 42)
            v = np.radians(a + 8)
            c = np.array([256 + 126 * np.cos(v) - (0), 256 + 126 * np.sin(v)])
            t, n = np.array([np.sin(v), -np.cos(v)]), np.array([np.cos(v), np.sin(v)])
            d.polygon([tuple(c + t * 62), tuple(c + n * 52), tuple(c - n * 52)], white)
        return im, circle
    if name == "parking":
        im, d, f = canvas(blue)
        d.text((256, 262), "P", white, f(400), anchor="mm")
        return im, square
    if name == "crossing":
        im, d, _ = canvas(blue)
        d.polygon([(256, 60), (470, 440), (42, 440)], white), walker(d, 256, 400, 230, black)
        for x in range(120, 400, 62):
            d.rectangle((x, 405, x + 34, 430), black)
        return im, square
    if name == "yield":
        im, d, _ = canvas(red)
        d.polygon([(110, 110), (402, 110), (256, 366)], white)
        return im, down
    if name == "priority":
        im, d, _ = canvas(white)
        d.polygon([(256, 60), (452, 256), (256, 452), (60, 256)], (250, 178, 10))
        return im, [(0, -.5), (.5, 0), (0, .5), (-.5, 0)]
    im, d, f = canvas(red)  # warnings
    d.polygon([(256, 122), (426, 420), (86, 420)], white)
    if name == "children":
        walker(d, 222, 402, 190, black), walker(d, 300, 402, 150, black)
    if name == "curve_ahead":
        d.line([(236, 405), (236, 330), (262, 285), (262, 240)], black, 30, "curve"), d.polygon([(262, 190), (296, 246), (228, 246)], black)
    if name == "roadworks":
        walker(d, 236, 402, 170, black), d.pieslice((280, 340, 400, 460), 180, 360, black), d.line([(250, 330), (330, 380)], black, 12)
    return im, tri


for _n, _t in (("stop", "Stop sign"), ("no_entry", "Sign: no entry"), ("speed_30", "Speed limit 30"), ("speed_50", "Speed limit 50"), ("speed_90", "Speed limit 90"), ("roundabout_sign", "Sign: roundabout"), ("parking", "Sign: parking"), ("crossing", "Sign: zebra crossing"),
               ("yield", "Sign: give way"), ("priority", "Sign: priority road"), ("children", "Warning: children"), ("curve_ahead", "Warning: bend"), ("roadworks", "Warning: roadworks")):
    @named("sign_" + _n.replace("_sign", ""), which=_n, title=_t)
    def sign(name, which, title):
        k = Kit(name, title, "Signs")
        k.add("zinc", cone((0, 0, 0), (0, 0, 2.95), .032, sides=14)), k.pillar(0, 0, 0, 2.95, .04)
        im, shape = art(which)
        plate(k, which, im, shape, 2.5, .75 if len(shape) != 3 else .9), k.fine("zinc", box((-.05, -.05, 2.42), (.05, .03, 2.46)), box((-.05, -.05, 2.62), (.05, .03, 2.66)))
        return k


@thing
def sign_direction():
    k = Kit("sign_direction", "Signpost with the ways to three places", "Signs")
    im = Image.new("RGB", (1024, 640), (0, 98, 62))
    d, f = ImageDraw.Draw(im), ImageFont.truetype(BOLD, 96)
    d.rectangle((14, 14, 1009, 625), outline="white", width=10)
    for i, (t, a) in enumerate((("HAVALİMANI  4", 0), ("MERKEZ  2", 1), ("SANAYİ  7", 0))):
        y = 130 + i * 190
        d.text((180 if a == 0 else 90, y), t, "white", f, anchor="lm")
        d.polygon([(60, y), (120, y - 46), (120, y + 46)] if a == 0 else [(964, y), (904, y - 46), (904, y + 46)], "white")
    k.add(poster("sign_ways", im), picture_face((-1.6, -.08, 2.4), (3.2, 0, 0), (0, 0, 2.0))), k.add("zinc", face((1.6, -.07, 2.4), (-1.6, -.07, 2.4), (-1.6, -.07, 4.4), (1.6, -.07, 4.4)))
    for x in (-1.1, 1.1):
        k.add("zinc", cone((x, 0, 0), (x, 0, 4.4), .05, sides=14)), k.pillar(x, 0, 0, 4.4, .05)
    k.solid((-1.6, -.1, 2.4), (1.6, 0, 4.4))
    return k


@thing
def billboard():
    k = Kit("billboard", "Billboard of 6 by 3 m, lit at night", "Signs")
    im = Image.new("RGB", (1024, 512))
    g = np.linspace(0, 1, 512)[:, None, None]
    im = Image.fromarray(np.broadcast_to((np.array([14, 42, 92]) * (1 - g) + np.array([236, 122, 48]) * g ** 1.6), (512, 1024, 3)).astype(np.uint8))
    d = ImageDraw.Draw(im)
    d.polygon([(0, 512), (0, 430), (180, 330), (330, 410), (520, 280), (720, 400), (860, 340), (1024, 420), (1024, 512)], (16, 24, 40))
    d.text((60, 90), "robosim", "white", ImageFont.truetype(BOLD, 130)), d.text((66, 236), "robots before they fly", (235, 235, 235), ImageFont.truetype(BOLD, 46))
    m = poster("billboard", im)
    k.add("anthracite", box((-3.1, -.12, 2.9), (3.1, .12, 6.1))), k.solid((-3.1, -.12, 2.9), (3.1, .12, 6.1)), k.light(m, picture_face((-3, -.125, 3.0), (6, 0, 0), (0, 0, 3)), (1, 1, 1), 25)
    for x in (-1.8, 1.8):
        k.add("zinc", cone((x, .1, 0), (x, .1, 3), .12, sides=16)), k.pillar(x, .1, 0, 3, .12)
    return k


def lights(k, x, y, z, way=-1, on="red", r=.1):
    """A head of three lamps that looks to -y."""
    k.add("black", rounded((x - .17, y - .1, z), (x + .17, y + .12, z + 1.02), .05))
    for i, c in enumerate(("green", "amber", "red")):
        h = z + .19 + i * .32
        k.fine("black", merge([face((x + r * 1.25 * np.cos(a), y - .1, h + r * 1.25 * np.sin(a)), (x + r * 1.25 * np.cos(b), y - .1, h + r * 1.25 * np.sin(b)), (x + r * 1.25 * np.cos(b), y - .29, h + r * 1.25 * np.sin(b)), (x + r * 1.25 * np.cos(a), y - .29, h + r * 1.25 * np.sin(a)))
                               for a, b in zip(np.radians(np.arange(-20, 200, 20)), np.radians(np.arange(0, 220, 20)))]))
        lens = cone((x, y - .1, h), (x, y - .125, h), r, r * .8, 20)
        if c == on:
            k.light("lamp_" + c, lens, {"red": (1, .05, .03), "amber": (1, .5, .05), "green": (.05, 1, .35)}[c], 6000)
        else:
            k.add("lamp_" + c, lens)


@named("traffic_light", on="red")
@named("traffic_light_green", on="green")
def traffic_light(name, on):
    k = Kit(name, f"Traffic light over the road, {on}; its arm reaches 5 m to +x", "Street")
    mast(k, 6.4, .11, .08), k.add("zinc", path([(0, 0, 6.0), (.4, 0, 6.25), (5.0, 0, 6.45)], .055, 12)), k.solid((0, -.06, 6.1), (5, .06, 6.5))
    lights(k, 4.7, -.12, 5.35, on=on), lights(k, 0, -.2, 2.3, on=on), k.fine("zinc", box((4.66, -.05, 6.0), (4.74, .02, 6.5)))
    k.add("yellow", rounded((-.05, .1, .95), (.09, .2, 1.18), .03))
    return k


# ---- on the pavement ----

@thing
def bench():
    k = Kit("bench", "Bench of wood and steel", "Street")
    for x in (-.75, .75):
        k.add("black", path([(x, -.24, 0), (x, -.2, .4), (x, .2, .4), (x, .26, 0)], .022, 8), path([(x, .16, .4), (x, .3, .86)], .02, 8))
    k.add("wood", *(box((-.95, -.25 + i * .105, .42), (.95, -.16 + i * .105, .455)) for i in range(5)), *(tilted(box((-.95, .2, .5 + i * .12), (.95, .23, .59 + i * .12)), -16, (1, 0, 0), (0, .18, .42)) for i in range(3)))
    k.solid((-.95, -.25, 0), (.95, .25, .46)), k.solid((-.95, .2, .46), (.95, .32, .9))
    return k


@thing
def litter_bin():
    k = Kit("litter_bin", "Litter bin", "Street")
    k.add("green", turned([(0, .1), (.2, .1), (.23, .78), (.25, .8), (.25, .84), (.21, .84), (.2, .2), (0, .2)], sides=28)), k.add("dark_steel", turned([(.27, 1.02), (.2, 1.1), (0, 1.13)], sides=28, smooth=60), *(cone((.235 * a, 0, 0), (.235 * a, 0, 1.03), .015, sides=8) for a in (-1, 1)), turned([(0, 0), (.24, 0), (.24, .03), (0, .03)], sides=24)), k.pillar(0, 0, 0, 1.1, .25)
    return k


@named("wheelie_bin", colour="green")
@named("wheelie_bin_blue", colour="blue")
def wheelie(name, colour):
    k = Kit(name, f"Wheelie bin, {colour}; it can be pushed over", "Street")
    lo, hi = [(-.24, -.22), (.24, -.22), (.24, .24), (-.24, .24)], [(-.29, -.3), (.29, -.3), (.29, .3), (-.29, .3)]
    k.add(colour, *(face((*lo[i], .1), (*lo[(i + 1) % 4], .1), (*hi[(i + 1) % 4], .95), (*hi[i], .95)) for i in range(4)), face(*((*p, .1) for p in lo[::-1])), box((-.31, -.33, .95), (.31, .34, 1.0)), tilted(box((-.3, -.31, 1.0), (.3, .32, 1.04)), 0, (1, 0, 0)))
    k.add("rubber", *(cone((s * .24, .26, .1), (s * .3, .26, .1), .1, sides=18) for s in (-1, 1))), k.fine(colour, cone((-.25, .4, .98), (.25, .4, .98), .016, sides=8))
    k.solid((-.28, -.29, 0), (.28, .3, 1.02)), setattr(k, "mass", 12)
    return k


@thing
def bus_stop():
    k = Kit("bus_stop", "Bus shelter with a bench and a timetable", "Street")
    x, y = 2.0, .7
    for a in (-x, 0, x):
        k.add("anthracite", box((a - .04, y - .08, 0), (a + .04, y, 2.35))), k.solid((a - .04, y - .08, 0), (a + .04, y, 2.35))
    k.add("glass_green", *(box((a + .05, y - .05, .25), (a + 1.95, y - .035, 2.15)) for a in (-x, 0))), k.solid((-x, y - .06, .25), (x, y, 2.15))
    k.add("glass_green", box((-x - .008, -.6, .25), (-x + .008, y - .1, 2.15))), k.solid((-x - .02, -.6, .2), (-x + .02, y, 2.2)), k.add("anthracite", box((-x - .03, -.68, 0), (-x + .03, -.6, 2.35)))
    k.box("anthracite", (-x - .2, -.85, 2.35), (x + .2, y + .1, 2.47), solid=True)
    k.add("wood", box((-1.7, .15, .44), (1.0, .55, .48))), k.add("anthracite", *(box((a, .3, 0), (a + .06, .4, .44)) for a in (-1.5, .8))), k.solid((-1.7, .15, .4), (1.0, .55, .48))
    im, d, f = canvas((250, 200, 20))
    d.rectangle((90, 110, 422, 360), (20, 20, 20)), d.rectangle((120, 140, 392, 250), (250, 200, 20)), d.ellipse((130, 330, 200, 400), (20, 20, 20)), d.ellipse((312, 330, 382, 400), (20, 20, 20)), d.text((256, 455), "DURAK", (20, 20, 20), f(72), anchor="mm")
    plate(k, "bus", im, [(-.5, -.5), (.5, -.5), (.5, .5), (-.5, .5)], 2.75, .55, x=x, y=-.6), k.add("zinc", cone((x, -.55, 0), (x, -.55, 3.05), .03, sides=12)), k.pillar(x, -.55, 0, 3, .03)
    k.light("lamp", box((-1.6, -.1, 2.335), (1.6, .05, 2.35), "C"), (.95, .97, 1), 1800, 140, 8, (0, -.3, 2.1))
    return k


@thing
def bike_stand():
    k = Kit("bike_stand", "Stands for eight bicycles", "Street")
    for i in range(4):
        x = -1.35 + i * .9
        k.add("steel", path([(x, -.4, 0), (x, -.4, .7), (x, -.3, .8), (x, .3, .8), (x, .4, .7), (x, .4, 0)], .024, 10)), k.solid((x - .025, -.42, 0), (x + .025, .42, .82))
    return k


@thing
def bollard():
    k = Kit("bollard", "Bollard of steel", "Street")
    k.add("anthracite", turned([(.06, 0), (.06, .82), (.045, .88), (0, .9)], sides=20, smooth=60)), k.add("line_white", turned([(.0615, .68), (.0615, .76)], sides=20)), k.pillar(0, 0, 0, .9, .06)
    return k


@thing
def traffic_cone():
    k = Kit("traffic_cone", "Traffic cone; it falls over", "Street")
    k.add("orange", rounded((-.19, -.19, 0), (.19, .19, .035), .03), turned([(.135, .035), (.028, .72), (0, .72)], sides=28)), k.add("line_white", turned([(.112, .195), (.092, .325)], sides=28), turned([(.073, .445), (.058, .545)], sides=28))
    k.solid((-.19, -.19, 0), (.19, .19, .035)), k.pillar(0, 0, .03, .5, .085), k.pillar(0, 0, .5, .72, .04), setattr(k, "mass", 2.2)
    return k


@thing
def road_barrier():
    k = Kit("road_barrier", "Barrier with red and white stripes and a lamp", "Street")
    im = Image.new("RGB", (1024, 128), "white")
    d = ImageDraw.Draw(im)
    [d.polygon([(x, 0), (x + 90, 0), (x + 10, 128), (x - 80, 128)], (196, 20, 24)) for x in range(-60, 1200, 180)]
    m = poster("barrier", im)
    for z in (.55, .85):
        k.add(m, picture_face((-1, -.02, z), (2, 0, 0), (0, 0, .2)), picture_face((1, .02, z), (-2, 0, 0), (0, 0, .2))), k.add("white", box((-1, -.019, z), (1, .019, z + .2), "bB"))
    for x in (-.85, .85):
        k.add("dark_steel", beam((x, 0, .04), (x, 0, 1.05), .045, .045)), k.add("rubber", box((x - .12, -.38, 0), (x + .12, .38, .09)))
    k.add("yellow", box((-.93, -.05, 1.05), (-.77, .05, 1.2))), k.light("lamp_amber", cone((-.85, -.06, 1.32), (-.85, .06, 1.32), .085, sides=20), (1, .5, .05), 3000)
    k.solid((-1, -.03, .5), (1, .03, 1.1)), k.solid((-.97, -.38, 0), (-.73, .38, .09)), k.solid((.73, -.38, 0), (.97, .38, .09)), setattr(k, "mass", 22)
    return k


@thing
def post_box():
    k = Kit("post_box", "Letter box, yellow", "Street")
    k.add("yellow", rounded((-.25, -.2, .75), (.25, .2, 1.5), .06)), k.add("black", box((-.17, -.205, 1.3), (.17, -.198, 1.335))), k.fine("offwhite", box((-.12, -.204, .95), (.12, -.198, 1.12))), k.add("dark_steel", cone((0, 0, 0), (0, 0, .75), .045, sides=14)), k.solid((-.25, -.2, .7), (.25, .2, 1.5)), k.pillar(0, 0, 0, .8, .05)
    return k


@thing
def charging_station():
    k = Kit("charging_station", "Charging station for two electric cars", "Street")
    k.add("white", rounded((-.3, -.2, .1), (.3, .2, 1.9), .07)), k.add("anthracite", box((-.34, -.24, 0), (.34, .24, .1)), box((-.22, -.205, 1.2), (.22, -.198, 1.7))), k.solid((-.34, -.24, 0), (.34, .24, 1.9))
    k.light("lamp_green", box((-.24, -.206, 1.75), (.24, -.198, 1.78)), (.1, 1, .45), 300)
    for s in (-1, 1):
        k.add("black", rounded((s * .3 - (.0 if s > 0 else .1), -.08, 1.0), (s * .3 + (.1 if s > 0 else 0), .08, 1.25), .03), path([(s * .36, 0, 1.0), (s * .52, 0, .55), (s * .5, 0, .28), (s * .38, 0, .4), (s * .31, 0, .7)], .017, 7))
    return k


@thing
def planter():
    k = Kit("planter", "Tub of concrete with flowers", "Street", 7)
    k.add("concrete", turned([(0, 0), (.45, 0), (.6, .55), (.62, .55), (.62, .62), (.5, .62), (.48, .52), (0, .52)], sides=32)), k.add("soil", turned([(.49, .53), (0, .57)], sides=32)), k.pillar(0, 0, 0, .62, .6)
    for i in range(60):
        a, r = k.rng.uniform(0, 7), .44 * np.sqrt(k.rng.random())
        k.copy(("flower", i % 3), lambda c=("red", "yellow", "white")[i % 3]: {"cloth_green": [face((-.05, 0, 0), (.05, 0, .02), (.02, .02, .16), (-.03, .01, .15)), face((.0, -.05, 0), (.02, .05, .02), (.02, .03, .13), (.01, -.03, .15)), cone((0, 0, 0), (.01, 0, .22), .004, sides=4)], c: [turned([(0, .20), (.035, .225), (.03, .235), (0, .225)], sides=7)]}, (r * np.cos(a), r * np.sin(a), .54), a, k.rng.uniform(.8, 1.4), near=60)
    return k


@thing
def statue():
    k = Kit("fountain", "Fountain of stone with three basins", "Street")
    k.add("ashlar", turned([(2.6, 0), (2.6, .15), (2.4, .15), (2.4, .62), (2.5, .68), (2.5, .78), (2.1, .78), (2.1, .3), (0, .3)], sides=48), turned([(.42, .3), (.3, .5), (.22, 1.4), (.3, 1.5), (1.1, 1.78), (1.12, 1.86), (1.0, 1.86), (0, 1.62)], sides=36), turned([(.18, 1.62), (.12, 2.3), (.55, 2.55), (.56, 2.62), (.48, 2.62), (0, 2.45)], sides=30), turned([(.08, 2.45), (.12, 2.8), (.05, 3.0), (0, 3.05)], sides=20))
    k.add("water", turned([(2.1, .66), (0, .66)], sides=48), turned([(1.05, 1.83), (0, 1.83)], sides=36), turned([(.5, 2.6), (0, 2.6)], sides=30)), k.pillar(0, 0, 0, .78, 2.5), k.pillar(0, 0, .7, 1.86, .9), k.pillar(0, 0, 1.8, 3, .3)
    return k


THINGS["fountain"] = THINGS.pop("statue")


@thing
def playground():
    k = Kit("playground", "Playground: a slide, two swings, a sand pit", "Street", 8)
    k.box("sand", (-5, -4, -.2), (5, 4, .05), skip="c", solid=True)
    for a, b in (((-5, -4), (5, -4)), ((5, -4), (5, 4)), ((5, 4), (-5, 4)), ((-5, 4), (-5, -4))):
        k.add("wood", beam((*a, .12), (*b, .12), .16, .2))
    # tower and slide
    for x in (-3.6, -2.2):
        for y in (.4, 1.8):
            k.add("wood", box((x - .06, y - .06, 0), (x + .06, y + .06, 3.0))), k.solid((x - .06, y - .06, 0), (x + .06, y + .06, 3))
    k.box("planks", (-3.6, .4, 1.5), (-2.2, 1.8, 1.58), solid=True), k.add("red", face((-3.8, .2, 2.95), (-2.0, .2, 2.95), (-2.9, 1.1, 3.8)), face((-2.0, .2, 2.95), (-2.0, 2.0, 2.95), (-2.9, 1.1, 3.8)), face((-2.0, 2.0, 2.95), (-3.8, 2.0, 2.95), (-2.9, 1.1, 3.8)), face((-3.8, 2.0, 2.95), (-3.8, .2, 2.95), (-2.9, 1.1, 3.8)), box((-3.8, .2, 2.93), (-2.0, 2.0, 2.95), "C"))
    pts = [(1.58, .0), (1.2, .55), (.62, 1.45), (.36, 2.1), (.3, 2.7)]
    for (z0, d0), (z1, d1) in zip(pts, pts[1:]):
        k.add("yellow", face((-3.15, .4 - d1, z1), (-2.65, .4 - d1, z1), (-2.65, .4 - d0, z0), (-3.15, .4 - d0, z0)), *(beam((x, .4 - d1, z1 + .08), (x, .4 - d0, z0 + .08), .04, .18) for x in (-3.17, -2.63)), face((-2.65, .4 - d1, z1 - .02), (-3.15, .4 - d1, z1 - .02), (-3.15, .4 - d0, z0 - .02), (-2.65, .4 - d0, z0 - .02)))
    k.solid((-3.2, -2.3, 0), (-2.6, .4, .5)), k.add("steel", *(cone((-2.55, y, 1.6 * i / 6), (-2.55 + .0, y + .0, 1.6 * i / 6 + .01), .02) for i in range(0) for y in (1,)))
    k.add("steel", *(cone((-3.2 + .0, 2.2 - .06 * i, .2 + .27 * i), (-2.6, 2.2 - .06 * i, .2 + .27 * i), .018, sides=8) for i in range(5)), *(cone((x, 2.25, 0), (x, 1.85, 1.6), .025, sides=8) for x in (-3.2, -2.6)))
    # swings
    for x in (.4, 4.0):
        for s in (-1, 1):
            k.add("blue", cone((x, 1 + s * 1.0, 0), (x, 1, 2.5), .045, sides=12))
        k.solid((x - .05, 0, 0), (x + .05, 2, 1.2))
    k.add("blue", cone((.3, 1, 2.5), (4.1, 1, 2.5), .05, sides=12)), k.solid((.3, .95, 2.45), (4.1, 1.05, 2.55))
    for x in (1.4, 3.0):
        k.fine("steel", *(cone((x + s * .22, 1, .5), (x + s * .22, 1, 2.5), .008, sides=5) for s in (-1, 1))), k.add("rubber", box((x - .24, .88, .46), (x + .24, 1.12, .5)))
    return k


# ---- fences and walls, 3 m each ----

@thing
def fence_wood():
    k = Kit("fence_wood", "Fence of pales, 3 m", "Fences")
    for x in (-1.45, 1.45):
        k.box("planks_white", (x - .05, -.02, 0), (x + .05, .08, 1.15))
    k.add("planks_white", *(box((-1.5, 0, z), (1.5, .035, z + .08)) for z in (.25, .8)))
    for x in np.arange(-1.42, 1.45, .142):
        k.add("planks_white", box((x - .042, -.022, .06), (x + .042, 0, 1.0)), prism([(x - .042, 0), (x + .042, 0), (x, .06)], 0, .022).moved((0, 0, 0)) if False else face((x - .042, -.022, 1.0), (x + .042, -.022, 1.0), (x, -.022, 1.07)), face((x + .042, 0, 1.0), (x - .042, 0, 1.0), (x, 0, 1.07)))
    k.solid((-1.5, -.03, 0), (1.5, .06, 1.05))
    return k


@thing
def fence_steel():
    k = Kit("fence_steel", "Fence of welded steel mesh, 3 m wide and 2 m high", "Fences")
    for x in (-1.5, 1.5):
        k.add("green", box((x - .03, -.03, 0), (x + .03, .03, 2.1)))
    k.fine("green", *(beam((x, 0, .05), (x, 0, 2.03), .006, .006) for x in np.arange(-1.45, 1.46, .1)), *(beam((-1.47, 0, z), (1.47, 0, z), .008, .008) for z in np.arange(.08, 2.05, .2)))
    k.solid((-1.5, -.03, 0), (1.5, .03, 2.05)), setattr(k, "reach", 160)
    return k


@thing
def fence_iron():
    k = Kit("fence_iron", "Fence of wrought iron on a low wall, 3 m", "Fences")
    k.box("ashlar", (-1.5, -.15, -.2), (1.5, .15, .5), skip="c", solid=True), k.box("curb", (-1.5, -.18, .5), (1.5, .18, .57))
    k.box("ashlar", (-1.5, -.2, -.2), (-1.1, .2, 1.95), skip="c", solid=True), k.box("curb", (-1.54, -.24, 1.95), (-1.06, .24, 2.05))
    k.add("black", *(beam((-1.1, 0, z), (1.5, 0, z), .03, .02) for z in (.75, 1.55))), k.fine("black", *(beam((x, 0, .57), (x, 0, 1.75), .016, .016) for x in np.arange(-.98, 1.5, .125)), *(cone((x, 0, 1.75), (x, 0, 1.87), .022, .001, 6) for x in np.arange(-.98, 1.5, .125))), k.solid((-1.1, -.03, .5), (1.5, .03, 1.85))
    return k


@thing
def wall_brick():
    k = Kit("wall_brick", "Garden wall of brick, 3 m", "Fences")
    k.box("brick_red", (-1.5, -.12, -.2), (1.5, .12, 1.7), skip="c", solid=True), k.box("concrete", (-1.5, -.16, 1.7), (1.5, .16, 1.78))
    return k


@thing
def wall_stone():
    k = Kit("wall_stone", "Dry stone wall, 3 m", "Fences")
    a, b = [(-.3, -.2), (.3, -.2), (.2, 1.0), (-.2, 1.0)], None
    q = [np.array(p) for p in a]
    for i in range(4):
        (y0, z0), (y1, z1) = q[i], q[(i + 1) % 4]
        k.add("stone", face((-1.5, y0, z0), (1.5, y0, z0), (1.5, y1, z1), (-1.5, y1, z1)) if i in (0, 1, 2, 3) and False else face(*((x, y, z) for x, y, z in (((-1.5, y1, z1), (-1.5, y0, z0), (1.5, y0, z0), (1.5, y1, z1)) if i in (1, 2) else ((-1.5, y1, z1), (-1.5, y0, z0), (1.5, y0, z0), (1.5, y1, z1))))))
    k.add("stone", face(*((1.5, y, z) for y, z in a)), face(*((-1.5, y, z) for y, z in a[::-1])))
    k.solid((-1.5, -.25, 0), (1.5, .25, 1.0))
    return k


@thing
def wall_concrete():
    k = Kit("wall_concrete", "Wall of concrete with barbed wire, 3 m", "Fences")
    k.box("concrete", (-1.5, -.08, -.2), (1.5, .08, 2.4), skip="c", solid=True), k.box("concrete", (-1.5, -.13, -.2), (-1.2, .13, 2.5), skip="c")
    k.fine("dark_steel", beam((-1.35, 0, 2.5), (-1.35, -.35, 3.0), .04, .04), *(cone((-1.35, -.35 * u, 2.5 + .5 * u), (1.65, -.35 * u, 2.5 + .5 * u), .004, sides=4) for u in (.3, .65, 1)), *(cone((x, -.35 * u - .03, 2.5 + .5 * u - .02), (x + .02, -.35 * u + .03, 2.5 + .5 * u + .02), .003, sides=4) for u in (.3, .65, 1) for x in np.arange(-1.3, 1.6, .14)))
    return k


@thing
def gate_steel():
    k = Kit("gate_steel", "Sliding gate of 6 m, closed", "Fences")
    for x in (-3.15, 3.15):
        k.box("concrete", (x - .15, -.15, -.2), (x + .15, .15, 2.2), skip="c", solid=True)
    k.add("anthracite", *(beam((-3, 0, z), (3, 0, z), .06, .08) for z in (.15, 1.95)), *(beam((x, 0, .15), (x, 0, 1.95), .06, .06) for x in (-2.97, 0, 2.97))), k.fine("anthracite", *(beam((x, 0, .15), (x, 0, 1.95), .022, .022) for x in np.arange(-2.85, 2.9, .12)))
    k.solid((-3, -.04, .1), (3, .04, 2)), k.add("yellow", box((2.85, -.35, 0), (3.3, -.17, .75)))
    k.light("lamp_amber", ball((3.15, 0, 2.28), .07, 12), (1, .5, .05), 2000)
    return k

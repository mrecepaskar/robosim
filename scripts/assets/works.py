"""Works of the library: power lines, a wind turbine, masts, tanks, building sites, bridges, and what robots need: pads, gates, markers, a ground station."""
import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from gltf import Part, merge
from kit import Kit, arc, ball, beam, box, cone, face, flat, path, picture_face, poster, prism, rounded, tilted, turned
from street import BOLD, HALF, ribbon

THINGS = {}
ALONG = np.array([1.0, 0, 0])


def thing(f):
    THINGS[f.__name__] = f
    return f


def named(name, **more):
    def keep(f):
        THINGS[name] = lambda: f(name, **more)
        return f
    return keep


def aruco(number, size):
    """The picture of a marker of DICT_4X4_50; its function has another name since OpenCV 4.7."""
    words = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    return cv2.aruco.generateImageMarker(words, number, size) if hasattr(cv2.aruco, "generateImageMarker") else cv2.aruco.drawMarker(words, number, size)


def lattice(k, colour, half, z0, z1, bays, leg=.12, brace=.06, at=(0, 0), fine=False):
    """A square mast of angle bars; half(z) is half its width."""
    corner = lambda i, z: np.array([at[0] + half(z) * (1, -1, -1, 1)[i % 4], at[1] + half(z) * (1, 1, -1, -1)[i % 4], z])
    zs = [z0]
    grow = np.array([half(z0 + (z1 - z0) * t) for t in np.linspace(0, 1, bays)])  # wide bays below, narrow ones above
    for g in np.cumsum(grow / grow.sum())[:-1]:
        zs.append(z0 + (z1 - z0) * g)
    zs.append(z1)
    for a, b in zip(zs, zs[1:]):
        for i in range(4):
            k.add(colour, beam(corner(i, a), corner(i, b), leg, leg))
            k.add(colour, beam(corner(i, a), corner(i + 1, b), brace, brace), beam(corner(i + 1, a), corner(i, b), brace, brace), beam(corner(i, b), corner(i + 1, b), brace, brace), fine=fine)


def sag(a, b, deep, steps=24):
    """A wire between two points that hangs through."""
    a, b = np.array(a, float), np.array(b, float)
    return [a + (b - a) * t - np.array([0, 0, 4 * deep * t * (1 - t)]) for t in np.linspace(0, 1, steps + 1)]


def wire(points, r):
    """As thin as it is, with six sides and no joints."""
    return merge([cone(a, b, r, sides=6, caps=False) for a, b in zip(points, points[1:])])


def insulator(top, long, r=.13, discs=8):
    return turned([q for i in range(discs) for q in ((.03, -long * i / discs), (r, -long * (i + .35) / discs), (r * .9, -long * (i + .6) / discs), (.03, -long * (i + .7) / discs))], top, 12, 20)


# ---- power ----

ARMS = ((17.5, 5.2), (22.0, 4.0), (26.5, 3.0))


@thing
def pylon_lattice():
    k = Kit("pylon_lattice", "Pylon of 31 m for a high-voltage line along x", "Power")
    lattice(k, "zinc", lambda z: 2.6 - 2.0 * min(1, z / 17.0) + (0 if z < 17 else -.2 * (z - 17) / 14), 0, 30, 13)
    k.add("zinc", *(beam((s * .4, t * .4, 30), (0, 0, 31.2), .1, .1) for s in (-1, 1) for t in (-1, 1)))
    for z, reach in ARMS:
        for s in (-1, 1):
            tip = np.array([0, s * reach, z])
            for x in (-.55, .55):
                k.add("zinc", beam((x, s * .55, z), tip, .09, .09), beam((x, s * .55, z + 1.4), tip, .07, .07))
                for t in (.25, .5, .75):
                    low, high = np.array([x, s * .55, z]) * (1 - t) + tip * t, np.array([x, s * .55, z + 1.4]) * (1 - t) + tip * t
                    k.fine("zinc", beam(low, high, .05, .05), beam(low, low * [-1, 1, 1], .05, .05))
            k.add("glass_green", insulator(tip, 1.9)), k.solid(np.array([-.5, min(s * .5, s * reach), z]), (.5, max(s * .5, s * reach), z + .6))
    for i in range(4):
        x, y = 2.6 * (1, -1, -1, 1)[i], 2.6 * (1, 1, -1, -1)[i]
        k.add("concrete", box((x - .5, y - .5, -.4), (x + .5, y + .5, .35)))
    k.add(poster("danger_volt", danger()), picture_face((-.3, -2.42, 2.2), (.6, 0, 0), (0, 0, .6))), k.solid((-2.4, -2.4, 0), (2.4, 2.4, 9)), k.solid((-1.4, -1.4, 9), (1.4, 1.4, 17)), k.solid((-.6, -.6, 17), (.6, .6, 31))
    return k


def danger():
    im = Image.new("RGB", (256, 256), (245, 190, 10))
    d = ImageDraw.Draw(im)
    d.polygon([(128, 18), (244, 226), (12, 226)], (20, 20, 20)), d.polygon([(128, 46), (220, 212), (36, 212)], (245, 190, 10))
    d.polygon([(146, 70), (94, 142), (124, 142), (108, 200), (166, 124), (134, 124)], (20, 20, 20))
    return im


@thing
def pylon_wires_200():
    k = Kit("pylon_wires_200", "Wires for 200 m between two pylon_lattice, from the middle to both sides along x", "Power")
    k.reach = 1e9
    for z, reach in ARMS:
        for s in (-1, 1):
            line = sag((-100, s * reach, z - 1.95), (100, s * reach, z - 1.95), 5.5, 40)
            k.add("dark_steel", wire(line, .022))
            for a, b in zip(line[::4], line[4::4]):
                hit(k, a, b, .05)
    line = sag((-100, 0, 31.2), (100, 0, 31.2), 4.2, 40)
    k.add("dark_steel", wire(line, .014)), [hit(k, a, b, .05) for a, b in zip(line[::4], line[4::4])]
    for x in (-60, -20, 20, 60):  # balls for aircraft
        k.add("red" if abs(x) > 30 else "white", ball((x, 0, 31.2 - 4.2 * (1 - (x / 100) ** 2)), .3, 16))
    return k


def hit(k, a, b, r):
    """A bar that things can hit, between any two points."""
    a, b = np.array(a, float), np.array(b, float)
    d, c = b - a, (a + b) / 2
    long = np.linalg.norm(d)
    k.solids.append(f"<pose>{c[0]:.3f} {c[1]:.3f} {c[2]:.3f} 0 {np.arccos(d[2] / long):.5f} {np.arctan2(d[1], d[0]):.5f}</pose><geometry><cylinder><radius>{r:.3f}</radius><length>{long:.3f}</length></cylinder></geometry>")


@thing
def pole_wood():
    k = Kit("pole_wood", "Wooden pole of 9 m for a power line along x", "Power")
    k.add("wood_dark", cone((0, 0, 0), (0, 0, 9), .15, .10, 14)), k.pillar(0, 0, 0, 9, .14)
    k.add("wood", box((-.06, -1.1, 8.3), (.06, 1.1, 8.42))), k.fine("zinc", *(beam((0, s * .7, 8.3), (0, s * .1, 7.7), .04, .015) for s in (-1, 1)), box((-.1, -.13, 8.33), (.1, .13, 8.39)))
    for y in (-1, 0, 1):
        z = 8.42 if y else 9.0
        k.add("zinc", cone((0, y, z), (0, y, z + .12), .012, sides=8)), k.add("terracotta", turned([(0, 0), (.05, 0), (.06, .05), (.035, .07), (.055, .10), (.03, .13), (.04, .16), (0, .17)], (0, y, z + .08), 14))
    k.fine("dark_steel", *(cone((s * .13, 0, z), (s * .28, 0, z), .01, sides=6) for z in np.arange(2.6, 8, .8) for s in (-1, 1)))
    return k


@thing
def pole_wires_40():
    k = Kit("pole_wires_40", "Wires for 40 m between two pole_wood, from the middle to both sides along x", "Power")
    k.reach = 1e9
    for y in (-1, 0, 1):
        z = 8.66 if y else 9.24
        line = sag((-20, y, z), (20, y, z), .7, 16)
        k.add("dark_steel", wire(line, .008)), [hit(k, a, b, .03) for a, b in zip(line[::4], line[4::4])]
    return k


@thing
def wind_turbine():
    k = Kit("wind_turbine", "Wind turbine: hub at 80 m, a rotor of 82 m that turns", "Power")
    k.reach = 900
    k.add("white", turned([(2.1, 0), (2.1, .25), (2.0, .3), (1.25, 77.8), (0, 77.8)], sides=48)), k.add("concrete", turned([(4.2, 0), (4.2, .18), (2.2, .3)], sides=40))
    k.add("grey", box((-.45, -2.12, .3), (.45, -1.9, 2.5))), k.fine("zinc", *(box((-.6, -2.1 - .28 * (4 - i), 0), (.6, -2.05, .3 * i / 4 + .06)) for i in range(4)))
    k.pillar(0, 0, 0, 78, 1.8)
    # The rotor looks to -x, into a wind that blows along x.
    house = [(-3.2, 1.45), (-2.8, 1.75), (4.5, 1.9), (7.0, 1.6), (7.3, 1.2)]
    ringed = lambda x, r: [np.array([x, r * np.sign(np.cos(v)) * abs(np.cos(v)) ** .45, 80 + r * np.sign(np.sin(v)) * abs(np.sin(v)) ** .45]) for v in np.linspace(0, 2 * np.pi, 33)[:-1]]
    k.add("white", loft([ringed(*q) for q in house]))
    k.solid((-3.2, -1.9, 78.1), (7.3, 1.9, 81.9))
    k.fine("zinc", cone((6, 0, 81.7), (6, 0, 83.2), .03, sides=8), cone((5.8, -.5, 83), (6.2, .5, 83), .02, sides=8)), k.light("lamp_red", ball((5.2, 0, 82.1), .22), (1, .06, .03), 6000, 900, 60, (5.2, 0, 83))
    rotor = Kit("wind_turbine", "", "")
    rotor.add("white", tilted(turned([(1.5, 0), (1.5, .9), (1.35, 1.6), (.95, 2.2), (.45, 2.55), (0, 2.65)], sides=36), -90, (0, 1, 0)))
    rotor.add("white", tilted(turned([(0, 0), (1.5, 0)], sides=36), -90, (0, 1, 0)))
    for i in range(3):
        rows = []
        for r in np.concatenate([np.linspace(1.2, 6, 4), np.linspace(8, 39.5, 15), [40.6, 41]]):
            t = np.clip((r - 2.5) / 6, 0, 1)
            chord = 1.9 * (1 - t) + t * (3.3 - 2.55 * np.clip((r - 8.5) / 32.5, 0, 1) ** .85)
            chord *= 1 if r < 40 else .55 if r < 40.8 else .1
            thick = 1.9 * (1 - t) + t * chord * (.3 - .14 * np.clip((r - 8) / 25, 0, 1))
            twist = np.radians(16 * (1 - np.clip(r / 38, 0, 1)) ** 1.6 + 1) * t
            w = np.linspace(0, 2 * np.pi, 25)[:-1]
            x = (.5 * np.cos(w) - .5) * chord + chord * (.5 * (1 - t) + .32 * t)
            y = thick / 2 * np.sin(w) * ((1 - t) + t * (.62 + .55 * np.cos(w)))
            a, b = x * np.cos(twist) - y * np.sin(twist), x * np.sin(twist) + y * np.cos(twist)
            rows.append([np.array([-1.0 + q - .035 * max(0, r - 10) * .9, p, r]) for p, q in zip(a, b)])
        rotor.add("white", tilted(loft(rows), 120 * i, (1, 0, 0)))
    k.links.append(("rotor", rotor, (-3.3, 0, 80), 21000, (1.05e7, 5.3e6, 5.3e6)))
    k.joints.append('<joint name="base" type="fixed"><parent>world</parent><child>link</child></joint>\n    <joint name="rotor_joint" type="revolute"><parent>link</parent><child>rotor</child><axis><xyz>1 0 0</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis></joint>\n'
                    '    <plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController"><joint_name>rotor_joint</joint_name><initial_velocity>1.4</initial_velocity></plugin>')
    k.mass = 250000
    return k


def loft(rows, ends=True):
    """A skin over closed outlines of equally many points, with smooth normals."""
    m, n = len(rows), len(rows[0])
    p = np.array([np.vstack([r, r[:1]]) for r in rows])
    du = np.gradient(p, axis=0) if m > 1 else p
    dv = np.roll(p[:, :-1], -1, 1) - np.roll(p[:, :-1], 1, 1)
    dv = np.concatenate([dv, dv[:, :1]], 1)
    normal = np.cross(dv, du)
    normal /= np.maximum(np.linalg.norm(normal, axis=2), 1e-9)[..., None]
    middle = p.mean(1, keepdims=True)
    if ((p - middle) * normal).sum() < 0:
        normal = -normal
    i, j = np.meshgrid(np.arange(m - 1), np.arange(n), indexing="ij")
    a, b, c, d = (i * (n + 1) + j).ravel(), (i * (n + 1) + j + 1).ravel(), ((i + 1) * (n + 1) + j + 1).ravel(), ((i + 1) * (n + 1) + j).ravel()
    f = np.concatenate([np.stack([a, b, c], 1), np.stack([a, c, d], 1)])
    q, nn = p.reshape(-1, 3), normal.reshape(-1, 3)
    t = q[f]
    wrong = (np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]) * nn[f].mean(1)).sum(1) < 0
    f[wrong] = f[wrong][:, ::-1]
    uv = np.column_stack([np.tile(np.arange(n + 1) / n, m), np.repeat(np.arange(m), n + 1) / m])
    out = [Part("", q, nn, uv, f)]
    if ends:
        for row, other in ((rows[0], rows[1]), (rows[-1], rows[-2])):
            r = np.array(row)
            away = r.mean(0) - np.array(other).mean(0)
            g = face(*r)
            out.append(g if (g.n[0] @ away) > 0 else face(*r[::-1]))
    return merge(out)


@thing
def solar_table():
    k = Kit("solar_table", "Solar panels: a row of 24 modules, 12.5 m, that look to -y", "Power")
    k.reach = 160
    lean = 25
    put = lambda q: tilted(q, lean, (1, 0, 0), (0, 0, 1.5))
    for i in range(12):
        for j in range(2):
            x, y = -6.24 + i * 1.04, -1.72 + j * 1.74
            k.add("solar", put(box((x + .02, y + .02, 1.505), (x + 1.0, y + 1.70, 1.52), "aAbBc")))
            k.add("zinc", put(box((x + .005, y, 1.48), (x + 1.015, y + 1.72, 1.505))))
            k.fine("light_grey", *(put(box((x + .02 + .163 * a - .0015, y + .02, 1.52), (x + .02 + .163 * a + .0015, y + 1.70, 1.5212), "aAbBc")) for a in range(1, 6)), *(put(box((x + .02, y + .02 + .168 * b - .0012, 1.52), (x + 1.0, y + .02 + .168 * b + .0012, 1.5211), "aAbBc")) for b in range(1, 10)))
    for y in (-1.2, -.2, .7, 1.4):
        k.add("zinc", put(box((-6.25, y - .025, 1.42), (6.25, y + .025, 1.48))))
    for x in np.linspace(-5.4, 5.4, 5):
        k.add("zinc", put(box((x - .04, -1.6, 1.34), (x + .04, 1.6, 1.42))), box((x - .05, -.95, 0), (x + .05, -.85, 1.02)), box((x - .05, .85, 0), (x + .05, .95, 1.85))), k.pillar(x, -.9, 0, 1, .05), k.pillar(x, .9, 0, 1.8, .05)
    a = np.radians(lean)
    k.solids.append(f"<pose>0 0 1.5 {a:.4f} 0 0</pose><geometry><box><size>12.5 3.5 0.08</size></box></geometry>")
    return k


@thing
def transformer_box():
    k = Kit("transformer_box", "Transformer station of a street", "Power")
    k.box("concrete", (-1.55, -1.25, 0), (1.55, 1.25, .18), solid=True), k.add("plaster_grey", box((-1.45, -1.15, .18), (1.45, 1.15, 2.2))), k.solid((-1.45, -1.15, .18), (1.45, 1.15, 2.4))
    k.add("anthracite", box((-1.6, -1.3, 2.2), (1.6, 1.3, 2.36)))
    for i in range(3):
        x = -1.32 + i * .88
        k.add("green", box((x, -1.18, .28), (x + .84, -1.15, 2.12))), k.fine("black", box((x + .7, -1.21, 1.1), (x + .74, -1.18, 1.3)), *(box((x + .16, -1.19, z), (x + .68, -1.18, z + .018)) for z in np.arange(1.55, 1.95, .045)))
        k.fine(poster("danger_volt", danger()), picture_face((x + .22, -1.185, .85), (.36, 0, 0), (0, 0, .36)))
    k.fine("black", *(box((1.45, y, z), (1.465, y + .7, z + .02)) for y in (-.9, .2) for z in np.arange(.5, 1.9, .06)))
    return k


# ---- masts and tanks ----

@thing
def cell_tower():
    k = Kit("cell_tower", "Lattice mast of 42 m with radio antennas and red lights", "Works")
    k.reach = 260
    lattice(k, "zinc", lambda z: 1.9 - 1.45 * z / 40, 0, 40, 17, .12, .055)
    k.add("zinc", cone((0, 0, 39.5), (0, 0, 43), .05, .03)), k.add("concrete", box((-2.6, -2.6, -.3), (2.6, 2.6, .15)))
    for z in (33, 37):
        k.add("dark_steel", *(cone(a, b, .035, sides=8) for a, b in zip(arc((0, 0, z), 1.15, 0, 360, 12, up=(0, 1, 0)), arc((0, 0, z), 1.15, 30, 390, 12, up=(0, 1, 0)))))
        for a in np.radians((0, 120, 240)):
            for off in (-.35, .35):
                w = a + off
                c = np.array([np.cos(w), np.sin(w), 0])
                k.add("offwhite", rounded((-.09, -.17, z - 1.2), (.09, .17, z + 1.2), .05).moved(tuple(c * 1.3), w))
                k.fine("grey", box((-.1, -.15, z - .3), (.1, .15, z + .3)).moved(tuple(c * .95), w)), k.fine("black", cone(c * 1.3 + [0, 0, z - 1.35], c * 1.3 + [0, 0, z - 1.2], .02, sides=6))
    for z, a in ((28, .5), (25.5, 2.4), (30, 4.1)):  # dishes
        c = np.array([np.cos(a), np.sin(a), 0])
        k.add("white", tilted(turned([(0, 0), (.35, .03), (.6, .14), (.6, .34), (0, .36)], sides=24), 90, (-c[1], c[0], 0)).moved(tuple(c * .85 + [0, 0, z])))
    k.fine("dark_steel", *(cone((.16, .0, z), (-.16, .0, z), .012, sides=6) for z in np.arange(.4, 39, .35)), cone((.16, 0, 0), (.16, 0, 39.5), .02, sides=6), cone((-.16, 0, 0), (-.16, 0, 39.5), .02, sides=6))
    for i, z in enumerate((21.5, 43)):
        k.light("lamp_red", ball((0 if i else 1.2, 0, z), .13, 12), (1, .05, .03), 6000, 500, 40, (0 if i else 1.8, 0, z + .3))
    k.add("light_grey", box((-1.4, 3.2, .1), (1.4, 5.2, 2.6))), k.solid((-1.4, 3.2, 0), (1.4, 5.2, 2.6)), k.add("concrete", box((-1.8, 2.9, -.2), (1.8, 5.5, .1))), k.fine("dark_steel", box((-.45, 3.17, .15), (.45, 3.2, 2.2)))
    k.solid((-1.7, -1.7, 0), (1.7, 1.7, 14)), k.solid((-1.2, -1.2, 14), (1.2, 1.2, 28)), k.solid((-1.3, -1.3, 28), (1.3, 1.3, 40)), k.pillar(0, 0, 40, 43, .06)
    return k


@thing
def water_tower():
    k = Kit("water_tower", "Water tower of 24 m on six legs", "Works")
    k.add("offwhite", turned([(0, 15.2), (1.6, 15.6), (3.4, 17.0), (3.9, 18.4), (3.9, 21.6), (3.7, 21.9), (.4, 23.6), (.4, 24.0), (0, 24.1)], sides=48))
    k.add("dark_steel", turned([(3.92, 18.3), (4.7, 18.3), (4.7, 18.4), (3.92, 18.4)], sides=48)), k.add("offwhite", cone((0, 0, 0), (0, 0, 15.6), .45, sides=20))
    ringed = [tuple(p) for p in arc((0, 0, 18.4), 4.65, 0, 360, 24, up=(0, 1, 0))]
    k.rail(ringed, 1.05, "dark_steel", .4)
    legs = [np.array([np.cos(a), np.sin(a), 0]) for a in np.radians(np.arange(6) * 60 + 30)]
    for i, c in enumerate(legs):
        d = legs[(i + 1) % 6]
        at = lambda e, z: e * (4.6 - 1.0 * z / 18) + np.array([0, 0, z])
        k.add("offwhite", cone(at(c, 0), at(c, 18.2), .17, sides=14)), k.add("concrete", box(tuple(c * 4.6 - [.45, .45, .3]), tuple(c * 4.6 + [.45, .45, .25])))
        for z0, z1 in ((.3, 6), (6, 12), (12, 17.6)):
            k.add("dark_steel", cone(at(c, z0), at(d, z1), .025, sides=6), cone(at(d, z0), at(c, z1), .025, sides=6)), k.add("offwhite", cone(at(c, z1), at(d, z1), .07, sides=8)) if z1 < 17 else None
        hit(k, at(c, 0), at(c, 18.2), .17)
    k.fine("dark_steel", *(cone((.62, -.2, z), (.62, .2, z), .012, sides=6) for z in np.arange(.4, 15.4, .32)), *(cone((.62, s * .2, 0), (.62, s * .2, 15.4), .02, sides=6) for s in (-1, 1)))
    k.pillar(0, 0, 0, 15.6, .45), k.pillar(0, 0, 15.4, 23.2, 3.9)
    k.light("lamp_red", ball((0, 0, 24.2), .14, 12), (1, .05, .03), 6000, 400, 40, (0, 0, 24.7))
    return k


@thing
def silo():
    k = Kit("silo", "Two grain silos of 14 m with a bucket elevator", "Farm")
    for x in (-3.4, 3.4):
        waves = [(3.0 + .025 * np.sin(z * 2 * np.pi / .27), z) for z in np.arange(.3, 11.2, .045)]
        k.add("zinc", turned(waves, (x, 0, 0), 48, 80), turned([(3.15, 11.15), (3.15, 11.25), (.5, 13.0), (.5, 13.4), (0, 13.55)], (x, 0, 0), 48)), k.add("concrete", turned([(3.4, 0), (3.4, .3), (0, .3)], (x, 0, 0), 48)), k.pillar(x, 0, 0, 12.2, 3.1)
        k.fine("zinc", *(beam((x + 3.0 * np.cos(a), 3.0 * np.sin(a), .3), (x + 3.0 * np.cos(a), 3.0 * np.sin(a), 11.2), .08, .08) for a in np.radians(np.arange(0, 360, 20))))
        k.fine("dark_steel", *(cone((x - .2, -3.16, z), (x + .2, -3.16, z), .012, sides=6) for z in np.arange(.5, 11.4, .3)), *(cone((x + s * .2, -3.16, .3), (x + s * .2, -3.16, 11.6), .02, sides=6) for s in (-1, 1)), *(turned([(.42, z), (.44, z), (.44, z + .06), (.42, z + .06)], (x, -3.45, 0), 16) for z in np.arange(3, 11.4, 1.1)))
    k.add("green", box((-.3, .2, 0), (.3, .75, 15.6)), box((-.45, .05, 15.4), (.45, .9, 16.3)), box((-.45, 0, 0), (.45, .95, 1.1))), k.solid((-.45, 0, 0), (.45, .95, 16.3))
    k.add("zinc", *(cone((s * .3, .47, 15.4), (s * 3.3, .1, 13.5), .13, sides=12) for s in (-1, 1)))
    k.box("concrete", (-7, -4, -.2), (7, 4, .06))
    return k


@thing
def chimney_stack():
    k = Kit("chimney_stack", "Brick chimney of a factory, 45 m", "Works")
    k.add("brick_red", turned([(2.5, 0), (2.5, 3.2), (2.2, 3.5), (1.25, 44), (1.5, 44.4), (1.5, 45.2), (1.1, 45.2), (1.05, 43)], sides=40)), k.add("black", turned([(1.1, 43.5), (0, 43.5)][::-1], sides=24)), k.add("concrete", turned([(2.6, 3.1), (2.65, 3.4), (2.2, 3.55)], sides=40))
    for z in np.arange(8, 44, 6):
        r = 2.2 - .95 * (z - 3.5) / 40.5
        k.add("dark_steel", turned([(r + .02, z), (r + .05, z), (r + .05, z + .12), (r + .01, z + .12)], sides=40))
    for z in (36, 39, 42):
        r = 2.2 - .95 * (z - 3.5) / 40.5
        k.add("white" if z == 39 else "red", turned([(r + .012, z), (r + .012 - .95 / 40.5 * 3, z + 3)], sides=40))
    k.fine("dark_steel", *(cone((-.2, -2.35 + .0235 * z, z), (.2, -2.35 + .0235 * z, z), .013, sides=6) for z in np.arange(3.6, 45, .33)))
    for a in (0, 2.1, 4.2):
        k.light("lamp_red", ball((1.6 * np.cos(a), 1.6 * np.sin(a), 45.0), .13, 12), (1, .05, .03), 6000, 300 if a == 0 else 0, 40, (2.3, 0, 45.4)) if a == 0 else k.light("lamp_red", ball((1.6 * np.cos(a), 1.6 * np.sin(a), 45.0), .13, 12), (1, .05, .03), 6000)
    k.pillar(0, 0, 0, 15, 2.35), k.pillar(0, 0, 15, 30, 1.9), k.pillar(0, 0, 30, 45.2, 1.5)
    return k


@thing
def oil_tank():
    k = Kit("oil_tank", "Storage tank of 14 m with a stair around it", "Works")
    r, h = 7.0, 9.0
    k.add("offwhite", turned([(r, .2), (r, h), (r + .1, h), (r + .1, h + .08), (r - .1, h + .1), (0, h + .9)], sides=72)), k.add("concrete", turned([(r + .5, 0), (r + .5, .2), (r, .2)], sides=72)), k.pillar(0, 0, 0, h + .3, r)
    k.fine("light_grey", *(turned([(r + .004, z), (r + .012, z), (r + .012, z + .03), (r + .004, z + .03)], sides=72) for z in (2.0, 3.8, 5.6, 7.4)))
    at = lambda a, q, z: np.array([q * np.cos(a), q * np.sin(a), z])
    steps = 44
    for i in range(steps):
        a, z = np.radians(-90 + i * 2.5), .2 + (h - .2) * (i + 1) / steps
        k.add("dark_steel", beam(at(a, r + .05, z), at(a, r + .85, z), .27, .03))
        if i % 4 == 0:
            k.fine("yellow", cone(at(a, r + .82, z), at(a, r + .82, z + 1.05), .018, sides=6)), k.fine("dark_steel", beam(at(a, r, z - .5), at(a, r + .85, z - .05), .05, .05))
    line = [at(np.radians(-90 + i * 2.5), r + .82, .2 + (h - .2) * (i + 1) / steps + 1.05) for i in range(0, steps + 1, 2)]
    k.fine("yellow", wire(line, .02), wire([p - [0, 0, .5] for p in line], .015))
    k.rail([tuple(p) for p in arc((0, 0, h + .1), r - .1, 0, 360, 48, up=(0, 1, 0))], 1.05, "yellow", 1.2, .014)
    k.add("zinc", path([(r - .2, 0, .8), (r + 1.4, 0, .8), (r + 1.4, 0, .15), (r + 3, 0, .15)], .16, 14)), k.fine("red", tilted(turned([(.0, 0), (.24, 0), (.24, .04), (0, .04)], sides=20), 0, (1, 0, 0)).moved((r + .75, 0, 1.25))), k.fine("dark_steel", cone((r + .75, 0, .8), (r + .75, 0, 1.25), .03, sides=8), cone((r + .55, 0, .8), (r + .95, 0, .8), .24, sides=16))
    return k


@thing
def pipe_rack():
    k = Kit("pipe_rack", "Pipes on a steel rack, 12 m along x", "Works")
    for x in (-5, 0, 5):
        for y in (-1.4, 1.4):
            k.add("dark_steel", box((x - .1, y - .1, 0), (x + .1, y + .1, 5.6))), k.solid((x - .1, y - .1, 0), (x + .1, y + .1, 5.6)), k.add("concrete", box((x - .3, y - .3, -.3), (x + .3, y + .3, .15)))
        for z in (3.8, 5.4):
            k.add("dark_steel", box((x - .09, -1.7, z), (x + .09, 1.7, z + .2)))
    for z, pipes in ((4.0, ((-1.15, .2, "zinc"), (-.55, .14, "yellow"), (-.1, .11, "red"), (.45, .22, "offwhite"), (1.1, .16, "zinc"))), (5.6, ((-1.1, .26, "offwhite"), (-.35, .16, "green"), (.2, .16, "zinc"), (.95, .3, "zinc")))):
        for y, r, colour in pipes:
            k.add(colour, cone((-6, y, z + r), (6, y, z + r), r, sides=20)), k.fine("dark_steel", *(cone((x - .04, y, z + r), (x + .04, y, z + r), r * 1.35, sides=20) for x in (-5.9, 5.9)))
        k.solid((-6, -1.4, z), (6, 1.3, z + .5))
    k.fine("dark_steel", *(beam((x, y, 3.0), (x + s * .9, y, 3.8), .08, .08) for x in (-5, 0, 5) for y in (-1.4, 1.4) for s in (-1, 1) if abs(x + s) < 6))
    return k


# ---- building sites ----

@thing
def tower_crane():
    k = Kit("tower_crane", "Tower crane: 40 m high, jib of 38 m along x", "Building site")
    k.reach = 260
    lattice(k, "yellow", lambda z: .85, 0, 38, 22, .16, .07), k.box("concrete", (-2.6, -2.6, -.3), (2.6, 2.6, .5), solid=True), k.solid((-.95, -.95, 0), (.95, .95, 40))
    k.add("dark_steel", turned([(1.2, 38), (1.2, 38.7), (0, 38.7)], sides=28))
    for x, z in ((0, 38.7),):
        lattice(k, "yellow", lambda q: .75 - .6 * (q - 38.7) / 7.3, 38.7, 46, 4, .13, .06)
    n = 26
    for i in range(n):  # the jib is a triangle in section
        a, b = .8 + (38 - .8) * i / n, .8 + (38 - .8) * (i + 1) / n
        for s in (-1, 1):
            k.add("yellow", beam((a, s * .6, 40), (b, s * .6, 40), .1, .1)), k.add("yellow", beam((a, s * .6, 40), ((a + b) / 2, 0, 41.1), .05, .05), beam(((a + b) / 2, 0, 41.1), (b, s * .6, 40), .05, .05))
        k.add("yellow", beam((a, 0, 41.1), (b, 0, 41.1), .09, .09)), k.fine("yellow", beam((a, -.6, 40), (a, .6, 40), .05, .05))
    for s in (-1, 1):
        k.add("yellow", beam((-.8, s * .6, 40), (-13, s * .6, 40), .14, .2))
    k.add("zinc", box((-13, -.6, 40.05), (-1, .6, 40.09))), k.rail([(-13, .65, 40), (-1, .65, 40)], 1.0, "yellow", 1.2), k.rail([(-13, -.65, 40), (-1, -.65, 40)], 1.0, "yellow", 1.2)
    for i in range(4):
        k.add("concrete", box((-12.8 + i * .85, -.7, 38.0), (-12.05 + i * .85, .7, 40.6)))
    k.add("dark_steel", *(cone((0, y, 46), p, .03, sides=6) for y, p in ((-.1, (-12, -.5, 40.1)), (.1, (-12, .5, 40.1)), (0, (14, 0, 41.1)), (0, (28, 0, 41.1)))))
    k.add("white", box((.9, -2.2, 38.0), (2.5, -.95, 40.0))), k.add("glass_dark", box((2.5, -2.1, 38.6), (2.52, -1.05, 39.8)), box((1.2, -2.22, 38.7), (2.4, -2.2, 39.8)))
    k.add("dark_steel", box((21.2, -.7, 39.6), (22.8, .7, 39.85)), *(cone((x, y, 39.6), (22, 0, 22.6), .012, sides=6) for x in (21.4, 22.6) for y in (-.4, .4))), k.add("yellow", box((21.7, -.15, 21.9), (22.3, .15, 22.6))), k.add("dark_steel", path([(22, 0, 21.9), *arc((22, 0, 21.55), .2, 90, -120, 8)], .04, 8))
    k.solid((.8, -.6, 39.9), (38, .6, 41.1)), k.solid((-13, -.7, 38), (-.8, .7, 40.3)), k.light("lamp_red", ball((0, 0, 46.2), .14, 12), (1, .05, .03), 6000, 400, 40, (0, 0, 46.8)), k.light("lamp_red", ball((38, 0, 41.3), .12, 12), (1, .05, .03), 6000)
    return k


@thing
def scaffolding():
    k = Kit("scaffolding", "Scaffolding: 12.5 m along x, four floors", "Building site")
    k.reach = 200
    for x in np.arange(-6.25, 6.3, 2.5):
        for y in (0, .8):
            k.add("zinc", cone((x, y, .1), (x, y, 9.2), .024, sides=8)), k.fine("dark_steel", box((x - .08, y - .08, 0), (x + .08, y + .08, .02)), cone((x, y, 0), (x, y, .15), .02, sides=6)), k.pillar(x, y, 0, 9.2, .03)
    for i, z in enumerate((2.1, 4.1, 6.1, 8.1)):
        k.add("deck", box((-6.25, .05, z), (6.25, .75, z + .045))), k.solid((-6.25, .05, z), (6.25, .75, z + .045))
        k.add("zinc", *(cone((-6.25, 0, z + h), (6.25, 0, z + h), .02, sides=6) for h in (.55, 1.05))), k.add("wood_light", box((-6.25, -.02, z + .045), (6.25, .01, z + .2)))
        k.fine("zinc", *(cone((x, 0, z), (x, .8, z), .02, sides=6) for x in np.arange(-6.25, 6.3, 2.5)))
        k.add("zinc", cone((-6.25 if i % 2 else -3.75, -.02, z - 2), (-3.75 if i % 2 else -6.25, -.02, z), .02, sides=6), cone((6.25 if i % 2 else 3.75, -.02, z - 2), (3.75 if i % 2 else 6.25, -.02, z), .02, sides=6))
        k.fine("dark_steel", *(cone((x, .25, z - 1.95), (x, .35, z), .015, sides=6) for x in (1.35, 1.75)), *(cone((1.35, .25 + .1 * t, z - 1.95 + 1.95 * t), (1.75, .25 + .1 * t, z - 1.95 + 1.95 * t), .012, sides=6) for t in np.linspace(.05, .95, 7)))
    return k


@thing
def site_fence():
    k = Kit("site_fence", "Mobile fence of a building site, 10.5 m along x", "Building site")
    k.reach = 90
    for i in range(3):
        x = -5.25 + 3.5 * i
        k.add("zinc", path([(x + .06, 0, .1), (x + .06, 0, 2.0), (x + 3.44, 0, 2.0), (x + 3.44, 0, .1)], .02, 8), cone((x + .06, 0, .25), (x + 3.44, 0, .25), .015, sides=6))
        k.fine("zinc", *(cone((u, 0, .25), (u, 0, 2.0), .0022, sides=4, caps=False) for u in np.arange(x + .16, x + 3.42, .1)), *(cone((x + .06, 0, z), (x + 3.44, 0, z), .0022, sides=4, caps=False) for z in np.arange(.45, 2, .2)))
    for x in (-5.25, -1.75, 1.75, 5.25):
        k.add("concrete", rounded((x - .11, -.33, 0), (x + .11, .33, .13), .04))
    k.solid((-5.25, -.03, .1), (5.25, .03, 2.0))
    return k


@thing
def site_office():
    k = Kit("site_office", "Two office containers, one on the other, with a stair", "Building site")
    k.reach = 160
    wall = lambda z0: lambda x, z, y=0.0: (np.array([-3 + x, -1.245 + y, z0 + z]), 0.0)  # windows and doors stand before the sheets
    for z in (0, 2.75):
        k.add("sheet_white", box((-3, -1.2, z + .15), (3, 1.2, z + 2.55))), k.solid((-3, -1.2, z), (3, 1.2, z + 2.7))
        k.add("blue", *(box((x - .08, y - .08, z), (x + .08, y + .08, z + 2.7)) for x in (-2.95, 2.95) for y in (-1.15, 1.15)), box((-3.03, -1.23, z), (3.03, 1.23, z + .16)), box((-3.03, -1.23, z + 2.54), (3.03, 1.23, z + 2.7)))
        k.window(wall(z), 1.7, .95, 1.8, 1.2, .04, frame="white", leaves=2), k.door(wall(z), 4.7, .16, .95, 2.05, .04, look="light_grey", step=False)
    k.add("zinc", box((-3, -2.25, 2.72), (3, -1.22, 2.78))), k.solid((-3, -2.25, 2.7), (3, -1.22, 2.78)), k.rail([(-3, -1.25, 2.78), (-3, -2.22, 2.78), (3, -2.22, 2.78)], 1.05, "dark_steel", .3)
    for i in range(12):
        x, z = 6.0 - i * .25, .23 * (i + 1)
        k.add("zinc", box((x - .14, -2.2, z - .03), (x + .14, -1.3, z)))
    k.add("dark_steel", *(beam((6.1, y, .05), (3.05, y, 2.78), .04, .2) for y in (-2.22, -1.28)), *(beam((6.1, y, 1.05), (3.05, y, 3.8), .04, .04) for y in (-2.22, -1.28)), *(box((x - .04, -2.24, 0), (x + .04, -2.16, 2.72)) for x in (-2.9, 0, 2.9)))
    k.solids.append(f"<pose>4.55 -1.75 1.36 0 {np.arctan2(2.76, 3.05):.4f} 0</pose><geometry><box><size>4.1 0.9 0.08</size></box></geometry>")
    return k


@thing
def pallet_bricks():
    k = Kit("pallet_bricks", "Pallet with bricks", "Building site")
    pallet(k), k.add("brick_red", box((-.55, -.36, .145), (.55, .36, .98), "c")), k.solid((-.6, -.4, 0), (.6, .4, .98))
    k.fine("black", *(box((x - .01, -.365, .145), (x + .01, .365, .986), "c") for x in (-.3, .3)))
    k.mass = 900
    return k


def pallet(k, z=0.0):
    k.add("wood_light", *(box((-.6, y - .06, z + .122), (.6, y + .06, z + .144)) for y in (-.34, -.17, 0, .17, .34)), *(box((x - .07, -.4, z + .1), (x + .07, .4, z + .122)) for x in (-.53, 0, .53)), *(box((x - .07, y - .05, z + .022), (x + .07, y + .05, z + .1)) for x in (-.53, 0, .53) for y in (-.35, 0, .35)), *(box((-.6, y - .05, z), (.6, y + .05, z + .022)) for y in (-.35, 0, .35)))


@thing
def pallet_boxes():
    k = Kit("pallet_boxes", "Pallet with cardboard boxes", "Work")
    pallet(k)
    for i in range(3):
        for j in range(2):
            for l in range(3):
                x, y, z = -.585 + i * .395, -.385 + j * .39, .146 + l * .32
                k.add("wood_light", box((x, y, z), (x + .38, y + .375, z + .31))), k.fine("offwhite", box((x + .17, y - .001, z), (x + .21, y + .376, z + .311)))
    k.solid((-.6, -.4, 0), (.6, .4, 1.11))
    k.mass = 140
    return k


@thing
def cable_drum():
    k = Kit("cable_drum", "Cable drum of 1.6 m", "Building site")
    put = lambda q: tilted(q, 90, (1, 0, 0)).moved((0, .45, .8))
    k.add("wood_light", put(turned([(0, 0), (.8, 0), (.8, .07), (0, .07)], sides=40)), put(turned([(0, .83), (.8, .83), (.8, .9), (0, .9)], sides=40)))
    k.add("black", put(turned([(.62 + .015 * np.sin(z * 2 * np.pi / .045), z) for z in np.arange(.07, .832, .0112)], sides=40, smooth=80)))
    k.solids.append("<pose>0 0 0.8 1.5708 0 0</pose><geometry><cylinder><radius>0.8</radius><length>0.9</length></cylinder></geometry>")
    k.mass = 600
    return k


@thing
def concrete_pipes():
    k = Kit("concrete_pipes", "Six concrete pipes in a heap", "Building site")
    for row, n in enumerate((3, 2, 1)):
        for i in range(n):
            y, z = (i - (n - 1) / 2) * 1.24, .62 + row * 1.074
            p = tilted(turned([(.46, 0), (.62, 0), (.62, 2.3), (.52, 2.32), (.52, 2.45), (.46, 2.45), (.46, 0)], sides=36), 90, (0, 1, 0)).moved((-1.22, y, z))
            k.add("concrete", p)
            for a in np.radians(np.arange(0, 360, 45)):  # hollow for things that fly through
                k.solids.append(f"<pose>0 {y + .54 * np.cos(a):.3f} {z + .54 * np.sin(a):.3f} {a:.4f} 0 0</pose><geometry><box><size>2.4 0.14 0.44</size></box></geometry>")
    return k


# ---- bridges and rails ----

@thing
def bridge_road():
    k = Kit("bridge_road", "Concrete bridge of 40 m for a road along x, its carriageway 6 m up", "Roads")
    k.reach = 250
    z = 6.0
    k.add("concrete", prism([(-20, -5.6), (20, -5.6), (20, 5.6), (-20, 5.6)], z - .32, z - .02)), k.add("concrete", *(box((-20, y - .3, z - 1.5), (20, y + .3, z - .32), "C") for y in (-4, -1.4, 1.4, 4)))
    k.add("asphalt", box((-20, -HALF, z - .02), (20, HALF, z), "c")), k.solid((-20, -5.6, z - .35), (20, 5.6, z)), k.solid((-20, -4.3, z - 1.5), (20, 4.3, z - .35))
    k.add("line_white", *(box((x, -.06, z), (x + 3, .06, z + .003), "c") for x in np.arange(-19, 19, 6)), *(box((-20, y - .06, z), (20, y + .06, z + .003), "c") for y in (-3.3, 3.3)))
    for s in (-1, 1):
        k.add("curb", box((-20, s * HALF, z - .02), (20, s * 5.6, z + .13))), k.rail([(-20, s * 5.45, z + .13), (20, s * 5.45, z + .13)], 1.1, "zinc", .14, .01), k.solid((-20, s * 5.4 - .05, z), (20, s * 5.4 + .05, z + 1.2))
    for x in (-8, 8):
        k.add("concrete", box((x - .7, -5, z - 2.4), (x + .7, 5, z - 1.5))), k.solid((x - .7, -5, z - 2.4), (x + .7, 5, z - 1.5))
        for y in (-3.2, 3.2):
            k.add("concrete", cone((x, y, -.3), (x, y, z - 2.4), .55, sides=28)), k.pillar(x, y, 0, z - 2.4, .55)
    for s in (-1, 1):
        k.box("concrete", (s * 19.2, -5.6, -.3), (s * 20, 5.6, z - .33), solid=True)
    return k


@thing
def bridge_ramp():
    k = Kit("bridge_ramp", "Ramp of 40 m up to the end of bridge_road, on an earth bank", "Roads")
    top = lambda x: 6.0 * (3 * ((x + 20) / 40) ** 2 - 2 * ((x + 20) / 40) ** 3) + .03 * (20 - x) / 40
    xs = np.linspace(-20, 20, 33)
    strip = lambda y0, y1, off: merge([face((a, y0, top(a) + off), (b, y0, top(b) + off), (b, y1, top(b) + off), (a, y1, top(a) + off)) for a, b in zip(xs, xs[1:])])
    k.add("asphalt", strip(-HALF, HALF, 0)), k.add("line_white", *(strip(y - .06, y + .06, .004) for y in (-3.3, 3.3)), *(face((a, -.06, top(a) + .004), (b, -.06, top(b) + .004), (b, .06, top(b) + .004), (a, .06, top(a) + .004)) for a, b in zip(xs[::4], xs[2::4])))
    for s in (-1, 1):
        k.add("curb", *(face(*((a, s * HALF, top(a) + .13), (b, s * HALF, top(b) + .13), (b, s * 5.6, top(b) + .13), (a, s * 5.6, top(a) + .13))[::s]) for a, b in zip(xs, xs[1:])), *(face(*((a, s * HALF, top(a)), (b, s * HALF, top(b)), (b, s * HALF, top(b) + .13), (a, s * HALF, top(a) + .13))[::s]) for a, b in zip(xs, xs[1:])))
        foot = lambda x: s * (5.6 + 1.6 * top(x))
        k.add("grass", *(face(*((a, s * 5.6, top(a) + .13), (b, s * 5.6, top(b) + .13), (b, foot(b), 0), (a, foot(a), 0))[::s]) for a, b in zip(xs, xs[1:])))
        k.rail([(x, s * 5.45, top(x) + .13) for x in xs[::2]], 1.1, "zinc", .3, .01)
    for a, b in zip(xs[::2], xs[2::2]):
        slope, long = np.arctan2(top(b) - top(a), b - a), np.hypot(top(b) - top(a), b - a)
        k.solids.append(f"<pose>{(a + b) / 2 + .5 * np.sin(slope):.3f} 0 {(top(a) + top(b)) / 2 - .5 * np.cos(slope):.3f} 0 {-slope:.4f} 0</pose><geometry><box><size>{long:.3f} 11.2 1</size></box></geometry>")
    return k


@thing
def rail_track():
    k = Kit("rail_track", "Railway track of 20 m along x", "Roads")
    k.reach = 140
    k.add("gravel", face((-10, -2.1, 0), (10, -2.1, 0), (10, -1.45, .3), (-10, -1.45, .3)), face((10, 2.1, 0), (-10, 2.1, 0), (-10, 1.45, .3), (10, 1.45, .3)), face((-10, -1.45, .3), (10, -1.45, .3), (10, 1.45, .3), (-10, 1.45, .3)))
    for i in range(33):
        k.copy("sleeper", lambda: {"concrete": [box((-.13, -1.3, 0), (.13, 1.3, .1), "c")], "dark_steel": [box((-.08, s * .7175 - .16, .1), (.08, s * .7175 + .16, .115)) for s in (-1, 1)]}, (-9.7 + i * .606, 0, .26))
    for s in (-1, 1):
        y = s * .755
        k.add("rust", box((-10, y - .07, .375), (10, y + .07, .39)), box((-10, y - .01, .39), (10, y + .01, .49), "cC")), k.add("steel", box((-10, y - .036, .49), (10, y + .036, .53))), k.solid((-10, y - .05, .3), (10, y + .05, .53))
    k.solid((-10, -1.45, 0), (10, 1.45, .3))
    return k


# ---- for robots ----

def pad(name, title, r, picture, lights, thick=.06):
    k = Kit(name, title, "Robotics")
    k.add("asphalt" if r > 3 else "anthracite", turned([(r, 0), (r, thick), (0, thick)], sides=96)), k.pillar(0, 0, 0, thick, r)
    q = flat([(r * .985 * np.cos(a), r * .985 * np.sin(a)) for a in np.linspace(0, 2 * np.pi, 97)[:-1]], thick + .003)
    q.uv = np.column_stack([.5 + q.p[:, 0] / (2 * r), .5 - q.p[:, 1] / (2 * r)])
    k.add(poster(name, picture), q)
    for i in range(lights):
        a = 2 * np.pi * i / lights
        c = np.array([np.cos(a), np.sin(a), 0]) * (r + .15)
        k.fine("dark_steel", turned([(.09, 0), (.09, .05), (.06, .08)], c, 14)), k.light("lamp_green", ball(c + [0, 0, .10], .055, 12), (.15, 1, .45), 5000, 60 if i % 4 == 0 else 0, 8, tuple(c * 1.02 + [0, 0, .3]))
    return k


def helipad_picture(back, line, letter, n=1024, ringed=2):
    im = Image.new("RGB", (n, n), back)
    d = ImageDraw.Draw(im)
    rng = np.random.default_rng(3)
    for i, w in ((.03, .035), (.20, .012))[:ringed]:
        d.ellipse((n * i, n * i, n * (1 - i), n * (1 - i)), outline=line, width=int(n * w))
    if letter == "H":
        for x in (.36, .57):
            d.rectangle((n * x, n * .31, n * (x + .07), n * .69), line)
        d.rectangle((n * .36, n * .465, n * .64, n * .535), line)
    noise = rng.normal(0, 5, (n // 4, n // 4)).repeat(4, 0).repeat(4, 1)
    return Image.fromarray(np.clip(np.asarray(im, float) + noise[..., None], 0, 255).astype(np.uint8))


THINGS["helipad"] = lambda: pad("helipad", "Helipad of 20 m with green lights", 10, helipad_picture((52, 53, 55), (232, 232, 228), "H"), 16, .08)


@thing
def landing_pad():
    n, im = 1024, helipad_picture((28, 74, 150), (244, 244, 240), "", ringed=1)
    d = ImageDraw.Draw(im)
    m = Image.fromarray(aruco(0, 380)).convert("RGB")
    d.rectangle((n / 2 - 250, n / 2 - 250, n / 2 + 250, n / 2 + 250), (250, 250, 250)), im.paste(m, (n // 2 - 190, n // 2 - 190))
    return pad("landing_pad", "Landing pad of 1.5 m for drones with an ArUco marker (4x4, number 0, 28 cm)", .75, im, 0, .02)


for _i in range(4):
    @named(f"marker_{_i}", i=_i)
    def marker(name, i):
        k = Kit(name, f"ArUco marker {i} (DICT_4X4_50), 50 cm, flat on the ground", "Robotics")
        im = Image.new("L", (1024, 1024), 255)
        im.paste(Image.fromarray(aruco(i, 816)), (104, 104))
        s = .5 * 1024 / 816 / 2
        k.box("white", (-s, -s, 0), (s, s, .012), solid=True), k.add(poster(name, im), picture_face((-s, -s, .0135), (2 * s, 0, 0), (0, 2 * s, 0)))
        return k


@thing
def target_board():
    k = Kit("target_board", "Target of 5 m on the ground: rings of 1 to 5 m", "Robotics")
    im = Image.new("RGB", (1024, 1024), (236, 236, 232))
    d = ImageDraw.Draw(im)
    for i, c in enumerate(((200, 30, 30), (240, 240, 238)) * 2 + ((200, 30, 30),)):
        q = 512 * i / 5
        d.ellipse((q, q, 1023 - q, 1023 - q), c)
    q = flat([(2.5 * np.cos(a), 2.5 * np.sin(a)) for a in np.linspace(0, 2 * np.pi, 97)[:-1]], .022)
    q.uv = np.column_stack([.5 + q.p[:, 0] / 5, .5 - q.p[:, 1] / 5])
    k.add(poster("target_rings", im), q), k.add("white", turned([(2.5, 0), (2.5, .02), (0, .02)], sides=96)), k.pillar(0, 0, 0, .02, 2.5)
    return k


@thing
def calibration_board():
    k = Kit("calibration_board", "Chessboard of 9 by 6 corners, fields of 10 cm, for the calibration of cameras; it looks to -y", "Robotics")
    im = Image.new("L", (1200, 900), 255)
    d = ImageDraw.Draw(im)
    for i in range(10):
        for j in range(7):
            if (i + j) % 2 == 0:
                d.rectangle((100 + i * 100, 100 + j * 100, 199 + i * 100, 199 + j * 100), 0)
    k.add(poster("chessboard", im), picture_face((-.6, -.02, .8), (1.2, 0, 0), (0, 0, .9))), k.box("white", (-.6, -.019, .8), (.6, 0, 1.7)), k.solid((-.6, -.02, .8), (.6, 0, 1.7))
    k.add("zinc", *(cone((x, .02, 0), (x, .02, 1.7), .018, sides=10) for x in (-.45, .45)), *(cone((x, -.4, .02), (x, .4, .02), .018, sides=10) for x in (-.45, .45)))
    return k


def gate(name, title, outline, colours, wide=.12, foot=True):
    """A race gate in the plane x = 0; outline: closed line of (y, z)."""
    k = Kit(name, title, "Robotics")
    p = [np.array([0, *q], float) for q in outline]
    for i, (a, b) in enumerate(zip(p, p[1:] + p[:1])):
        k.add(colours[i % len(colours)], beam(a, b, wide, wide) if len(p) < 9 else cone(a, b, wide / 2, sides=14, caps=False)), hit(k, a, b, wide / 2)
    low = min(q[1] for q in outline)
    if foot:
        for y in ((-.45, .45) if len(p) > 8 else (min(q[0] for q in outline), max(q[0] for q in outline))):
            z = low if len(p) < 9 else low + .09
            k.add("dark_steel", beam((-.5, y, .03), (.5, y, .03), .08, .06)), k.add("dark_steel", cone((0, y, 0), (0, y, z), .03, sides=10)) if z > .1 else None
    return k


THINGS["gate_square"] = lambda: square_gate()


def square_gate():
    k = gate("gate_square", "Race gate, square, 2 m inside, to fly through along x", [(-1.1, .4), (1.1, .4), (1.1, 2.6), (-1.1, 2.6)], ("anthracite",), .2)
    im = Image.new("RGB", (1024, 1024), (214, 60, 18))
    d, f = ImageDraw.Draw(im), ImageFont.truetype(BOLD, 74)
    d.rectangle((92, 92, 932, 932), outline=(250, 250, 250), width=12)
    for t in range(0, 1024, 128):
        for e in (0, 1):
            d.rectangle((t, e * 960, t + 64, e * 960 + 64), (250, 250, 250)), d.rectangle((e * 960, t, e * 960 + 64, t + 64), (250, 250, 250))
    m = poster("gate_cloth", im)
    for way in (-1, 1):  # a printed cloth around the opening
        for (y0, z0, y1, z1) in ((-1.4, .1, 1.4, .5), (-1.4, 2.5, 1.4, 2.9), (-1.4, .5, -1.0, 2.5), (1.0, .5, 1.4, 2.5)):
            x = .11 * way
            c = [(x, y0, z0), (x, y1, z0), (x, y1, z1), (x, y0, z1)]
            uv = np.array([[(q[1] + 1.4) / 2.8, (2.9 - q[2]) / 2.8] for q in c])
            n = np.tile([float(way), 0, 0], (4, 1))
            k.add(m, Part("", np.array(c), n, uv, np.array([[0, 1, 2], [0, 2, 3]]) if way > 0 else np.array([[0, 2, 1], [0, 3, 2]])))
    for y, z, w, h in ((0, .3, 2.8, .4), (0, 2.7, 2.8, .4), (-1.2, 1.5, .4, 2), (1.2, 1.5, .4, 2)):
        k.solid((-.11, y - w / 2, z - h / 2), (.11, y + w / 2, z + h / 2))
    return k


THINGS["gate_round"] = lambda: gate("gate_round", "Race gate, round, 2 m inside, to fly through along x", [(1.06 * np.cos(a), 1.5 + 1.06 * np.sin(a)) for a in np.linspace(0, 2 * np.pi, 33)[:-1]], ("orange", "orange", "white", "white"), .12)
THINGS["gate_arch"] = lambda: arch()


def arch():
    line = [(-2.0, 0), *[(2.0 * np.cos(a), 1.8 + 1.6 * np.sin(a)) for a in np.linspace(np.pi, 0, 15)], (2.0, 0)]
    k = Kit("gate_arch", "Inflated arch of 4 m for a start or a finish, to fly through along x", "Robotics")
    for i, (a, b) in enumerate(zip(line, line[1:])):
        k.add("blue" if i % 4 < 2 else "white", cone((0, *a), (0, *b), .28, sides=20, caps=False), ball((0, *b), .28, 20)), hit(k, (0, *a), (0, *b), .28)
    for y in (-2, 2):
        k.add("black", box((-.4, y - .4, 0), (.4, y + .4, .03)))
    return k


@thing
def flag_pole():
    k = Kit("flag_race", "Flag of 3 m that racers fly around", "Robotics")
    line = [(0, 0, .1), (0, 0, 2.2), (.12, 0, 2.7), (.38, 0, 3.02), (.7, 0, 3.05)]
    k.add("dark_steel", path(line, .014, 8), *(beam((-.4 * c, -.4 * s, .02), (.4 * c, .4 * s, .02), .05, .03) for c, s in ((1, 0), (0, 1))), cone((0, 0, 0), (0, 0, .3), .03, sides=10))
    o = [(.0, .75), (.45, .95), (.68, 1.5), (.74, 2.3), (.7, 3.04), (.38, 3.0), (.12, 2.68), (.0, 2.2)]
    p = np.array([(x, 0, z) for x, z in o])
    tri = flat([(x, z) for x, z in o], 0).index
    for way in (-1, 1):
        k.add("orange", Part("", p + [0, .004 * way, 0], np.tile([0, float(way), 0], (len(p), 1)), p[:, [0, 2]], tri[:, ::-1] if way > 0 else tri))
    k.pillar(0, 0, 0, 2.6, .03)
    return k


THINGS["flag_race"] = THINGS.pop("flag_pole")


@thing
def drone_dock():
    k = Kit("drone_dock", "Open drone dock: a pad of 1.2 m with an ArUco marker (4x4, number 1), a weather mast", "Robotics")
    k.add("light_grey", rounded((-.85, -.85, .12), (.85, .85, .78), .08)), k.add("anthracite", rounded((-.8, -.8, 0), (.8, .8, .12), .08)), k.solid((-.85, -.85, 0), (.85, .85, .8))
    im = Image.new("RGB", (1024, 1024), (34, 36, 40))
    d = ImageDraw.Draw(im)
    d.ellipse((60, 60, 964, 964), outline=(240, 200, 20), width=18), d.rectangle((312, 312, 712, 712), (250, 250, 250))
    im.paste(Image.fromarray(aruco(1, 320)).convert("RGB"), (352, 352))
    k.add(poster("dock_pad", im), picture_face((-.6, -.6, .803), (1.2, 0, 0), (0, 1.2, 0))), k.add("dark_steel", box((-.62, -.62, .78), (.62, .62, .8)))
    for s in (-1, 1):  # the two halves of the roof, folded to the sides
        k.add("offwhite", tilted(rounded((s * .86 - (.0 if s > 0 else .06), -.85, .1), (s * .86 + (.06 if s > 0 else 0), .85, .78), .02), 0, (0, 1, 0))), k.add("offwhite", box((min(s * .86, s * 1.35), -.82, .72), (max(s * .86, s * 1.35), .82, .78)))
        k.solid((min(s * .86, s * 1.35), -.85, .7), (max(s * .86, s * 1.35), .85, .8))
    k.fine("black", *(box((-.4, -.856, z), (.4, -.85, z + .02)) for z in np.arange(.25, .55, .045))), k.light("lamp_green", box((.5, -.86, .6), (.62, -.85, .64)), (.1, 1, .4), 3000)
    k.add("white", cone((-.7, .95, 0), (-.7, .95, 2.4), .025, sides=12)), k.pillar(-.7, .95, 0, 2.4, .03), k.fine("white", cone((-1.0, .95, 2.2), (-.4, .95, 2.2), .012, sides=8), *(ball((-1.0 + .09 * np.cos(a), .95 + .09 * np.sin(a), 2.33), .035, 10) for a in (0, 2.09, 4.19))), k.fine("black", cone((-1.0, .95, 2.2), (-1.0, .95, 2.33), .01, sides=8), box((-.5, .94, 2.2), (-.3, .96, 2.32)))
    return k


@thing
def ground_station():
    k = Kit("ground_station", "Ground station: a table with a laptop, an antenna on a tripod of 3 m that carries a radio", "Robotics")
    k.reach = 90
    k.add("light_grey", rounded((-.9, -.35, .72), (.9, .35, .75), .03)), k.solid((-.9, -.35, .7), (.9, .35, .75)), k.add("zinc", *(cone((x, y, 0), (x * .96, y * .9, .72), .015, sides=8) for x in (-.8, .8) for y in (-.3, .3)))
    k.add("dark_steel", box((-.25, -.15, .75), (.12, .11, .768)), tilted(box((-.25, .11, .768), (.12, .122, 1.01)), -14, (1, 0, 0), (0, .11, .768)))
    im = Image.new("RGB", (512, 320), (16, 26, 38))
    d = ImageDraw.Draw(im)
    d.rectangle((0, 0, 330, 200), (74, 104, 62)), d.line([(30, 170), (120, 60), (220, 90), (300, 30)], (255, 210, 40), 5), d.ellipse((212, 82, 228, 98), (230, 60, 50)), d.rectangle((345, 14, 500, 100), (60, 130, 200)), d.polygon([(345, 100), (500, 80), (500, 186), (345, 186)], (130, 90, 50))
    for i in range(5):
        d.rectangle((20, 220 + i * 18, 20 + 60 * (i % 3 + 2), 228 + i * 18), (90, 200, 160))
    k.light(poster("station_screen", im), tilted(picture_face((-.24, .1085, .785), (.35, 0, 0), (0, 0, .215)), -14, (1, 0, 0), (0, .11, .768)), (1, 1, 1), 260)
    k.fine("black", *(box((-.235 + i * .024, -.05 + j * .024, .768), (-.215 + i * .024, -.03 + j * .024, .771)) for i in range(14) for j in range(5)))
    k.add("orange", rounded((.35, -.2, .75), (.72, .1, .9), .03)), k.fine("black", box((.5, -.21, .8), (.58, -.2, .84)))
    at = np.array([1.5, .2, 0])
    k.add("dark_steel", *(cone(at + [.75 * np.cos(a), .75 * np.sin(a), 0], at + [0, 0, 1.25], .018, sides=10) for a in np.radians((90, 210, 330))), cone(at + [0, 0, .8], at + [0, 0, 2.75], .02, sides=12)), k.pillar(*at[:2], 0, 2.9, .05)
    k.add("offwhite", rounded((at[0] - .1, at[1] - .04, 2.45), (at[0] + .1, at[1] + .05, 2.72), .02), rounded((at[0] - .14, at[1] - .1, 2.72), (at[0] + .14, at[1] - .06, 3.0), .02)), k.add("black", *(cone(at + [x, .03, 2.72], at + [x, .03, 3.0], .008, sides=8) for x in (-.07, .07)))
    k.fine("black", wire(sag(at + [0, 0, 2.45], (.72, 0, .85), .4, 12), .005), wire(sag((.35, 0, .8), (.12, 0, .765), .01, 4), .004))
    k.add("cloth_blue", box((-.35, -1.0, .42), (.1, -.55, .46)), tilted(box((-.35, -1.02, .46), (.1, -1.0, .85)), 8, (1, 0, 0), (0, -1.0, .46))), k.add("zinc", *(cone((x, y, 0), (x, y, .43), .012, sides=8) for x in (-.33, .08) for y in (-.98, -.57)))
    k.after.append('<robosim:radio name="ground" at="1.5,0.2,2.95" profile="esp32c5_6m"/>')
    return k


@thing
def hay_bales():
    k = Kit("hay_bales", "Three round bales of straw", "Farm")
    for x, y, turn in ((0, 0, .1), (1.75, .5, 1.2), (.7, -1.7, 2.3)):
        q = tilted(turned([(0, -.6), (.5, -.61), (.72, -.58), (.76, -.5), (.77, 0), (.76, .5), (.72, .58), (.5, .61), (0, .6)], sides=36, smooth=60), 90, (1, 0, 0)).moved((x, y, .75), turn)
        k.add("straw", q), k.solids.append(f"<pose>{x} {y} 0.75 1.5708 0 {turn}</pose><geometry><cylinder><radius>0.76</radius><length>1.2</length></cylinder></geometry>")
    return k

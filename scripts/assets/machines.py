#!/usr/bin/env python3
"""Makes what works in the fields: a combine harvester, a tractor with what it pulls, and arms and pipes that water. They drive (`<robosim:route>`),
and raise dust while they do. The tractor is a model that its author gave away under CC BY 4.0 (in TRACTOR, in NOTICE and in the model), all else is made here.
usage: machines.py [NAME ...]"""
import sys

import numpy as np
from PIL import Image
from scipy.ndimage import gaussian_filter

import cars
from gltf import CACHE, Part, get, merge, write_obj
from kit import OUT, Kit, arc, ball, beam, box, cone, config, face, path, poster, prism, tilted, turned

PI = np.pi
TRACTOR = ("278fc1e0", "le0tard", "Tractor")
X, Y = (1, 0, 0), (0, 1, 0)


def slab(outline, y0, y1, smooth=20):
    """A body as wide as from y0 to y1 over an outline in (x, z), counter-clockwise."""
    q = prism(outline, -y1, -y0, smooth)
    return tilted(q, 90, X)


def about_y(part):
    """What was turned around z, now around y."""
    return tilted(part, 90, X)


def paint(name, colour, dust=.35, tile=3.0):
    """Lacquer that has worked in the dust for some weeks: a <material> whose image is `tile` metres large."""
    rng, n = np.random.default_rng(sum(map(ord, name))), 1024
    noise = lambda s, a=None: (lambda q: (q - q.mean()) / q.std())(gaussian_filter(rng.standard_normal((n, n)), a or s, mode="wrap"))
    soft = noise(70) * .5 + noise(22) * .35 + noise(5) * .25 + noise(1, (26, 1.2)) * .35      # runs down in streaks
    over = np.clip(dust + .16 * soft, 0, .9)[..., None]
    shade = 1 + .05 * noise(3)[..., None]
    image = (np.array(colour) * shade * (1 - over) + np.array((.42, .33, .22)) * over).clip(0, 1) ** (1 / 2.2)
    return poster(f"paint_{name}", Image.fromarray((image * 255).astype(np.uint8))).replace("<roughness>0.45<", "<roughness>0.62<"), tile


class Machine(Kit):
    def lacquer(self, look, *parts, fine=False):
        """Paint on parts; its image runs in metres over them."""
        material, tile = look
        self.add(material, *(Part("", q.p, q.n, q.uv / tile, q.index) for q in parts), fine=fine)

    def dust(self, name, at, size, rate, colour=(.62, .555, .46), thick=.16, grain=1.4, growth=1.1, life=4.5, full=1.4, rise=.75):
        self.extra.append(f"""<particle_emitter name="{name}" type="box"><pose>{at[0]} {at[1]} {at[2]} 0 -1.5708 0</pose><emitting>true</emitting>
        <size>{size[2]} {size[1]} {size[0]}</size><particle_size>{grain} {grain} {grain}</particle_size><lifetime>{life}</lifetime><rate>{rate}</rate>
        <min_velocity>0.05</min_velocity><max_velocity>{rise}</max_velocity><scale_rate>{growth}</scale_rate>
        <color_start>{colour[0]} {colour[1]} {colour[2]} {thick}</color_start><color_end>{colour[0]} {colour[1]} {colour[2]} 0</color_end>
        <particle_scatter_ratio>0.1</particle_scatter_ratio><topic>~/{name}</topic><robosim:raised_at>{full}</robosim:raised_at></particle_emitter>""")


RUBBER = "<material><ambient>.05 .046 .04 1</ambient><diffuse>.05 .046 .04 1</diffuse><pbr><metal><roughness>0.95</roughness><metalness>0</metalness></metal></pbr></material>"


def tyre(k, r, wide, rim, look, lugs=22, hand=1):
    """A tyre of the field with its lugs and its rim, around y; `hand`: which side looks out."""
    h = wide / 2
    k.add(RUBBER, about_y(turned([(rim, -h * .82), (rim + (r - rim) * .45, -h * 1.02), (r * .955, -h * .93), (r * .965, 0), (r * .955, h * .93), (rim + (r - rim) * .45, h * 1.02), (rim, h * .82)], sides=40, smooth=50)))
    lug = []
    for i in range(lugs):
        for s in (-1, 1):
            a = 2 * PI * (i + (s > 0) * .5) / lugs
            p0, p1 = np.array((np.cos(a), 0, np.sin(a))) * r * .975, np.array((np.cos(a + .23), 0, np.sin(a + .23))) * r * .975
            lug.append(beam(p0 + (0, s * h * .02, 0), p1 + (0, s * h * .96, 0), .055 * r / .8, .075 * r / .8, up=(np.cos(a + .1), 0, np.sin(a + .1))))
    k.add(RUBBER, *lug)
    face_ = hand * h
    k.lacquer(look, about_y(turned([(0, 0), (rim * .30, 0), (rim * .42, -.05 * r), (rim * .80, -.05 * r), (rim * .93, .10 * r), (rim, .14 * r), (rim * .985, -.2 * r)] if hand < 0 else
                                   [(0, 0), (rim * .30, 0), (rim * .42, .05 * r), (rim * .80, .05 * r), (rim * .93, -.10 * r), (rim, -.14 * r), (rim * .985, .2 * r)][::-1], sides=36, smooth=30)).moved((0, face_ * .55, 0)))
    k.add("dark_steel", *(cone((rim * .22 * np.cos(a), face_ * .5, rim * .22 * np.sin(a)), (rim * .22 * np.cos(a), face_ * .62, rim * .22 * np.sin(a)), .018 * r / .5, sides=6) for a in np.arange(8) * PI / 4))
    k.solids.append(f'<pose>0 0 0 1.5707963 0 0</pose><geometry><cylinder><radius>{r}</radius><length>{wide}</length></cylinder></geometry><surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode></friction></surface>')


def wheel(k, name, parent, at, r, wide, rim, look, kg, limits=1e16):
    q = Machine(k.name, "", "")
    tyre(q, r, wide, rim, look, hand=1 if at[1] > 0 else -1)
    k.links.append((name, q, at, kg, (kg * r * r * .3, kg * r * r * .5, kg * r * r * .3)))
    k.joints.append(f'<joint name="{name}_axle" type="revolute"><parent>{parent}</parent><child>{name}</child><axis><xyz>0 1 0</xyz><limit><lower>{-limits}</lower><upper>{limits}</upper></limit><dynamics><damping>8</damping></dynamics></axis></joint>')


def bare(k, name, at, kg):
    """A small link without a look of its own, such as what a steered wheel hangs on."""
    q = Machine(k.name, "", "")
    q.add("dark_steel", box((-.08, -.08, -.08), (.08, .08, .25)))
    k.links.append((name, q, at, kg, (kg * .05,) * 3))


def combine(name="combine", title="Combine harvester, 5.4 m wide, that threshes along a route", colour=(.42, .018, .014), rims=(.75, .74, .70)):
    k = Machine(name, title, "Farm")
    k.mass, k.reach, k.heart = 8200, 160, ((.15, 0, 1.45), (6.5, 2.6, 2.4))
    body, white = paint(f"{name}", colour, .20), paint("rim_white", rims, .42)
    dark = "anthracite"
    # The trunk: threshing drum in front, straw walkers behind, the hood that throws the straw out.
    k.lacquer(body, slab([(-4.15, 1.55), (-3.3, 1.12), (1.0, 1.05), (1.35, 1.5), (1.25, 3.05), (.9, 3.28), (-2.6, 3.28), (-3.55, 3.05), (-4.35, 2.45), (-4.42, 1.85)], -1.20, 1.20, 35))
    for s in (-1, 1):
        side = lambda o, a=1.20, b=1.36: slab(o, *sorted((s * a, s * b)))
        k.lacquer(body, side([(-1.95, 1.18), (.82, 1.10), (.98, 1.55), (.92, 2.92), (-1.95, 2.98)]), side([(-4.02, 1.72), (-3.28, 1.30), (-2.02, 1.22), (-2.02, 2.96), (-3.45, 2.86), (-4.12, 2.38)]))
        k.add(dark, side([(-1.55, 1.62), (-.35, 1.62), (-.35, 2.0), (-1.55, 2.0)], 1.36, 1.372), side([(-3.35, 2.35), (-2.35, 2.35), (-2.35, 2.72), (-3.35, 2.72)], 1.36, 1.372))
        k.fine("steel", *(box((x, s * 1.36, 1.32), (x + .12, s * 1.40, 1.36)) for x in (-1.2, .3, -3.0)))
        k.fine("offwhite", side([(-3.9, 2.02), (.93, 2.12), (.94, 2.22), (-4.0, 2.10)], 1.36, 1.3695))
        for j in range(7):      # slats of the grilles
            k.fine("dark_steel", box((-1.52, s * 1.37, 1.65 + j * .05), (-.38, s * 1.395, 1.665 + j * .05)))
        k.add(dark, cone((.55, s * 1.36, 1.55), (.55, s * 1.43, 1.55), .34, sides=26), cone((-2.55, s * 1.36, 1.78), (-2.55, s * 1.43, 1.78), .25, sides=22), cone((-.2, s * 1.36, 1.36), (-.2, s * 1.42, 1.36), .15, sides=18))
        k.add("lamp_red", box((-4.30, s * 1.02, 2.2), (-4.40, s * 1.18, 2.36)))
        k.add("dark_steel", beam((1.55, s * .55, .88), (1.55, s * 1.05, .88), .34, .34), beam((-2.75, s * .1, .78), (-2.75, s * 1.0, .78), .2, .2))
    k.add("dark_steel", box((.2, -.55, .68), (1.75, .55, 1.12)), beam((-2.75, 0, .7), (-2.75, 0, 1.25), .4, .3), beam((-3.4, 0, 1.12), (1.2, 0, 1.05), .7, .12))
    # The chopper under the hood, dark and dusty.
    k.add(dark, slab([(-4.62, 1.38), (-4.25, 1.12), (-3.75, 1.16), (-3.75, 1.6), (-4.40, 1.78)], -.95, .95), *(box((-4.66, y - .012, 1.18), (-4.2, y + .012, 1.42)) for y in np.linspace(-.85, .85, 9)))
    # The tank with its flaps, full of grain.
    lo, hi = (-1.75, -1.18), (.72, 1.18)
    rim = [(lo[0], lo[1]), (hi[0], lo[1]), (hi[0], hi[1]), (lo[0], hi[1])]
    out = [(lo[0] - .22, lo[1] - .16), (hi[0] + .10, lo[1] - .16), (hi[0] + .10, hi[1] + .16), (lo[0] - .22, hi[1] + .16)]
    for i in range(4):
        j = (i + 1) % 4
        a, b, c, d = (*rim[i], 3.26), (*rim[j], 3.26), (*out[j], 3.74), (*out[i], 3.74)
        k.lacquer(body, face(a, b, c, d), face(b, a, d, c).moved((0, 0, .012)))
        k.fine(dark, beam(d, c, .05, .05))
    n = 14
    gx, gy = np.meshgrid(np.linspace(lo[0] - .1, hi[0] + .04, n), np.linspace(lo[1] - .06, hi[1] + .06, n), indexing="ij")
    rng = np.random.default_rng(4)
    gz = 3.80 - .42 * np.hypot((gx + .45) / 1.3, gy / 1.25) + rng.normal(0, .012, gx.shape)
    grain = np.stack([gx, gy, gz], -1)
    index = [[a * n + b, (a + 1) * n + b, (a + 1) * n + b + 1] for a in range(n - 1) for b in range(n - 1)] + [[a * n + b, (a + 1) * n + b + 1, a * n + b + 1] for a in range(n - 1) for b in range(n - 1)]
    normal = np.stack([-np.gradient(gz, axis=0) * 5, -np.gradient(gz, axis=1) * 5, np.ones_like(gz)], -1)
    k.add("straw", Part("", grain.reshape(-1, 3), (normal / np.linalg.norm(normal, axis=-1, keepdims=True)).reshape(-1, 3), np.stack([gx, gy], -1).reshape(-1, 2) * 3, np.array(index)))
    # Engine deck behind it: hood, screen of the radiator, exhaust, air filter.
    k.lacquer(body, slab([(-3.35, 3.0), (-1.9, 3.2), (-1.9, 3.62), (-2.05, 3.70), (-3.0, 3.62), (-3.35, 3.38)], -.95, .75, 40))
    k.add(dark, box((-3.1, .75, 3.12), (-2.0, .80, 3.58)), box((-3.05, -.98, 3.15), (-2.1, -.95, 3.55)))
    k.fine("dark_steel", *(cone((-2.55, .80, 3.36), (-2.55, .83, 3.36), r, sides=24) for r in (.20,)))
    k.add("dark_steel", path([(-2.3, -.6, 3.6), (-2.3, -.6, 4.05), (-2.45, -.6, 4.2)], .06), cone((-2.75, .2, 3.6), (-2.75, .2, 3.9), .13), cone((-2.75, .2, 3.9), (-2.75, .2, 4.0), .19))
    # The cab, forward of the drum and over the feeder.
    glass = [(1.28, 1.95), (2.62, 1.88), (2.92, 2.30), (2.72, 3.42), (1.28, 3.42)]
    k.add("glass", slab(glass, -.92, .92))
    k.add(dark, box((1.25, -.96, 1.72), (2.66, .96, 1.94)))
    k.lacquer(body, slab([(1.12, 3.42), (2.98, 3.40), (3.08, 3.50), (2.9, 3.64), (1.3, 3.70), (1.12, 3.62)], -1.04, 1.04, 40))
    for s in (-1, 1):
        y = s * .93
        k.add(dark, beam((1.30, y, 1.9), (1.30, y, 3.44), .09, .09), beam((2.62, y, 1.9), (2.92, y, 2.30), .07, .07), beam((2.92, y, 2.30), (2.72, y, 3.44), .07, .07), beam((2.05, y, 1.9), (2.02, y, 3.44), .05, .06), beam((1.3, y, 1.93), (2.64, y, 1.90), .07, .07))
        k.fine(dark, path([(2.85, s * 1.0, 3.35), (3.05, s * 1.35, 3.25), (3.05, s * 1.42, 2.95)], .018), box((3.03, s * 1.42 - .11, 2.55), (3.07, s * 1.42 + .11, 2.98)))
        k.fine("lamp", *(box((3.04, s * y0 - .08, 3.46), (3.075, s * y0 + .08, 3.56)) for y0 in (.35, .62, .88)))
        k.fine("lamp", cone((2.66, s * .75, 1.83), (2.70, s * .75, 1.83), .09))
    k.add("grey", box((1.55, -.27, 2.0), (2.0, .27, 2.42)), box((1.48, -.25, 2.4), (1.62, .25, 3.0)))      # seat, wheel
    k.add("cloth_blue", box((1.62, -.21, 2.42), (1.86, .21, 3.0)), box((1.7, -.2, 2.42), (2.15, .2, 2.58)))     # who drives
    k.add("wood_light", ball((1.76, 0, 3.17), .115, 14))
    k.add("offwhite", cone((1.76, 0, 3.20), (1.76, 0, 3.30), .125, .10))
    k.add("black", cone((2.3, 0, 2.62), (2.33, 0, 2.66), .2, sides=20), cone((2.45, 0, 1.95), (2.32, 0, 2.63), .035))
    k.fine("lamp_amber", cone((1.4, -.8, 3.68), (1.4, -.8, 3.84), .06, .05))
    # Platform and ladder on the left.
    k.add(dark, box((.95, .96, 1.86), (2.45, 1.62, 1.92)))
    k.rail([(1.05, 1.60, 1.92), (1.65, 1.60, 1.92)], .95, "offwhite", .6), k.rail([(2.42, .98, 1.92), (2.42, 1.60, 1.92)], .95, "offwhite", .62)
    for x in (1.78, 2.28):
        k.add(dark, beam((x, 1.60, 1.9), (x, 1.92, .45), .05, .06))
    k.add(dark, *(box((1.78, 1.62 + .32 * t, 1.88 - 1.43 * t), (2.28, 1.62 + .32 * t + .13, 1.91 - 1.43 * t)) for t in (.22, .42, .62, .82, 1.0)))
    # The pipe that empties the tank, folded back along the left side.
    k.lacquer(body, path([(.45, 1.36, 2.4), (.45, 1.50, 3.05), (.25, 1.56, 3.42), (-4.55, 1.50, 3.42)], .165, 18))
    k.add("rubber", path([(-4.5, 1.50, 3.42), (-4.82, 1.50, 3.33), (-4.95, 1.50, 3.02)], .175, 16))
    k.add(dark, beam((-3.3, 1.2, 2.95), (-3.3, 1.5, 3.25), .08, .08))
    # The feeder down to the header.
    k.lacquer(body, slab([(1.25, 1.30), (3.25, .38), (3.25, 1.02), (1.6, 1.88), (1.25, 1.88)], -.62, .62))
    k.add("steel", *(cone((1.6, s * .75, .95), (2.9, s * .72, .50), .045) for s in (-1, 1)), *(cone((1.6, s * .75, .95), (2.2, s * .735, .742), .075) for s in (-1, 1)))
    # The header: back wall, table, dividers, auger, knife.
    w = 2.72
    k.lacquer(body, slab([(3.22, .22), (3.35, .20), (3.35, 1.16), (3.22, 1.20)], -w, w), beam((3.28, -w, 1.20), (3.28, w, 1.20), .20, .16))
    k.add("steel", slab([(3.35, .19), (4.30, .14), (4.30, .165), (3.9, .24), (3.35, .30)], -w, w))
    k.add("dark_steel", *(cone((4.28, y, .15), (4.44, y, .15), .022, .004, 6) for y in np.arange(-w + .04, w, .0762 * 2)))
    for s in (-1, 1):
        k.lacquer(body, slab([(3.20, .14), (4.45, .10), (5.05, .16), (4.60, .62), (4.05, .98), (3.45, 1.22), (3.20, 1.22)], *sorted((s * w, s * (w + .10))), 25))
        k.add(dark, slab([(3.35, .32), (3.95, .32), (3.95, .82), (3.35, .92)], *sorted((s * (w + .10), s * (w + .17)))))
        k.add("dark_steel", beam((3.3, s * (w - .06), 1.27), (4.30, s * (w - .06), 1.30), .07, .09), cone((3.55, s * (w - .10), .75), (4.0, s * (w - .08), 1.26), .03))
    # The auger: a drum with flights that bring the straw to the middle.
    k.add("dark_steel", cone((3.72, -w, .52), (3.72, w, .52), .19, sides=20))
    for s in (-1, 1):
        t = np.linspace(0, 1, 120)
        a, y = t * 2 * PI * 4.6, s * (w - t * (w - .55))
        row = lambda r: np.column_stack([3.72 + r * np.cos(a), y, .52 + r * s * np.sin(a)])
        p = np.concatenate([row(.18), row(.31)])
        i = np.arange(119)
        q = np.concatenate([np.stack([i, i + 1, i + 121], 1), np.stack([i, i + 121, i + 120], 1)])
        out_ = np.tile([0.0, s, 0], (len(p), 1))
        k.add("steel", Part("", p, out_, p[:, :2], q), Part("", p, -out_, p[:, :2], q[:, ::-1]))
    for lo_, hi_ in (((-4.4, -1.36, 1.15), (1.2, 1.36, 3.3)), ((-3.3, -1.1, 3.3), (1.0, 1.1, 3.7)), ((1.2, -.96, 1.3), (2.9, .96, 3.65)), ((3.2, -w, .14), (4.4, w, .7))):
        k.solid(lo_, hi_)
    # The reel turns before it.
    reel, r = Machine(name, "", ""), .56
    reel.add("steel", cone((0, -w + .12, 0), (0, w - .12, 0), .06, sides=12))
    for y in (-w + .16, -.9, .9, w - .16):
        reel.add(dark, *(beam((0, y, 0), (r * np.cos(a), y, r * np.sin(a)), .015, .06, up=(0, 1, 0)) for a in np.arange(6) * PI / 3))
        reel.lacquer(body, *(beam((r * .62 * np.cos(a), y, r * .62 * np.sin(a)), (r * .62 * np.cos(a + PI / 3), y, r * .62 * np.sin(a + PI / 3)), .02, .05, up=(0, 1, 0)) for a in np.arange(6) * PI / 3))
    for a in np.arange(6) * PI / 3:
        x, z = r * np.cos(a), r * np.sin(a)
        reel.add("dark_steel", cone((x, -w + .1, z), (x, w - .1, z), .024, sides=8))
        reel.fine("black", *(beam((x, y, z), (x - .05, y, z - .20), .009, .009) for y in np.arange(-w + .16, w - .1, .15)))
    k.links.append(("reel", reel, (4.12, 0, 1.0), 60, (150, 12, 150)))
    k.joints.append('<joint name="reel_joint" type="revolute"><parent>link</parent><child>reel</child><axis><xyz>0 1 0</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis></joint>')
    # Front wheels drive; those behind swing as they like, which is how a combine steers.
    for s, hand in ((1, "left"), (-1, "right")):
        wheel(k, f"front_{hand}_wheel", "link", (1.55, s * 1.36, .86), .86, .62, .42, white, 260)
        bare(k, f"{hand}_knuckle", (-2.75, s * 1.12, .95), 40)
        k.joints.append(f'<joint name="{hand}_swing" type="revolute"><parent>link</parent><child>{hand}_knuckle</child><axis><xyz>0 0 1</xyz><limit><lower>-0.9</lower><upper>0.9</upper></limit><dynamics><damping>60</damping></dynamics></axis></joint>')
        wheel(k, f"rear_{hand}_wheel", f"{hand}_knuckle", (-3.10, s * 1.22, .56), .56, .38, .28, white, 90)
    k.after += ["""<plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive"><left_joint>front_left_wheel_axle</left_joint><right_joint>front_right_wheel_axle</right_joint>
      <wheel_separation>2.72</wheel_separation><wheel_radius>0.86</wheel_radius><min_velocity>-2</min_velocity><max_velocity>6</max_velocity><min_acceleration>-1.5</min_acceleration><max_acceleration>0.8</max_acceleration></plugin>""",
                """<plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController"><joint_name>reel_joint</joint_name><initial_velocity>3.4</initial_velocity></plugin>"""]
    k.after.append('<robosim:works width="5.4" at="4.2" makes="stubble"/>')
    k.dust("chaff", (-4.6, 0, 1.5), (.6, 2.0, .6), 16, (.62, .55, .44), .20, 1.2, 1.3, 5.5)
    k.dust("header_dust", (4.0, 0, .8), (1.0, 5.2, .5), 9, (.62, .55, .45), .13, .9, 1.0, 3.5)
    return k


def tractor_parts():
    """The tractor of le0tard in metres, x forward, wheels on z = 0: its body, one front and one rear wheel of each side, and its images on one sheet."""
    number, author, title = TRACTOR
    uid, where = cars.files()[number]
    g = cars.Glb(get(cars.STORE + where, CACHE / f"objaverse/{uid}.glb"))
    parts = g.all()
    p = np.concatenate([q.p for q in parts])
    scale = 3.75 / np.ptp(p[:, 0])
    middle = (p[:, 1].min() + p[:, 1].max()) / 2
    for q in parts:
        q.p = (q.p - [0, middle, p[:, 2].min()]) * scale * [1, .84, 1]      # as wide as one that works between rows
        q.turns = None
    return g, parts, uid


def tractor(name="tractor", title="Tractor, 60 kW, that drives along a route", tool=None):
    from cars import atlas, some, visual, write
    k = Machine(name, title, "Farm")
    k.mass, k.reach, k.heart = 2900, 140, ((.05 if tool in (plough, drill) else -.2, 0, .85), (3.2, 1.3, 1.3))      # with weights in front when a tool hangs behind
    g, parts, uid = tractor_parts()
    for q in parts:
        q.node = "wheel" if "Tire" in q.node else "still"       # atlas() puts these last
    sheet, images, _ = atlas(g, parts)
    folder = OUT / name
    (folder / "textures").mkdir(parents=True, exist_ok=True)
    colour = np.asarray(images[0]).astype(float) / 255
    rng = np.random.default_rng(3)
    dirt = np.clip(.22 + .13 * sum(gaussian_filter(rng.standard_normal(colour.shape[:2]), s) * s * 2 for s in (3, 11, 34)), 0, .7)[..., None]
    grey = colour @ [.3, .6, .1]
    colour = colour * .82 + .18 * grey[..., None] * (colour / np.maximum(colour.max(2, keepdims=True), .05))     # lacquer after ten summers
    colour = colour * (1 - dirt) + np.array((.53, .45, .35)) * dirt * (.35 + .65 * grey[..., None] ** .5)
    maps = {"color": "tractor.jpg", "normal": "tractor_normal.jpg", "rough": "tractor_rough.png"}
    Image.fromarray(((colour.clip(0, 1) ** .72) * 255).astype(np.uint8)).save(folder / "textures" / maps["color"], quality=92)
    images[2].resize((1024, 1024), Image.LANCZOS).save(folder / "textures" / maps["normal"], quality=92)
    images[1].getchannel(1).resize((1024, 1024)).point(lambda v: int(140 + v * .4)).save(folder / "textures" / maps["rough"])
    still = np.arange(len(sheet.index)) < sheet.still
    at = sheet.p[sheet.index].mean(1)
    k.meshes = [("machine", some(sheet, still), "")]
    axles = {}
    for end, mine in (("front", at[:, 0] > 0), ("rear", at[:, 0] <= 0)):
        for hand, s in (("left", 1), ("right", -1)):
            q = some(sheet, ~still & mine & (at[:, 1] * s > 0))
            lo, hi = q.p.min(0), q.p.max(0)
            c = np.array([(lo[0] + hi[0]) / 2, 0, (lo[2] + hi[2]) / 2])
            r, y = (hi[2] - lo[2]) / 2, (lo[1] + hi[1]) / 2
            c[1] = y
            axles[end] = (c[0], abs(y), r, min(hi[1] - lo[1], .5))
            q.p = q.p - c
            k.meshes.append((f"{end}_{hand}_tyre", q, f"{end}_{hand}_wheel"))
            z = r      # both stand on the ground
            w = Machine(name, "", "")
            w.add("dark_steel", cone((0, -.05 * s, 0), (0, .02 * s, 0), .05))
            w.solids.append(f'<pose>0 0 0 1.5707963 0 0</pose><geometry><cylinder><radius>{r:.3f}</radius><length>{hi[1] - lo[1]:.3f}</length></cylinder></geometry><surface><friction><ode><mu>0.95</mu><mu2>0.95</mu2></ode></friction></surface>')
            w.extra.append(visual(name, f"{end}_{hand}_tyre", dict(maps=maps), name))
            kg = 60 if end == "front" else 190
            k.links.append((f"{end}_{hand}_wheel", w, (c[0], y, z), kg, (kg * r * r * .3, kg * r * r * .5, kg * r * r * .3)))
            parent = "link"
            if end == "front":
                parent = f"{hand}_knuckle"
                bare(k, parent, (c[0], y - .12 * s, z), 30)
                k.joints.append(f'<joint name="{hand}_steering" type="revolute"><parent>link</parent><child>{parent}</child><axis><xyz>0 0 1</xyz><limit><lower>-0.7</lower><upper>0.7</upper><effort>9000</effort><velocity>1.2</velocity></limit><dynamics><damping>5</damping></dynamics></axis></joint>')
            k.joints.append(f'<joint name="{end}_{hand}_wheel_axle" type="revolute"><parent>{parent}</parent><child>{end}_{hand}_wheel</child><axis><xyz>0 1 0</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit><dynamics><damping>4</damping></dynamics></axis></joint>')
    k.extra.append(visual(name, "machine", dict(maps=maps), name))
    fx, fy, fr, _ = axles["front"]
    rx, ry, rr, _ = axles["rear"]
    k.solid((rx - .5, -.45, .75), (fx + .5, .45, 1.6)), k.solid((rx - .4, -.55, 1.6), (rx + .9, .55, 2.45))
    back = rx - .55
    k.back = back
    # Who drives.
    k.add("cloth_blue", box((rx - .06, -.21, 1.42), (rx + .20, .21, 1.98)), beam((rx + .1, -.13, 1.46), (rx + .62, -.13, 1.40), .15, .15), beam((rx + .1, .13, 1.46), (rx + .62, .13, 1.40), .15, .15), beam((rx + .1, -.25, 1.88), (rx + .55, -.2, 1.62), .1, .1), beam((rx + .1, .25, 1.88), (rx + .55, .2, 1.62), .1, .1))
    k.add("wood_light", ball((rx + .08, 0, 2.13), .11, 14))
    k.add("grey", cone((rx + .08, 0, 2.17), (rx + .08, 0, 2.26), .125, .10), box((rx + .1, -.09, 2.165), (rx + .27, .09, 2.185)))
    k.after.append(f"""<plugin filename="gz-sim-ackermann-steering-system" name="gz::sim::systems::AckermannSteering"><left_joint>rear_left_wheel_axle</left_joint><right_joint>rear_right_wheel_axle</right_joint>
      <left_steering_joint>left_steering</left_steering_joint><right_steering_joint>right_steering</right_steering_joint>
      <wheel_separation>{2 * ry:.3f}</wheel_separation><kingpin_width>{2 * fy - .24:.3f}</kingpin_width><wheel_base>{fx - rx:.3f}</wheel_base><steering_limit>0.6</steering_limit><steer_p_gain>8</steer_p_gain><wheel_radius>{rr:.3f}</wheel_radius>
      <min_velocity>-3</min_velocity><max_velocity>9</max_velocity><min_acceleration>-2.5</min_acceleration><max_acceleration>1.2</max_acceleration></plugin>""")
    k.credit = f'The tractor: "{TRACTOR[2]}" by {TRACTOR[1]}, https://sketchfab.com/3d-models/{uid}, CC BY 4.0; changed: size, colour, images on one sheet, wheels that turn'
    k.dust("wheels", (rx - .3, 0, .4), (.6, 1.9, .3), 8, thick=.14, full=3)
    if tool:
        tool(k, back)
    print(name, {e: np.round(v, 2).tolist() for e, v in axles.items()})
    return k


def hitch(k, back):
    k.add("dark_steel", *(beam((back + .45, s * .3, .55), (back - .35, s * .42, .62), .05, .07) for s in (-1, 1)), beam((back + .4, 0, 1.05), (back - .35, 0, 1.18), .06, .06), *(beam((back - .35, s * .42, .58), (back - .35, 0, 1.22), .07, .07) for s in (-1, 1)))


BLUE, GREEN = (.012, .06, .25), (.02, .13, .035)


def plough(k, back):
    """Four furrows, each 35 cm."""
    hitch(k, back)
    look = paint("plough_blue", BLUE, .25)
    x0 = back - .4
    k.lacquer(look, beam((x0, .55, .78), (x0 - 2.75, -.95, .78), .14, .14), beam((x0, -.55, .74), (x0, .75, .74), .12, .12))
    for i in range(4):
        x, y = x0 - .25 - i * .72, .42 - i * .39
        k.lacquer(look, slab([(x - .06, .10), (x + .14, .10), (x + .22, .76), (x + .02, .76)], y - .035, y + .035))
        # The board: a curved sheet that turns the slice over.
        u, v = np.meshgrid(np.linspace(0, 1, 10), np.linspace(0, 1, 7), indexing="ij")
        px, py, pz = x + .42 - .95 * u, y + .02 - (.06 + .36 * v ** 1.5) * u ** 1.2, .02 + .48 * v * (1 - .25 * (1 - u))
        p, idx = np.stack([px, py, pz], -1).reshape(-1, 3), []
        for a in range(9):
            for b in range(6):
                m = a * 7 + b
                idx += [[m, m + 7, m + 8], [m, m + 8, m + 1]]
        n = np.cross(np.gradient(np.stack([px, py, pz], -1), axis=0), np.gradient(np.stack([px, py, pz], -1), axis=1)).reshape(-1, 3)
        n /= np.linalg.norm(n, axis=1, keepdims=True)
        idx = np.array(idx)
        k.add("steel", Part("", p, n, p[:, [0, 2]], idx), Part("", p, -n, p[:, [0, 2]], idx[:, ::-1]))
    k.add(RUBBER, about_y(turned([(.12, -.08), (.25, -.09), (.28, 0), (.25, .09), (.12, .08)], sides=24)).moved((x0 - 2.3, -.98, .28)))
    k.add("dark_steel", beam((x0 - 2.3, -.88, .28), (x0 - 2.3, -.75, .78), .06, .06))
    k.after.append(f'<robosim:works width="1.7" at="{x0 - 2.2:.2f}" makes="soil"/>')
    k.dust("soil", (x0 - 1.8, -.3, .4), (1.6, 1.6, .4), 16, (.60, .54, .46), .46, 1.1, 1.25, 8.0, rise=.7)


def drill(k, back):
    """A seed drill of 3 m: a hopper, tubes, discs."""
    hitch(k, back)
    look = paint("drill_green", GREEN, .16)
    x0 = back - .75
    k.lacquer(look, slab([(x0 - .52, .78), (x0 - .10, .78), (x0 + .22, 1.42), (x0 - .82, 1.42)], -1.5, 1.5), slab([(x0 - .86, 1.42), (x0 + .26, 1.42), (x0 + .20, 1.50), (x0 - .80, 1.50)], -1.53, 1.53), beam((x0 - .3, -1.5, .66), (x0 - .3, 1.5, .66), .12, .12))
    for y in np.linspace(-1.42, 1.42, 23):
        back_ = .22 * (round((y + 1.42) / (2.84 / 22)) % 2)
        x = x0 - .55 - back_
        k.fine("black", path([(x0 - .32, y, .80), (x0 - .40, y, .62), (x + .04, y, .28)], .017, 6))
        k.add("steel", cone((x, y - .006, .17), (x, y + .006, .17), .17, sides=18))
        k.fine("dark_steel", beam((x0 - .3, y, .60), (x, y, .22), .02, .04), cone((x - .35, y, .02), (x - .36, y, .34), .008), beam((x, y, .3), (x - .36, y, .34), .015, .015))
    for s in (-1, 1):
        k.add(RUBBER, about_y(turned([(.22, -.10), (.40, -.11), (.45, -.06), (.45, .06), (.40, .11), (.22, .10)], sides=28)).moved((x0 - .1, s * 1.66, .45)))
        k.add("offwhite", about_y(turned([(0, -.04), (.22, -.06), (.23, .06), (0, .04)], sides=20)).moved((x0 - .1, s * 1.66, .45)))
    k.after.append(f'<robosim:works width="3.0" at="{x0 - .8:.2f}" makes="soil"/>')
    k.dust("soil", (x0 - .9, 0, .3), (.8, 3.2, .4), 20, (.60, .54, .46), thick=.44, grain=1.1, growth=1.25, life=8, rise=.7)


def trailer(k, back):
    """A tipping trailer of 4 m on one axle, on a ring that lets it turn; grain in it."""
    q = Machine(k.name, "", "")
    look = paint("trailer_blue", BLUE, .33)
    # Its own place is the ring of the drawbar.
    x1, x0, w, z0, z1 = -1.15, -5.15, 1.08, .98, 1.62
    q.add("dark_steel", beam((0, 0, .55), (-1.3, .5, .82), .09, .11), beam((0, 0, .55), (-1.3, -.5, .82), .09, .11), *(beam((-1.2, s * .5, .85), (x0 + .05, s * .5, .85), .09, .16) for s in (-1, 1)), beam((-3.45, -1.02, .5), (-3.45, 1.02, .5), .12, .12), *(beam((-3.45, s * .5, .5), (-3.45, s * .5, .82), .2, .1) for s in (-1, 1)))
    q.lacquer(look, box((x0, -w, z0 - .06), (x1, w, z0)))
    for s in (-1, 1):
        q.lacquer(look, box((x0, s * w - .025, z0), (x1, s * w + .025, z1)), *(box((x, s * w, z0 - .06), (x + .06, s * (w + .06), z1 + .03)) for x in np.linspace(x0, x1 - .06, 6)))
    q.lacquer(look, box((x0 - .025, -w, z0), (x0 + .025, w, z1)), box((x1 - .025, -w, z0), (x1 + .025, w, z1)))
    u, v = np.meshgrid(np.linspace(x0 + .03, x1 - .03, 16), np.linspace(-w + .03, w - .03, 10), indexing="ij")
    h = z1 - .12 + .32 * np.clip(1 - np.hypot((u - (x0 + x1) / 2) / 2.1, v / 1.1), 0, 1) + np.random.default_rng(2).normal(0, .012, u.shape)
    idx = [[a * 10 + b, (a + 1) * 10 + b, (a + 1) * 10 + b + 1] for a in range(15) for b in range(9)] + [[a * 10 + b, (a + 1) * 10 + b + 1, a * 10 + b + 1] for a in range(15) for b in range(9)]
    n = np.stack([-np.gradient(h, axis=0) * 3.7, -np.gradient(h, axis=1) * 4.2, np.ones_like(h)], -1)
    q.add("straw", Part("", np.stack([u, v, h], -1).reshape(-1, 3), (n / np.linalg.norm(n, axis=-1, keepdims=True)).reshape(-1, 3), np.stack([u, v], -1).reshape(-1, 2) * 3, np.array(idx)))
    q.add("lamp_red", *(box((x0 - .05, s * .95 - .07, z0 - .05), (x0 - .02, s * .95 + .07, z0 + .03)) for s in (-1, 1)))
    q.solid((x0, -w, z0), (x1, w, z1))
    k.links.append(("trailer", q, (back - .1, 0, 0), 1400, (900, 2600, 3000)))
    k.joints.append('<joint name="ring" type="universal"><parent>link</parent><child>trailer</child><axis><xyz>0 0 1</xyz><limit><lower>-1.4</lower><upper>1.4</upper></limit><dynamics><damping>20</damping></dynamics></axis><axis2><xyz>0 1 0</xyz><limit><lower>-0.4</lower><upper>0.4</upper></limit></axis2></joint>')
    # A joint turns about the place of its child: the wheels hang on links of their own.
    for s, hand in ((1, "left"), (-1, "right")):
        wheel(k, f"trailer_{hand}_wheel", "trailer", (back - .1 - 3.45, s * 1.20, .5), .5, .28, .27, paint("rim_white", (.75, .74, .70), .42), 45)
    k.add("dark_steel", beam((back + .4, 0, .55), (back - .12, 0, .55), .1, .06))


def pivot(name="pivot_150", spans=3, long=50.0):
    """An arm of steel that turns about its first tower and lets it rain: `spans` bows of `long` metres along x."""
    k = Machine(name, f"Centre pivot: an arm of {spans * long:.0f} m along x that waters a circle", "Farm")
    k.reach = 500
    deck, r = 3.9, .085
    k.add("zinc", *(beam((sx * 1.6, sy * 1.6, .1), (sx * .35, sy * .35, deck + .4), .09, .09) for sx in (-1, 1) for sy in (-1, 1)), *(beam((-c * (1.6 - .30 * z), s * (1.6 - .30 * z), z), (c * (1.6 - .30 * z), s * (1.6 - .30 * z), z), .05, .05) for z in (1.4, 2.8) for s in (-1, 1) for c in (1,)), cone((0, 0, 0), (0, 0, deck + .1), .11))
    k.box("concrete", (-2.0, -2.0, -.3), (2.0, 2.0, .12), solid=True), k.box("light_grey", (.5, -.25, 1.0), (.9, .25, 1.9))
    k.pillar(0, 0, 0, deck, .6)

    def span():
        zinc, fine = [], []
        t = np.linspace(0, 1, 9)
        bow = lambda u: deck + 1.15 * 4 * u * (1 - u)
        pts = [(long * u, 0, bow(u)) for u in t]
        zinc.append(path(pts, r, 10))
        low = lambda u, s: np.array((long * u, s * .75, bow(u) - .95))
        for s in (-1, 1):
            rod = [np.array(pts[0])] + [low(u, s) for u in t[1:-1]] + [np.array(pts[-1])]
            zinc += [cone(a, b, .016, sides=6, caps=False) for a, b in zip(rod, rod[1:])]
            for u, p in list(zip(t, pts))[1:-1]:
                zinc += [cone(low(u, s), np.array(p) + (-1.4, 0, 0), .028, sides=6), cone(low(u, s), np.array(p) + (1.4, 0, 0), .028, sides=6)]
        zinc += [cone(low(u, -1), low(u, 1), .025, sides=6) for u in t[1:-1]]
        for x in np.arange(1.5, long, 3.0):       # hoses down to the crop, a nozzle at each
            z = bow(x / long)
            fine.append(path([(x, 0, z), (x, .22, z + .12), (x, .3, z - .3), (x, .3, 1.75)], .014, 6))
        # The tower at the end of the span, on two wheels.
        for s in (-1, 1):
            zinc += [beam((long, s * 2.0, .75), (long, s * .12, deck), .10, .10), beam((long, s * 1.45, 1.55), (long - 2.4, 0, bow(1 - 2.4 / long)), .05, .05)]
        zinc += [beam((long, -2.1, .72), (long, 2.1, .72), .14, .14), beam((long, -1.1, 2.15), (long, 1.1, 2.15), .06, .06)]
        tyres = [about_y(turned([(.26, -.13), (.45, -.15), (.60, -.13), (.60, .13), (.45, .15), (.26, .13)], sides=26, smooth=40)) for _ in range(2)]
        tyres = [tilted(q, 90, (0, 0, 1)).moved((long, s * 2.0, .60)) for q, s in zip(tyres, (-1, 1))]
        rim = [tilted(about_y(turned([(0, -.05), (.26, -.10), (.27, .10), (0, .05)], sides=18)), 90, (0, 0, 1)).moved((long, s * 2.0, .60)) for s in (-1, 1)]
        return {"zinc": zinc, "zinc_": fine, RUBBER: tyres, "grey": rim}

    made = span()
    small = made.pop("zinc_")
    k.copy("span", lambda: made, (0, 0, 0), near=1e9), k.copy("hoses", lambda: {"black": small}, (0, 0, 0), near=160)
    for i in range(1, spans):
        k.copy("span", None, (i * long, 0, 0)), k.copy("hoses", None, (i * long, 0, 0))
    end = spans * long
    k.add("zinc", path([(end, 0, deck), (end + 9, 0, deck + .25)], .06, 8), *(cone((end, 0, deck + 2.0), (end + v, 0, deck + .03 * v), .012, sides=5) for v in (4, 8)), beam((end, 0, deck), (end, 0, deck + 2.0), .08, .08))
    for i in range(spans):
        k.pillar((i + 1) * long, 0, 0, deck, .35)
        k.solid((i * long, -.4, deck - .3), ((i + 1) * long, .4, deck + 1.2))
        # What falls out of the nozzles hangs under the arm like a thin veil.
        k.extra.append(f"""<particle_emitter name="water_{i}" type="box"><pose>{(i + .5) * long:g} .3 1.7 0 1.5708 0</pose><emitting>true</emitting><size>0.2 4.5 {long:g}</size><particle_size>4.5 2.0 2.0</particle_size>
        <lifetime>1.3</lifetime><rate>60</rate><min_velocity>0.5</min_velocity><max_velocity>1.0</max_velocity><scale_rate>0.6</scale_rate><color_start>0.86 0.90 0.93 0.16</color_start><color_end>0.86 0.90 0.93 0</color_end>
        <particle_scatter_ratio>0.02</particle_scatter_ratio><topic>~/water_{i}</topic></particle_emitter>""")
    return k


def sprinklers(name="sprinkler_line", count=8, gap=12.0):
    """Pipes on the ground with a sprinkler every 12 m."""
    k = Machine(name, f"Pipe with {count} sprinklers, {count * gap:.0f} m along x", "Farm")
    k.reach = 90
    k.copy("pipe", lambda: {"zinc": [cone((0, 0, .09), (6, 0, .09), .055, sides=10), cone((5.92, 0, .09), (6.06, 0, .09), .075, sides=10)]}, (0, 0, 0), near=260)
    for i in range(1, int(count * gap / 6)):
        k.copy("pipe", None, (i * 6, 0, 0))
    k.copy("head", lambda: {"zinc": [cone((0, 0, .1), (0, 0, 1.05), .016, sides=6)], "copper": [cone((0, 0, 1.05), (0, 0, 1.17), .03), cone((-.02, 0, 1.13), (.15, 0, 1.19), .014, .008)]}, (3, 0, 0), near=120)
    for i in range(count):
        if i:
            k.copy("head", None, (3 + i * gap, 0, 0))
        k.extra.append(f"""<particle_emitter name="water_{i}" type="box"><pose>{3 + i * gap:g} 0 1.17 0 -0.44 0</pose><emitting>true</emitting><size>0.02 0.02 0.02</size><particle_size>0.10 0.10 0.10</particle_size>
        <lifetime>1.35</lifetime><rate>260</rate><min_velocity>7.5</min_velocity><max_velocity>11.5</max_velocity><scale_rate>0.55</scale_rate><color_start>0.90 0.93 0.95 0.26</color_start><color_end>0.90 0.93 0.95 0.03</color_end><robosim:jet>{24 + 5 * (i * 7 % 5)}</robosim:jet>
        <particle_scatter_ratio>0.01</particle_scatter_ratio><topic>~/water_{i}</topic></particle_emitter>""")
    return k


MAKERS = {"combine": combine, "combine_yellow": lambda: combine("combine_yellow", "Combine harvester, yellow, 5.4 m wide", (.70, .36, .02)),
          "tractor": tractor, "tractor_plough": lambda: tractor("tractor_plough", "Tractor with a plough of four furrows", plough),
          "tractor_drill": lambda: tractor("tractor_drill", "Tractor with a seed drill of 3 m", drill), "tractor_trailer": lambda: tractor("tractor_trailer", "Tractor with a trailer full of grain", trailer),
          "pivot_150": pivot, "sprinkler_line": sprinklers}

if __name__ == "__main__":
    for name in sys.argv[1:] or MAKERS:
        k = MAKERS[name]()
        n = k.save()
        for mesh, part, _ in getattr(k, "meshes", []):
            cars.write(OUT / name / "meshes", mesh, part, {})
            n += len(part.index)
        if hasattr(k, "credit"):
            file = OUT / name / "model.sdf"
            file.write_text(file.read_text().replace("<!-- ", f"<!-- {k.credit}. ", 1))
            config(OUT / name, name, f"{k.title}. {k.credit}".replace("&", "&amp;"))
        print(name, n, "triangles", flush=True)

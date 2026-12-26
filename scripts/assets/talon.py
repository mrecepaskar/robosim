#!/usr/bin/env python3
"""Makes vehicles/robosim_talon: the X-UAV Talon of 1718 mm span, a V-tail pusher out of EPO foam, for PX4.
Where the numbers are from, and which of them are estimates: docs/talon.md. usage: talon.py"""
from pathlib import Path

import numpy as np
from PIL import Image

import stickers
import talon_shape as s
from aeroplane import (Frame, Scales, autopilot_sensors, collision, cube_map, fixed, inertial, joint, link, model, plate, range_finder, ribbon, rod, round_part, servo, skin, tyre)
from build import block
from gltf import Part
from lettering import globe, text
from shapes import loft

NAME = "robosim_talon"
FOLDER = Path(__file__).resolve().parents[2] / "vehicles" / NAME
FOAM, PLY, CARBON = 28.0, 620.0, 1600.0  # kg/m3
WHITE, BLACK, STEEL, WOOD = (.86, .865, .87), (.025, .025, .028), (.55, .56, .58), (.62, .44, .24)
CG_BEHIND = 75.0  # mm behind the leading edge at the root: the maker's manual
MOTOR_X, HUB, DIAMETER, PITCH = (-752.0, -702.0), np.array([-768.0, 0, -44.0]), 304.8, 152.4  # SunnySky X3525 KV880, APC 12x6E
CAMERA = np.array([336.0, 0, -51.0])  # the front of the box of the camera
TAIL_NUMBER = "ANT-001"
NOSE_WHEEL, WING_WHEEL = (np.array([228.0, 0, -178.0]), 31.0, 23.0), (np.array([-224.0, 417.0, -219.0]), 17.0, 9.0)
both = lambda parts: parts + [s.mirrored(q) for q in parts]
unit = lambda v: np.array(v, float) / np.linalg.norm(v)

# ---- Shapes, in millimetres ----
# The body is hollow: the skin comes out of the nose, runs back and turns into the tube of the motor.
circle = lambda x, r, z=s.AXIS, n=48: np.column_stack([np.full(n, x), r * np.cos(np.linspace(0, 2 * np.pi, n, endpoint=False)), z + r * np.sin(np.linspace(0, 2 * np.pi, n, endpoint=False))])
outer = s.body()
hull = [skin([circle(292, 47), circle(322, 47), circle(324, 48.5), *outer, circle(-712, 36.5, -44), circle(-710, 35.5, -44), circle(-640, 35.5, -44)])]
pod = []
for x, low, wide in ((284, -108, 31), (277, -119, 34), (262, -130, 35), (248, -137, 35), (215, -141, 35), (179, -145, 35), (171, -139, 34.5), (166, -118, 33)):
    a = np.linspace(0, 2 * np.pi, 32, endpoint=False)
    c, k = np.cos(a), np.sin(a)
    high = -85
    pod.append(np.column_stack([np.full(32, x), wide * np.sign(c) * np.abs(c) ** .3, (low + high) / 2 + (high - low) / 2 * np.sign(k) * np.abs(k) ** .3]))
hull.append(loft(pod))
hull.append(s.keel())
belly = lambda x: s.table(s.BODY[::-1], x)[3]
hull += block((-352, -29, belly(-345) - 3), (-343, 29, belly(-345) + 6)) + block((-176, -23, belly(-160) - 2.5), (-150, 23, belly(-160) + 6))

a0, a1 = s.AILERON
gap = lambda y, mm: mm / np.ptp(s.wing_edges(y)[[0, 2]])
wing = [loft([s.wing_section(y) for y in np.unique(np.r_[np.linspace(0, a0, 8), 84])]),
        loft([s.wing_section(y, (0, s.wing_share(y) - gap(y, .6))) for y in np.linspace(a0, a1, 14)]),
        loft([s.wing_section(y) for y in np.r_[a1, s.WING[s.WING[:, 0] > a1, 0]]])]
aileron = [loft([s.wing_section(y, (s.wing_share(y) + gap(y, .6), 1), n=16) for y in np.linspace(a0 + 1, a1 - 1, 12)])]
t0, t1 = 58.0, 264.0
tail_gap = lambda d, mm: mm / (s.table(s.TAIL, d)[1] - s.table(s.TAIL, d)[2])
tail = [loft([s.tail_section(d) for d in (36, 47, t0)]), loft([s.tail_section(d, (0, s.tail_hinge_share(d) - tail_gap(d, .6))) for d in np.linspace(t0, t1, 9)]),
        loft([s.tail_section(d) for d in np.r_[t1, s.TAIL[3:, 0]]])]
ruddervator = [loft([s.tail_section(d, (s.tail_hinge_share(d) + tail_gap(d, .6), 1), n=12) for d in np.linspace(t0 + 1, t1 - 1, 9)])]


def middle_line(outline, share):
    """The point of a section halfway between its two sides."""
    n = len(outline) // 2
    t = (1 - np.cos(np.linspace(0, np.pi, n + 1))) / 2
    f = lambda q: np.array([np.interp(share, t, q[:, i]) for i in range(3)])
    return (f(outline[:n + 1][::-1]) + f(outline[n:])) / 2


aileron_hinge = [middle_line(s.wing_section(y), s.wing_share(y)) for y in (a0, a1)]
tail_hinge = [middle_line(s.tail_section(d), s.tail_hinge_share(d)) for d in (t0, t1)]

dome = [skin([np.column_stack([np.full(40, s.RING + .4 + (s.DOME - .4) * np.sin(t)), 50 * max(np.cos(t), .004) * np.cos(b), s.AXIS + 50 * max(np.cos(t), .004) * np.sin(b)])
              for b in [np.linspace(0, 2 * np.pi, 40, endpoint=False)] for t in np.r_[0, np.linspace(.05, np.pi / 2, 14)]])]

# Plywood: the plate behind the dome with its slots, the two strips on the hatch, the mount of the motor, the skid.
plate_x = 296.0
ply = [loft([circle(plate_x - 1.5, 46.5), circle(plate_x + 1.5, 46.5)])]
slots = []
for y, z, wy, wz in ((-29, -4, 4, 17), (29, -4, 4, 17), (-15, -21, 17, 4), (15, -21, 17, 4), (0, -32, 50, 10), (-20, 17, 24, 9), (20, 17, 24, 9)):
    slots += block((plate_x + 1.4, y - wy / 2, s.AXIS + z - wz / 2), (plate_x + 1.8, y + wy / 2, s.AXIS + z + wz / 2))
slots += round_part([(4, 0), (0, 0)][::-1], (plate_x + 1.8, 0, s.AXIS), "x", 16) + round_part([(4, 0), (4, .3), (0, .3)], (plate_x + 1.6, 0, s.AXIS), "x", 16)
screws = []
for x in (163.0, -338.0):
    line = [np.array([(x + e, y, s.top(x, y) + h) for e, h in ((-4.5, -1), (4.5, -1), (4.5, 1.1), (-4.5, 1.1))]) for y in np.linspace(-28.5, 28.5, 9)]
    ply.append(loft(line))
    screws += round_part([(4.2, 0), (4.0, 1.4), (2.2, 2.2), (0, 2.2)], (x, 0, s.top(x, 0) + 1), "z", 18)
screws += round_part([(2.6, 0), (2.6, .5), (0, .5)], (199, 0, s.top(199, 0)), "z", 14)
ply.append(loft([circle(-701.5, 35.4, -44), circle(-698.5, 35.4, -44)]))
keel = [(-500, -190), (-545, -199.5), (-594, -201), (-602, -192), (-612, -211), (-600, -213.5), (-552, -211)]
ply.append(plate([(x, 0, z) for x, z in keel], (0, 1, 0), 3))

# Lines: the joint between the halves of the mould, the hatch, the ring of the nose, the joints of the wing.
lines = []
on_top = lambda x, y: np.array([x, y, s.top(x, y)])
def normal(x, y):
    e = 2.0
    return unit([-(s.top(x + e, y) - s.top(x - e, y)) / 2 / e, -(s.top(x, y + e) - s.top(x, y - e)) / 2 / e, 1])
def drawn(points, width=.8):
    p = [on_top(*q) for q in points]
    lines.append(ribbon(p, [normal(*q) for q in points], width))
drawn([(x, 0) for x in np.linspace(323, 186, 30)])
drawn([(x, 0) for x in np.linspace(-372, -711, 60)])
for side in (-1, 1):
    drawn([(x, side * 39.0) for x in np.linspace(186, 14, 34)])
    drawn([(x, side * 39.0) for x in np.linspace(-2, -312, 60)])
    drawn([(x, side * 39.0) for x in np.linspace(-326, -346, 6)])
    drawn([(x, side * s.WING[1, 0]) for x in np.linspace(3, -316, 60)])
drawn([(186, y) for y in np.linspace(-39, 39, 16)])
seam = lambda x, a: np.array([x, *s.body_ring(x, 96)[a % 96]])
ring, out = [], []
for i in range(97):
    x = s.NOSE_SEAM + (9 if 18 <= i <= 30 else 0)
    p = seam(x, i)
    ring.append(p), out.append(p - [x, 0, s.AXIS])
lines.append(ribbon(ring, out, .9))
for i in (18, 30):
    q = [seam(x, i) for x in np.linspace(s.NOSE_SEAM, s.NOSE_SEAM + 9, 4)]
    lines.append(ribbon(q, [v - [v[0], 0, s.AXIS] for v in q], .9))
under = [np.array([x, 0, s.table(s.BODY[::-1], x)[3]]) for x in np.linspace(322, -340, 70) if not 164 < x < 285]
lines.append(ribbon(under, [(0, 0, -1)] * len(under), .8))

# A raised arrow and the finger edge behind the hatch.
z = lambda x, y, h: (x, y, s.top(x, y) + h)
arrow = [loft([[z(265, 0, -.5), z(238, 9, -.5), z(238, -9, -.5)], [z(264, 0, .5), z(238.5, 8.6, .5), z(238.5, -8.6, .5)]])]
lip, edge_of_hatch = [], []
for t in np.linspace(-1.25, 1.25, 21):
    x, y = -340 - 31 * np.cos(t) ** .6, 42 * np.sin(t)
    r = unit([-(np.cos(t)), np.sin(t), 0])
    base = max(s.top(x, y), s.top(x - 6, y))
    lip.append([np.array([x, y, base - 7]) - 3.5 * r, np.array([x, y, base + 1.6]) - 2.0 * r, np.array([x, y, base + 2.2]), np.array([x, y, base + 1.2]) + 3.5 * r, np.array([x, y, base - 7]) + 6 * r])
edge_of_hatch.append(loft(lip))

# Clips that hold the dome.
clips = []
for side in (-1, 1):
    clips += block((316, side * 46.5 - 3.5, s.AXIS - 5), (331, side * 46.5 + 3.5, s.AXIS + 5)) + round_part([(3, 0), (3, 5), (0, 5)], (329, side * 45, s.AXIS), "x", 14)

# Servos under the wings and the tail, with arms, rods and horns; those of the tail and its carbon strip as in the film by ArcticRc.
def linkage(hinge, share, place, size, up):
    """On the left side: servo, arm and rod, then the horn. place(x, y) gives the point of the lower side."""
    at = hinge[0] + (hinge[1] - hinge[0]) * share
    p, q = place(at[0] + 78, at[1]), place(at[0] - 14, at[1])
    down, side, ahead = -np.array(up), unit(np.cross(up, [1, 0, 0])), np.array([1.0, 0, 0])
    around = lambda middle, x, y: [middle + e * x * ahead + f * y * side for e, f in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    case = loft([around(p + h * down, size[0] / 2, size[1] / 2) for h in (-4, 1.2)])
    arm = [rod(p + down, p + 4 * down, 3.4, 12), loft([around(p + 3.2 * down, 3, 1), around(p + 16 * down, 1.6, 1)])]
    wire = rod(p + 14.5 * down, q + 14.5 * down + 4 * ahead, .9)
    horn = plate([q - down + 10 * ahead, q - down - 9 * ahead, q + 17 * down + 2 * ahead, q + 17 * down + 6 * ahead], side, 1.6)
    return [case, *arm], [wire], [horn], p


wing_low = lambda x, y: np.array([x, y, s.side_of_wing(x, y, True)])
def tail_low(x, d):
    o = s.tail_section(d, n=30)[29:]
    return np.array([np.interp(-x, -o[:, 0], o[:, i]) for i in range(3)])
n_tail = np.array([0, -np.sin(s.TAIL_ANGLE), np.cos(s.TAIL_ANGLE)])
wing_servo, wing_wire, wing_horn, wing_servo_at = linkage(aileron_hinge, .22, wing_low, (28.5, 13), (0, 0, 1))
tail_servo, tail_wire, tail_horn, tail_servo_at = linkage(tail_hinge, .38, tail_low, (28.5, 13), n_tail)
tail_strip = [ribbon([tail_low(np.interp(d, *zip(*s.TAIL_HINGE)) + 17, d) for d in np.linspace(50, 252, 24)], [-n_tail] * 24, 7, .6)]

# The wheels: wires out of the wings, two arms below the nose.
w0, wr, ww = WING_WHEEL
n0, nr, nw = NOSE_WHEEL
wires = both([rod((w0[0], w0[1] - 12, -30), (w0[0], w0[1] - 12, w0[2]), 1.1), rod((w0[0], w0[1] - 13, w0[2]), (w0[0], w0[1] + 7, w0[2]), 1.1)])
arms = [loft([[(n0[0] + e, side * 16 + f, -138) for e, f in ((-8, -1), (8, -1), (8, 1), (-8, 1))], [(n0[0] + e, side * 16 + f, n0[2] - 5) for e, f in ((-5, -1), (5, -1), (5, 1), (-5, 1))]]) for side in (-1, 1)]
arms += [rod((n0[0], -20, n0[2]), (n0[0], 20, n0[2]), 1.5)]
collars = [rod((n0[0], side * 17, n0[2]), (n0[0], side * 22, n0[2]), 4, 14) for side in (-1, 1)]
def wheel(r, w):
    rubber = round_part([(r * .5, -w * .42), (r * .8, -w * .5), (r * .95, -w * .32), (r, 0), (r * .95, w * .32), (r * .8, w * .5), (r * .5, w * .42)], (0, 0, 0), "y", 32)
    return rubber, round_part([(0, -w * .36), (r * .2, -w * .46), (r * .24, -w * .30), (r * .5, -w * .30), (r * .5, -w * .42)], (0, 0, 0), "y", 24) + round_part([(r * .5, w * .42), (r * .5, w * .30), (r * .24, w * .30), (r * .2, w * .46), (0, w * .36)], (0, 0, 0), "y", 24)

# Motor: 42.5 mm wide, 50 mm long, outside the tube; the shaft looks backwards. Seen from behind the bell has six arms with holes between them.
m0, m1 = MOTOR_X
zm = HUB[2]
can = round_part([(0, m0 - 1.5), (7, m0 - 1.5), (8, m0 + 1), (9, m0 + 1.5)], (0, 0, zm), "x", 36)
can += round_part([(18.3, m0 + 4.5), (18.8, m0 + 1.2), (19.8, m0), (21.25, m0 + 2), (21.25, m0 + 38), (20.4, m0 + 38.6), (20.0, m0 + 38), (20.0, m0 + 5)], (0, 0, zm), "x", 48)
for t in np.linspace(0, 2 * np.pi, 7)[:-1]:
    arm = lambda x, r, w: [(x, r * np.cos(t) - q * np.sin(t), zm + r * np.sin(t) + q * np.cos(t)) for q in (-w, w)]
    can.append(loft([arm(m0 - 1, 6, 2.8) + arm(m0 + 3.5, 6, 2.8)[::-1], arm(m0 + .6, 19.2, 2.2) + arm(m0 + 4, 19.2, 2.2)[::-1]]))
stator = round_part([(21, m0 + 40), (21, m0 + 47), (17, m1), (0, m1)], (0, 0, zm), "x", 40) + round_part([(0, m0 + 8), (17.6, m0 + 8), (17.6, m0 + 40)], (0, 0, zm), "x", 36)
winding = [rod((m0 + 6.5, 9 * np.cos(t), zm + 9 * np.sin(t)), (m0 + 6.5, 16.5 * np.cos(t), zm + 16.5 * np.sin(t)), 2.0, 8) for t in np.linspace(0, 2 * np.pi, 13)[:-1]]
bands = round_part([(21.25, m0 + 31), (21.4, m0 + 31), (21.4, m0 + 34), (21.25, m0 + 34)], (0, 0, zm), "x", 48)
shaft = [rod((m0, 0, zm), (HUB[0] - 17, 0, zm), 2.5, 16)] + round_part([(6, -7.5), (8.5, -7.5), (8.5, -5.4)], HUB, "x", 32) + round_part([(8.5, 5.4), (8.5, 10), (6, 13), (2, 13)], HUB, "x", 32)
nut = round_part([(0, -21), (3, -20), (6.5, -14), (7, -7.4)], HUB, "x", 6)
cables = [rod((m1 - 6, 14 * np.cos(t), zm + 14 * np.sin(t)), (-660, 22 * np.cos(t), zm + 22 * np.sin(t)), 2.0) for t in (1.2, 1.57, 1.94)]

# The propeller turns against the clock seen from behind, and pushes forwards.
def section(share, chord, thick):
    o = s.airfoil((0, 1), thick, .045, n=9, blunt=.02)
    return (o - [share, 0]) * chord
def root(k):
    """k points round the middle of the propeller, so that the same ring turned by half a turn has its points at the same places."""
    t = np.pi / 2 + np.pi * round(k / 2) / k - 2 * np.pi * np.arange(k) / k
    c, d = np.cos(t), np.sin(t)
    return np.column_stack([5.4 * np.sign(d) * np.abs(d) ** .7, 9.6 * np.sign(c) * np.abs(c) ** .8])  # x, y
half = []
for r in np.r_[0, np.linspace(3, 30, 13) / (DIAMETER / 2), np.linspace(.22, .96, 14), .985, 1.0]:  # one piece from tip to tip: the blades grow out of the hub
    chord = np.interp(r, [.085, .15, .25, .40, .55, .70, .85, .95, .985, 1], [.105, .125, .170, .200, .192, .166, .125, .088, .06, .02]) * DIAMETER / 2
    beta = np.arctan(PITCH / (np.pi * r * DIAMETER)) if r > .2 else np.arctan(PITCH / (np.pi * .2 * DIAMETER)) * (r / .2)
    o = section(.35, chord, np.interp(r, [.085, .2, .5, 1], [.46, .24, .12, .09]))
    y = np.cos(beta) * -o[:, 0] - np.sin(beta) * o[:, 1]  # the nose goes towards +y
    x = np.sin(beta) * -o[:, 0] + np.cos(beta) * o[:, 1]
    w = np.clip((r * DIAMETER / 2 - 7) / 21, 0, 1)
    w = w * w * (3 - 2 * w)
    half.append(np.column_stack([w * np.column_stack([x, y]) + (1 - w) * root(len(o)), np.full(len(o), r * DIAMETER / 2)]))
same = [int(np.argmin(np.linalg.norm(half[0] * [1, -1, -1] - q, axis=1))) for q in half[0]]
blade = [loft([(q * [1, -1, -1])[same] for q in half[:0:-1]] + half)]
blade += round_part([(0, -5.5), (9.5, -5.5), (10.5, -4.5), (10.5, 4.5), (9.5, 5.5), (0, 5.5)], (0, 0, 0), "x", 48)

# An industrial camera with a global shutter behind the dome: Basler ace 2, a2A1920-160ucBAS. A box of 29 x 29 x 36.3 mm, a C-mount and a lens of 6 mm.
c = CAMERA
camera = loft([[(c[0] - 36.3, y, c[2] + z) for y, z in ((-14.5, -13.3), (-13.3, -14.5), (13.3, -14.5), (14.5, -13.3), (14.5, 13.3), (13.3, 14.5), (-13.3, 14.5), (-14.5, 13.3))],
               [(c[0], y, c[2] + z) for y, z in ((-14.5, -13.3), (-13.3, -14.5), (13.3, -14.5), (14.5, -13.3), (14.5, 13.3), (13.3, 14.5), (-13.3, 14.5), (-14.5, 13.3))]])
camera = [camera] + [q for y in (-10, 10) for z in (-10, 10) for q in round_part([(1.6, .0), (1.6, .25), (0, .25)], c + [0, y, z], "x", 12)]
camera_ribs = [q for x in (-8, -14, -20, -26) for y in (-14.6, 14.1) for q in block((c[0] + x - 1, y, c[2] - 11), (c[0] + x + 1, y + .5, c[2] + 11))]
mount = round_part([(14.2, 0), (14.2, 4.2), (13.4, 4.6), (12.7, 4.6)], c, "x", 40)
barrel = round_part([(14.5, 5), (14.9, 5.5), (14.9, 12), (14.2, 12.4), (14.2, 13.6), (14.9, 14), (14.9, 22), (14.2, 22.4), (14.2, 25.5), (13.2, 26.5), (10.8, 26.5), (8.6, 23.5)], c, "x", 48)
barrel += [rod(c + [x, 14.8 * np.cos(q), 14.8 * np.sin(q)], c + [x + 5.4, 14.8 * np.cos(q), 14.8 * np.sin(q)], .35, 6) for x in (6, 15.5) for q in np.linspace(0, 2 * np.pi, 41)[:-1]]
bracket = block((plate_x + 1.5, -13, c[2] - 17.5), (c[0] - 4, 13, c[2] - 14.6)) + block((plate_x + 1.5, -13, c[2] - 26), (plate_x + 3.5, 13, c[2] - 14.6))
lens = round_part([(8.6, 23.5), (7.4, 24.5), (4.2, 25.4), (0, 25.7)], c, "x", 32)
pitot_y = 640.0
le = s.wing_edges(pitot_y)
pitot = [rod((le[0] - 30, pitot_y, le[1] - 1), (le[0] + 85, pitot_y, le[1] - 1), 2.0, 12), rod((le[0] + 84, pitot_y, le[1] - 1), (le[0] + 100, pitot_y, le[1] - 1), 1.3, 12)]
RANGE = np.array([60.0, 0, s.table(s.BODY[::-1], 60.0)[3]])
finder = block((RANGE[0] - 20, -10, RANGE[2] - 5), (RANGE[0] + 20, 10, RANGE[2] + 6))


# ---- The markings: letters that follow the skin ----
def laid(pieces, place, fine=3):
    """Pieces with four corners in the plane of the letters, put on a surface: place(u, v) gives point and normal."""
    out = []
    g = np.linspace(0, 1, fine + 1)
    for q in pieces:
        p, n = [], []
        for a in g:
            for b in g:
                u, v = (1 - a) * (1 - b) * q[0] + a * (1 - b) * q[1] + a * b * q[2] + (1 - a) * b * q[3]
                x, m = place(u, v)
                p.append(x + .35 * m), n.append(m)
        p, n = np.array(p), np.array(n)
        i, j = np.meshgrid(np.arange(fine), np.arange(fine), indexing="ij")
        k = fine + 1
        a, b, c, d = (i * k + j), ((i + 1) * k + j), ((i + 1) * k + j + 1), (i * k + j + 1)
        f = np.stack([a, b, c, a, c, d], -1).reshape(-1, 3)
        flat = np.cross(p[f[:, 1]] - p[f[:, 0]], p[f[:, 2]] - p[f[:, 0]])
        if (flat @ n.mean(0)).sum() < 0:
            f = f[:, ::-1]
        out.append(Part("", p, n, np.zeros((len(p), 2)), f))
    return out


INK = {"black": (.012, .012, .012), "blue": (.05, .20, .42), "white": (.85, .86, .87)}
marks = {}
def mark(word, place, reds):
    letters, o, length = text(word)
    for (_, pieces), red in zip(letters, reds):
        name = f"{int(red * 100):02d}"
        INK[name] = tuple(np.array([.60, .010, .008]) * red + np.array([.012, .012, .012]) * (1 - red))
        marks.setdefault(name, []).extend(laid(pieces, place))
    if o is not None:
        blue, white, dark = globe(o * length)
        scale = lambda q, lift: laid([p / [length, 1] for p in q], lambda u, v: (lambda r: (r[0] + lift * r[1], r[1]))(place(u, v)), 2)
        for name, q, lift in (("blue", blue, .1), ("white", white, .25), ("black", dark, .4)):
            marks.setdefault(name, []).extend(scale(q, lift))

on_wing = lambda y0, y1: lambda u, v: (lambda x, y: (on_top(x, y), normal(x, y)))(-170 + 70 * v, y0 + (y1 - y0) * u)
mark("TALON", on_wing(-285, -565), (1, .72, .55, .12))
mark("X-UAV", on_wing(545, 260), (1, .75, .55, .28, .06))
def on_side(side):
    def place(u, v):
        x, z = (74 - 136 * u if side > 0 else -62 + 136 * u), -68 + 35 * v
        w, e = lambda x, z: s.side_of_body(x, z), 2.0
        n = unit([-(w(x + e, z) - w(x - e, z)) / 2 / e, 1, -(w(x, z + e) - w(x, z - e)) / 2 / e])
        return np.array([x, side * w(x, z), z]), n * [1, side, 1]
    return place
for side in (1, -1):
    mark("TALON", on_side(side), (1, .72, .55, .12))

# Stickers with pictures: the sign and the name of the team, the flag, the number of the aeroplane.
(FOLDER / "textures").mkdir(parents=True, exist_ok=True)
PICTURES = {"flag": stickers.flag(384), "sign": stickers.read("anatek_sign.png"), "name": stickers.read("anatek_name.png"), "number": stickers.words(TAIL_NUMBER)}
WIDE = {k: v.width / v.height for k, v in PICTURES.items()}
for k, v in PICTURES.items():
    v.save(FOLDER / "textures" / f"sticker_{k}.png")
stuck = {k: [] for k in PICTURES}
def stick(what, place, disc=False, fine=14):
    """place(u, v): u from 0 to 1 along the picture, v from 0 at its lower edge to 1; gives point and normal."""
    if disc:
        a, r = np.linspace(0, 2 * np.pi, 49)[:-1], np.linspace(0, 1, 8)
        q = [(.5 + .5 * x * np.cos(b), .5 + .5 * x * np.sin(b)) for x in r for b in a]
        k = len(a)
        i, j = np.meshgrid(np.arange(len(r) - 1), np.arange(k), indexing="ij")
        n0, n1, n2, n3 = i * k + j, (i + 1) * k + j, (i + 1) * k + (j + 1) % k, i * k + (j + 1) % k
    else:
        g = np.linspace(0, 1, fine + 1)
        q = [(x, y) for x in g for y in g]
        i, j = np.meshgrid(np.arange(fine), np.arange(fine), indexing="ij")
        k = fine + 1
        n0, n1, n2, n3 = i * k + j, (i + 1) * k + j, (i + 1) * k + j + 1, i * k + j + 1
    f = np.stack([n0, n1, n2, n0, n2, n3], -1).reshape(-1, 3)
    at = [place(*x) for x in q]
    p, n = np.array([x + .3 * m for x, m in at]), np.array([m for _, m in at])
    if (np.cross(p[f[:, 1]] - p[f[:, 0]], p[f[:, 2]] - p[f[:, 0]]) @ n.mean(0)).sum() < 0:
        f = f[:, ::-1]
    stuck[what].append(Part("", p, n, np.array([(u, 1 - v) for u, v in q]), f))  # Part counts v from the top

def body_side(side, x0, z0, tall, what):
    """Reads from the left on both sides: x0 is the middle, z0 the lower edge."""
    wide = tall * WIDE[what]
    def place(u, v):
        x, z = x0 - side * (u - .5) * wide, z0 + tall * v
        w, e = s.side_of_body, 2.0
        n = unit([-(w(x + e, z) - w(x - e, z)) / 2 / e, 1, -(w(x, z + e) - w(x, z - e)) / 2 / e])
        return np.array([x, side * w(x, z), z]), n * [1, side, 1]
    return place
def under_wing(y0, x0, tall, what):
    """Read from below, with the nose up: y0 is the middle, x0 the rear edge."""
    wide = tall * WIDE[what]
    def place(u, v):
        x, y = x0 + tall * v, y0 + (u - .5) * wide
        low, e = lambda x, y: s.side_of_wing(x, abs(y), True), 2.0
        return np.array([x, y, low(x, y)]), -unit([-(low(x + e, y) - low(x - e, y)) / 2 / e, -(low(x, y + e) - low(x, y - e)) / 2 / e, 1])
    return place
def tail_side(side, d0, x0, tall, what, below):
    """The hoist or the first letter looks to the nose; `d0` out along the tail, x0 the front edge."""
    wide = tall * WIDE[what]
    def place(u, v):
        x, d = x0 - wide * u, d0 + (v - .5) * tall * np.cos(s.TAIL_ANGLE)
        o = s.tail_section(d, n=30)
        o = o[29:] if below else o[:30][::-1]
        n = n_tail * (-1 if below else 1)
        return np.array([np.interp(-x, -o[:, 0], o[:, i]) for i in range(3)]) * [1, side, 1], n * [1, side, 1]
    return place

for side in (1, -1):
    stick("sign", body_side(side, 236, -86, 58, "sign"), disc=True)
    stick("name", body_side(side, 148, -71, 21, "name"))
    stick("number", body_side(side, -440, -80, 25, "number"))
    for below in (True, False):
        stick("flag", tail_side(side, 168, -548, 58, "flag", below))
stick("sign", under_wing(-300, -205, 150, "sign"), disc=True)
stick("name", under_wing(-545, -165, 62, "name"))
stick("flag", under_wing(515, -205, 130, "flag"))
stick("number", under_wing(270, -165, 52, "number"))

# ---- Weights, in grams ----
w = Scales()
w.solid("wings", both(wing), FOAM)
w.shell("body", [loft(outer)], 13, FOAM)
w.solid("keel", [s.keel()], FOAM)
w.solid("nose pod", [hull[1]], FOAM * .5)
w.solid("tail", both(tail), FOAM)
for x, r, inner, half in ((-88, 5, 4, 600), (-215, 3, 2, 420)):
    zs = (s.side_of_wing(x, 100) + s.side_of_wing(x, 100, True)) / 2
    w.rod(f"spar at {x:g}", 2 * half * np.pi * (r ** 2 - inner ** 2) * CARBON * 1e-6, (x, -half, zs), (x, half, zs))
for side in (-1, 1):
    w.rod("rod in the body", 620 * np.pi * (3 ** 2 - 2 ** 2) * CARBON * 1e-6, (250, side * 55, -80), (-370, side * 50, -80))
    d = np.array([[-540, side * 40, -25], [-655, side * 230, 90]], float)
    w.rod("rod in the tail", np.linalg.norm(d[1] - d[0]) * np.pi * (2.5 ** 2 - 1.5 ** 2) * CARBON * 1e-6, *d)
    w.box("aileron servo", 20, (wing_servo_at + [0, 0, 14]) * [1, side, 1], (28.5, 13, 31))
    w.box("tail servo", 20, (tail_servo_at + 8 * n_tail) * [1, side, 1], (28.5, 13, 31))
    w.box("arm, rod and lead", 9, (wing_servo_at * [1, .5, 1] + [0, 0, 8]) * [1, side, 1], (30, 200, 5))
    w.box("rod and lead of the tail", 8, (tail_servo_at + [60, -30, 0]) * [1, side, 1], (150, 40, 20))
    w.rod("wing wheel wire", 9, (w0[0], side * (w0[1] - 12), -30), (w0[0], side * w0[1], w0[2]))
w.cylinder("plate behind the dome", np.pi * 46.5 ** 2 * 3 * PLY * 1e-6, (plate_x, 0, s.AXIS), (1, 0, 0), 46.5, 3)
w.box("plywood tray", 230 * 100 * 3 * PLY * 1e-6, (120, 0, -112), (230, 100, 3))
w.box("plywood frames", 26, (-120, 0, -60), (260, 110, 70))
w.cylinder("mount of the motor", 16, (-700, 0, zm), (1, 0, 0), 32, 5)
w.box("strips and skid", 9, (-250, 0, -60), (600, 40, 150))
w.box("dome", 14, (340, 0, s.AXIS), (40, 90, 90))
w.box("clips and screws", 8, (150, 0, -30), (300, 60, 60))
w.box("arms of the nose wheel", 14, (n0[0], 0, -150), (20, 36, 50))
w.cylinder("motor", 253, ((m0 + m1) / 2, 0, zm), (1, 0, 0), 19, 50)
w.box("speed controller", 63, (-560, 0, -50), (70, 32, 18))
w.box("autopilot with GPS and power module", 110, (-60, 0, -75), (140, 60, 25))
w.box("receiver, telemetry and video", 65, (-250, 0, -80), (120, 60, 25))
w.box("camera", 85, c - [18, 0, 0], (36.3, 29, 29))
w.cylinder("lens and bracket", 55, c + [12, 0, -3], (1, 0, 0), 14, 26)
w.box("range finder", 10, RANGE, (40, 20, 12))
w.box("air speed sensor", 14, (le[0] - 20, pitot_y, le[1]), (110, 15, 10))
w.box("wires", 75, (-250, 0, -80), (500, 40, 30))
w.box("glue and markings", 45, (-160, 0, -20), (500, 700, 60))
moving = Scales()
moving.solid("aileron", aileron, FOAM), moving.solid("ruddervator", ruddervator, FOAM)
WHEELS = {"wing": 7.0, "nose": 22.0}
SPIN = 24.0 + 13.0  # the propeller and its adapter
others = [(2 * (moving.rows[0][1] + 2), moving.rows[0][2] * [1, 0, 1]), (2 * (moving.rows[1][1] + 2), moving.rows[1][2] * [1, 0, 1]), (2 * WHEELS["wing"], w0 * [1, 0, 1]), (WHEELS["nose"], n0), (SPIN, HUB)]
BATTERY = 1000.0
m, cg, _ = w.total()
rest = m + sum(q[0] for q in others)
at = (m * cg + sum(q[0] * q[1] for q in others)) / rest
root_le = s.WING[0, 1]
goal = root_le - CG_BEHIND
battery_x = (goal * (rest + BATTERY) - rest * at[0]) / BATTERY
w.box("battery", BATTERY, (battery_x, 0, -90), (130, 93, 37))  # 5 x 4 cells of 18.5 x 65 mm: two lengths, five beside each other, two layers
total = rest + BATTERY
m, cg, inertia = w.total()
cg_all = (m * cg + sum(q[0] * q[1] for q in others)) / total
CG = np.array([goal, 0, cg_all[2]])

# ---- The model ----
F = Frame(FOLDER, NAME, CG)
(FOLDER / "textures").mkdir(exist_ok=True)


def beads(size=512, width=60.0, bead=3.6):
    """The skin of moulded foam: flat beads with thin lines between them. A normal map that repeats."""
    r = np.random.default_rng(4)
    n = int(width / bead)
    g = (np.stack(np.meshgrid(np.arange(n), np.arange(n), indexing="ij"), -1).reshape(-1, 2) + .5 + r.uniform(-.38, .38, (n * n, 2))) / n
    from scipy.ndimage import gaussian_filter
    from scipy.spatial import cKDTree
    p = np.stack(np.meshgrid(np.arange(size), np.arange(size), indexing="ij"), -1).reshape(-1, 2) / size
    d, which = cKDTree(g, boxsize=1).query(p, k=2)
    edge = np.clip((d[:, 1] - d[:, 0]) * width / .8, 0, 1).reshape(size, size)
    h = gaussian_filter(edge * .014 + r.uniform(0, .012, len(g))[which[:, 0]].reshape(size, size), 1.4, mode="wrap")
    mm = width / size
    gx, gy = ((np.roll(h, -1, k) - np.roll(h, 1, k)) / 2 / mm for k in (1, 0))
    v = np.dstack([-gx, gy, np.ones_like(h)])
    v /= np.linalg.norm(v, axis=2, keepdims=True)
    Image.fromarray(((v * .5 + .5) * 255).round().astype(np.uint8)).save(FOLDER / "textures/beads_normal.png")


beads()
BEADS = f"<normal_map>model://{NAME}/textures/beads_normal.png</normal_map>"
foam = lambda name, parts, about=None: F.visual(name, [cube_map(q, 60.0) for q in parts], about, WHITE, .5, maps=BEADS)
visuals = [foam("body", hull + edge_of_hatch), F.visual("arrow", arrow, diffuse=(.66, .67, .68), roughness=.6), foam("wing", both(wing)), foam("tail", both(tail)), F.visual("lines", lines, diffuse=(.56, .57, .58), roughness=.8), F.visual("wood", ply, diffuse=WOOD, roughness=.75),
           F.visual("slots", slots, diffuse=(.10, .06, .03), roughness=.9), F.visual("black", screws + clips + both(wing_servo + tail_servo + tail_strip) + finder, diffuse=BLACK, roughness=.45),
           F.visual("lens", lens, diffuse=(.01, .012, .03), roughness=.05), F.visual("camera", camera, diffuse=(.20, .21, .22), roughness=.38, metalness=.75), F.visual("camera_ribs", camera_ribs, diffuse=(.06, .06, .065), roughness=.5, metalness=.6),
           F.visual("mount", mount + bracket, diffuse=(.62, .63, .65), roughness=.28, metalness=.95), F.visual("barrel", barrel, diffuse=(.018, .018, .02), roughness=.42, metalness=.4), F.visual("steel", wires + both(wing_wire + tail_wire) + shaft + pitot, diffuse=STEEL, roughness=.3, metalness=.9), F.visual("collars", collars + arms, diffuse=(.75, .74, .70), roughness=.5),
           F.visual("winding", winding, diffuse=(.55, .24, .09), roughness=.35, metalness=.9), F.visual("stator", stator + cables, diffuse=(.05, .05, .05), roughness=.5, metalness=.4), F.visual("dome", dome, diffuse=(.9, .92, .94), roughness=.04, finish="glass 0.15")]
visuals += [F.visual(f"ink_{k}", v, diffuse=INK[k], roughness=.65) for k, v in marks.items()]
visuals += [F.visual(f"sticker_{k}", v, diffuse=(1, 1, 1), roughness=.42, maps=f"<albedo_map>model://{NAME}/textures/sticker_{k}.png</albedo_map>", shadows=False) for k, v in stuck.items()]
mid = F.at
boxes = [collision("body", mid((-10, 0, -70)), (.64, .14, .13)), collision("rear", mid((-520, 0, -45)), (.38, .09, .08)), collision("keel", mid((-555, 0, -187)), (.10, .02, .05)), collision("pod", mid((222, 0, -130)), (.1, .07, .03)),
         collision("left_wing", mid((-155, 430, -5)), (.30, .84, .03)), collision("right_wing", mid((-155, -430, -5)), (.30, .84, .03)), collision("left_tail", mid((-640, 170, 50)), (.13, .22, .10)), collision("right_tail", mid((-640, -170, 50)), (.13, .22, .10))]
# The sensor is 6.62 mm wide behind a lens of 6 mm; the camera adds up 2 x 2 of its 1920 x 1200 pixels. All pixels are exposed at once, as every camera here does unless told otherwise. It looks out from just before the dome.
# The opening of the lens lies some 20 mm behind the tip of the dome, so the picture shows 2 x 20 x tan(fov / 2) = 22 mm of it.
eye = f'<sensor name="camera" type="camera"><pose>{" ".join(f"{v:.4f}" for v in mid((s.RING + s.DOME + 1, 0, c[2])))} 0 0 0</pose><update_rate>30</update_rate><camera><robosim:glass>22</robosim:glass><horizontal_fov>1.009</horizontal_fov><image><width>960</width><height>600</height></image><clip><near>0.02</near><far>5000</far></clip></camera></sensor>'
sdf = '    <robosim:battery name="battery" cells="5" capacity="13.4" resistance="13" charge="1" idle="11"/>\n'
sdf += link("base_link", (0, 0, 0), inertial(m / 1000, inertia * 1e-9, mid(cg)), visuals + boxes + [eye, autopilot_sensors()])

plugins = ""
SERVO = .2  # Nm that a servo of 17 g with metal gears holds
def surface_link(name, number, parts, horn, hinge, side):
    """A moving surface on its hinge; the trailing edge goes up with a positive angle."""
    global sdf, plugins
    f = np.array([1, side, 1.0])
    origin = (hinge[0] + hinge[1]) / 2 * f
    along = unit(hinge[1] - hinge[0]) * f * side  # towards the left on both sides
    q = parts + horn if side > 0 else [s.mirrored(p) for p in parts + horn]
    one = Scales()
    one.solid("foam", q[:len(parts)], FOAM), one.box("horn", 2, origin + [-8, 0, -8], (18, 2, 18))
    grams, middle, j = one.total()
    sdf += link(name, mid(origin), inertial(grams / 1000, j * 1e-9, (middle - origin) / 1000), [foam(name, q[:len(parts)], origin), F.visual(name + "_horn", q[len(parts):], origin, BLACK, .5)])
    sdf += joint(f"servo_{number}", name, along, (-.49, .49), damping=.004, effort=SERVO)
    plugins += servo(f"servo_{number}", f"servo_{number}", 8.0 if number < 2 else 10.5)


surface_link("left_aileron", 0, aileron, wing_horn, aileron_hinge, 1)
surface_link("right_aileron", 1, aileron, wing_horn, aileron_hinge, -1)
surface_link("left_ruddervator", 2, ruddervator, tail_horn, tail_hinge, 1)
surface_link("right_ruddervator", 3, ruddervator, tail_horn, tail_hinge, -1)

p = Scales()
p.shell("propeller", blade[:1], 1, grams=24), p.cylinder("hub", 13, (0, 0, 0), (1, 0, 0), 8, 25)
_, _, spin = p.total()
bell = 130 * 19.5 ** 2  # of the motor, what turns: 130 g near the rim
sdf += link("propeller", mid(HUB), inertial(SPIN / 1000, np.diag(spin) * 1e-9), [F.visual("blades", blade, (0, 0, 0), (.20, .205, .21), .42), F.visual("nut", nut, HUB, (.05, .05, .055), .3, .8),
            F.visual("can", can, HUB, (.03, .03, .032), .35, .6), F.visual("bands", bands, HUB, (.62, .62, .64), .4, .5)])
sdf += joint("propeller_joint", "propeller", (1, 0, 0), damping=.0005)
nose_rubber, nose_rim = wheel(nr, nw)
wing_rubber, wing_rim = wheel(wr, ww)
def wheel_link(name, at, r, wide, grams, looks):
    global sdf
    j = grams * 1e-3 * (r * 1e-3) ** 2 * np.array([.35, .6, .35]) + 2e-7
    sdf += link(name, mid(at), inertial(grams / 1000, np.maximum(j, 2e-6)), looks + [tyre(r / 1000, wide / 1000)]) + joint(name + "_joint", name, (0, 1, 0), friction=.0012 if r < 20 else .003, damping=2e-5)
looks = [F.visual("wing_tyre", wing_rubber, (0, 0, 0), BLACK, .85), F.visual("wing_rim", wing_rim, (0, 0, 0), (.06, .06, .06), .5)]
wheel_link("left_wheel", w0, wr, ww, WHEELS["wing"], looks), wheel_link("right_wheel", w0 * [1, -1, 1], wr, ww, WHEELS["wing"], looks)
wheel_link("nose_wheel", n0, nr, nw, WHEELS["nose"], [F.visual("nose_tyre", nose_rubber, (0, 0, 0), BLACK, .85), F.visual("nose_rim", nose_rim, (0, 0, 0), (.05, .05, .05), .5)])
r = mid(RANGE - [0, 0, 8])
sdf += f'    <link name="lidar_sensor_link"><pose>{r[0]:.4f} 0 {r[2]:.4f} 0 1.5708 0</pose>{inertial(.001, (1e-6, 1e-6, 1e-6))}\n      {range_finder()}\n    </link>\n' + fixed("lidar_joint", "lidar_sensor_link")
q = mid((le[0] + 100, pitot_y, le[1]))
sdf += link("airspeed_link", q, inertial(.001, (1e-6, 1e-6, 1e-6)), ['<sensor name="air_speed" type="air_speed"><gz_frame_id>airspeed_link</gz_frame_id><update_rate>5</update_rate><always_on>1</always_on></sensor>']) + fixed("airspeed_joint", "airspeed_link")

# ---- Air ----
AREA = 2 * np.trapz([np.ptp(s.wing_edges(y)[[0, 2]]) for y in np.linspace(0, 859, 400)], np.linspace(0, 859, 400))
RATIO = s.SPAN ** 2 / AREA
air = ""
def strip(name, main, at, roll, pitch, span, chord, numbers, control, strips):
    zero, high, low, stall, back, drag, moment, slope, ratio = numbers
    flap = f"<control><joint>{control[0]}</joint><chord_share>{control[1]:.3f}</chord_share><gain>-1</gain></control>" if control else ""
    return (f"      <surface><name>{name}</name><main>{str(main).lower()}</main><pose>{at[0]:.4f} {at[1]:.4f} {at[2]:.4f} {roll:.4f} {pitch:.4f} 0</pose><span>{span:.4f}</span><chord>{chord:.4f}</chord><aspect_ratio>{ratio:.2f}</aspect_ratio>"
            f"<strips>{strips}</strips><slope>{slope}</slope><zero_lift_angle>{zero}</zero_lift_angle><highest_lift>{high:.3f}</highest_lift><lowest_lift>{low}</lowest_lift><stall_angle>{stall}</stall_angle><low_stall_angle>{back}</low_stall_angle>"
            f"<drag>{drag}</drag><moment>{moment}</moment>{flap}</surface>\n")
# The wing after the Clark-Y in the wind tunnel, whose shape is nearly the same; it leaves the flow between the two branches of that measurement. Thin ends stall earlier.
edges = (0, 84, 167, 250, 334, 430, 525, 620, 715, 765, 810, 840, 859)
for side in (1, -1):
    for y0, y1 in zip(edges, edges[1:]):
        y = (y0 + y1) / 2
        lx, lz, tx, tz, thick = s.wing_edges(y)
        chord = np.mean([np.ptp(s.wing_edges(v)[[0, 2]]) for v in np.linspace(y0, y1, 9)])
        control = (f"servo_{0 if side > 0 else 1}", 1 - s.wing_share(y)) if a0 <= y <= a1 else None
        air += strip(f"{'left' if side > 0 else 'right'}_wing_{y0}", True, mid((lx + .25 * (tx - lx), side * y, lz + .25 * (tz - lz))), 0, -np.arctan2(lz - tz, lx - tx), (y1 - y0) / 1000, chord / 1000,
                     (-.0593, 1.33 - 4 * max(.12 - thick, 0), .8, .27, .19, .012, -.085, 5.9, RATIO), control, 1)
    ends = (43, 58, 103, 149, 195, 230, 264, 280, 290)
    for d0, d1 in zip(ends, ends[1:]):
        d = (d0 + d1) / 2
        z_, lx, tx, _ = s.table(s.TAIL, d)
        control = (f"servo_{2 if side > 0 else 3}", 1 - s.tail_hinge_share(d)) if t0 <= d <= t1 else None
        chord = np.mean([s.table(s.TAIL, v)[1] - s.table(s.TAIL, v)[2] for v in np.linspace(d0, d1, 9)])
        air += strip(f"{'left' if side > 0 else 'right'}_tail_{d0}", False, mid((lx + .25 * (tx - lx), side * d, z_)), side * s.TAIL_ANGLE, -s.TAIL_INCIDENCE, (d1 - d0) / 1000 / np.cos(s.TAIL_ANGLE), chord / 1000,
                     (0, 1.0, 1.0, .21, .21, .012, 0, 6.2, 3.9), control, 1)
# The keel is a small fin.
levels = np.linspace(-200, -104, 4)
def keel_edges(z):
    x, low = s.KEEL[:, 0], s.KEEL[:, 1]
    i = low.argmin()
    return np.interp(z, low[:i + 1][::-1], x[:i + 1][::-1]), np.interp(z, low[i:], x[i:])
for z0, z1 in zip(levels, levels[1:]):
    lx, tx = keel_edges((z0 + z1) / 2)
    air += strip(f"keel_{-z1:.0f}", False, mid((lx + .25 * (tx - lx), 0, (z0 + z1) / 2)), np.pi / 2, 0, (z1 - z0) / 1000, (lx - tx) / 1000, (0, .9, .9, .21, .21, .016, 0, 5.5, .9), None, 1)
# The rest of the body in air from the side and from below: a rounded box of that length has a drag of about .65 and .75 of its area. The wing covers its top.
places = np.linspace(s.RING + 30, s.TAIL_END, 13)
for x0, x1 in zip(places, places[1:]):
    x = min((x0 + x1) / 2, s.RING)
    half, high, _, low = s.table(s.BODY[::-1], x)[:4]
    covered = max(0, min(x0, 8) - max(x1, -321)) / (x0 - x1)
    at = mid((x, 0, (high + low) / 2))
    air += f"      <body_station><at>{at[0]:.4f} 0 {at[2]:.4f}</at><side>{.65 * (high - low) * (x0 - x1) * 1e-6:.5f}</side><top>{.75 * 2 * half * (x0 - x1) * (1 - covered) * 1e-6:.5f}</top></body_station>\n"
xs = np.linspace(s.RING, s.TAIL_END, 200)
def cut(x):
    q = s.body_ring(x, 96)
    return abs(np.sum(q[:, 0] * np.roll(q[:, 1], -1) - np.roll(q[:, 0], -1) * q[:, 1])) / 2
VOLUME = np.trapz([cut(x) for x in xs], -xs) * 1e-9
hub = mid(HUB)
HALF_WING = sum(g for n, g, _, _ in w.rows if n == "wings" or n.startswith("spar") or n == "aileron servo") / 2000
WHOLE_SPIN = (spin[0, 0] + bell) * 1e-9
plugins += f"""    <plugin filename="robosim-aircraft" name="robosim::Aircraft">
      <link_name>base_link</link_name>
{air}      <propeller>
        <joint>propeller_joint</joint><pose>{hub[0]:.4f} 0 {hub[2]:.4f} 0 0 0</pose><turning_direction>ccw</turning_direction>
        <diameter>{DIAMETER / 1000}</diameter><pitch>{PITCH / 1000}</pitch><blades>2</blades><chord>0.95</chord><motor_number>0</motor_number><max_command>1000</max_command>
        <kv>880</kv><resistance>0.05</resistance><idle_current>2.4</idle_current><highest_current>80</highest_current><ramp>0.25</ramp><battery_voltage>19</battery_voltage><inertia>{WHOLE_SPIN:.3g}</inertia>
      </propeller>
      <body_drag>0.012 0 0</body_drag>
      <body_centre>{mid((-150, 0, 0))[0]:.4f} 0 {mid((0, 0, -80))[2]:.4f}</body_centre>
      <body_volume>{VOLUME:.4f}</body_volume>
      <wing_strength>40</wing_strength><wing_mass>{HALF_WING:.3f}</wing_mass>
      <turbulence>0</turbulence>
    </plugin>
"""
lowest = min(w0[2] - wr, n0[2] - nr)
model(FOLDER, NAME, "talon.py", "X-UAV Talon of 1718 mm span: V-tail, pusher, EPO foam; for PX4. Not a product of X-UAV, and not endorsed by them", sdf + plugins, (CG[2] - lowest) / 1000 + .004)
(FOLDER / "px4.params").write_text("""# PX4 for this vehicle: the airframe it starts from, and what differs.
AIRFRAME=4003
SENS_EN_ARSPDSIM=0
TRIM_PITCH=0
# Two ailerons and a V-tail; the motor behind.
CA_SV_CS_COUNT=4
CA_SV_CS0_TYPE=1
CA_SV_CS0_TRQ_P=0
CA_SV_CS0_TRQ_R=-0.5
CA_SV_CS0_TRQ_Y=0
CA_SV_CS1_TYPE=2
CA_SV_CS1_TRQ_P=0
CA_SV_CS1_TRQ_R=0.5
CA_SV_CS1_TRQ_Y=0
CA_SV_CS2_TYPE=7
CA_SV_CS2_TRQ_P=0.5
CA_SV_CS2_TRQ_R=0
CA_SV_CS2_TRQ_Y=0.5
CA_SV_CS3_TYPE=8
CA_SV_CS3_TRQ_P=0.5
CA_SV_CS3_TRQ_R=0
CA_SV_CS3_TRQ_Y=-0.5
CA_ROTOR0_PX=-0.70
FW_AIRSPD_STALL=8.7
FW_AIRSPD_MIN=11.5
FW_AIRSPD_TRIM=15
FW_AIRSPD_MAX=28
# Room for a gust that ends just above the ground.
FW_LND_AIRSPD=12.5
FW_PR_P=0.10
FW_PR_I=0.15
FW_PR_FF=0.35
FW_RR_P=0.06
FW_RR_I=0.1
FW_RR_FF=0.35
FW_YR_P=0.5
FW_YR_I=0.2
FW_YR_FF=0.3
FW_PSP_OFF=1
FW_P_LIM_MIN=-20
FW_THR_TRIM=0.42
FW_SPOILERS_LND=0
""")

# ---- What came out ----
rows = {}
for name, grams, _, _ in w.rows:
    rows[name] = rows.get(name, 0) + grams
for name, grams in rows.items():
    print(f"  {name:38s}{grams:7.0f} g")
whole = Scales()
whole.rows = list(w.rows) + [(n, g * k, q[2] * f, (q[3] if k else 0) * np.outer(f, f)) for q in moving.rows for n, g, k in ((q[0], q[1], 1),) for f in (np.array([1, 1, 1.0]), np.array([1, -1, 1.0]))]
for side in (-1, 1):
    whole.box("wheel", WHEELS["wing"], w0 * [1, side, 1], (30, 9, 30))
whole.box("wheel", WHEELS["nose"], n0, (50, 23, 50)), whole.box("propeller", SPIN, HUB, (5, 150, 150)), whole.box("horns", 8, (-330, 0, -20), (400, 600, 5))
g, middle, j = whole.total()
print(f"  ailerons {2 * moving.rows[0][1]:.0f} g, tail surfaces {2 * moving.rows[1][1]:.0f} g; battery {battery_x + 65:.0f} to {battery_x - 65:.0f} mm")
print(f"mass {g / 1000:.3f} kg, without the battery {(g - BATTERY) / 1000:.3f}; centre {root_le - middle[0]:.1f} mm behind the leading edge, z {middle[2]:.1f}; inertia {np.diag(j) * 1e-9} xz {j[0, 2] * 1e-9:.4f} kg m2")
print(f"area {AREA * 1e-6:.4f} m2, aspect ratio {RATIO:.2f}, body {VOLUME * 1000:.1f} l, turning parts {WHOLE_SPIN:.3g} kg m2")
print(FOLDER, sum(f.stat().st_size for f in FOLDER.rglob("*") if f.is_file()) // 1000, "kB")

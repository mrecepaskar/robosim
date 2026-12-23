#!/usr/bin/env python3
"""Makes worlds/factory_hall.sdf: the inside of a factory with a crane, pallet racks, a conveyor
with robot arms, machines and lamps. The origin is on the floor of the middle aisle. usage: factory.py"""
import numpy as np

import copies
from build import CREDIT, OUT, block, lathe, quad
from gltf import ModelWriter, Part, merge
from ground import maps
from world import World

rng = np.random.default_rng(8)
HX, HY, EAVE, RIDGE, BAY = 36, 20, 8.4, 11.4, 6
NAVE = 6.4  # half the width of the middle aisle, with the crane above it
many = lambda *a, **k: copies.many(w, *a, **k)
thing = lambda *a, **k: copies.thing(w, *a, **k)
steel = {"diffuse": (0.22, 0.27, 0.32), "roughness": 0.45, "metalness": 0.6}


def both(corner, u, v, tile, thick=0.12):
    """A wall seen from both sides."""
    corner, u, v = (np.array(a, float) for a in (corner, u, v))
    n = np.cross(u, v) / np.linalg.norm(np.cross(u, v))
    return [quad(corner, u, v, tile), quad(corner + u - n * thick, -u, v, tile)]


def beam(a, b, size=0.12):
    """A square bar from a to b."""
    a, b = np.array(a, float), np.array(b, float)
    along = b - a
    side = np.cross(along, [0, 0, 1.0]) if abs(along[2]) < 0.99 * np.linalg.norm(along) else np.array([1.0, 0, 0])
    side = side / np.linalg.norm(side) * size
    up = np.cross(side, along)
    up = up / np.linalg.norm(up) * size
    out = []
    for o, d in ((side, up), (up, -side), (-side, -up), (-up, side)):
        out.append(quad(a + o / 2 - d / 2, along, d, 1))
    return out


# ------------------------------------------------------------------ the building
w = ModelWriter(OUT, "hall_building")
walls, plinth, frame, roof, mullions, slab, yard = [], [], [], [], [], [], []
low, sill, head = 1.3, 4.6, 7.4  # top of the concrete, window band
gate = (-3.5, 3.5, 5.2)
for s in (-1, 1):
    y = s * HY
    u = (-s * 2 * HX, 0, 0) if s > 0 else (2 * HX, 0, 0)
    c = (s * HX if s > 0 else -HX, y)
    plinth += both((*c, 0), u, (0, 0, low), 3, 0.25)
    walls += both((*c, low), u, (0, 0, sill - low), 2) + both((*c, head), u, (0, 0, EAVE - head), 2)
    for x in np.arange(-HX, HX + 0.1, 1.5):
        mullions += beam((x, y, sill), (x, y, head), 0.07)
    for z in (sill, (sill + head) / 2, head):
        mullions += beam((-HX, y, z), (HX, y, z), 0.09)
    # The gable ends; the one to the east has the gate.
    x = s * HX
    spans = [(-HY, HY, 0, EAVE)] if s < 0 else [(-HY, gate[0], 0, EAVE), (gate[1], HY, 0, EAVE), (gate[0], gate[1], gate[2], EAVE)]
    for y0, y1, z0, z1 in spans:
        v = lambda a, b: both((x, a if s > 0 else b, z0 if z0 else low), (0, (b - a) * s, 0), (0, 0, z1 - (z0 if z0 else low)), 2)
        walls += v(y0, y1)
        if not z0:
            plinth += both((x, y0 if s > 0 else y1, 0), (0, (y1 - y0) * s, 0), (0, 0, low), 3, 0.25)
    for k in range(20):  # the triangle under the roof
        a, b = -HY + 2 * k, -HY + 2 * k + 2
        h = min(RIDGE - (RIDGE - EAVE) * abs(t) / HY for t in (a, b))
        if h > EAVE + 0.01:
            walls += both((x, a if s > 0 else b, EAVE), (0, 2 * s, 0), (0, 0, h - EAVE), 2)
for s in (-1, 1):  # roof with a strip of glass, which is open here, in each half
    at = lambda t: (s * t, RIDGE - (RIDGE - EAVE) * t / HY)
    for t0, t1 in ((0, 7.5), (10.0, HY + 0.6)):
        (y0, z0), (y1, z1) = at(t0), at(t1)
        slope = np.array([0, y1 - y0, z1 - z0])
        roof += both((-HX if s > 0 else HX, y0, z0), (s * 2 * HX, 0, 0), slope, 2, -0.1)
    for x in np.arange(-HX, HX + 0.1, 2):
        mullions += beam((x, *at(7.5)), (x, *at(10.0)), 0.07)
    mullions += beam((-HX, *at(8.75)), (HX, *at(8.75)), 0.07)
for x in np.arange(-HX, HX + 0.1, BAY):
    for s in (-1, 1):
        for y, top in ((s * (HY - 0.35), EAVE), (s * NAVE, 9.6)):  # columns as I beams
            frame += block((x - 0.15, y - 0.15, 0), (x + 0.15, y - 0.13, top)) + block((x - 0.15, y + 0.13, 0), (x + 0.15, y + 0.15, top)) + block((x - 0.01, y - 0.13, 0), (x + 0.01, y + 0.13, top))
        lo, hi = lambda t: (x, s * t, EAVE - 0.3 + 1.1 * (1 - t / HY)), lambda t: (x, s * t, RIDGE - 0.18 - (RIDGE - EAVE) * t / HY)
        frame += beam(lo(0), lo(HY - 0.3), 0.14) + beam(hi(0), hi(HY - 0.3), 0.14)
        steps = np.linspace(0, HY - 0.5, 9)
        for a, b in zip(steps, steps[1:]):
            frame += beam(lo(a), hi(a), 0.07) + beam(hi(a), lo(b), 0.07)
for s in (-1, 1):  # crane rails on the inner columns, purlins below the roof
    frame += block((-HX + 0.2, s * NAVE - s * 0.32 - 0.1, 6.55), (HX - 0.2, s * NAVE - s * 0.32 + 0.1, 6.85))
    for t in np.arange(1, HY, 2.6):
        z = RIDGE - 0.06 - (RIDGE - EAVE) * t / HY
        frame += beam((-HX, s * t, z), (HX, s * t, z), 0.1)
slab.append(quad((-HX, -HY, 0), (2 * HX, 0, 0), (0, 2 * HY, 0), 5))
yard.append(quad((-150, -150, -0.02), (300, 0, 0), (0, 300, 0), 6))
paint, red = [], []
line = lambda x0, x1, y0, y1: quad((x0, y0, 0.004), (x1 - x0, 0, 0), (0, y1 - y0, 0), 1)
for s in (-1, 1):
    paint += [line(-HX + 1, HX - 1, s * 3.2 - 0.06, s * 3.2 + 0.06), line(-HX + 1, HX - 1, s * 7.4 - 0.05, s * 7.4 + 0.05)]
for k in np.arange(-3.2, 3.2, 0.9):  # hatched field in front of the gate
    q = Part("", np.array([[HX - 4, k, 0.004], [HX - 1, k + 0.45, 0.004], [HX - 1, k + 0.8, 0.004], [HX - 4, k + 0.35, 0.004]]), np.array([[0, 0, 1.0]] * 4), np.zeros((4, 2)), np.array([[0, 1, 2], [0, 2, 3]]))
    paint.append(q)
for a in np.linspace(0, 2 * np.pi, 49)[:-1]:  # the landing place: a ring and an H
    b = a + 2 * np.pi / 48
    p = [(np.cos(t) * r, np.sin(t) * r, 0.004) for r, t in ((1.35, a), (1.5, a), (1.5, b), (1.35, b))]
    paint.append(Part("", np.array(p), np.array([[0, 0, 1.0]] * 4), np.zeros((4, 2)), np.array([[0, 1, 2], [0, 2, 3]])))
paint += [line(-0.55, 0.55, -0.4, -0.25), line(-0.55, 0.55, 0.25, 0.4), line(-0.08, 0.08, -0.25, 0.25)]
w.add("sheet", walls, maps("box_profile_metal_sheet", "2k"), ("_white", lambda i: __import__("PIL.Image", fromlist=["x"]).fromarray(
    np.clip(np.asarray(i.convert("L"), float)[..., None] * 175 / np.asarray(i.convert("L")).mean() * [0.96, 1, 1], 0, 255).astype(np.uint8))))
w.add("roof", roof, maps("corrugated_iron", "2k"), diffuse=(0.8, 0.8, 0.8))
w.add("plinth", plinth, maps("concrete_wall_008", "2k"), diffuse=(0.8, 0.82, 0.86))
w.add("frame", frame, **steel)
w.add("mullions", mullions, diffuse=(0.12, 0.13, 0.14), roughness=0.5, metalness=0.5)
w.add("floor", slab, maps("concrete_floor_worn_001", "2k"), diffuse=(0.85, 0.85, 0.85))
w.add("yard", yard, maps("asphalt_02", "2k"), diffuse=(0.6, 0.6, 0.6))
w.add("paint", paint, diffuse=(0.75, 0.5, 0.03), roughness=0.6)
w.collisions.append('<collision name="ground"><geometry><plane><normal>0 0 1</normal><size>300 300</size></plane></geometry></collision>')
for s in (-1, 1):
    w.box((-HX, s * HY - 0.15, 0), (HX, s * HY + 0.15, EAVE))
    for x in np.arange(-HX, HX + 0.1, BAY):
        w.box((x - 0.15, s * NAVE - 0.15, 0), (x + 0.15, s * NAVE + 0.15, 9.6))
    w.box((-HX, s * NAVE - s * 0.32 - 0.1, 6.55), (HX, s * NAVE - s * 0.32 + 0.1, 6.85))
w.box((-HX - 0.15, -HY, 0), (-HX + 0.15, HY, RIDGE))
w.box((HX - 0.15, -HY, 0), (HX + 0.15, gate[0], RIDGE))
w.box((HX - 0.15, gate[1], 0), (HX + 0.15, HY, RIDGE))
w.box((HX - 0.15, gate[0], gate[2]), (HX + 0.15, gate[1], RIDGE))
w.box((-HX, -HY, EAVE), (HX, HY, EAVE + 0.2))
w.save(CREDIT)

# ------------------------------------------------------------------ pallet racks in the north aisle
w = ModelWriter(OUT, "hall_racks")
LONG, DEEP, LEVELS = 2.8, 1.1, (0.12, 1.75, 3.4, 5.0)
post, bars, boards = [], [], []
for y in (0, DEEP):
    post += block((-0.05, y - 0.05, 0), (0.05, y + 0.05, 6.2))
for k in range(5):
    post += beam((0, 0, 0.3 + 1.2 * k), (0, DEEP, 0.9 + 1.2 * k), 0.04) + beam((0, DEEP, 0.9 + 1.2 * k), (0, 0, 1.5 + 1.2 * k), 0.04)
for z in LEVELS:
    for y in (-0.02, DEEP + 0.02):
        bars += block((0.05, y - 0.03, z - 0.12), (LONG - 0.05, y + 0.03, z))
    boards += block((0.05, 0, z), (LONG - 0.05, DEEP, z + 0.03), 1.5)
racks, ends, boxes, crates, bins, pallets, bags = [], [], [], [], [], [], []
for row_y in (9.0, 13.2, 14.4, 18.2):
    for k in range(17):
        x = -30 + LONG * k + (3.4 if k > 8 else 0)
        racks.append((x, row_y, 0, 0, 1))
        ends.append((x, row_y, 0, 0, 1))
        if k in (8, 16):
            ends.append((x + LONG, row_y, 0, 0, 1))
        for z in LEVELS:
            for side in (0.72, 2.08):
                if rng.random() < 0.14:
                    continue
                at = np.array([x + side, row_y + DEEP / 2, z + 0.03])
                pallets.append((*at, 0, 1))
                kind = rng.random()
                top = at[2] + 0.13
                if kind < 0.55:  # a stack of boxes
                    size = rng.choice([1.0, 1.25])
                    dx, dy, dz = 0.40 * size, 0.54 * size, 0.345 * size
                    for a in range(int(1.15 // dx)):
                        for b in range(int(1.02 // dy)):
                            for c in range(int(rng.integers(1, 4 if size == 1 else 3))):
                                boxes.append((at[0] - 0.57 + dx * (a + 0.5), at[1] - 0.51 + dy * (b + 0.5) + 0.03, top + dz * c, rng.normal(0, 0.03) + np.pi * rng.integers(2), size))
                elif kind < 0.75:
                    crates.append((at[0], at[1], top, rng.normal(0, 0.05), 1.0))
                elif kind < 0.9:
                    for a in (-0.28, 0.28):
                        for b in (-0.23, 0.23):
                            for c in range(int(rng.integers(1, 5))):
                                bins.append((at[0] + a, at[1] + b, top + 0.24 * c, 0, 1))
                else:
                    for c in range(4):
                        for a in (-0.27, 0.27):
                            bags.append((at[0] + a, at[1], top + 0.16 * c, rng.normal(0, 0.06), 1.2))
    for first in (-30, -30 + 9 * LONG + 3.4):
        n = 9 if first == -30 else 8
        w.box((first, row_y, 0), (first + n * LONG, row_y + DEEP, 6.2))
for x, y in ((-22, 11.6), (3, 11.9), (3.9, 11.4), (24, 16.6)):  # and some on the floor
    pallets.append((x, y, 0, rng.uniform(0, 1), 1))
    for c in range(3):
        for a in (-0.3, 0.12):
            boxes.append((x + a, y, 0.13 + 0.345 * c, 0.02 * c, 1.0))
    w.box((x - 0.6, y - 0.5, 0), (x + 0.6, y + 0.5, 1.2))
many("posts", post, ends, diffuse=(0.03, 0.10, 0.30), roughness=0.4, metalness=0.2)
many("bars", bars, racks, diffuse=(0.85, 0.22, 0.02), roughness=0.4, metalness=0.2)
many("boards", boards, racks, maps=maps("brown_planks_05"))
wood = []
for y in (-0.45, 0, 0.45):
    wood += block((-0.6, y - 0.05, 0), (0.6, y + 0.05, 0.1), 1)
for x in np.linspace(-0.55, 0.55, 7):
    wood += block((x - 0.05, -0.5, 0.1), (x + 0.05, 0.5, 0.125), 1)
many("pallets", wood, pallets, [(35, merge(block((-0.6, -0.5, 0.02), (0.6, 0.5, 0.125), 1)))], maps=maps("brown_planks_05"), diffuse=(1.0, 0.9, 0.75))
thing("cardboard_box_01", None, boxes, 900, 200, shift=(0, 0.03, 0.01), near=12)
thing("wooden_crate_02", None, [(x, y, z, t, 0.8) for x, y, z, t, _ in crates], 1500, 200, near=14)
thing("plastic_crate_02", None, bins, 900, 200, near=12)
thing("cement_bag", None, bags, 844, 200, near=18)
w.save(CREDIT)
print(len(boxes), "boxes,", len(crates), "crates,", len(bins), "bins")

# ------------------------------------------------------------------ the line in the south aisle
w = ModelWriter(OUT, "hall_line")
sides, legs, rollers, belts = [], [], [], []
Y, TOP = -11.2, 0.85
for s in (-1, 1):
    sides += block((-26, Y + s * 0.42 - 0.03, TOP - 0.14), (22, Y + s * 0.42 + 0.03, TOP + 0.05))
for x in np.arange(-25.5, 22, 2.0):
    for s in (-1, 1):
        legs += block((x - 0.04, Y + s * 0.38 - 0.04, 0), (x + 0.04, Y + s * 0.38 + 0.04, TOP - 0.14))
    legs += block((x - 0.02, Y - 0.38, 0.25), (x + 0.02, Y + 0.38, 0.29))
roller = lathe([(0.001, -0.39), (0.035, -0.39), (0.035, 0.39), (0.001, 0.39)], 1, 12)
turned = [Part("", q.p[:, [0, 2, 1]] * [1, 1, -1], q.n[:, [0, 2, 1]] * [1, 1, -1], q.uv, q.index) for q in roller]
many("rollers", turned, [(x, Y, TOP, 0, 1) for x in np.arange(-25.9, 22, 0.14)], [(60, None)], diffuse=(0.55, 0.56, 0.58), roughness=0.3, metalness=0.9)
w.add("sides", sides, diffuse=(0.05, 0.16, 0.36), roughness=0.4, metalness=0.2)
w.add("legs", legs, **steel)
on_line = [(x + rng.uniform(-0.3, 0.3), Y + rng.uniform(-0.04, 0.04), TOP + 0.035, rng.normal(np.pi / 2, 0.08), rng.choice([1.0, 1.2])) for x in np.arange(-25, 21.5, 1.6)]
thing("cardboard_box_01", None, on_line, 900, 200, shift=(0, 0.03, 0.01), near=12)
w.box((-26, Y - 0.45, 0), (22, Y + 0.45, TOP + 0.05))

# A robot arm of six axes, as it stands in its cell.
orange, dark, metal_parts = [], [], []


def turn_y(parts, angle, at):
    c, s = np.cos(angle), np.sin(angle)
    r = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return [Part("", q.p @ r.T + at, q.n @ r.T, q.uv, q.index) for q in parts]


def across(radius, length):
    """A drum with its axis along y."""
    d = lathe([(0.001, -length / 2), (radius * 0.9, -length / 2), (radius, -length / 2 + 0.02), (radius, length / 2 - 0.02), (radius * 0.9, length / 2), (0.001, length / 2)], 1, 28)
    return [Part("", q.p[:, [0, 2, 1]] * [1, 1, -1], q.n[:, [0, 2, 1]] * [1, 1, -1], q.uv, q.index) for q in d]


dark += lathe([(0.42, 0), (0.42, 0.06), (0.30, 0.08), (0.27, 0.30), (0.001, 0.30)], 1, 28)
orange += lathe([(0.30, 0.30), (0.32, 0.34), (0.32, 0.52), (0.24, 0.60), (0.001, 0.60)], 1, 28)
shoulder, lean = np.array([0.12, 0, 0.72]), 0.35
orange += [q.moved(shoulder) for q in across(0.21, 0.36)]
upper = block((-0.10, -0.09, 0), (0.10, 0.09, 0.95)) + block((-0.13, -0.11, 0.1), (-0.06, 0.11, 0.8))
orange += turn_y(upper, lean, shoulder)
elbow = shoulder + 0.98 * np.array([np.sin(lean), 0, np.cos(lean)])
dark += [q.moved(elbow) for q in across(0.13, 0.34)]
orange += [q.moved(elbow) for q in across(0.16, 0.26)]
fore = 1.75
orange += turn_y(lathe([(0.12, -0.22), (0.13, 0.0), (0.10, 0.25), (0.075, 0.85), (0.001, 0.85)], 1, 24), fore, elbow)
wrist = elbow + 0.88 * np.array([np.sin(fore), 0, np.cos(fore)])
dark += [q.moved(wrist) for q in across(0.085, 0.16)]
metal_parts += lathe([(0.05, -0.20), (0.055, 0), (0.001, 0)], 1, 20) and [q.moved(wrist) for q in lathe([(0.001, -0.22), (0.055, -0.22), (0.055, 0.0), (0.001, 0.0)], 1, 20)]
metal_parts += [q.moved(wrist) for q in block((-0.02, -0.11, -0.26), (0.02, 0.11, -0.22)) + block((-0.02, -0.11, -0.40), (0.02, -0.085, -0.26)) + block((-0.02, 0.085, -0.40), (0.02, 0.11, -0.26))]
for k in range(8):  # a hose along the arm
    a, b = k / 8, (k + 1) / 8
    p = lambda t: shoulder * (1 - t) + elbow * t + np.array([-0.2 - 0.12 * np.sin(np.pi * t), 0.13, 0.05])
    dark += beam(p(a), p(b), 0.035)
arms = [(x, Y - 1.35, 0, np.pi / 2 + t, 1.15) for x, t in ((-20, 0.1), (-11, -0.25), (-2, 0.3), (7, -0.1), (16, 0.2))]
many("arm_orange", orange, arms, diffuse=(0.85, 0.24, 0.02), roughness=0.35)
many("arm_dark", dark, arms, diffuse=(0.05, 0.05, 0.055), roughness=0.5)
many("arm_metal", metal_parts, arms, diffuse=(0.6, 0.6, 0.6), roughness=0.3, metalness=0.9)
fence, mesh = [], []
for x, *_ in arms:  # a low fence behind each cell
    w.box((x - 0.4, Y - 1.8, 0), (x + 0.4, Y - 0.9, 1.9))
    for a in (-2.2, 0, 2.2):
        fence += block((x + a - 0.03, Y - 3.03, 0), (x + a + 0.03, Y - 2.97, 1.8))
    for z in np.arange(0.15, 1.8, 0.11):
        mesh += block((x - 2.2, Y - 3.005, z), (x + 2.2, Y - 2.995, z + 0.012))
    for a in np.arange(-2.15, 2.2, 0.11):
        mesh += block((x + a, Y - 3.005, 0.15), (x + a + 0.012, Y - 2.995, 1.78))
    w.box((x - 2.2, Y - 3.03, 0), (x + 2.2, Y - 2.97, 1.8))
w.add("fence", fence, diffuse=(0.8, 0.55, 0.03), roughness=0.5)
w.add("mesh", mesh, diffuse=(0.03, 0.03, 0.03), roughness=0.6)

# Machine tools along the south wall.
body, window, trim, screen = [], [], [], []
body += block((-1.6, -0.9, 0.12), (1.6, 0.9, 2.15)) + block((-1.25, -0.6, 2.15), (0.2, 0.6, 2.5))
trim += block((-1.55, -0.85, 0), (1.55, 0.85, 0.12)) + block((-1.62, 0.9, 0.75), (0.62, 0.93, 0.82)) + block((-0.56, 0.9, 0.82), (-0.50, 0.95, 1.95)) + block((-0.48, 0.93, 1.1), (-0.45, 0.99, 1.6)) + block((1.0, 0.9, 1.0), (1.45, 1.05, 1.9))
window += block((-1.45, 0.9, 0.9), (-0.58, 0.92, 1.9)) + block((-0.42, 0.9, 0.9), (0.5, 0.92, 1.9))
screen += block((1.05, 1.05, 1.45), (1.4, 1.06, 1.8))
tools = [(x, -18.3, 0, 0, 1) for x in np.arange(-27, 22, 7)]
many("tool_body", body, tools, diffuse=(0.62, 0.65, 0.66), roughness=0.35)
many("tool_trim", trim, tools, diffuse=(0.06, 0.07, 0.08), roughness=0.4)
many("tool_window", window, tools, diffuse=(0.02, 0.025, 0.03), roughness=0.06)
many("tool_screen", screen, tools, diffuse=(0.05, 0.35, 0.6), roughness=0.1)
for x, y, *_ in tools:
    w.box((x - 1.6, y - 0.9, 0), (x + 1.6, y + 1.05, 2.5))
w.save(CREDIT)

# ------------------------------------------------------------------ crane, lamps and small things
w = ModelWriter(OUT, "hall_things")
crane = [(-14, 0, 7.35, np.pi / 2, 0.985)]
thing("overhead_crane", ["overhead_crane", "overhead_crane_winch"], crane, 24000, 300, near=60)
w.box((-15.6, -6, 7.0), (-13.4, 6, 8.4))
lamps = [(x, s * 3.4, 8.3, 0, 1.6) for x in np.arange(-33, 34, BAY) for s in (-1, 1)] + [(x, s * 13.2, 7.6, 0, 1.6) for x in np.arange(-30, 31, 12) for s in (-1, 1)]
thing("hanging_industrial_lamp", None, lamps, 3000, 200)
many("glow", block((-0.13, -0.13, -1.27), (0.13, 0.13, -1.24)), lamps, diffuse=(1, 0.95, 0.85), roughness=1)
floor = lambda *rows: [(x, y, 0, t, 1) for x, y, t in rows]
stands = {
    "tool_cart": (None, floor((-8, -8.4, 0.2), (12, -14.8, 1.4), (-24, -15.6, 0.1), (20, -8.5, 2.9)), 5000, (-0.62, -0.37, 0.62, 0.38, 0.96)),
    "worn_metal_rack": (None, floor((-34.9, -8, np.pi / 2), (-34.9, -10, np.pi / 2), (-34.9, -12, np.pi / 2), (34.8, 8, -np.pi / 2), (34.8, 10, -np.pi / 2)), 4000, (-0.46, -0.3, 0.46, 0.3, 1.9)),
    "portable_generator": (None, floor((30, -17.6, 0.3), (31.4, -17.8, -0.1)), 5000, (-0.4, -0.28, 0.4, 0.28, 0.58)),
    "wooden_ladder": (None, floor((-20.4, 7.9, 0.4), (27.5, -8.3, 1.9)), 3000, (-0.48, -0.25, 0.47, 0.25, 1.3)),
    "WetFloorSign_01": (None, floor((8.6, 2.1, 0.7), (-9.4, -2.4, 2.0)), 228, (-0.15, -0.17, 0.15, 0.19, 0.63)),
    "korean_fire_extinguisher_01": (None, floor(*[(x, s * (NAVE + 0.35), 0) for x in (-24, 0, 24) for s in (-1, 1)]), 3000, (-0.14, -0.24, 0.14, 0.12, 0.66)),
    "metal_tool_chest": (None, floor((-15.5, -8.3, 0.1), (2.5, -14.9, 2.0)), 5000, (-0.37, -0.18, 0.32, 0.2, 0.65)),
}
for asset, (nodes, rows, triangles, b) in stands.items():
    thing(asset, nodes, rows, triangles, 90)
    for x, y, z, t, _ in rows:
        w.collisions.append(f'<collision name="c{len(w.collisions)}"><pose>{x:.2f} {y:.2f} {b[4] / 2:.2f} 0 0 {t:.3f}</pose><geometry><box><size>{b[2] - b[0]:.2f} {b[3] - b[1]:.2f} {b[4]:.2f}</size></box></geometry></collision>')
# Benches with a drill, and ducts under the roof.
tops, feet = [], []
for x in (-32, -29.4):
    tops += block((x - 1.0, -8.9, 0.82), (x + 1.0, -8.1, 0.88), 1.5)
    for a in (-0.92, 0.92):
        for b in (-8.82, -8.18):
            feet += block((x + a - 0.03, b - 0.03, 0), (x + a + 0.03, b + 0.03, 0.82))
    w.box((x - 1, -8.9, 0), (x + 1, -8.1, 0.88))
w.add("tops", tops, maps("brown_planks_05"))
w.add("feet", feet, **steel)
thing("drill_press_01", None, [(-32.4, -8.5, 0.88, 0.2, 1), (-29.0, -8.5, 0.88, -0.3, 1)], 12000, 60)
ducts, rings = [], []
for s in (-1, 1):
    pipe = lathe([(0.38, -HX + 2), (0.38, HX - 4)], 1.5, 28)
    ducts += [Part("", q.p[:, [2, 1, 0]] * [1, 1, -1] + [0, s * 9.4, 7.55], q.n[:, [2, 1, 0]] * [1, 1, -1], q.uv, q.index) for q in pipe]
    for x in np.arange(-HX + 2, HX - 3.9, 2):
        ring = lathe([(0.38, x - 0.03), (0.41, x - 0.03), (0.41, x + 0.03), (0.38, x + 0.03)], 1.5, 28)
        rings += [Part("", q.p[:, [2, 1, 0]] * [1, 1, -1] + [0, s * 9.4, 7.55], q.n[:, [2, 1, 0]] * [1, 1, -1], q.uv, q.index) for q in ring]
w.add("ducts", ducts + rings, diffuse=(0.6, 0.62, 0.64), roughness=0.35, metalness=0.85)
w.save(CREDIT)

world = World("factory_hall", "factory.py", CREDIT, sun=(-0.42, 0.55, -0.72))
for name in ("hall_building", "hall_racks", "hall_line", "hall_things"):
    world.put(name)
for x, y, z, _, k in lamps:
    if (round(x) // 6) % 2 or abs(y) > 5:  # every other lamp gives light, twice as much
        world.lamp(x, y, z - 1.32 * k, (1.0, 0.93, 0.82), 22, 60 if abs(y) < 5 else 45, cone=2.3, shadows=abs(y) > 5)
world.put("container_blue", 46, 9, 0.1)
world.put("container_red", 47, -8, -0.05)
world.put("factory_large", 75, 4, -np.pi / 2)
for x, y, k in ((31.2, 8.4, 1), (31.9, 8.7, 2), (31.4, 9.1, 3), (-33, 18.2, 1), (-32.3, 18.4, 1), (23.5, -17.9, 2)):
    world.put(f"barrel_0{k}", x, y, x)
world.put("hand_truck", 5.2, 7.9, 2.4)
world.put("industrial_storage_cart", 14.5, 7.9, 0.1)
world.put("wooden_crate", 25.5, -8.6, 0.2)
world.put("propane_tank", 27.5, -18.9)
world.put("propane_tank", 28.1, -18.9, 1)
world.save()

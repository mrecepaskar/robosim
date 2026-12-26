#!/usr/bin/env python3
"""Makes assets/models/robosim_van: a delivery van that drives (AckermannSteering), 5 m long and 2 t heavy.
Something that moves, is heard and is warm, for whoever looks for it from the air. usage: van.py"""
from pathlib import Path

import numpy as np

from build import block, lathe
from chassis import box, write
from gltf import ModelWriter, Part
from shapes import loft, smooth

ROOT = Path(__file__).resolve().parents[2]
NAME = "robosim_van"
FRONT, REAR, TRACK, WHEEL, ARCH = 1.55, -1.50, 0.83, 0.345, 0.43  # axles, half track, radii
WHITE, DARK, GLASS = (0.82, 0.83, 0.83), (0.035, 0.036, 0.04), (0.015, 0.018, 0.02)

TOP = np.array([(2.46, 0.66), (2.44, 0.76), (2.38, 0.87), (2.25, 0.955), (2.0, 1.045), (1.75, 1.115), (1.58, 1.18), (1.50, 1.235), (0.80, 1.90), (0.70, 1.975), (0.55, 2.04), (0.3, 2.085),
                (-0.3, 2.11), (-1.5, 2.12), (-2.2, 2.10), (-2.40, 2.07), (-2.47, 2.02), (-2.50, 1.96)])[::-1]
HALF = np.array([(2.46, 0.70), (2.43, 0.80), (2.37, 0.87), (2.26, 0.92), (2.05, 0.955), (1.75, 0.975), (1.3, 0.985), (-2.2, 0.985), (-2.40, 0.965), (-2.47, 0.94), (-2.50, 0.90)])[::-1]


def top(x):
    return np.interp(x, *TOP.T)


def corner(x):
    return np.interp(x, [-2.5, 0.6, 1.4, 2.0, 2.46], [0.13, 0.13, 0.10, 0.09, 0.05])


def side(x, z):
    """How far out the side is."""
    w = np.interp(x, *HALF.T) * (1 - 0.075 * np.clip((z - 1.08) / 1.04, 0, 1) ** 1.3 - 0.03 * np.clip((0.5 - z) / 0.3, 0, 1) ** 2)
    r = corner(x)
    over = np.clip(z - (top(x) - r), 0, r)
    return w - r + np.sqrt(np.maximum(r * r - over * over, 0))


def ring(x):
    low = 0.25
    for axle in (FRONT, REAR):
        if abs(x - axle) < ARCH:
            low = max(low, WHEEL + np.sqrt(ARCH ** 2 - (x - axle) ** 2))
    r, high = corner(x), top(x)
    z = np.concatenate([np.linspace(low, high - r, 26), high - r + r * np.sin(np.linspace(0, np.pi / 2, 9)[1:])])
    y = side(x, z)
    across = np.linspace(1, 0, 9)[1:-1] * y[-1]
    crown = 0.03 * min(1, (high - 0.6) / 0.5)
    right = [(low, 0.0)] + list(zip(z, y)) + [(high + crown * (1 - (a / y[-1]) ** 2), a) for a in across]
    peak = (high + crown, 0.0)
    return [(x, a, b) for b, a in right] + [(x, peak[1], peak[0])] + [(x, -a, b) for b, a in right[:0:-1]]


def sheet(rows, out):
    """An open skin over rows of points that looks towards `out`."""
    p = np.array(rows, float)
    a, b = p.shape[:2]
    faces = [f for i in range(a - 1) for j in range(b - 1) for f in ([i * b + j, (i + 1) * b + j, (i + 1) * b + j + 1], [i * b + j, (i + 1) * b + j + 1, i * b + j + 1])]
    part = smooth(p.reshape(-1, 3), faces, 0.5)
    return part if (part.n @ np.array(out, float)).sum() > 0 else smooth(p.reshape(-1, 3), [f[::-1] for f in faces], 0.5)


def on_side(s, x0, x1, z0, z1, off=0.004, n=8):
    """A field on the left (s=1) or right side; x0 and x1 may be functions of the height."""
    rows = []
    for z in np.linspace(z0, z1, n):
        a, b = (v(z) if callable(v) else v for v in (x0, x1))
        rows.append([(x, s * (side(x, z) + off), z) for x in np.linspace(a, b, n)])
    return sheet(rows, (0, s, 0))


def band(z0, z1, back, off, n=3):
    """Around the nose from one side to the other."""
    xs = np.concatenate([np.linspace(back, 2.2, 8), np.linspace(2.24, 2.46, 12)])
    line = [(x + off * (x > 2.4), side(x, 0.5) + off) for x in xs]
    line = line + [(2.46 + off, y) for y in np.linspace(0.66, -0.66, 9)] + [(x, -y) for x, y in line[::-1]]
    return sheet([[(x, y, z) for x, y in line] for z in np.linspace(z0, z1, n)], (1, 0, 0))


def around(s, x0, x1, z0, z1, off=0.005):
    return on_side(s, x0, x1, z0, z1, off, 10)


xs = np.unique(np.round(np.concatenate([np.linspace(-2.5, -2.38, 9), np.linspace(-2.38, 2.2, 46), np.linspace(2.2, 2.46, 16), TOP[:, 0]]
                                       + [axle - ARCH * np.cos(np.linspace(0, np.pi, 25)) for axle in (FRONT, REAR)]), 4))
w = ModelWriter(ROOT / "assets/models", NAME)
w.add("body", [loft([ring(x) for x in xs if x <= 1.5])], diffuse=WHITE, roughness=0.25)
w.add("bonnet", [loft([ring(x) for x in xs if x >= 1.5])], diffuse=WHITE, roughness=0.25)
w.visuals[-1] = w.visuals[-1].replace("</visual>", '<robosim:warms by="engine" to="24" after="300" from="1"/></visual>')

screen = lambda z: np.interp(z, TOP[::-1, 1][6:10], TOP[::-1, 0][6:10])  # x of the windscreen at a height
glass = [sheet([[(x, f * (side(x, top(x) - corner(x)) - 0.10), top(x) + 0.03 * (1 - f ** 2) + 0.005) for f in np.linspace(-1, 1, 15)] for x in np.linspace(1.44, 0.79, 8)], (1, 0, 1))]
for s in (-1, 1):
    glass.append(on_side(s, 0.02, lambda z: screen(z) - 0.17, 1.14, 1.80))
back = lambda y0, y1, z0, z1, x=-2.505: Part("", np.array([(x, y0, z0), (x, y0, z1), (x, y1, z1), (x, y1, z0)], float), np.array([(-1.0, 0, 0)] * 4), np.zeros((4, 2)), np.array([[0, 2, 1], [0, 3, 2]]))
glass += [back(0.07, 0.70, 1.18, 1.72), back(-0.70, -0.07, 1.18, 1.72)]
w.add("glass", glass, diffuse=GLASS, roughness=0.04)

dark = [band(0.27, 0.50, 2.0, 0.018), sheet([[(2.468, y, z) for y in np.linspace(-0.50, 0.50, 5)] for z in (0.545, 0.635)], (1, 0, 0))]
for s in (-1, 1):
    dark += [on_side(s, -1.05, 1.10, 0.27, 0.42, 0.012), on_side(s, -2.46, -1.95, 0.27, 0.42, 0.012)]
    # Gaps of the doors, the rail of the sliding one and the handles.
    dark += [on_side(s, -0.045, -0.037, 0.43, 1.96, 0.002), on_side(s, 1.085, 1.093, 0.80, 1.16, 0.002), on_side(s, -2.35, -1.25, 1.150, 1.170, 0.003), on_side(s, 0.06, 0.20, 1.02, 1.05, 0.02)]
    if s < 0:
        dark += [on_side(s, -1.215, -1.207, 0.86, 1.96, 0.002), on_side(s, -0.24, -0.10, 1.02, 1.05, 0.02)]
    for axle in (FRONT, REAR):  # lips of the arches
        a = np.linspace(0.02, np.pi - 0.02, 28)
        dark.append(sheet([[(axle + r * np.cos(t), s * (side(axle + r * np.cos(t), WHEEL + r * np.sin(t)) + 0.008), max(WHEEL + r * np.sin(t), 0.27)) for t in a] for r in (ARCH, ARCH + 0.045)], (0, s, 0)))
    mirror = []
    for d in np.linspace(-1, 1, 11):
        k = (1 - abs(d) ** 4) ** 0.5 + 0.02
        t = np.linspace(0, 2 * np.pi, 21)[:-1]
        mirror.append(np.column_stack([1.13 + 0.05 * k * np.sign(np.cos(t)) * np.abs(np.cos(t)) ** 0.8, np.full(20, s * (1.10 + 0.085 * d)), 1.27 + 0.125 * k * np.sign(np.sin(t)) * np.abs(np.sin(t)) ** 0.6]))
    dark.append(loft(mirror))
    dark += block((1.10, min(s * 0.92, s * 1.05), 1.16), (1.15, max(s * 0.92, s * 1.05), 1.19))
dark += block((-2.60, -0.90, 0.30), (-2.48, 0.90, 0.48)) + [back(-0.004, 0.004, 0.50, 1.96), back(-0.20, 0.20, 0.88, 0.92, -2.52)]
w.add("trim", dark, diffuse=DARK, roughness=0.6)
w.add("headlights", [around(s, 2.06, 2.41, 0.66, 0.80) for s in (-1, 1)], diffuse=(0.75, 0.78, 0.80), roughness=0.05, metalness=0.6)
w.add("lamps", [on_side(s, -2.497, -2.42, 0.80, 1.32, 0.004) for s in (-1, 1)] + [back(*sorted((s * 0.80, s * 0.895)), 0.80, 1.32) for s in (-1, 1)], diffuse=(0.45, 0.01, 0.01), roughness=0.15)
w.add("stripe", [on_side(s, a, b, 0.62, 0.74, 0.0035, 24) for s in (-1, 1) for a, b in ((-1.05, 1.06), (-2.47, -1.95))], diffuse=(0.85, 0.25, 0.02), roughness=0.3)
plate = [back(-0.26, 0.26, 0.60, 0.71, -2.512)]
plate.append(sheet([[(2.49, y, z) for y in (-0.26, 0.26)] for z in (0.33, 0.44)], (1, 0, 0)))
w.add("plates", plate, diffuse=(0.8, 0.8, 0.78), roughness=0.4)
w_body = w.visuals


def visual(name, parts, **look):
    w.visuals = []
    w.add(name, parts, **look)
    return w.visuals[0]


to_y = lambda q: Part("", q.p[:, [1, 2, 0]], q.n[:, [1, 2, 0]], q.uv, q.index)
tyre = lathe([(0.21, -0.105), (0.30, -0.112), (0.332, -0.10), (0.345, -0.075), (0.345, 0.075), (0.332, 0.10), (0.30, 0.112), (0.21, 0.105)], 1, 56)
rim = lathe([(0.045, 0.080), (0.06, 0.070), (0.12, 0.060), (0.185, 0.078), (0.205, 0.108), (0.215, 0.108)], 1, 56) + lathe([(0.0, 0.092), (0.04, 0.090), (0.045, 0.080)], 1, 56)
rim += [Part("", q.p * [1, -1, -1], q.n * [1, -1, -1], q.uv, q.index) for q in rim]
holes = []
for s in (-1, 1):
    for k in range(10):
        c, r = 2 * np.pi * k / 10, 0.150
        t = np.linspace(0, 2 * np.pi, 17)[:-1]
        x, y = r * np.cos(c) + 0.026 * np.cos(t), r * np.sin(c) + 0.026 * np.sin(t)
        h = np.interp(np.hypot(x, y), [0.12, 0.185, 0.205], [0.060, 0.078, 0.108]) + 0.0015
        holes.append(sheet([np.column_stack([x, y, s * h]).tolist() + [(x[0], y[0], s * h[0])], [(r * np.cos(c), r * np.sin(c), s * 0.070)] * 17], (0, 0, s)))
wheels = [visual("tyre", [to_y(q) for q in tyre], diffuse=(0.02, 0.02, 0.021), roughness=0.9), visual("rim", [to_y(q) for q in rim], diffuse=(0.55, 0.56, 0.58), roughness=0.35, metalness=0.8),
          visual("holes", [to_y(q) for q in holes], diffuse=(0.01, 0.01, 0.01), roughness=0.9)]

write(w.folder, NAME, "van.py", "", "A delivery van that drives by itself along a route, or by the arrow keys",
      w_body + [box("cabin", (-2.5, -0.96, 0.78), (1.2, 0.96, 2.1)), box("nose", (1.2, -0.95, 0.78), (2.44, 0.95, 1.05))],
      {k: wheels for k in ("front_left", "front_right", "rear_left", "rear_right")}, FRONT, REAR, TRACK, WHEEL, 1800, (1150, 4200, 4300), "0.1 0 0.72")

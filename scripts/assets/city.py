#!/usr/bin/env python3
"""Makes worlds/city.sdf: nine by nine blocks around a park, with houses of plaster and brick, glass
towers, streets, trees and parked cars. Everything that repeats is one mesh drawn many times.
usage: city.py"""
import numpy as np
from PIL import Image

import copies
from build import CREDIT, OUT, block, lathe, quad
from cars import park as park_cars, size
from gltf import Gltf, ModelWriter, Part, merge
from ground import maps
from plants import scatter, small
from simple import simplify
from solid import merge as merge_solids
from trees import stand
from world import World

rng = np.random.default_rng(21)
BLOCKS, WIDE, DEEP, ROAD, WALK = 9, 66.0, 54.0, 13.0, 4.0  # of a block with its pavement; road between
PX, PY = WIDE + ROAD, DEEP + ROAD
KITS = {"plaster": Gltf("modular_urban_apartments_facade", "2k"), "brick": Gltf("modular_factory_facade", "2k")}
TINTS = {"plaster": {"cream": (0.95, 0.88, 0.74), "white": (0.95, 0.95, 0.95), "rose": (0.86, 0.62, 0.50), "sage": (0.62, 0.70, 0.62), "blue": (0.55, 0.64, 0.74)},
         "brick": {"red": (1, 1, 1), "dark": (0.6, 0.55, 0.52)}}
placed = {}  # (kit, tint, node): rows of x y z yaw scale


def put(kit, tint, node, origin, turn, along, z):
    c, s = np.cos(turn), np.sin(turn)
    placed.setdefault((kit, tint, node), []).append((origin[0] + c * along, origin[1] + s * along, z, turn, 1.0))


bodies, roofs, cores, units = [], [], [], []


def house(kit, tint, x, y, front, side, floors, turn, style):
    """front and side count modules of 3 m; the front looks to -y before the turn."""
    c, s = np.cos(turn), np.sin(turn)
    at = lambda a, b: (x + c * a - s * b, y + s * a + c * b)
    hx, hy = front * 1.5, side * 1.5
    top = 3 * floors
    for (ox, oy), wall_turn, count, is_front in (((-hx, -hy), 0, front, True), ((hx, -hy), np.pi / 2, side, False),
                                                 ((hx, hy), np.pi, front, False), ((-hx, hy), -np.pi / 2, side, False)):
        o, t = at(ox, oy), turn + wall_turn
        door = rng.integers(count) if is_front else -1
        for i in range(count):
            a = 3 * i + 3
            for floor in range(floors):
                z = 3 * floor
                if floor == 0 and (i == door):
                    wall, extra = "wall_door_centered_large_01", ["door_centered_large_01", "dado_door_centered_large_01"]
                elif not is_front and wall_turn != np.pi and (i * 7 + len(bodies)) % 3 == 0:
                    wall, extra = "wall_standard_standard_01", []
                else:
                    wall, extra = f"wall_window_{style}", [f"window_{style}"]
                for node in [wall] + extra:
                    put(kit, tint, node, o, t, a, z)
                if floor == 0 and i != door:
                    put(kit, tint, "dado_standard_standard_01", o, t, a, z)
                if floor and (floor == 1 or kit == "brick"):
                    put(kit, tint, "cornice_standard_standard_01" if kit == "plaster" else "cornice01_standard_standard_01", o, t, a, z - 0.05)
            if i and i % 2 == 0:
                for floor in range(floors):
                    put(kit, tint, "wall_pier_standard_01", o, t, 3 * i, 3 * floor)
            put(kit, tint, "crown_standard_standard_01", o, t, a, top - 0.05)
        for floor in range(floors):
            put(kit, tint, "wall_pier_corner_01", o, t, 0, 3 * floor)
        put(kit, tint, "crown_pier_corner_01", o, t, 0, top - 0.05)
    roofs.extend(q.moved((x, y, 0), turn) for q in block((-hx, -hy, top), (hx, hy, top + 0.12), 4)[4:5])
    cores.extend(q.moved((x, y, 0), turn) for q in block((-hx + 0.3, -hy + 0.3, 0.1), (hx - 0.3, hy - 0.3, top - 0.05))[:4])
    # A stairhead and a few machines on the roof.
    if front * side > 14:
        a, b = rng.uniform(-hx + 3, hx - 3), rng.uniform(-hy + 3, hy - 3)
        bodies.append((*at(a, b), top, 3.2, 2.6, 2.5, turn))
    for _ in range(rng.integers(1, 5)):
        units.append((*at(rng.uniform(-hx + 1.2, hx - 1.2), rng.uniform(-hy + 1.2, hy - 1.2)), top + 0.12, turn + rng.integers(4) * np.pi / 2, rng.uniform(1.0, 1.5)))
    solid.append((x, y, top / 2, front * 3, side * 3, top + 1.2, turn))


solid, glass_rows, frame_rows, bands = [], [], [], []


def tower(x, y, front, side, floors, tone):
    """A glass tower: storeys of 3.6 m, on a base of stone, narrower at the top."""
    z = 0.0
    for part, (n, a, b) in enumerate(((2, front, side), (int(floors * 0.7), front, side), (floors - int(floors * 0.7), front - 2, side - 2))):
        hx, hy = a * 1.5, b * 1.5
        for f in range(n):
            for ox, oy, t, count in ((-hx, -hy, 0, a), (hx, -hy, np.pi / 2, b), (hx, hy, np.pi, a), (-hx, hy, -np.pi / 2, b)):
                for i in range(count):
                    c, s = np.cos(t), np.sin(t)
                    glass_rows.append((x + ox + c * 3 * i, y + oy + s * 3 * i, z, t, tone))
            z += 3.6
        bands.extend(q.moved((x, y, 0)) for q in block((-hx - 0.25, -hy - 0.25, z - 0.35), (hx + 0.25, hy + 0.25, z + 0.9), 4))
        solid.append((x, y, z - n * 1.8, a * 3, b * 3, n * 3.6 + 0.9, 0))
        roofs.extend(q.moved((x, y, 0)) for q in block((-hx, -hy, z), (hx, hy, z + 0.92), 4)[4:5])
    bodies.append((x, y, z, hx * 1.1, hy * 1.1, 4.0, 0))
    for k in range(4):
        units.append((x + rng.uniform(-hx, hx) * 0.8, y + rng.uniform(-hy, hy) * 0.8, z + 0.92, k, 2.2))


STYLES = {"plaster": ["centered_large_01", "centered_large_02", "centered_double_02", "centered_double_01", "centered_small_02"], "brick": ["centered_large_01"]}
half = BLOCKS // 2
trees, lamps, cars, benches, cans, hydrants, manholes = [], [], [], [], [], [], []
walks, park, marks, stops = [], [], [], []
flat = lambda a, b, c, d, z, tile: quad((a, c, z), (b - a, 0, 0), (0, d - c, 0), tile)
for i in range(-half, half + 1):
    for j in range(-half, half + 1):
        cx, cy = i * PX, j * PY
        x0, x1, y0, y1 = cx - WIDE / 2, cx + WIDE / 2, cy - DEEP / 2, cy + DEEP / 2
        kerb = block((x0, y0, 0), (x1, y1, 0.15), 3)
        walks += kerb[:4] + kerb[4:5]
        middle = i == 0 and j == 0
        far = max(abs(i), abs(j))
        # Lamps, trees, cars and small things along the kerbs.
        for k, t in enumerate(np.arange(x0 + 7, x1 - 6, 13)):
            for yy, out in ((y0 + 0.7, -np.pi / 2), (y1 - 0.7, np.pi / 2)):
                (lamps if k % 2 == 0 else trees).append((t, yy, 0.15, out))
        for k, t in enumerate(np.arange(y0 + 8, y1 - 7, 12)):
            for xx, out in ((x0 + 0.7, np.pi), (x1 - 0.7, 0)):
                (lamps if k % 2 else trees).append((xx, t, 0.15, out))
        for t in np.arange(x0 + 6, x1 - 8, 5.6):
            for yy, yaw in ((y0 - 1.25, 0), (y1 + 1.25, np.pi)):
                if rng.random() < 0.62:
                    cars.append((t + rng.uniform(-0.3, 0.3), yy + rng.uniform(-0.08, 0.08), 0.0, yaw + rng.normal(0, 0.012)))
        for t in np.arange(y0 + 7, y1 - 8, 5.6):
            for xx, yaw in ((x0 - 1.25, -np.pi / 2), (x1 + 1.25, np.pi / 2)):
                if rng.random() < 0.55:
                    cars.append((xx + rng.uniform(-0.08, 0.08), t + rng.uniform(-0.3, 0.3), 0.0, yaw + rng.normal(0, 0.012)))
        hydrants.append((x0 + 2.8, y0 + 0.6, 0.15, 0, 1))
        cans += [(x1 - 3, y0 + 1, 0.15, rng.uniform(0, 6), 1), (x0 + 1, y1 - 3.4, 0.15, rng.uniform(0, 6), 1)]
        manholes += [(cx + 9, y0 - ROAD / 2 + 1.8, 0.0, 1, 1), (x1 + ROAD / 2 - 1.7, cy - 8, 0.0, 2, 1)]
        if middle:
            continue
        ix, iy = x0 + WALK, y0 + WALK  # houses stand at the inner edge of the pavement
        w, d = WIDE - 2 * WALK, DEEP - 2 * WALK
        if (i, j) in ((1, 1), (1, 2), (2, 1), (2, 2), (0, 2), (2, 0), (-1, 2), (3, 1)):
            tower(cx - 14, cy, 7, 9, int(rng.integers(16, 34)), rng.uniform())
            tower(cx + 15, cy + 3, 6, 7, int(rng.integers(9, 22)), rng.uniform())
            continue
        base = 4 + int(rng.integers(0, 3)) - (far > 3)
        # Two rows of houses back to back, wall to wall, with a yard between them.
        for row in (0, 1):
            left = int(w // 3)
            x = ix + (w - 3 * left) / 2
            while left > 0:
                n = left if left <= 7 else int(rng.integers(4, 7))
                if left - n in (1, 2, 3):
                    n = left - 4 if left - 4 >= 4 else left
                kit = "brick" if rng.random() < 0.35 else "plaster"
                deep = int(rng.integers(4, 6))
                tint = str(rng.choice(list(TINTS[kit])))
                y = (iy + deep * 1.5) if row == 0 else (iy + d - deep * 1.5)
                house(kit, tint, x + n * 1.5, y, n, deep, max(3, base + int(rng.integers(-1, 3))), 0 if row == 0 else np.pi, str(rng.choice(STYLES[kit])))
                x += 3 * n
                left -= n
        for _ in range(4):
            trees.append((cx + rng.uniform(-24, 24), cy + rng.uniform(-3, 3), 0.15, 0))
print(len(solid), "houses,", sum(map(len, placed.values())) + len(glass_rows), "parts,", len(cars), "cars")

# Streets: one large road surface with paint, 5 mm above it.
ex, ey = half * PX + WIDE / 2 + ROAD, half * PY + DEEP / 2 + ROAD
road = [flat(-ex, ex, -ey, ey, 0.0, 6)]
for i in range(-half, half + 2):
    sx = (i - 0.5) * PX
    for j in range(-half, half + 1):
        cy = j * PY
        for t in np.arange(cy - DEEP / 2 + 6, cy + DEEP / 2 - 8, 6):
            marks.append(flat(sx - 0.06, sx + 0.06, t, t + 3, 0.006, 1))
        for s in (-1, 1):
            e = cy + s * (DEEP / 2 - 1.2)
            for k in np.arange(-ROAD / 2 + 0.6, ROAD / 2 - 0.5, 1.1):
                marks.append(flat(sx + k, sx + k + 0.5, min(e, e - s * 3), max(e, e - s * 3), 0.006, 1))
            lo, hi = sorted((0.0, -s * (ROAD / 2 - 0.4)))
            marks.append(flat(sx + lo, sx + hi, e - s * 4.4 - 0.2, e - s * 4.4 + 0.2, 0.006, 1))
for j in range(-half, half + 2):
    sy = (j - 0.5) * PY
    for i in range(-half, half + 1):
        cx = i * PX
        for t in np.arange(cx - WIDE / 2 + 6, cx + WIDE / 2 - 8, 6):
            marks.append(flat(t, t + 3, sy - 0.06, sy + 0.06, 0.006, 1))
        for s in (-1, 1):
            e = cx + s * (WIDE / 2 - 1.2)
            for k in np.arange(-ROAD / 2 + 0.6, ROAD / 2 - 0.5, 1.1):
                marks.append(flat(min(e, e - s * 3), max(e, e - s * 3), sy + k, sy + k + 0.5, 0.006, 1))

# The park in the middle: lawns, a plaza of stone where robots start, benches and trees.
lawn = []
gx, gy = WIDE / 2 - 5, DEEP / 2 - 5
for sx in (-1, 1):
    for sy in (-1, 1):
        a, b = sorted((sx * 11, sx * gx))
        c, d = sorted((sy * 9, sy * gy))
        lawn += block((a, c, 0.1), (b, d, 0.27), 3)[:5]
        own = []
        for _ in range(200):  # crowns may touch, trunks not
            x, y = rng.uniform(a + 1.5, b - 1.5), rng.uniform(c + 1.5, d - 1.5)
            if len(own) < 6 and all(np.hypot(x - u, y - v) > 4.8 for u, v, *_ in own):
                own.append((x, y, 0.25, 0))
        trees += own
        for k in range(2):
            benches.append((sx * (13 + 5 * k), sy * 8.3, 0.15, 0 if sy > 0 else np.pi, 1))
    benches.append((sx * 10.2, 5, 0.15, -sx * np.pi / 2, 1))
    lamps += [(sx * 10.3, 8.4, 0.15, 0), (sx * 10.3, -8.4, 0.15, 0)]
plaza = [flat(-11, 11, -9, 9, 0.156, 2.5)]

w = ModelWriter(OUT, "city_streets")
w.add("road", road, maps("asphalt_02", "2k"), diffuse=(0.55, 0.55, 0.56))
w.add("walks", walks, maps("concrete_pavement", "2k"), diffuse=(0.62, 0.66, 0.72))
w.add("marks", marks, diffuse=(0.72, 0.72, 0.70), roughness=0.75)
w.add("lawn", lawn, maps("leafy_grass", "2k"), diffuse=(0.30, 0.46, 0.22))
w.add("plaza", plaza, maps("pavement_02", "2k"), diffuse=(0.7, 0.75, 0.82))
country = w.texture(maps("grass_ground", "2k")["color"])
w.visuals.append('<visual name="country"><pose>0 0 -0.12 0 0 0</pose><geometry><plane><normal>0 0 1</normal><size>4000 4000</size></plane></geometry>'
                 f"<material><diffuse>0.45 0.6 0.36 1</diffuse><pbr><metal><albedo_map>{country}</albedo_map><roughness>0.95</roughness><metalness>0</metalness></metal></pbr></material></visual>")
w.collisions.append('<collision name="ground"><geometry><plane><normal>0 0 1</normal><size>2000 2000</size></plane></geometry></collision>')
for i in range(-half, half + 1):
    for j in range(-half, half + 1):
        w.box((i * PX - WIDE / 2, j * PY - DEEP / 2, -0.5), (i * PX + WIDE / 2, j * PY + DEEP / 2, 0.15))
w.save(CREDIT)

w = ModelWriter(OUT, "city_houses")
w.add("roofs", roofs, maps("bitumen"), diffuse=(0.55, 0.55, 0.55))
w.add("cores", cores, diffuse=(0.025, 0.028, 0.032), roughness=0.9)
w.add("bands", bands, maps("concrete_wall_008", "2k"), diffuse=(0.6, 0.65, 0.75))
w.add("stairs", [q.moved((x, y, z), t) for x, y, z, a, b, h, t in bodies for q in block((-a / 2, -b / 2, 0), (a / 2, b / 2, h), 3)], maps("concrete_wall_008", "2k"), diffuse=(0.55, 0.6, 0.7))
for x, y, z, a, b, h, t in solid + [(x, y, z + h / 2, a, b, h, t) for x, y, z, a, b, h, t in bodies]:
    w.collisions.append(f'<collision name="c{len(w.collisions)}"><pose>{x:.2f} {y:.2f} {z:.2f} 0 0 {t:.4f}</pose><geometry><box><size>{a:.2f} {b:.2f} {h:.2f}</size></box></geometry></collision>')
w.save(CREDIT)


def fit(part):
    """uv as a linear function of x and z, over what faces the street."""
    front = np.abs(part.n[:, 1]) > 0.7 if (np.abs(part.n[:, 1]) > 0.7).sum() > 3 else np.ones(len(part.p), bool)
    a = np.column_stack([part.p[front][:, [0, 2]], np.ones(front.sum())])
    return np.linalg.lstsq(a, part.uv[front], rcond=None)[0]


def panel(x0, x1, z0, z1, y, k):
    """A rectangle that faces the street, with the image given by fit()."""
    q = quad((x0, y, z0), (x1 - x0, 0, 0), (0, 0, z1 - z0), 1)
    q.uv = np.column_stack([q.p[:, [0, 2]], np.ones(4)]) @ k
    return q


def wall(part, hole):
    """The wall of 3 x 3 m without its thousands of triangles, and the sides of its opening."""
    k = fit(part)
    if hole is None:
        return merge([panel(-3, 0, 0, 3, 0, k)])
    x0, x1, z0, z1 = hole
    out = [panel(-3, 0, z1, 3, 0, k), panel(-3, x0, z0, z1, 0, k), panel(x1, 0, z0, z1, 0, k)]
    if z0 > 0.01:
        out.append(panel(-3, 0, 0, z0, 0, k))
    d = 0.24
    sides = [quad((x0, 0, z0), (0, d, 0), (0, 0, z1 - z0), 3), quad((x1, d, z0), (0, -d, 0), (0, 0, z1 - z0), 3),
             quad((x0, d, z1), (x1 - x0, 0, 0), (0, -d, 0), 3), quad((x0, 0, z0), (x1 - x0, 0, 0), (0, d, 0), 3)]
    return merge(out + sides)


def pale(image):
    """Plaster without its own colour, so that each house can have another."""
    v = np.asarray(image, float)
    grey = v @ [0.3, 0.6, 0.1]
    v = grey[..., None] * 0.85 + v * 0.15
    return Image.fromarray(np.clip(v * 205 / v.mean(), 0, 255).astype(np.uint8))


kinds = {}
for (kit, tint, node), rows in placed.items():
    parts = KITS[kit].parts(node)
    prefix = "modular_urban_apartments_facade_" if kit == "plaster" else "modular_factory_facade_"
    hole = None
    if node.startswith(("wall_window", "wall_door")):
        inner = np.concatenate([q.p for q in KITS[kit].parts(node.replace("wall_", "", 1))])
        old = parts[0].p
        # The opening shows in the points of the wall itself: those on its rim, not at the outer edge.
        rim = old[(old[:, 0] > -2.98) & (old[:, 0] < -0.02) & (old[:, 2] < 2.98)]
        lo, hi = inner.min(0), inner.max(0)
        hole = (max(lo[0], -2.95) + 0.04, min(hi[0], -0.05) - 0.04, 0 if lo[2] < 0.05 else lo[2] + 0.04, min(hi[2], 2.95) - 0.04)
    for q in parts:
        material = q.material.replace(prefix, "")
        kinds.setdefault((kit, tint if material in ("plaster", "brick") else "", material, node), [q, hole, []])[2].extend(rows)
w = ModelWriter(OUT, "city_facades")


many = lambda *a, **k: copies.many(w, *a, **k)
thing = lambda *a, **k: copies.thing(w, *a, **k)
count = 0
for (kit, tint, material, node), (q, hole, rows) in kinds.items():
    look = {"diffuse": TINTS[kit].get(tint, (1, 1, 1))}
    name = f"{kit}_{tint}_{material}_{node}".replace("__", "_")
    if material == "glass":
        look = {"diffuse": (0.03, 0.04, 0.05), "roughness": 0.05, "glow": (1, 1, 1, 3.5, 0.3)}
        lo, hi = q.p.min(0), q.p.max(0)
        far = [(35, merge([panel(lo[0], hi[0], lo[2], hi[2], q.p[:, 1].mean(), np.zeros((3, 2)))]))]
    else:
        look["maps"] = KITS[kit].maps(q.material)
        if material == "plaster":
            look["tint"] = ("_pale", pale)
        if node.startswith("wall_") and "pier" not in node:
            q, far = wall(q, hole), []
        elif node.startswith(("window", "door")):
            lo, hi = q.p.min(0), q.p.max(0)
            point = np.vstack([np.zeros((2, 2)), np.median(q.uv, 0)])  # one colour of the frame
            t, y = 0.13, float(np.median(q.p[:, 1]))
            bars = [panel(lo[0], hi[0], hi[2] - t, hi[2], y, point), panel(lo[0], hi[0], lo[2], lo[2] + t, y, point),
                    panel(lo[0], lo[0] + t, lo[2], hi[2], y, point), panel(hi[0] - t, hi[0], lo[2], hi[2], y, point)]
            middle = (lo[0] + hi[0]) / 2
            bars.append(panel(middle - 0.05, middle + 0.05, lo[2], hi[2], y, point))
            q, far = simplify(q, 900), [(38, merge(bars)), (260, None)]
        else:
            k = fit(q)
            lo, hi = q.p.min(0), q.p.max(0)
            lid = quad((lo[0], lo[1], hi[2]), (hi[0] - lo[0], 0, 0), (0, hi[1] - lo[1], 0), 3)
            box = [panel(lo[0], hi[0], lo[2], hi[2], lo[1], k), lid]
            if "pier" in node:
                box += [Part("", np.array(v.p), v.n, v.uv, v.index) for v in block(lo, hi, 3)[:4]]
            q, far = simplify(q, 500), [(40, merge(box))]
    many(name, [q], rows, far, **look)
    count += len(rows)
# Curtain walls of the towers: four tones of glass, one frame.
rows = np.array(glass_rows)
for t, tone in enumerate(((0.035, 0.06, 0.08), (0.05, 0.05, 0.055), (0.03, 0.075, 0.07), (0.09, 0.07, 0.05))):
    mine = rows[(rows[:, 4] * 4).astype(int) == t].copy()
    mine[:, 4] = 1
    if len(mine):
        many(f"tower_glass_{t}", [quad((0, 0, 0.7), (3, 0, 0), (0, 0, 2.9), 1)], mine, diffuse=tone, roughness=0.04, metalness=0.35, glow=(0.9, 1, 1.05, 3, 0.3))
rows[:, 4] = 1
frame = block((-0.04, -0.09, 0), (0.04, 0.02, 3.6)) + block((1.47, -0.06, 0.7), (1.53, 0.02, 3.6)) + block((0, -0.05, 2.75), (3, 0.02, 2.81)) + block((0, -0.07, 3.54), (3, 0.02, 3.6))
many("tower_frame", frame, rows, [(120, merge([quad((-0.05, -0.05, 0), (0.1, 0, 0), (0, 0, 3.6), 1)])), (600, None)], diffuse=(0.45, 0.47, 0.5), roughness=0.35, metalness=0.8)
many("tower_band", [quad((0, -0.02, 0), (3, 0, 0), (0, 0, 0.7), 1)], rows, diffuse=(0.35, 0.37, 0.4), roughness=0.4, metalness=0.6)
w.save(CREDIT)
print(count + 3 * len(rows), "instances of", len(w.visuals), "meshes")


w = ModelWriter(OUT, "city_things")
for file in (w.folder / "meshes").glob("*"):  # what earlier versions wrote
    file.unlink()
kinds = park_cars(w, cars, rng)
boxes = {k: size(k) for k in set(kinds)}
for (x, y, z, t), kind in zip(cars, kinds):
    if np.hypot(x, y) < 220:
        long, wide, high = boxes[kind]
        w.collisions.append(f'<collision name="c{len(w.collisions)}"><pose>{x:.2f} {y:.2f} {0.15 + high / 2:.2f} 0 0 {t:.3f}</pose><geometry><box><size>{long} {wide} {high}</size></box></geometry></collision>')
lamp_rows = np.array([(x, y, z, t, 1.35) for x, y, z, t in lamps])


thing("street_lamp_01", ["street_lamp_01"], lamp_rows, 5000, 260, light=((1, 0.66, 0.33), 60, 500, 28))  # warm white, 2700 K
for x, y, z, t, _ in lamp_rows[np.hypot(lamp_rows[:, 0], lamp_rows[:, 1]) < 220]:
    w.collisions.append(f'<collision name="c{len(w.collisions)}"><pose>{x:.2f} {y:.2f} {z + 2.6:.2f} 0 0 0</pose><geometry><cylinder><radius>0.09</radius><length>5.2</length></cylinder></geometry></collision>')
thing("fire_hydrant", ["fire_hydrant"], hydrants, 3000, 70)
thing("metal_trash_can", ["metal_trash_can"], cans, 2000, 70)
thing("water_manhole_cover", ["water_manhole_cover"], manholes, 1200, 50)
g = Gltf("modular_street_seating", "1k")
bench = {}
for node, x in (("legs_double", -0.8), ("legs_double", 0.8), ("seat", 0), ("seat_back", 0), ("back_support_l", -0.8), ("back_support_r", 0.8), ("arm_rest_01", -0.88), ("arm_rest_01", 0.88)):
    name = next(n for n in g.names() if n == node)
    for q in g.parts(name):
        bench.setdefault(q.material, []).append(q.moved((x, 0, 0 if "legs" in node else 0.47)))
for material, parts in bench.items():
    many(material, [simplify(merge(parts), 2500, hard=False)], benches, [(90, None)], maps=g.maps(material))
g = Gltf("exterior_aircon_unit", "1k")
parts = g.parts("exterior_aircon_unit_rusted")
for material in sorted({q.material for q in parts}):
    q = merge([v for v in parts if v.material == material])
    lo, hi = q.p.min(0), q.p.max(0)
    q = simplify(q.moved([-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2]]), 1500)
    many("unit_" + material, [q], units, [(30, simplify(q, 150)), (250, None)], maps=g.maps(material))
w.save(CREDIT + ". The cars: see the models car_*, CC BY 4.0")

forest, trunks, about, tones = {}, [], {}, {}
t = np.array(trees)
# A street has trees of one kind, as a city plants them; here and there one was replaced.
block = np.round((t[:, :2] + 3) / 90).astype(int) + 50
which = np.where(rng.random(len(t)) < 0.92, rng.random((100, 100))[block[:, 0], block[:, 1]], rng.random(len(t)))
for name, m, tall in (("silver_linden", which < 0.36, 9.0), ("norway_maple", (which >= 0.36) & (which < 0.64), 8.5),
                      ("hornbeam", (which >= 0.64) & (which < 0.92), 7.2), ("pedunculate_oak", which >= 0.92, 10.0)):
    high = rng.normal(tall, 1.0, m.sum()).clip(4.5, 11)
    rng.uniform(0, 6.28, m.sum())
    kinds, more, tone, stems = stand(name, t[m][:, :3], high, np.random.default_rng([80, *name.encode()]))
    forest, about, tones = forest | kinds, about | more, tones | tone
    trunks += [(x, y, z, max(q * 0.8, 0.06), h * 0.6) for (x, y, z, _), (q, h) in zip(t[m], stems) if np.hypot(x, y) < 220]
scatter(OUT, "city_trees", forest, CREDIT, trunks, tones=tones, about=about)

for name in ("city_houses", "city_things", "city_trees"):
    merge_solids(name)

world = World("city", "city.py", CREDIT, sun=(0.55, 0.62, -0.72))
for name in ("city_streets", "city_houses", "city_facades", "city_things", "city_trees"):
    world.put(name, z=-0.15)  # robots start on the plaza, at height 0
# A car drives around the park, on the right side of the street. It is heard, and cameras have something to follow.
x, y = PX / 2 + 2.4, PY / 2 + 2.4
world.put("robosim_car", -x + 12, -y, z=-0.13)
world.text += f'    <robosim:route model="robosim_car_0" points="{x:g},{-y:g} {x:g},{y:g} {-x:g},{y:g} {-x:g},{-y:g}" speed="8" loop="yes"/>\n'
world.save()

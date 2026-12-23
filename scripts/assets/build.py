#!/usr/bin/env python3
"""Builds the models of worlds/industrial_yard.sdf into assets/models.
The geometry and textures come from Poly Haven (CC0); containers and buildings
are put together here. usage: build.py [MODEL ...]"""
import sys
from pathlib import Path

import numpy as np
from PIL import Image

from gltf import Gltf, ModelWriter, Part, fetch

OUT = Path(__file__).resolve().parents[2] / "assets/models"
CREDIT = "Made from assets of polyhaven.com, which are CC0"
MODELS = {}


def model(f):
    MODELS[f.__name__] = f
    return f


def bounds(parts):
    p = np.concatenate([q.p for q in parts])
    return p.min(0), p.max(0)


def by_material(parts):
    out = {}
    for q in parts:
        out.setdefault(q.material, []).append(q)
    return out


def prop(name, nodes=None, size="1k", source=None):
    """A model as it is, centred on its footprint and standing on the ground."""
    g = Gltf(source or name, size)
    children = {c for n in g.doc["nodes"] for c in n.get("children", [])}
    names = nodes or [n for i, n in enumerate(g.names()) if i not in children]
    parts = [q for n in names for q in g.parts(n, keep_place=True)]
    lo, hi = bounds(parts)
    shift = [-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2]]
    w = ModelWriter(OUT, name.lower())
    for material, group in by_material(parts).items():
        w.add(material.lower(), [q.moved(shift) for q in group], g.maps(material))
    w.box(lo + shift, hi + shift)
    w.save(CREDIT)


for _name in ("Barrel_01", "Barrel_02", "barrel_03", "concrete_road_barrier", "concrete_road_barrier_02", "covered_car",
              "utility_box_01", "utility_box_02", "propane_tank", "old_tyre", "hand_truck", "industrial_storage_cart"):
    MODELS[_name.lower()] = lambda n=_name: prop(n)
MODELS["wooden_crate"] = lambda: prop("wooden_crate", source="wooden_crate_02")
MODELS["aircon"] = lambda: prop("aircon", ["exterior_aircon_unit_rusted"], source="exterior_aircon_unit")


@model
def electricity_pole():
    g = Gltf("modular_electricity_poles", "1k")
    names = [n for n in g.names() if n.startswith("preset_03_")]
    parts = [q for n in names for q in g.parts(n, keep_place=True)]
    pole = bounds(g.parts("preset_03_pole", keep_place=True))
    shift = [-(pole[0][0] + pole[1][0]) / 2, -(pole[0][1] + pole[1][1]) / 2, -pole[0][2]]
    w = ModelWriter(OUT, "electricity_pole")
    for material, group in by_material(parts).items():
        w.add(material, [q.moved(shift) for q in group], g.maps(material))
    w.box([-0.08, -0.08, 0], [0.08, 0.08, 6])
    w.save(CREDIT)


def quad(corner, u, v, tile):
    """A rectangle from a corner along u and v (metres); its front is u x v."""
    corner, u, v = (np.array(a, float) for a in (corner, u, v))
    n = np.cross(u, v)
    n /= np.linalg.norm(n)
    lu, lv = np.linalg.norm(u) / tile, np.linalg.norm(v) / tile
    return Part("", np.array([corner, corner + u, corner + u + v, corner + v]), np.array([n] * 4),
                np.array([[0, lv], [lu, lv], [lu, 0], [0, 0]]), np.array([[0, 1, 2], [0, 2, 3]]))


def block(lo, hi, tile=1.0):
    (x0, y0, z0), (x1, y1, z1) = lo, hi
    x, y, z = x1 - x0, y1 - y0, z1 - z0
    return [quad((x0, y0, z0), (x, 0, 0), (0, 0, z), tile), quad((x1, y1, z0), (-x, 0, 0), (0, 0, z), tile),
            quad((x1, y0, z0), (0, y, 0), (0, 0, z), tile), quad((x0, y1, z0), (0, -y, 0), (0, 0, z), tile),
            quad((x0, y0, z1), (x, 0, 0), (0, y, 0), tile), quad((x0, y1, z0), (x, 0, 0), (0, -y, 0), tile)]


def noise(shape, scale_x, scale_y, seed):
    """Smooth noise from 0 to 1 that repeats without a seam; scales in pixels."""
    f = np.fft.rfft2(np.random.default_rng(seed).normal(size=shape))
    ky, kx = np.fft.fftfreq(shape[0])[:, None], np.fft.rfftfreq(shape[1])[None]
    n = np.fft.irfft2(f * np.exp(-((kx * scale_x) ** 2 + (ky * scale_y) ** 2) * 10), shape)
    return n.argsort(axis=None).argsort().reshape(shape) / n.size


def paint(hue, saturation, value, rust=0.1):  # value: 1 = as bright as the image
    """Gives the paint of a texture another colour, with dirt, streaks and rust."""
    def change(image):
        h, s, v = (np.asarray(c, float) for c in image.convert("HSV").split())
        out = np.stack([np.full_like(h, hue * 255), s * saturation, v * value], -1).clip(0, 255).astype(np.uint8)
        rgb = np.asarray(Image.fromarray(out, "HSV").convert("RGB"), float)
        k = h.shape[0] / 2048
        dirt = 0.6 * noise(h.shape, 14 * k, 420 * k, 1) + 0.4 * noise(h.shape, 160 * k, 160 * k, 2)
        rgb *= (1.12 - 0.5 * dirt ** 2)[..., None]
        spots = 0.45 * noise(h.shape, 60 * k, 110 * k, 3) + 0.3 * noise(h.shape, 9 * k, 45 * k, 4) + 0.25 * noise(h.shape, 5 * k, 5 * k, 5)
        spots = np.clip((spots - np.quantile(spots, 1 - rust)) / 0.06, 0, 1)[..., None] * 0.85
        brown = np.array([104, 58, 34]) * (0.55 + 0.8 * noise(h.shape, 12 * k, 12 * k, 6))[..., None] * (v / v.mean())[..., None]
        return Image.fromarray((rgb * (1 - spots) + brown * spots).clip(0, 255).astype(np.uint8))
    return change


def metal(name):
    folder = fetch("green_metal_rust", "1k") / "textures"
    return {"color": folder / "green_metal_rust_diff_1k.jpg", "normal": folder / "green_metal_rust_nor_gl_1k.jpg",
            "rough": folder / "green_metal_rust_rough_1k.jpg"}


def container(name, hue, saturation, value, frame_value):
    """A 20 foot ISO container, doors towards +x."""
    length, width, height, t = 6.06, 2.44, 2.59, 0.04
    x, y = length / 2, width / 2
    texture = fetch("container_side", "2k") / "textures"
    maps = {"color": texture / "container_side_diff_2k.jpg", "normal": texture / "container_side_nor_gl_2k.jpg",
            "arm": texture / "container_side_arm_2k.jpg"}
    tile = 1.94
    w = ModelWriter(OUT, name)
    w.add("panels", [
        quad((-x, -y + t, 0.1), (length, 0, 0), (0, 0, height - 0.2), tile),
        quad((x, y - t, 0.1), (-length, 0, 0), (0, 0, height - 0.2), tile),
        quad((-x + t, y, 0.1), (0, -width, 0), (0, 0, height - 0.2), tile),
        quad((-x, -y, height - 0.03), (length, 0, 0), (0, width, 0), tile)],
        maps, ("_" + name, paint(hue, saturation, value)))
    beams = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            beams += block((sx * x - (sx > 0) * 0.16, sy * y - (sy > 0) * 0.12, 0), (sx * x + (sx < 0) * 0.16, sy * y + (sy < 0) * 0.12, height))
        for z in (0.03, height - 0.12):
            beams += block((sx * x - (sx > 0) * 0.1, -y, z), (sx * x + (sx < 0) * 0.1, y, z + 0.12))
    for sy in (-1, 1):
        for z, h in ((0.03, 0.15), (height - 0.09, 0.09)):
            beams += block((-x, sy * y - (sy > 0) * 0.08, z), (x, sy * y + (sy < 0) * 0.08, z + h))
    beams += block((x - 0.09, -y + 0.12, 0.15), (x - 0.05, -0.01, height - 0.12))
    beams += block((x - 0.09, 0.01, 0.15), (x - 0.05, y - 0.12, height - 0.12))
    beams += block((-x, -y, 0.12), (x, y, 0.16))
    w.add("frame", beams, metal(name), ("_" + name, paint(hue, saturation, frame_value, 0.16)))
    rods = []
    for ry in (-0.85, -0.35, 0.35, 0.85):
        rods += block((x - 0.05, ry - 0.017, 0.1), (x - 0.015, ry + 0.017, height - 0.08))
        for z in (0.45, 1.2, 2.0):
            rods += block((x - 0.05, ry - 0.05, z), (x - 0.005, ry + 0.05, z + 0.07))
        rods += block((x - 0.03, ry - 0.02, 1.05), (x - 0.005, ry + 0.3, 1.09))
    w.add("rods", rods, diffuse=(0.45, 0.45, 0.45), roughness=0.4, metalness=0.8)
    w.box((-x, -y, 0), (x, y, height))
    w.save(CREDIT)


MODELS["container_red"] = lambda: container("container_red", 0.015, 1.5, 0.8, 1.35)
MODELS["container_blue"] = lambda: container("container_blue", 0.58, 1.4, 0.75, 1.25)
MODELS["container_green"] = lambda: container("container_green", 0.40, 0.9, 0.7, 1.1)
MODELS["container_grey"] = lambda: container("container_grey", 0.10, 0.12, 1.1, 1.9)


def building(name, front, side, floors, ground):
    """A brick factory; front and side count 3 m modules, its front looks to -y.
    `ground` gives the ground floor of the front from left to right."""
    g = Gltf("modular_factory_facade", "2k")
    known, parts = set(g.names()), []
    half = (front * 1.5, side * 1.5)

    def put(node, origin, turn, along, z):
        if node not in known:
            raise KeyError(node)
        c, s = np.cos(turn), np.sin(turn)
        at = (origin[0] + c * along, origin[1] + s * along, z)
        parts.extend(q.moved(at, turn) for q in g.parts(node))

    # Each wall runs along its own +x with the outside at -y.
    walls = [((-half[0], -half[1]), 0, front, ground), ((half[0], -half[1]), np.pi / 2, side, None),
             ((half[0], half[1]), np.pi, front, None), ((-half[0], half[1]), -np.pi / 2, side, None)]
    for origin, turn, count, plan in walls:
        slots = plan or ["window"] * count
        along = 0
        for kind in slots:
            wide = 6 if kind == "garage" else 3
            along += wide
            wall, extra = {"window": ("wall_window_centered_large_01", ["window_centered_large_01", "dado_standard_standard_01"]),
                           "garage": ("wall_door_garage_centered_01", ["door_garage_centered_01", "dado_garage_centered_01"]),
                           "door": ("wall_door_centered_large_01", ["door_centered_large_01", "dado_door_centered_large_01"]),
                           "blank": ("wall_standard_standard_01", ["dado_standard_standard_01"])}[kind]
            for node in [wall] + extra:
                put(node, origin, turn, along, 0)
        if along != count * 3:
            raise ValueError("the ground floor does not fit the front")
        for i in range(count):
            for floor in range(floors):
                z = 3 * floor
                if floor:
                    put("wall_window_centered_large_01", origin, turn, 3 * i + 3, z)
                    put("window_centered_large_01", origin, turn, 3 * i + 3, z)
                    put("cornice01_standard_standard_01", origin, turn, 3 * i + 3, z - 0.05)
                if i % 2 == 0 and i:
                    put("wall_pier_standard_01", origin, turn, 3 * i, z)
            put("crown_standard_standard_01", origin, turn, 3 * i + 3, 3 * floors - 0.05)
        for floor in range(floors):
            put("wall_pier_corner_01", origin, turn, 0, 3 * floor)
        put("crown_pier_corner_01", origin, turn, 0, 3 * floors - 0.05)
    w = ModelWriter(OUT, name)
    for material, group in by_material(parts).items():
        if material.endswith("_glass"):
            w.add("glass", group, diffuse=(0.02, 0.025, 0.03), roughness=0.06)
        else:
            w.add(material.replace("modular_factory_facade_", ""), group, g.maps(material))
    top = 3 * floors
    # Dark rooms behind the windows, and a roof.
    w.add("inside", block((-half[0] + 0.35, -half[1] + 0.35, 0), (half[0] - 0.35, half[1] - 0.35, top - 0.1)),
          diffuse=(0.03, 0.03, 0.03), roughness=0.9)
    w.add("roof", block((-half[0], -half[1], top), (half[0], half[1], top + 0.12)), diffuse=(0.13, 0.13, 0.13), roughness=0.95)
    w.box((-half[0], -half[1], 0), (half[0], half[1], top))
    w.save(CREDIT)


MODELS["factory_large"] = lambda: building("factory_large", 12, 5, 3, ["window", "door", "garage", "garage", "window", "window", "door", "garage", "window"])
MODELS["factory_small"] = lambda: building("factory_small", 8, 4, 2, ["window", "garage", "door", "window", "garage", "window"])


def lathe(profile, tile, sides=48):
    """Turns a line of (radius, height) points around the z axis."""
    a = np.linspace(0, 2 * np.pi, sides + 1)
    parts, along = [], 0.0
    around = 2 * np.pi * max(r for r, _ in profile) / tile
    for (r0, z0), (r1, z1) in zip(profile, profile[1:]):
        size = np.hypot(r1 - r0, z1 - z0)
        ring = lambda r, z: np.stack([r * np.cos(a), r * np.sin(a), np.full_like(a, z)], 1)
        slope = np.array([(z1 - z0) / size, (r0 - r1) / size])
        n = np.stack([slope[0] * np.cos(a), slope[0] * np.sin(a), np.full_like(a, slope[1])], 1)
        uv = lambda d: np.stack([a / (2 * np.pi) * round(around), np.full_like(a, -d / tile)], 1)
        i = np.arange(sides)
        k = sides + 1
        faces = np.concatenate([np.stack([i, i + 1, i + k + 1], 1), np.stack([i, i + k + 1, i + k], 1)])
        parts.append(Part("", np.concatenate([ring(r0, z0), ring(r1, z1)]), np.concatenate([n, n]),
                          np.concatenate([uv(along), uv(along + size)]), faces))
        along += size
    return parts


@model
def storage_tank():
    w = ModelWriter(OUT, "storage_tank")
    r, h = 3.2, 9.0
    rows = [(r, 0)]
    for i in range(1, 6):  # a ring at each weld
        z = h * i / 6
        rows += [(r, z - 0.05), (r + 0.05, z - 0.05), (r + 0.05, z + 0.05), (r, z + 0.05)]
    rows += [(r, h), (r + 0.08, h), (r + 0.08, h + 0.12), (r * 0.7, h + 0.75), (r * 0.35, h + 1.0), (0.01, h + 1.08)]
    w.add("shell", lathe(rows, 2.0), metal("storage_tank"), ("_storage_tank", paint(0.11, 0.12, 2.7, 0.10)))
    steps = []
    for sy in (-0.25, 0.25):
        steps += block((-r - 0.25, sy - 0.03, 0), (-r - 0.19, sy + 0.03, h + 1.0))
    for i in range(33):
        steps += block((-r - 0.24, -0.25, 0.3 * i + 0.3), (-r - 0.20, 0.25, 0.3 * i + 0.33))
    w.add("ladder", steps, diffuse=(0.35, 0.33, 0.30), roughness=0.5, metalness=0.7)
    w.box((-r, -r, 0), (r, r, h + 1))
    w.save(CREDIT)


@model
def chimney():
    g = Gltf("modular_factory_facade", "2k")
    brick = next(m for m in {q.material for q in g.parts("wall_standard_standard_01")} if m.endswith("_brick"))
    w = ModelWriter(OUT, "chimney")
    w.add("brick", lathe([(1.7, 0), (1.7, 2.2), (1.45, 2.4), (0.95, 24), (1.15, 24.2), (1.15, 25), (0.8, 25), (0.8, 23)], 3.0, 32), g.maps(brick))
    w.box((-1.3, -1.3, 0), (1.3, 1.3, 25))
    w.save(CREDIT)


@model
def yard_ground():
    folder = fetch("asphalt_04", "2k") / "textures"
    w = ModelWriter(OUT, "yard_ground")
    color = w.texture(folder / "asphalt_04_diff_2k.jpg")
    normal = w.texture(folder / "asphalt_04_nor_gl_2k.jpg")
    rough = w.texture(folder / "asphalt_04_arm_2k.jpg", "_rough", lambda i: i.split()[1])
    w.visuals.append('<visual name="ground"><geometry><plane><normal>0 0 1</normal><size>400 400</size></plane></geometry>'
                     f"<material><diffuse>0.42 0.42 0.44 1</diffuse><pbr><metal><albedo_map>{color}</albedo_map><normal_map>{normal}</normal_map>"
                     f"<roughness_map>{rough}</roughness_map><metalness>0</metalness></metal></pbr></material></visual>")
    w.collisions.append('<collision name="ground"><geometry><plane><normal>0 0 1</normal><size>400 400</size></plane></geometry></collision>')
    w.save(CREDIT)


if __name__ == "__main__":
    for chosen in sys.argv[1:] or MODELS:
        MODELS[chosen]()
        size = sum(f.stat().st_size for f in (OUT / chosen).rglob("*") if f.is_file())
        print(f"{chosen}: {size / 1e6:.1f} MB", flush=True)

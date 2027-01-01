"""What buildings, streets and other things of the library are put together from: walls with openings, windows, doors, roofs, rails, pipes.

Metres, z up. The surfaces share one set of images in the model `robosim_materials`, so that a house costs little more than its shape."""
import json
import pathlib
import re

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

from build import OUT
from gltf import CACHE, Part, get, merge, write_obj

SHARED = OUT / "robosim_materials"
CREDIT = "Written by scripts/assets/library.py. Images of surfaces: polyhaven.com, CC0"
UP = np.array([0, 0, 1.0])

# name: image of polyhaven.com, tint, roughness (None: as in the image), metres of the image (None: as they say)
SURFACES = {
    # A ~ before the image: only its light and shade, the colour is ours.
    "plaster_white": ("~beige_wall_001", (.90, .89, .86)), "plaster_cream": ("~beige_wall_001", (.86, .77, .60)), "plaster_ochre": ("~beige_wall_001", (.80, .58, .30)),
    "plaster_rose": ("~beige_wall_001", (.74, .47, .37)), "plaster_sage": ("~beige_wall_001", (.55, .62, .48)), "plaster_blue": ("~beige_wall_001", (.44, .56, .68)),
    "plaster_grey": ("~beige_wall_001", (.44, .44, .44)), "plaster_rough": ("plastered_stone_wall", (1, 1, 1)),
    "brick_red": ("red_bricks_04", (1, 1, 1)), "brick_brown": ("brown_brick_02", (1, 1, 1)), "brick_hollow": ("~red_bricks_04", (.56, .33, .22)), "stone": ("rustic_stone_wall_02", (1, 1, 1)), "stone_yellow": ("yellow_stone_wall", (1, 1, 1)),
    "ashlar": ("~castle_brick_02_white", (.78, .74, .66)), "concrete": ("~concrete_wall_008", (.50, .49, .47)), "concrete_plates": ("concrete_tile_facade", (1, 1, 1)), "blocks": ("~concrete_brick_wall_001", (.52, .51, .49)),
    "tiles_red": ("~clay_roof_tiles_02", (.30, .105, .07)), "tiles_brown": ("clay_roof_tiles", (.8, .72, .66)), "tiles_grey": ("grey_roof_tiles_02", (1, 1, 1)), "slate": ("~roof_slates_02", (.17, .18, .20)), "bitumen": ("~bitumen", (.13, .13, .135)),
    "planks": ("brown_planks_05", (1, 1, 1)), "planks_grey": ("weathered_planks", (1, 1, 1)), "planks_red": ("~weathered_planks", (.36, .065, .045)), "planks_white": ("~white_planks_clean", (.86, .85, .82)), "deck": ("wood_floor_deck", (.8, .8, .8)),
    "sheet_white": ("~box_profile_metal_sheet", (.80, .81, .81)), "sheet_blue": ("~box_profile_metal_sheet", (.05, .16, .36)), "sheet_grey": ("~box_profile_metal_sheet", (.28, .29, .31)), "corrugated": ("corrugated_iron", (1, 1, 1)), "rust": ("rusty_metal_02", (1, 1, 1)),
    "asphalt": ("~asphalt_02", (.115, .115, .12)), "paving": ("~concrete_pavement", (.42, .41, .39)), "cobbles": ("cobblestone_floor_04", (1, 1, 1)), "gravel": ("gravel_concrete_03", (1, 1, 1)), "earth": ("brown_mud_03", (1, 1, 1)), "track": ("dirt_floor", (1, 1, 1)),
    "straw": ("~brown_mud_03", (.62, .46, .20)), "grass": ("~leafy_grass", (.085, .115, .035)), "turf_dry": ("~leafy_grass", (.25, .195, .105)), "soil": ("farm_soil", (1, 1, 1)), "sand": ("gravelly_sand", (1, 1, 1)), "rock": ("rock_face_03", (1, 1, 1)),
}
# Without an image: colour, roughness, metalness, finish
PLAIN = {
    "white": ((.86, .86, .85), .45, 0), "offwhite": ((.78, .76, .71), .55, 0), "black": ((.025, .025, .028), .4, 0), "anthracite": ((.09, .10, .11), .45, .1), "grey": ((.38, .39, .40), .55, 0), "light_grey": ((.62, .63, .64), .5, 0),
    "steel": ((.55, .56, .58), .38, .9), "zinc": ((.60, .62, .64), .5, .8), "dark_steel": ((.13, .13, .14), .5, .7), "copper": ((.30, .47, .40), .6, .3), "gold": ((.83, .62, .22), .25, 1),
    "wood": ((.36, .21, .11), .55, 0), "wood_light": ((.56, .38, .21), .6, 0), "wood_dark": ((.13, .075, .045), .5, 0), "rubber": ((.03, .03, .03), .85, 0),
    "red": ((.62, .035, .03), .4, 0), "blue": ((.03, .12, .42), .4, 0), "green": ((.03, .25, .10), .45, 0), "yellow": ((.86, .55, .02), .45, 0), "orange": ((.86, .22, .02), .45, 0), "teal": ((.05, .30, .33), .45, 0),
    "line_white": ((.78, .78, .76), .6, 0), "line_yellow": ((.83, .58, .10), .6, 0), "terracotta": ((.55, .24, .13), .8, 0), "cloth_green": ((.05, .23, .13), .85, 0), "cloth_red": ((.45, .06, .05), .85, 0), "cloth_blue": ((.07, .16, .34), .85, 0),
    "glass": ((.02, .025, .028), .04, 0, "glass 0.25"), "glass_green": ((.03, .06, .05), .04, 0, "glass 0.35"), "glass_dark": ((.02, .026, .032), .05, .2), "lamp": ((.92, .9, .84), .3, 0), "lamp_red": ((.55, .02, .02), .2, 0), "lamp_amber": ((.75, .30, .02), .2, 0), "lamp_green": ((.02, .42, .16), .2, 0),
    "foil": ((.62, .68, .68), .18, 0, "glass 0.38"), "solar": ((.012, .018, .055), .12, .3), "curb": ((.55, .55, .53), .85, 0), "water": ((.03, .07, .08), .05, 0),
}


def shared(name):
    """The <material> of a surface; its images are fetched the first time."""
    folder = SHARED / "textures"
    if name in PLAIN:
        (r, g, b), rough, metal = PLAIN[name][:3]
        return f"<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse><pbr><metal><roughness>{rough}</roughness><metalness>{metal}</metalness></metal></pbr></material>"
    image, (r, g, b) = SURFACES[name][:2]
    if not (folder / f"{image.strip('~')}{'_plain' if image[0] == '~' else ''}.jpg").is_file():
        images(image)
    image, colours = image.strip("~"), image.strip("~") + ("_plain" if image[0] == "~" else "")
    at = f"model://robosim_materials/textures/{image}"
    return (f"<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse><pbr><metal><albedo_map>model://robosim_materials/textures/{colours}.jpg</albedo_map><normal_map>{at}_normal.jpg</normal_map>"
            f"<roughness_map>{at}_rough.jpg</roughness_map><metalness>0</metalness></metal></pbr></material>")


def images(image):
    folder = SHARED / "textures"
    folder.mkdir(parents=True, exist_ok=True)
    plain, image = image[0] == "~", image.strip("~")
    listing = json.loads(get("https://api.polyhaven.com/files/" + image, CACHE / f"{image}_kit" / "files.json").read_text())
    keys = {k.lower(): k for k in listing}
    for kind, names in (("", ("diffuse", "col", "col_01", "col_1", "color", "col 01")), ("_normal", ("nor_gl",)), ("_rough", ("rough",))):
        key = next(keys[n] for n in names if n in keys)
        file = get(listing[key]["2k"]["jpg"]["url"], CACHE / f"{image}_kit" / f"{image}{kind}.jpg")
        picture, to = Image.open(file).convert("RGB" if kind != "_rough" else "L").resize((1024, 1024), Image.LANCZOS), folder / f"{image}{kind}.jpg"
        if plain and not kind:  # its linear mean becomes 0.8, so that the tint is the colour that one sees
            light = (np.asarray(picture.convert("L"), float) / 255) ** 2.2
            light = np.clip(light / light.mean() * .8, 0, 1) if light.std() / light.mean() < .5 else np.clip(.8 + (light / light.mean() - 1) * .35, 0, 1)
            picture, to = Image.fromarray((light ** (1 / 2.2) * 255).astype(np.uint8)), folder / f"{image}_plain.jpg"
        picture.save(str(to) + ".tmp", "JPEG", quality=86)
        pathlib.Path(str(to) + ".tmp").replace(to)


_sizes = {}


def tile(name):
    if name in PLAIN:
        return 1.0
    if not _sizes:
        for k, v in json.loads(get("https://api.polyhaven.com/assets?type=textures", CACHE / "textures.json").read_text()).items():
            _sizes[k] = (v.get("dimensions") or [2000])[0] / 1000
    return SURFACES[name][2] if len(SURFACES[name]) > 2 else float(np.clip(_sizes[SURFACES[name][0].strip("~")], .8, 6))


def config(folder, name, title):
    (folder / "model.config").write_text(f'<?xml version="1.0"?>\n<model><name>{name}</name><version>1.0</version><sdf version="1.9">model.sdf</sdf><description>{title}</description></model>\n')


# ---- shapes; images run in metres over them ----

def face(*points):
    """A flat polygon, seen from its front counter-clockwise."""
    p = np.array(points, float)
    n = np.zeros(3)
    for a, b in zip(p, np.roll(p, -1, 0)):
        n += np.cross(a, b)
    n /= np.linalg.norm(n)
    t = np.array([1.0, 0, 0]) if abs(n[2]) > .97 else np.cross(UP, n) / np.linalg.norm(np.cross(UP, n))
    b = np.cross(n, t)
    return Part("", p, np.tile(n, (len(p), 1)), np.column_stack([p @ t, -(p @ b)]), np.array([[0, i, i + 1] for i in range(1, len(p) - 1)]))


def box(lo, hi, skip=""):
    """skip: letters of the sides that nobody sees, of -x x -y y -z z as a A b B c C."""
    (x0, y0, z0), (x1, y1, z1) = np.minimum(lo, hi), np.maximum(lo, hi)
    out = {"b": ((x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1)), "B": ((x1, y1, z0), (x0, y1, z0), (x0, y1, z1), (x1, y1, z1)), "A": ((x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1)),
           "a": ((x0, y1, z0), (x0, y0, z0), (x0, y0, z1), (x0, y1, z1)), "C": ((x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)), "c": ((x0, y1, z0), (x1, y1, z0), (x1, y0, z0), (x0, y0, z0))}
    return merge([face(*v) for k, v in out.items() if k not in skip])


def beam(a, b, wide, high, up=UP):
    """A bar from a to b with a rectangular section."""
    a, b = np.array(a, float), np.array(b, float)
    d = b - a
    length = np.linalg.norm(d)
    d /= length
    side = np.cross(up, d)
    side = np.cross([0, 1.0, 0], d) if np.linalg.norm(side) < 1e-6 else side
    side /= np.linalg.norm(side)
    q = box((0, -wide / 2, -high / 2), (length, wide / 2, high / 2))
    r = np.array([d, side, np.cross(d, side)])
    return Part("", q.p @ r + a, q.n @ r, q.uv, q.index)


def cone(a, b, ra, rb=None, sides=12, caps=True):
    """A round bar from a to b, or a cone."""
    a, b, rb = np.array(a, float), np.array(b, float), ra if rb is None else rb
    d = b - a
    length = np.linalg.norm(d)
    d /= length
    s = np.cross(d, [1.0, 0, 0] if abs(d[0]) < .8 else [0, 1.0, 0])
    s /= np.linalg.norm(s)
    t = np.cross(d, s)
    w = np.linspace(0, 2 * np.pi, sides + 1)
    ring = np.cos(w)[:, None] * s + np.sin(w)[:, None] * t
    slope = (ra - rb) / length
    n = (ring + d * slope) / np.hypot(1, slope)
    around = max(ra, rb) * w
    i, k = np.arange(sides), sides + 1
    out = [Part("", np.concatenate([a + ring * ra, b + ring * rb]), np.concatenate([n, n]), np.concatenate([np.column_stack([around, np.zeros(k)]), np.column_stack([around, np.full(k, -length)])]),
                np.concatenate([np.stack([i, i + 1, i + k + 1], 1), np.stack([i, i + k + 1, i + k], 1)]))]
    if caps:
        out += [face(*(a + ring[:-1][::-1] * ra))] if ra > 1e-4 else []
        out += [face(*(b + ring[:-1] * rb))] if rb > 1e-4 else []
    return merge(out)


def path(points, r, sides=10):
    """A pipe along points, with round joints."""
    points = [np.array(p, float) for p in points]
    return merge([cone(a, b, r, sides=sides, caps=i in (0, len(points) - 2)) for i, (a, b) in enumerate(zip(points, points[1:]))] + [turned([(r * np.sin(v), -r * np.cos(v)) for v in np.linspace(0, np.pi, 6)], p, sides) for p in points[1:-1]])


def arc(centre, radius, start, end, steps, across=(1, 0, 0), up=(0, 0, 1)):
    across, up = np.array(across, float), np.array(up, float)
    return [np.array(centre, float) + radius * (np.cos(v) * across + np.sin(v) * up) for v in np.radians(np.linspace(start, end, steps + 1))]


def turned(profile, at=(0, 0, 0), sides=24, smooth=35):
    """A line of (radius, height) turned around the z axis; corners sharper than `smooth` degrees stay corners."""
    q = np.array(profile, float)
    d = np.diff(q, axis=0)
    size = np.maximum(np.hypot(*d.T), 1e-9)
    normal = np.column_stack([d[:, 1], -d[:, 0]]) / size[:, None]
    along = np.append(0, np.cumsum(size))
    w = np.linspace(0, 2 * np.pi, sides + 1)
    parts, k, i, big = [], sides + 1, np.arange(sides), max(q[:, 0].max(), 1e-3)
    for j in range(len(d)):
        ends = []
        for other in (j - 1, j + 1):
            soft = 0 <= other < len(d) and normal[other] @ normal[j] > np.cos(np.radians(smooth))
            n = normal[j] + (normal[other] if soft else 0)
            ends.append(n / np.linalg.norm(n))
        ring = lambda r, z: np.column_stack([r * np.cos(w), r * np.sin(w), np.full(k, z)]) + np.array(at)
        ns = lambda n: np.column_stack([n[0] * np.cos(w), n[0] * np.sin(w), np.full(k, n[1])])
        uv = lambda s: np.column_stack([big * w, np.full(k, -s)])
        faces = ([np.stack([i, i + 1, i + k + 1], 1)] if q[j, 0] > 1e-6 else []) + ([np.stack([i, i + k + 1, i + k], 1)] if q[j + 1, 0] > 1e-6 else [])
        if faces:
            parts.append(Part("", np.concatenate([ring(*q[j]), ring(*q[j + 1])]), np.concatenate([ns(ends[0]), ns(ends[1])]), np.concatenate([uv(along[j]), uv(along[j + 1])]), np.concatenate(faces)))
    return merge(parts)


def ball(at, r, sides=20):
    return turned([(r * np.sin(v), -r * np.cos(v)) for v in np.linspace(0, np.pi, max(6, sides // 2) + 1)], at, sides, 60)


def rounded(lo, hi, r, steps=4):
    """A box whose upright edges are round."""
    (x0, y0, z0), (x1, y1, z1) = lo, hi
    r, outline = min(r, .49 * (x1 - x0), .49 * (y1 - y0)), []
    for (cx, cy), start in (((x1 - r, y1 - r), 0), ((x0 + r, y1 - r), 90), ((x0 + r, y0 + r), 180), ((x1 - r, y0 + r), 270)):
        outline += [(cx + r * np.cos(v), cy + r * np.sin(v)) for v in np.radians(np.linspace(start, start + 90, steps + 1))]
    return prism(outline, z0, z1, 40)


def prism(outline, z0, z1, smooth=20, caps=True):
    """An upright body over an outline that runs counter-clockwise; it may not be hollow where caps are wanted."""
    o = np.array(outline, float)
    e = np.roll(o, -1, 0) - o
    size = np.hypot(*e.T)
    n = np.column_stack([e[:, 1], -e[:, 0]]) / np.maximum(size, 1e-9)[:, None]
    along, parts = np.append(0, np.cumsum(size)), []
    for i in range(len(o)):
        j = (i + 1) % len(o)
        a = n[i] + (n[i - 1] if n[i] @ n[i - 1] > np.cos(np.radians(smooth)) else 0)
        b = n[i] + (n[j] if n[i] @ n[j] > np.cos(np.radians(smooth)) else 0)
        a, b = a / np.linalg.norm(a), b / np.linalg.norm(b)
        parts.append(Part("", np.array([(*o[i], z0), (*o[j], z0), (*o[j], z1), (*o[i], z1)]), np.array([(*a, 0), (*b, 0), (*b, 0), (*a, 0)]),
                          np.array([(along[i], -z0), (along[i + 1], -z0), (along[i + 1], -z1), (along[i], -z1)]), np.array([[0, 1, 2], [0, 2, 3]])))
    if caps:
        parts += [flat(o, z1), flat(o, z0, True)]
    return merge(parts)


def flat(outline, z, under=False):
    """A level polygon that may have bays, cut into triangles by its ears."""
    o = [tuple(map(float, p)) for p in outline]
    o = [p for i, p in enumerate(o) if np.hypot(p[0] - o[i - 1][0], p[1] - o[i - 1][1]) > 1e-6]  # no point twice
    left, out = list(range(len(o))), []
    cross = lambda a, b, c: (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    while len(left) > 3:
        for k in range(len(left)):
            a, b, c = left[k - 1], left[k], left[(k + 1) % len(left)]
            if cross(o[a], o[b], o[c]) <= 1e-12:
                continue
            if any(cross(o[a], o[b], o[q]) > -1e-12 and cross(o[b], o[c], o[q]) > -1e-12 and cross(o[c], o[a], o[q]) > -1e-12 for q in left if q not in (a, b, c)):
                continue
            out.append((a, b, c)), left.pop(k)
            break
        else:
            break
    out.append(tuple(left[:3]))
    p = np.array([(x, y, z) for x, y in o])
    index = np.array(out)
    return Part("", p, np.tile([0, 0, -1.0 if under else 1.0], (len(p), 1)), np.column_stack([p[:, 0], -p[:, 1]]), index[:, ::-1] if under else index)


def cloth(part, turn=0.0, at=(0, 0, 0)):
    return part.moved(at, turn)


def tilted(part, turn, axis, about=(0, 0, 0)):
    """Turned by degrees about an axis through a point."""
    k, v, c = np.array(axis, float), np.radians(turn), np.array(about, float)
    k /= np.linalg.norm(k)
    m = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    r = np.eye(3) + np.sin(v) * m + (1 - np.cos(v)) * m @ m
    return Part(part.material, (part.p - c) @ r.T + c, part.n @ r.T, part.uv, part.index)


# ---- pictures behind the windows ----

def panes():
    """What one sees in a window: curtains, blinds, a dark room."""
    folder = SHARED / "textures"
    folder.mkdir(parents=True, exist_ok=True)
    rng, n = np.random.default_rng(5), 512
    v, u = np.mgrid[0:n, 0:n] / n
    for name in "abcdefs":
        room = np.stack([.10 + .07 * (1 - v) + .03 * np.sin(u * 3), .10 + .06 * (1 - v), .095 + .05 * (1 - v)], -1)
        room[(v > .62) & (u > .15) & (u < .6)] *= .55  # furniture
        room[(v > .25) & (v < .45) & (u > .62) & (u < .8)] *= 1.7  # a picture on the wall
        picture = room
        folds = lambda f, k: .78 + .22 * np.sin(u * f + 2.2 * np.sin(u * f * .37 + k) + .5 * np.sin(v * 3 + u * 9))
        if name in "abc":
            cloth_, edge = {"a": ((.80, .77, .70), (.24, .76)), "b": ((.55, .47, .40), (.34, .62)), "c": ((.62, .66, .70), (.18, 2))}[name]
            left = u < edge[0] + .03 * np.sin(v * 4) + .02 * v
            right = u > edge[1] - .03 * np.sin(v * 3 + 1)
            picture = np.where((left | right)[..., None], np.array(cloth_) * folds(95, 1)[..., None], room)
        if name == "d":  # thin curtain over all
            picture = room * .45 + np.array((.62, .62, .60)) * .6 * folds(130, 2)[..., None]
        if name == "e":  # blinds, half down
            slat = .62 + .38 * ((v * 34) % 1)
            picture = np.where((v < .55)[..., None], np.array((.74, .73, .69)) * slat[..., None], room)
        if name == "s":  # a shop
            picture = np.stack([.42 + .3 * (1 - v), .39 + .28 * (1 - v), .33 + .24 * (1 - v)], -1)
            for shelf in np.arange(.25, .95, .17):
                for x in np.arange(.02, .97, .045):
                    colour, tall = rng.uniform(.12, .85, 3), rng.uniform(.06, .13)
                    picture[(v < shelf) & (v > shelf - tall) & (u > x) & (u < x + rng.uniform(.025, .042))] = colour
                picture[(v > shelf) & (v < shelf + .018)] = (.30, .27, .24)
            picture[v < .06] = (1, .98, .92)
        image = Image.fromarray((np.clip(picture, 0, 1) ** .8 * 255).astype(np.uint8)).filter(ImageFilter.GaussianBlur(1.2))
        image.save(folder / f"pane_{name}.jpg", quality=88)


def pane(letter):
    return (f"<material><diffuse>1 1 1 1</diffuse><pbr><metal><albedo_map>model://robosim_materials/textures/pane_{letter}.jpg</albedo_map><roughness>0.06</roughness><metalness>0</metalness></metal></pbr></material>")


def poster(name, picture, size=(512, 512)):
    """An image of our own among the shared ones: signs, boards. Returns its <material>."""
    folder = SHARED / "textures"
    folder.mkdir(parents=True, exist_ok=True)
    picture.convert("RGB").save(folder / f"{name}.jpg", quality=92)
    return f"<material><diffuse>1 1 1 1</diffuse><pbr><metal><albedo_map>model://robosim_materials/textures/{name}.jpg</albedo_map><roughness>0.45</roughness><metalness>0</metalness></metal></pbr></material>"


def picture_face(corner, u, v):
    """A rectangle that shows a whole image, from its lower left corner."""
    c, u, v = (np.array(a, float) for a in (corner, u, v))
    n = np.cross(u, v)
    return Part("", np.array([c, c + u, c + u + v, c + v]), np.tile(n / np.linalg.norm(n), (4, 1)), np.array([[0, 1.0], [1, 1], [1, 0], [0, 0]]), np.array([[0, 1, 2], [0, 2, 3]]))


# ---- a thing of the library ----

class Kit:
    def __init__(self, name, title, group, seed=1):
        self.name, self.title, self.group = name, title, group
        self.parts, self.many, self.solids, self.extra = {}, {}, [], []
        self.rng = np.random.default_rng(seed)
        self.reach = 120  # metres from which small things are left out
        self.mass = 0  # kg of a thing that can be moved; 0: it stands fast
        self.heart = None  # (where its middle of mass is, the size of the block that turns as heavily), if not as its shape says
        self.glows = {}
        self.links, self.joints, self.after = [], [], []  # moving parts: (name, Kit, where, kg, moments of inertia); joints and what else belongs to the model

    # Large things and small ones; the small ones vanish in the distance.
    def add(self, material, *parts, fine=False):
        self.parts.setdefault((material, fine), []).extend(p for p in parts if p is not None)
        return self

    def fine(self, material, *parts):
        return self.add(material, *parts, fine=True)

    def box(self, material, lo, hi, solid=False, fine=False, skip=""):
        self.add(material, box(lo, hi, skip), fine=fine)
        if solid:
            self.solid(lo, hi)

    def solid(self, lo, hi, turn=0.0, at=(0, 0, 0)):
        c, s = (np.array(lo, float) + hi) / 2, np.abs(np.array(hi, float) - lo)
        self.solids.append(f"<pose>{c[0] + at[0]:.3f} {c[1] + at[1]:.3f} {c[2] + at[2]:.3f} 0 0 {turn:.4f}</pose><geometry><box><size>{s[0]:.3f} {s[1]:.3f} {s[2]:.3f}</size></box></geometry>")

    def pillar(self, x, y, z0, z1, r):
        self.solids.append(f"<pose>{x:.3f} {y:.3f} {(z0 + z1) / 2:.3f} 0 0 0</pose><geometry><cylinder><radius>{r:.3f}</radius><length>{z1 - z0:.3f}</length></cylinder></geometry>")

    def copy(self, key, make, at, turn=0.0, scale=1.0, near=None, glow=None):
        """One more of a small thing that occurs often; make() gives {material: parts}, the material may be a whole <material>."""
        if key not in self.many:
            self.many[key] = [make(), [], near or self.reach, glow]
        self.many[key][1].append((*at, turn, scale))

    # A wall from a to b with its outside on the right hand; holes: (along, height, width, tall).
    def wall(self, material, a, b, z0, z1, holes=(), deep=.16, solid=.25, reveal=None):
        a, b = np.array(a, float), np.array(b, float)
        d = (b - a) / np.linalg.norm(b - a)
        long, inside = np.linalg.norm(b - a), np.array([-d[1], d[0]])
        at = lambda x, z, y=0.0: np.array([*(a + d * x + inside * y), z])
        xs = sorted({0.0, long, *(round(v, 4) for h in holes for v in (h[0], h[0] + h[2]))})
        out = []
        for x0, x1 in zip(xs, xs[1:]):
            middle, z = (x0 + x1) / 2, z0
            for h in sorted((h for h in holes if h[0] < middle < h[0] + h[2]), key=lambda h: h[1]):
                if h[1] > z + 1e-4:
                    out.append(face(at(x0, z), at(x1, z), at(x1, h[1]), at(x0, h[1])))
                z = h[1] + h[3]
            if z < z1 - 1e-4:
                out.append(face(at(x0, z), at(x1, z), at(x1, z1), at(x0, z1)))
        self.add(material, *out)
        for x, z, w, h in holes:
            self.add(reveal or material, face(at(x, z), at(x, z, deep), at(x, z + h, deep), at(x, z + h)), face(at(x + w, z, deep), at(x + w, z), at(x + w, z + h), at(x + w, z + h, deep)),
                     face(at(x, z + h), at(x, z + h, deep), at(x + w, z + h, deep), at(x + w, z + h)), face(at(x, z, deep), at(x, z), at(x + w, z), at(x + w, z, deep)))
        if solid:
            c, turn = (a + b) / 2 + inside * solid / 2, np.arctan2(d[1], d[0])
            self.solids.append(f"<pose>{c[0]:.3f} {c[1]:.3f} {(z0 + z1) / 2:.3f} 0 0 {turn:.4f}</pose><geometry><box><size>{long:.3f} {solid:.3f} {z1 - z0:.3f}</size></box></geometry>")
        return lambda x, z, y=0.0: (at(x, z, y), np.arctan2(d[1], d[0]))

    def window(self, spot, x, z, w, h, deep=.16, frame="white", leaves=2, sill="offwhite", shutters=None, look="abcde", bars=0, lit=.35):
        """Fills a hole; `spot` is what wall() gave back."""
        at, turn = spot(x, z)

        def make():
            t, d = .055, .06
            y0, y1 = deep - d, deep + .01
            f = [box((0, y0, 0), (t, y1, h)), box((w - t, y0, 0), (w, y1, h)), box((t, y0, 0), (w - t, y1, t)), box((t, y0, h - t), (w - t, y1, h))]
            for k in range(1, leaves):
                f.append(box((w * k / leaves - t * .6, y0 - .012, t), (w * k / leaves + t * .6, y1, h - t)))
            for k in range(1, bars + 1):
                f.append(box((t, y0 + .01, h * k / (bars + 1) - .018), (w - t, y1, h * k / (bars + 1) + .018)))
            out = {frame: f}
            if sill:
                out[sill] = [box((-.06, -.05, -.05), (w + .06, deep, 0), "C"), face((-.06, -.05, 0), (w + .06, -.05, 0), (w + .06, deep, .015), (-.06, deep, .015))]
            if shutters:
                s = out.setdefault(shutters, [])
                for x0 in (-w / leaves * 1.0 - .02, w + .02):
                    x1 = x0 + w / leaves
                    s += [box((x0, -.045, 0), (x0 + .07, -.01, h)), box((x1 - .07, -.045, 0), (x1, -.01, h)), box((x0 + .07, -.045, 0), (x1 - .07, -.01, .08)), box((x0 + .07, -.045, h - .08), (x1 - .07, -.01, h))]
                    for v in np.arange(.1, h - .1, .055):
                        s.append(face((x0 + .07, -.012, v), (x1 - .07, -.012, v), (x1 - .07, -.038, v + .035)[:1] + (-.02, v + .05), (x0 + .07, -.02, v + .05)))
            return out
        self.copy(("frame", w, h, deep, frame, leaves, sill, shutters, bars), make, at, turn)
        letter = look[int(self.rng.integers(len(look)))]
        self.copy(("pane", w, h, deep, letter), lambda: {pane(letter): [picture_face((0, deep - .012, 0), (w, 0, 0), (0, 0, h))]}, at, turn, near=1e9, glow=(1, .72, .42, 3.2, lit) if letter != "s" else (1, .9, .75, 9, 1))

    def windows(self, material, a, b, z0, z1, rows, w, h, count=None, every=None, deep=.16, doors=(), skip=(), solid=.25, reveal=None, start=None, **look):
        """A wall with rows of equal windows; rows: heights of their lower edges; doors: further holes, which stay empty here."""
        long = np.linalg.norm(np.subtract(b, a))
        count = count or max(1, int(long / every))
        gap = long / count
        xs = [gap * (k + .5) - w / 2 for k in range(count)]
        clash = lambda x, z: any(x < d[0] + d[2] + .1 and d[0] < x + w + .1 and z < d[1] + d[3] + .1 and d[1] < z + h + .1 for d in doors)
        holes = [(x, z, w, h) for i, x in enumerate(xs) for j, z in enumerate(rows) if (i, j) not in skip and not clash(x, z)]
        spot = self.wall(material, a, b, z0, z1, [*holes, *doors], deep, solid, reveal)
        for x, z, *_ in holes:
            self.window(spot, x, z, w, h, deep, **look)
        return spot

    def door(self, spot, x, z, w, h, deep=.16, look="wood", frame="white", glass=False, step=True):
        at, turn = spot(x, z)
        put = lambda p: p.moved(at, turn)
        t = .07
        self.add(frame, *(put(q) for q in (box((0, deep - .08, 0), (t, deep + .02, h)), box((w - t, deep - .08, 0), (w, deep + .02, h)), box((t, deep - .08, h - t), (w - t, deep + .02, h)))))
        self.add(look, put(box((t, deep - .05, 0), (w - t, deep, h - t))))
        for k in range(1 if glass else 3):  # panels, or a pane
            z0, z1 = (.25 * h, .92 * h - t) if glass else (.08 * h + k * .29 * h, .33 * h + k * .29 * h)
            q = put(box((t + .13, deep - .065, z0), (w - t - .13, deep - .05, z1), "B"))
            self.add("glass_dark" if glass else look, q)
        self.fine("steel", put(cone((w - t - .07, deep - .05, 1.0), (w - t - .07, deep - .11, 1.0), .012)), put(cone((w - t - .07, deep - .11, 1.0), (w - t - .19, deep - .11, 1.0), .012)))
        if step:
            self.add("concrete", put(box((-.15, -.38, -.16), (w + .15, deep, 0))))

    def gate(self, spot, x, z, w, h, deep=.16, look="light_grey", ribs=.5):
        """A garage door of panels."""
        at, turn = spot(x, z)
        self.add(look, box((0, deep - .03, 0), (w, deep, h)).moved(at, turn))
        for v in np.arange(ribs, h - .05, ribs):
            self.fine("anthracite", box((0, deep - .034, v - .008), (w, deep - .02, v + .008)).moved(at, turn))
        self.fine("dark_steel", box((w / 2 - .09, deep - .06, .5), (w / 2 + .09, deep - .03, .54)).moved(at, turn))

    def shopfront(self, spot, x, z, w, h, deep=.12, frame="anthracite", every=1.6):
        """Large panes with a shop behind them, and a door in one of them."""
        at, turn = spot(x, z)
        n = max(1, round(w / every))
        g = w / n
        put = lambda p: p.moved(at, turn)
        for k in range(n + 1):
            self.add(frame, put(box((min(max(k * g - .03, 0), w - .06), deep - .07, 0), (min(max(k * g + .03, .06), w), deep + .02, h))))
        self.add(frame, put(box((0, deep - .07, 0), (w, deep + .02, .14))), put(box((0, deep - .07, h - .06), (w, deep + .02, h))), put(box((0, deep - .06, 2.15), (w, deep + .02, 2.20))) if h > 2.5 else None)
        self.copy(("shop", w, h, deep), lambda: {pane("s"): [picture_face((0, deep - .012, 0), (w, 0, 0), (0, 0, h))]}, at, turn, near=1e9, glow=(1, .9, .75, 9, 1))
        self.fine("steel", put(cone((g * .82, deep - .12, .9), (g * .82, deep - .12, 1.5), .014)))

    def balcony(self, spot, x, z, w, out=1.3, rail="bars", colour="anthracite", slab="offwhite"):
        at, turn = spot(x, z)
        put = lambda p: p.moved(at, turn)
        self.add(slab, put(box((0, -out, -.16), (w, 0, 0))))
        self.solid((0, -out, -.16), (w, 0, 1.0), turn, (0, 0, 0)) if False else None
        c, s = np.cos(turn), np.sin(turn)
        m = (w / 2, -out / 2)
        self.solids.append(f"<pose>{at[0] + c * m[0] - s * m[1]:.3f} {at[1] + s * m[0] + c * m[1]:.3f} {at[2] + .42:.3f} 0 0 {turn:.4f}</pose><geometry><box><size>{w:.3f} {out:.3f} 1.16</size></box></geometry>")

        def make():
            o = {}
            run = [((.03, 0), (.03, -out + .03)), ((.03, -out + .03), (w - .03, -out + .03)), ((w - .03, -out + .03), (w - .03, 0))]
            for a, b in run:
                a, b = np.array(a), np.array(b)
                long, d = np.linalg.norm(b - a), (b - a) / np.linalg.norm(b - a)
                o.setdefault("steel" if rail == "glass" else colour, []).append(beam((*a, 1.03), (*b, 1.03), .05, .04))
                if rail == "wall":
                    o.setdefault(slab, []).append(beam((*a, .48), (*b, .48), .08, .96))
                elif rail == "glass":
                    o.setdefault("glass_green", []).append(beam((*a, .54), (*b, .54), .012, .86))
                else:
                    o[colour].append(beam((*a, .08), (*b, .08), .03, .03))
                    o[colour] += [beam((*(a + d * v), .08), (*(a + d * v), 1.02), .016, .016) for v in np.linspace(0, long, max(2, round(long / .11)) + 1)[:-1]]
            return o
        self.copy(("balcony", w, out, rail, colour, slab), make, at, turn, near=160)

    def eaves(self, x0, x1, y, z, side, gutter="zinc", down=None):
        """A gutter along x, and pipes down at the places `down`."""
        self.fine(gutter, *(cone((x0, y + side * .06, z), (x1, y + side * .06, z), .065, sides=10),))
        for x, ground in down or ():
            self.fine(gutter, path([(x, y + side * .06, z), (x, y + side * .06, z - .15), (x, y - side * (abs(y) * 0 + .34), z - .55), (x, y - side * .34, ground)], .04, 8))

    def gable(self, material, x0, x1, y0, y1, z, pitch, over=.5, side=.35, thick=.14, wall=None, soffit="wood_light", ridge=None):
        """A roof whose ridge runs along x, over a rectangle; `wall`: closes both ends up to it. Returns the height of the ridge."""
        rise = np.tan(np.radians(pitch))
        half, ym = (y1 - y0) / 2, (y0 + y1) / 2
        top, low = z + half * rise, z - over * rise
        a, b = x0 - side, x1 + side
        for s in (-1, 1):
            e = ym + s * (half + over)
            q = [(a, e, low + thick), (b, e, low + thick), (b, ym, top + thick), (a, ym, top + thick)]
            q = q if s < 0 else q[::-1]
            self.add(material, face(*q))
            self.add(soffit, face(*[(p[0], p[1], p[2] - thick) for p in q[::-1]]))
            edge = [(a, e, low), (b, e, low), (b, e, low + thick), (a, e, low + thick)]
            self.add("white", face(*(edge if s < 0 else edge[::-1])))
            for x, way in ((a, -1), (b, 1)):
                verge = [(x, e, low - .05), (x, ym, top - .05), (x, ym, top + thick + .01), (x, e, low + thick + .01)]
                self.add("white", face(*(verge if s * way < 0 else verge[::-1])), face(*[(p[0] - way * .03, p[1], p[2]) for p in (verge[::-1] if s * way < 0 else verge)]))
        n = max(2, round((b - a) / .38))
        cap = ridge or {"tiles_red": "terracotta", "tiles_brown": "wood"}.get(material, "grey")
        self.fine(cap, *(cone((a + (b - a) * i / n - .02, ym, top + thick - .02), (a + (b - a) * (i + 1) / n, ym, top + thick - .02), .125, .11, 10) for i in range(n)))
        if wall:
            self.add(wall, face((x0, y1, z), (x0, y0, z), (x0, ym, top)), face((x1, y0, z), (x1, y1, z), (x1, ym, top)))
        # The physics sees two slabs.
        long = np.hypot(half + over, (half + over) * rise)
        for s in (-1, 1):
            y, h = ym + s * (half + over) / 2, (top + low) / 2 + thick / 2
            self.solids.append(f"<pose>{(a + b) / 2:.3f} {y:.3f} {h:.3f} {-s * np.radians(pitch):.4f} 0 0</pose><geometry><box><size>{b - a:.3f} {long:.3f} {thick:.3f}</size></box></geometry>")
        return top + thick

    def hip(self, material, x0, x1, y0, y1, z, pitch, over=.5, thick=.14, soffit="white"):
        rise = np.tan(np.radians(pitch))
        a, b, c, d = x0 - over, x1 + over, y0 - over, y1 + over
        half, low = (d - c) / 2, z - over * rise
        ym, top = (c + d) / 2, low + half * rise + thick
        r0, r1 = a + min(half, (b - a) / 2), b - min(half, (b - a) / 2)
        e = low + thick
        self.add(material, face((a, c, e), (b, c, e), (r1, ym, top), (r0, ym, top)), face((b, d, e), (a, d, e), (r0, ym, top), (r1, ym, top)), face((b, c, e), (b, d, e), (r1, ym, top)), face((a, d, e), (a, c, e), (r0, ym, top)))
        self.add(soffit, box((a, c, low), (b, d, e), "C"))
        cap = {"tiles_red": "terracotta", "tiles_brown": "wood"}.get(material, "grey")
        for p, q in (((r0, ym, top), (r1, ym, top)), ((a, c, e), (r0, ym, top)), ((a, d, e), (r0, ym, top)), ((b, c, e), (r1, ym, top)), ((b, d, e), (r1, ym, top))):
            if np.linalg.norm(np.subtract(p, q)) > .2:
                self.fine(cap, cone(p, q, .10, sides=8))
        self.solid((a + half * .5, c + half * .5, low), (b - half * .5, d - half * .5, low + half * rise * .6)), self.solid((a, c, low), (b, d, e))
        return top

    def chimney(self, x, y, z0, z1, material="brick_red", size=.55):
        h = size / 2
        self.box(material, (x - h, y - h, z0), (x + h, y + h, z1), solid=True)
        self.box("concrete", (x - h - .06, y - h - .06, z1), (x + h + .06, y + h + .06, z1 + .1))
        self.fine("terracotta", cone((x, y, z1 + .1), (x, y, z1 + .42), .12, .1, 14))

    def parapet(self, x0, x1, y0, y1, z, high=.6, thick=.22, wall="plaster_white", roof="bitumen", cap="zinc"):
        """A flat roof with a rim."""
        self.add(roof, face((x0, y0, z), (x1, y0, z), (x1, y1, z), (x0, y1, z)))
        for lo, hi in (((x0, y0), (x1, y0 + thick)), ((x0, y1 - thick), (x1, y1)), ((x0, y0 + thick), (x0 + thick, y1 - thick)), ((x1 - thick, y0 + thick), (x1, y1 - thick))):
            self.box(wall, (*lo, z), (*hi, z + high), skip="cC")
            self.box(cap, (lo[0] - .03, lo[1] - .03, z + high), (hi[0] + .03, hi[1] + .03, z + high + .05))
        self.solid((x0, y0, z - .3), (x1, y1, z))

    def rail(self, points, high=1.05, colour="dark_steel", every=.12, r=.012):
        for a, b in zip(points, points[1:]):
            a, b = np.array(a, float), np.array(b, float)
            long = np.linalg.norm(b - a)
            self.fine(colour, beam(a + UP * high, b + UP * high, .05, .04), beam(a + UP * .1, b + UP * .1, .03, .03), *(beam(a + (b - a) * t + UP * .1, a + (b - a) * t + UP * high, r * 1.4, r * 1.4) for t in np.linspace(0, 1, max(2, round(long / every)) + 1)))

    def light(self, material, part, colour, luminance, candela=0, reach=0, at=None):
        """Something that shines at night, and lights what is around it."""
        name = f"light{len(self.glows)}"
        self.glows[name] = (material, part, (*colour, luminance, 1) + ((candela, reach, *at) if candela else ()))

    def visual(self, name, uri, material):
        self.extra.append(f'<visual name="{name}"><geometry><mesh><uri>{uri}</uri></mesh></geometry>{material}</visual>')

    def save(self):
        folder = OUT / self.name
        meshes = folder / "meshes"
        if meshes.is_dir():
            [f.unlink() for f in meshes.iterdir()]
        meshes.mkdir(parents=True, exist_ok=True)
        body, triangles, size, inertia = self.shape(meshes)
        links = ""
        for name, kit, at, kg, (ixx, iyy, izz) in self.links:
            kit.reach = self.reach
            inner, more, *_ = kit.shape(meshes, name + "_")
            triangles += more
            links += (f'    <link name="{name}">\n      <pose>{at[0]:g} {at[1]:g} {at[2]:g} 0 0 0</pose>\n      <inertial><mass>{kg}</mass><inertia><ixx>{ixx}</ixx><iyy>{iyy}</iyy><izz>{izz}</izz></inertia></inertial>\n      {inner}\n    </link>\n')
        links += "".join(f"    {t}\n" for t in self.joints + self.after)
        space = ' xmlns:robosim="https://robosim.dev"' if "<robosim:" in links + body else ""
        (folder / "model.sdf").write_text(f'<?xml version="1.0"?>\n<!-- {CREDIT} -->\n<sdf version="1.9">\n  <model name="{self.name}"{space}>\n    <static>{"false" if self.mass else "true"}</static>\n    <link name="link">\n      {inertia}{body}\n    </link>\n{links}  </model>\n</sdf>\n')
        config(folder, self.name, self.title)
        (folder / "library.json").write_text(json.dumps({"title": self.title, "group": self.group, "size": [round(float(v), 2) for v in size], "triangles": int(triangles)}) + "\n")
        return triangles

    def shape(self, meshes, label=""):
        """Writes the meshes; the inside of the link, its triangles, its size and its <inertial>."""
        visuals, triangles = [], 0

        def put(name, parts, material, levels=None, rows=None, glow=None):
            nonlocal triangles
            size, finish = 1.0, None
            whole, name = material.startswith("<"), label + name
            if not whole:
                size, finish = tile(material), (PLAIN.get(material) or ())[3:]
            q = merge(parts)
            q = Part("", q.p, q.n, q.uv / size, q.index)
            write_obj(meshes / f"{name}.obj", [q])
            triangles += len(q.index) * len(rows or [0])
            if rows:
                (meshes / f"{name}.obj.instances").write_text("".join("%.3f %.3f %.3f %.4f %.3f\n" % tuple(r) for r in rows))
            if levels:
                (meshes / f"{name}.obj.levels").write_text(f"{levels:g} -\n")
            if finish:
                (meshes / f"{name}.obj.finish").write_text(finish[0] + "\n")
            if glow:
                (meshes / f"{name}.obj.glow").write_text(" ".join(f"{v:g}" for v in glow) + "\n")
            visuals.append(f'<visual name="{name}"><geometry><mesh><uri>model://{self.name}/meshes/{name}.obj</uri></mesh></geometry>{material if whole else shared(material)}</visual>')

        for n, ((material, fine), parts) in enumerate(self.parts.items()):
            if parts:
                put(re.sub(r"\W", "", material) + ("_small" if fine else "") if not material.startswith("<") else f"picture{n}", parts, material, self.reach if fine else None)
        for n, (made, rows, near, glow) in enumerate(self.many.values()):
            for k, (material, parts) in enumerate(made.items()):
                put(f"copies{n}_{k}", parts, material, near if near < 1e8 else None, rows, glow if material.startswith("<") else None)
        for name, (material, part, glow) in self.glows.items():
            put(name, [part], material, None, None, glow)
        body = "\n      ".join(visuals + self.extra + [f'<collision name="c{i}">{s}</collision>' for i, s in enumerate(self.solids)])
        every = np.concatenate([p.p for v in self.parts.values() for p in v] + [p.p + np.array(r[:3]) for made, rows, *_ in self.many.values() for v in made.values() for p in v for r in rows[:1]] + [g[1].p for g in self.glows.values()])
        size = np.ptp(every, axis=0)
        inertia = ""
        if self.mass:
            c, m = (every.min(0) + every.max(0)) / 2, self.mass
            drop = size[2] * .15
            if self.heart:
                c, size_, drop = np.array(self.heart[0]), self.heart[1], 0
            else:
                size_ = size
            i = m / 12 * np.array([size_[1] ** 2 + size_[2] ** 2, size_[0] ** 2 + size_[2] ** 2, size_[0] ** 2 + size_[1] ** 2]) + 1e-6
            inertia = f"<inertial><pose>{c[0]:.3f} {c[1]:.3f} {c[2] - drop:.3f} 0 0 0</pose><mass>{m}</mass><inertia><ixx>{i[0]:.5f}</ixx><iyy>{i[1]:.5f}</iyy><izz>{i[2]:.5f}</izz></inertia></inertial>\n      "
        return body, triangles, size, inertia

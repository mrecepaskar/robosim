"""What grows and lies where on a ground, through the year. Writes what M_Terrain reads (docs/grounds.md):
map.png       one pixel a metre or so: number of the field, distance to its edge
data.png      a column for each field, eight rows for each half of a month: where it lies, its rows, its crop, its colours
pictures.txt  the surfaces of the library that it needs, see surfaces.py

A field follows a CALENDAR through the year: the farm work of the Anatolian plain, moved by `shift` months; what nature laid out follows its own."""
import json
from dataclasses import dataclass, replace

import cv2
import numpy as np

STANDING, STUBBLE, BARE, RIDGES, WILD = 0, 1, 2, 3, 4
FAR = 200.0  # m, distances to the edge end here
STEPS = 24   # of a year
MOST = 1024  # fields on a ground


@dataclass
class Look:
    """How a field looks from a day on, until the next look."""
    surface: str
    height: float = 0             # m; 0: as in the library
    state: int = STANDING
    straw: bool = False           # it lies in swaths on the stubble
    weeds: float = 0.0            # share of the stubble that is green again
    tint: tuple = (1, 1, 1)
    grow: float = 0               # m, the height it reaches before the next look


L = Look
WORKED = dict(state=BARE)
CALENDAR = {     # month with its share (1 = begin of January) and what one sees from then on
    "wheat": {1: L("cereal_tillers", .08, grow=.14), 3.6: L("cereal_stems", .25, grow=.62), 5: L("wheat_green", .72, grow=.85), 6.1: L("wheat_turning", .85), 6.6: L("wheat_ripe", .82), 7.4: L("stubble", .16, STUBBLE, True),
              8: L("stubble", .15, STUBBLE, weeds=.15), 9: L("soil_ploughed", **WORKED), 10: L("soil_seedbed", **WORKED), 10.9: L("cereal_sprout", .05), 11.8: L("cereal_tillers", .07)},
    "barley": {1: L("cereal_tillers", .08, grow=.15), 3.5: L("cereal_stems", .28, grow=.65), 4.7: L("barley_green", .85, grow=.95), 5.9: L("barley_ripe", .88), 6.6: L("stubble", .16, STUBBLE, True), 7.2: L("stubble", .15, STUBBLE, weeds=.1),
               8.6: L("stubble_burnt", .10, STUBBLE), 9.4: L("soil_harrowed", **WORKED), 10.4: L("cereal_sprout", .05), 11.4: L("cereal_tillers", .07)},
    "wheat_dry": {1: L("cereal_tillers", .06, grow=.10), 4: L("cereal_stems", .20, grow=.35), 5.4: L("cereal_poor", .42), 7: L("stubble", .12, STUBBLE, True), 7.6: L("stubble", .11, STUBBLE), 9.5: L("soil_harrowed", **WORKED), 10.9: L("cereal_sprout", .05), 12: L("cereal_tillers", .05)},
    "maize": {1: L("soil_ploughed", **WORKED), 3.8: L("soil_seedbed", **WORKED), 5.4: L("maize_young", .25, grow=.75), 6.5: L("maize", 1.4, grow=2.35), 8.6: L("maize", 2.35, tint=(1.35, 1.05, .9)), 9.3: L("maize_dry", 2.2), 10.6: L("stubble", .25, STUBBLE, tint=(.85, .85, .9)), 11.5: L("soil_ploughed", **WORKED)},
    "sunflower": {1: L("soil_ploughed", **WORKED), 3.6: L("soil_harrowed", **WORKED), 4.2: L("soil_seedbed", **WORKED), 5.2: L("sunflower_young", .20, grow=.75), 6.5: L("sunflower", 1.2, grow=1.6), 8: L("sunflower_dry", 1.4), 9.3: L("stubble", .22, STUBBLE, tint=(.72, .70, .72)), 10.3: L("soil_harrowed", **WORKED), 11.4: L("soil_ploughed", **WORKED)},
    "canola": {1: L("canola_young", .16, tint=(1.45, 1.0, .72), grow=.3), 3.7: L("canola_young", .45, tint=(1.45, 1.0, .72), grow=.8), 4.2: L("canola", 1.15, tint=(.90, .93, 1.8), grow=1.3), 5.5: L("canola_pods", 1.25, tint=(.62, .95, .7)), 6.2: L("canola_pods", 1.2), 7: L("stubble", .25, STUBBLE, True), 7.7: L("stubble", .2, STUBBLE, weeds=.35),
               8.8: L("soil_seedbed", **WORKED), 9.6: L("canola_young", .06, tint=(1.45, 1.0, .72), grow=.16)},
    "beet": {1: L("soil_ploughed", **WORKED), 3.5: L("soil_seedbed", **WORKED), 4.6: L("beet_young", .06, grow=.2), 6: L("beet", .4, grow=.52), 10.6: L("soil_harrowed", **WORKED), 11.5: L("soil_ploughed", **WORKED)},
    "potato": {1: L("soil_ploughed", **WORKED), 4: L("soil_seedbed", .22, RIDGES), 5.6: L("potato", .3, grow=.55), 8.4: L("potato", .45, tint=(1.9, 1.35, 1.1)), 9.1: L("soil_harrowed", **WORKED), 11: L("soil_ploughed", **WORKED)},
    "cotton": {1: L("soil_ploughed", **WORKED), 4: L("soil_seedbed", **WORKED), 5.5: L("beet_young", .10, grow=.25), 6.5: L("cotton_green", .5, grow=.95), 9.1: L("cotton", .92), 11: L("stubble", .3, STUBBLE, tint=(.6, .55, .55)), 12: L("soil_ploughed", **WORKED)},
    "pulses": {1: L("soil_harrowed", **WORKED), 3.4: L("soil_seedbed", **WORKED), 4.3: L("pulses", .10, grow=.32), 6.5: L("pulses", .3, tint=(2.3, 1.5, 1.4)), 7.3: L("stubble", .06, STUBBLE), 9: L("soil_harrowed", **WORKED)},
    "alfalfa": {1: L("pasture", .06), 3.6: L("alfalfa", .2, grow=.55), 5.4: L("pasture", .07, tint=(1.15, 1.05, 1)), 5.8: L("alfalfa", .25, grow=.55), 6.9: L("pasture", .07, tint=(1.15, 1.05, 1)), 7.3: L("alfalfa", .25, grow=.55), 8.5: L("pasture", .07, tint=(1.15, 1.05, 1)), 9: L("alfalfa", .2, grow=.4), 10.8: L("pasture", .07)},
    "lavender": {1: L("lavender", .35, tint=(1.1, 1.0, .55)), 4.5: L("lavender", .42, tint=(.85, 1.25, .5)), 6.1: L("lavender", .55), 7.9: L("lavender", .35, tint=(.95, 1.1, .55))},
    "vineyard": {1: L("vineyard_bare", 1.0), 4.2: L("vineyard", .9, tint=(1.15, 1.2, .9), grow=1.4), 5.6: L("vineyard", 1.6), 9.9: L("vineyard", 1.55, tint=(3.0, 1.45, .9)), 11.1: L("vineyard_bare", 1.0)},
    "black": {1: L("soil_ploughed", **WORKED), 4: L("soil_harrowed", **WORKED), 7: L("soil_cracked", **WORKED), 9.5: L("soil_harrowed", **WORKED), 11: L("soil_ploughed", **WORKED)},     # rests bare, to save water
    "fallow_poppy": {1: L("weeds", .15), 3.5: L("pasture", .1), 4.4: L("meadow_poppies", .32), 6.1: L("weeds", .35), 11.5: L("weeds", .2)},
    "fallow_white": {1: L("weeds", .15), 3.5: L("pasture", .1), 4.5: L("meadow_chamomile", .3), 6.2: L("weeds", .35), 11.5: L("weeds", .2)},
    "fallow_violet": {1: L("weeds", .15), 3.5: L("pasture", .1), 4.3: L("fallow_violet", .3), 5.9: L("weeds", .35), 11.5: L("weeds", .2)},
    "hay": {1: L("pasture", .06), 4: L("meadow", .2, grow=.4), 5: L("meadow_flowers", .35), 6.2: L("pasture", .06, tint=(1.35, 1.15, 1.05)), 6.8: L("meadow", .2, grow=.35), 8.6: L("pasture", .06)},
    "pasture": {1: L("pasture", .05)},
    "steppe": {1: L("steppe", .2), 3.2: L("steppe_green", .2), 6: L("steppe", .22)},
}
CALENDAR["steppe"][3.2] = L("steppe_green", .2)
CALENDAR["asphalt"] = {1: L("asphalt", .02, **WORKED)}


def late(crop, months=.6):
    """The calendar of the part of a field that machines reach some days after the other: half reaped, half ploughed."""
    return {day + (months if now.state in (STUBBLE, BARE, RIDGES) and day > 1 else 0): now for day, now in (CALENDAR[crop] if isinstance(crop, str) else crop).items()}


GRASSY = {"turf_grazed", "turf_stony", "pasture", "meadow", "meadow_flowers", "steppe_green"}        # colours of these follow the warmth of the place
# Broad leaves seen beside each other in films from above are darker than one by one; so are the wet stones of a stream.
SHADE = {**dict.fromkeys(("maize", "maize_young"), (.62, .60, .84)), "beet": (.54, .46, .95), "beet_young": (.75, .70, .95), "alfalfa": (.80, .76, 1.05), "potato": (.68, .70, .80), "cotton_green": (.70, .78, .74), "sunflower": (.72, .70, .85), "sunflower_young": (.72, .70, .85), "gravel": (.72, .72, .74),
         # Straw and earth of the plain are greyer in films than on photographs from near.
         "stubble": (.95, .97, 1.24), "straw": (.95, .97, 1.24), "wheat_ripe": (.94, .95, 1.16), "barley_ripe": (.95, .96, 1.16), "soil_ploughed": (.92, .97, 1.22), "soil_harrowed": (.95, .98, 1.14)}
OWN = {"snow_old"}        # has its own colour wherever it lies
PROUD = {"scree": .9, "turf_stony": .6, "limestone": .7, "stone_plates": .6, "scree_fine": .5, "soil_red_stony": .5, "soil_ploughed": .9, "soil_harrowed": .7, "stubble": .8, "stubble_burnt": .7, "gravel": .7, "steppe": .6, "steppe_green": .6, "weeds": .8, "meadow": .4, "grass_dry": .6, "reeds": 1, "vineyard_bare": .3}
POOLS = {"wash": .8, "clay_crust": .15, "limestone": .3, "turf_grazed": .1, "soil_ploughed": .7, "soil_harrowed": .6, "soil_seedbed": .45, "soil_cracked": .5, "salt_crust": 1, "mud": 1, "dirt": .8, "yard": .8, "track": 1, "stubble": .25, "pasture": .12, "sand_ripples": .7, "mud_cracked": .6, "asphalt": .25, "reeds": .8}


@dataclass
class Field:
    corners: list                 # x, y in metres, north up
    grows: object                 # a name of CALENDAR, or one of a surface of the library that stays the year through, or a calendar
    angle: float = 0.0            # of the rows, radians from the x axis
    lines: float = 24.0           # m between the tramlines, the width of the sprayer; 0: none
    gauge: float = 1.9            # m from wheel to wheel
    wheel: float = .42            # m
    lodged: float = 0.0           # share that lies flat when it is ripe
    uneven: float = .5            # 0 a carpet .. 1 poor and patchy
    tint: tuple = (1, 1, 1)
    worn: float = .5              # how bare the wheels leave the ground, 0..1
    soil: tuple = (1, 1, 1)
    weeds: float = .0             # more of them in the stubble
    shift: float = 0.0            # months that it is later than its neighbours
    soft: float = 6.0             # m, how far the tongues of a wild one reach
    centre: tuple = None          # of the circles that its rows lie on, where they follow a hill instead of running straight
    round: bool = False           # an arm with sprinklers turns about its middle: rows and wheel marks run in circles, `lines` metres apart
    drawn: bool = False           # the photo of the ground tells its colours, the surface only what is smaller
    wild: bool = None             # laid out by nature: no rows, no wheels, a torn edge. None: as the surface is


def pack(value, low, high):
    n = int(round(np.clip((value - low) / (high - low), 0, 1) * 65535))
    return n >> 8, n & 255


def library(folder):
    return json.loads((folder / "ground_library/materials/surfaces.json").read_text())


def look(field, month, known):
    """What is on a field at a month: a Look, its height, and whether it is wild."""
    calendar = CALENDAR.get(field.grows) if isinstance(field.grows, str) else field.grows
    wild = field.wild
    if calendar is None:
        calendar = {1: Look(field.grows)}
        wild = True if wild is None else wild
    if wild is None:
        wild = field.grows in ("pasture", "steppe")
    month = (month - 1 - field.shift) % 12 + 1
    days = sorted(calendar)
    i = max((k for k, d in enumerate(days) if d <= month), default=len(days) - 1)     # before the first day it still is as at the end of the year
    now = calendar[days[i]]
    length = (days[(i + 1) % len(days)] - days[i]) % 12 or 12
    high = now.height or (.04 if known[now.surface]["photo"] else known[now.surface]["tall"])
    if now.grow:
        high += (now.grow - high) * np.clip(((month - days[i]) % 12) / length, 0, 1)
    return replace(now, state=WILD) if wild else now, float(high), wild


SHARES = {"wheat": 22, "barley": 13, "wheat_dry": 7, "sunflower": 13, "maize": 9, "canola": 8, "beet": 8, "alfalfa": 6, "pulses": 5, "potato": 4, "cotton": 3, "black": 8, "hay": 5, "fallow_poppy": 3, "fallow_white": 3, "fallow_violet": 3, "lavender": 2, "vineyard": 4}
SOILS = ((1, 1, 1), (1.10, 1.06, 1.0), (1.22, 1.16, 1.08), (.80, .80, .82), (1.12, .97, .86), (1.32, 1.28, 1.20))


def sown(corners, angle, rng, area, not_=None, shares=SHARES):
    """A field of some farmer: a crop by the share it has of the land, sown a little earlier or later than others."""
    names, odds = list(shares), np.array(list(shares.values()), float)
    crop = not_
    while crop == not_ or (crop in ("lavender", "vineyard") and area > 26000):
        crop = str(rng.choice(names, p=odds / odds.sum()))
    return Field(corners, crop, angle=angle + rng.normal(0, .01), lines=float(rng.choice((0, 18, 21, 24, 27), p=(.3, .2, .2, .2, .1))), gauge=rng.uniform(1.75, 2.05), wheel=rng.uniform(.32, .5), lodged=float(rng.choice((0, .03, .08, .2), p=(.55, .25, .13, .07))),
                 uneven=rng.uniform(.3, .85), tint=tuple(np.exp(rng.normal(0, .05, 3)) * np.exp(rng.normal(0, .06))), worn=rng.uniform(.3, .9), soil=SOILS[rng.integers(len(SOILS))], weeds=float(rng.choice((0, .15, .4))), shift=float(np.clip(rng.normal(0, .28), -.6, .6)))


def quilt(wide, deep, turn, reach, rng, verge=1.7, shares=SHARES):
    """Fields side by side: `wide` along the lie `turn` of the land and `deep` across, every second row half a field on; within `reach` metres from the origin along x and y."""
    out, c, s = [], np.cos(turn), np.sin(turn)
    n = int(1.5 * reach / min(wide, deep)) + 1
    for j in range(-n, n):
        last = None
        for i in range(-n, n):
            v = np.concatenate([np.linspace(0, 1, 8), np.linspace(1, 0, 8)]) * (1 - 2 * verge / deep) + verge / deep + j
            u = np.repeat([i + verge / wide, i + 1 - verge / wide], 8) - .35 * (j % 2) - .03 * np.sin(v * 5)
            p = np.column_stack([u * wide * c - v * deep * s, u * wide * s + v * deep * c])
            if np.abs(p.mean(0)).max() > reach:
                continue
            out.append(sown(p, turn + (np.pi / 2 if rng.random() < .35 else 0), rng, wide * deep, last, shares))
            last = out[-1].grows
    return out


def write(models, ground, fields, west, north, size, pixels=2048, free=None):
    """free: a picture of the same square, 0 where nothing of all this grows: roads, woods, houses.
    models: the folder of the library; ground: the model that gets materials/fields; west, north: the corner of the square of `size` metres that the map shows."""
    folder, known = models / ground / "materials/fields", library(models)
    folder.mkdir(parents=True, exist_ok=True)
    assert len(fields) < MOST
    k = pixels / size
    # Whose a pixel is, how far inside its edge it lies (below 0: outside), and the same for the one that comes next: so one knows how wide the verge between them is.
    number, away, second = np.zeros((pixels, pixels), np.uint16), np.full((pixels, pixels), -1e6, np.float32), np.full((pixels, pixels), -1e6, np.float32)
    r = np.random.default_rng(3)
    tongues = sum(share * cv2.resize(r.normal(0, 1, [int(size / metres) + 2] * 2).astype(np.float32), (pixels, pixels), interpolation=cv2.INTER_CUBIC) for metres, share in ((40, .55), (15, .45), (6, .35), (3, .2)))
    for i, f in enumerate(fields, 1):
        c = np.array(f.corners, float)
        torn = f.soft if f.soft and (f.wild or f.wild is None and isinstance(f.grows, str) and f.grows not in CALENDAR) else 0
        out = 8 + int(2 * torn * k)       # pixels around it that hear of it
        at = np.column_stack([(c[:, 0] - west) * k, (north - c[:, 1]) * k])
        x0, y0 = np.clip(np.floor(at.min(0)).astype(int) - 2 * out, 0, pixels)
        x1, y1 = np.clip(np.ceil(at.max(0)).astype(int) + 2 * out, 0, pixels)
        if x1 <= x0 or y1 <= y0:
            continue
        inside = np.zeros((y1 - y0, x1 - x0), np.uint8)
        cv2.fillPoly(inside, [np.round((at - .5 - [x0, y0]) * 256).astype(np.int32)], 1, shift=8)
        rows, cols = np.nonzero(cv2.dilate(inside, np.ones([2 * out + 1] * 2, np.uint8)))
        p = np.column_stack([cols + x0 + .5, rows + y0 + .5])
        best, within = np.full(len(p), 1e9), np.zeros(len(p), bool)       # fillPoly also takes the pixels that an edge only touches
        for a, b in zip(at, np.roll(at, -1, 0)):
            t = np.clip(((p - a) @ (b - a)) / max((b - a) @ (b - a), 1e-9), 0, 1)
            best = np.minimum(best, np.linalg.norm(p - a - t[:, None] * (b - a), axis=1))
            if a[1] != b[1]:
                within ^= ((a[1] > p[:, 1]) != (b[1] > p[:, 1])) & (p[:, 0] < (b[0] - a[0]) * (p[:, 1] - a[1]) / (b[1] - a[1]) + a[0])
        best = np.where(within, best, -best) / k
        rows, cols = rows + y0, cols + x0
        if torn:     # tongues and islands, so that one passes over into the other
            best = best + torn * tongues[rows, cols]
            within = best > 0
        was, then = away[rows, cols], second[rows, cols]
        take = within | (was < best)       # the verge belongs to the nearest; of two that lie on each other the later one is on top
        second[rows, cols] = np.where(take, np.maximum(then, np.where(was > 0, -best, was)), np.maximum(then, best))
        away[rows, cols] = np.where(take, best, np.where(was > 0, np.minimum(was, -best), was))
        number[rows[take], cols[take]] = i
    number[away < -2.5 / k] = 0
    if free is not None:
        free = cv2.resize(np.asarray(free, np.uint8), (pixels, pixels), interpolation=cv2.INTER_NEAREST)
        number[free == 0] = 0
    # Where nothing grows the edge is not that of the corners.
    outside, inside = ((cv2.distanceTransform(m.astype(np.uint8), cv2.DIST_L2, 5) - .5) / k for m in (number == 0, number > 0))
    away = np.where(number == 0, outside, np.where(inside < away - 2.5 / k, inside, away))
    gap = np.clip(np.round(-(away + second) * 10), 0, 63).astype(np.uint16) * (number > 0) * (second > -1e5)
    return _save(folder, fields, known, number, away, gap)


def paint(models, ground, kinds, which, west, north, size):
    """Untouched land. which: an image, north up, with the number of what lies there: 1 the first of `kinds`, 0 only the images of the ground itself (cliffs, where a picture from
    above would be drawn out). Its colours are those of the photo of the ground, and the surfaces give them grain and shape: fields with drawn=True."""
    folder, known = models / ground / "materials/fields", library(models)
    folder.mkdir(parents=True, exist_ok=True)
    which, k = np.asarray(which, np.uint16), len(which) / size
    inside, top = np.zeros(which.shape, np.float32), which.max()
    assert top <= len(kinds) < MOST
    for i in range(top + 1):
        mine = which == i
        if mine.any():
            inside[mine] = (cv2.distanceTransform(mine.astype(np.uint8), cv2.DIST_L2, 5)[mine] - .5) / k
    square = [(west, north), (west + size, north), (west + size, north - size), (west, north - size)]
    return _save(folder, [replace(f, corners=square) for f in kinds], known, which, inside, np.zeros(which.shape, np.uint16))


def _save(folder, fields, known, number, away, gap):
    names = ["soil_seedbed", "straw"]        # the shader takes these two by their place
    layer = lambda name: names.index(name) if name in names else names.append(name) or len(names) - 1
    data = np.zeros((8 * STEPS, MOST, 4), np.uint8)  # red, green, blue, alpha
    byte = lambda v: int(np.clip(round(v), 0, 255))
    for i, f in enumerate(fields, 1):
        m, angle = np.array(f.corners, float).mean(0), f.angle
        if f.centre is not None:
            angle = np.arctan2(*(m - f.centre)[::-1])
            m = np.array(f.centre, float)
        for step in range(STEPS):
            now, high, wild = look(f, 1.25 + step / 2, known)
            s = known[now.surface]
            ripe = now.state == STANDING and now.surface in ("wheat_green", "wheat_turning", "wheat_ripe", "barley_green", "barley_ripe")
            lines = f.lines if now.state == STANDING and now.surface not in ("vineyard", "vineyard_bare", "lavender", "pasture", "weeds", "fallow_violet") and not now.surface.startswith("meadow") and high < 1.3 else f.lines if now.surface == "track" else 0
            tint = np.array(now.tint) * f.tint * SHADE.get(now.surface, (1, 1, 1)) * (f.soil if now.state in (BARE, RIDGES) else 1)
            rows = data[8 * step:8 * step + 8, i]
            rows[0] = (*pack(m[0], -8192, 8192), *pack(m[1], -8192, 8192))
            rows[1] = (*pack(angle % (2 * np.pi), 0, 2 * np.pi), byte(min(high, 5.1) * 50), now.state)
            rows[2] = (layer(now.surface), byte(lines * 5), byte(f.gauge * 50), byte(f.wheel * 200))
            rows[3] = (*(byte(v * 100) for v in tint), byte(f.lodged * ripe * 255))
            rows[4] = (*(byte(v * 100) for v in f.soil), byte(f.uneven * 255))
            rows[5] = (byte(f.worn * 255), byte(max(now.weeds, f.weeds * (now.state == STUBBLE)) * 255), byte(4 / s["row"] if s["row"] else 0), byte(s["gap"] * 255))
            rows[6] = (byte(s["size"] * 2), byte(f.soft * 5), byte(s["wind"] * 255), layer(s["detail"]) if s["detail"] else 0)
            turf = 1 if now.surface == "soil_cracked" else .5 if now.surface in GRASSY else 0
            rows[7] = (byte(POOLS.get(now.surface, 0) * 255), 32 * (now.straw + 2 * (f.round and now.state == STANDING) + 4 * (f.centre is not None)) + 16 * (f.drawn and now.surface not in OWN), byte(PROUD.get(now.surface, .35 if high > .3 else .1) * 255), byte(turf * 255))
    d = np.round((np.clip(away, -4, FAR - 4) + 4) / FAR * 65535 / 8).astype(np.uint16) * 8      # 2 cm are fine enough, and the file is small
    cv2.imwrite(str(folder / "map.png"), np.dstack([d & 255, d >> 8, number & 255, 255 - (number >> 8) - 4 * gap]).astype(np.uint8))
    cv2.imwrite(str(folder / "data.png"), data[..., [2, 1, 0, 3]])
    (folder / "pictures.txt").write_text("".join(f"../../../ground_library/materials/{n}\n" for n in names))
    return names

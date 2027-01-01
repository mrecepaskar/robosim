#!/usr/bin/env python3
"""The library of grounds: what fields, meadows, steppes, soils, stones and rocks look like from above.
Most are grown and laid plant by plant and clod by clod (crops.py); some are photographs of real ground from above (polyhaven.com, CC0).
Writes assets/models/ground_library: for each a colour, a height and a shape image, and surfaces.json with their measures.
usage: surfaces.py [NAME...]"""
import json
import sys
from dataclasses import dataclass
from multiprocessing import Pool

import numpy as np

from crops import DEAD, LEAF, SOIL, STEM, STRAW, Crop, Piece, bare, cereal, closed, heap, pictures, save, soil, straw, stubble, waves, write

SIZE, PIXELS = 4.0, 2048
A = np.array
SURFACES = {}


@dataclass
class Surface:
    make: object
    title: str
    size: float = SIZE     # m of ground that a picture shows
    row: float = 0         # m between the rows, 0: none
    gap: float = 0         # share of a row that stays bare
    wind: float = 0        # how much waves run through it in the wind, 0..1
    detail: str = ""       # a finer surface that is seen in it from near


def surface(name, title, **more):
    def keep(make):
        SURFACES[name] = Surface(make, title, **more)
        return make
    return keep


def shades(rng, many, spread=.16):
    return np.exp(rng.normal(0, spread, (many, 1)))


def rows(rng, row, along, shake=.03, size=SIZE):
    """Plants in drilled rows: x, y."""
    lines, each = round(size / row), round(size / along)
    y, x = np.meshgrid((np.arange(lines) + .5) * row, (np.arange(each) + .5) * along, indexing="ij")
    x = x + rng.uniform(0, along, (lines, 1))
    out = np.column_stack([x.ravel(), y.ravel()])
    return out + rng.normal(0, shake, out.shape)


def loose(rng, many, size=SIZE):
    return rng.uniform(0, size, (int(many), 2))


def patchy(rng, many, scale, above, size=SIZE, field=None):
    """Points that gather in patches: most where the field is above `above`, some everywhere."""
    f = waves(256, size, scale, rng) if field is None else field
    p = loose(rng, many * 4, size)
    keep = rng.random(len(p)) < 1 / (1 + np.exp(-3 * (f[(p[:, 1] / size * 256).astype(int) % 256, (p[:, 0] / size * 256).astype(int) % 256] - above)))
    return p[keep][:int(many)]


def at(p, z=0.0):
    return np.column_stack([p, np.broadcast_to(z, len(p))]).astype(np.float32)


# ---- soils ----

def stones(piece, rng, many, low, high, colour, field=None, scale=.6, above=-9):
    p = patchy(rng, many, scale, above, piece.size, field) if above > -9 else loose(rng, many, piece.size)
    r = low * (high / low) ** (rng.random(len(p)) ** 2.2)
    c = np.asarray(colour) * shades(rng, len(p), .25) * (1 + rng.normal(0, .05, (len(p), 3)))
    piece.discs(at(p, -.15 * r), r, c, turn=rng.uniform(0, 6.28, len(p)), dome=.65, rough=.055, squeeze=rng.uniform(.55, 1, len(p)))


def relief(piece, high, colour):
    """Ground of the heights `high`, with the colours of its spots."""
    n = piece.n
    slope = np.gradient(np.pad(high, 1, "wrap"), piece.size / n)
    normal = np.stack([-slope[1][1:-1, 1:-1], -slope[0][1:-1, 1:-1], np.ones_like(high)], -1)
    normal /= np.linalg.norm(normal, axis=-1, keepdims=True)
    piece.z, piece.normal, piece.colour = (high - high.min()).ravel().astype(np.float32), normal.reshape(-1, 3).astype(np.float32), colour.reshape(-1, 3).astype(np.float32)


def clods(n, size, rng, scales, sharp=2.0):
    """Lumps of several sizes that lie on each other; each keeps edges, as broken earth does."""
    out = np.zeros((n, n), np.float32)
    for scale, high in scales:
        a, b = waves(n, size, scale, rng), waves(n, size, scale, rng)
        out += high * (np.clip(1 - np.abs(a) * sharp * .5, -1, 1) * .5 + .5 * np.tanh(b * sharp))
    return out


@surface("soil_seedbed", "Fine soil, harrowed and rolled for the seed", row=.125)
def seedbed():
    p = bare(row=.125, clods=.016, seed=5)
    stones(p, np.random.default_rng(5), 900, .006, .022, SOIL * 1.5)
    return p


@surface("soil_harrowed", "Soil after the cultivator: clods in shallow stripes", row=.25)
def harrowed():
    rng, p = np.random.default_rng(11), Piece(SIZE, PIXELS)
    y = (np.arange(PIXELS) + .5) / PIXELS * SIZE
    high = clods(PIXELS, SIZE, rng, ((.11, .020), (.045, .014), (.018, .007))) + (.022 * np.cos(2 * np.pi * y / .25))[:, None]
    relief(p, high, SOIL * (1 + 2.6 * (high - high.mean()) / .03 * .10 + .08 * waves(PIXELS, SIZE, .02, rng))[..., None])
    stones(p, rng, 500, .008, .03, SOIL * 1.7)
    return p


@surface("soil_ploughed", "Ploughed land: furrow slices, open and rough", row=1 / 3)
def ploughed():
    rng, p = np.random.default_rng(12), Piece(SIZE, PIXELS)
    y, x = np.mgrid[0:PIXELS, 0:PIXELS] / PIXELS * SIZE
    v = y / (1 / 3) + .16 * waves(PIXELS, SIZE, .35, rng) + .07 * waves(PIXELS, SIZE, .10, rng)
    slice_ = v - np.floor(v)
    high = .15 * np.where(slice_ < .72, slice_ / .72, (1 - slice_) / .28) ** .8       # each slice lies on the one before
    broken = clods(PIXELS, SIZE, rng, ((.16, .05), (.07, .034), (.03, .018), (.012, .006)))
    high = high * (1 + .25 * waves(PIXELS, SIZE, .30, rng)) + broken
    fresh = np.clip(.5 + .5 * waves(PIXELS, SIZE, .12, rng), 0, 1)       # the cut side shines dark, crumbs dry pale
    colour = SOIL * (.72 + .42 * fresh + 1.1 * (high - high.mean()))[..., None]
    relief(p, high, np.maximum(colour, .01))
    straw(p, rng, 500, .14, .10, .3)
    return p


@surface("soil_cracked", "Clay that dried out: plates with open cracks")
def cracked(colour=(.33, .265, .19), cell=.17, seed=13):
    from scipy.spatial import cKDTree
    rng, p, n = np.random.default_rng(seed), Piece(SIZE, PIXELS), PIXELS
    seeds = loose(rng, (SIZE / cell) ** 2)
    y, x = np.mgrid[0:n, 0:n] / n * SIZE
    x, y = x + .012 * waves(n, SIZE, .05, rng) + .006 * waves(n, SIZE, .012, rng), y + .012 * waves(n, SIZE, .05, rng) + .006 * waves(n, SIZE, .012, rng)
    d, i = cKDTree(seeds, boxsize=SIZE).query(np.column_stack([x.ravel(), y.ravel()]) % SIZE, 2, workers=4)
    away = ((d[:, 1] - d[:, 0]) / 2).reshape(n, n)
    wide = .0045 * np.clip(1 + .3 * waves(n, SIZE, .3, rng), .5, 1.6)
    crack = np.clip((away - wide) / .004, 0, 1)
    plate = rng.normal(0, 1, len(seeds))[i[:, 0]].reshape(n, n)
    high = .030 * crack + .010 * np.exp(-(away / .02) ** 2) * crack + .002 * waves(n, SIZE, .03, rng) + .003 * plate      # the rims curl up
    relief(p, high, A(colour) * ((.16 + .84 * crack) * (1 + .07 * plate + .05 * waves(n, SIZE, .015, rng)))[..., None])
    return p


@surface("salt_crust", "Salt lake in summer: white plates with raised seams")
def salt():
    from scipy.spatial import cKDTree
    rng, p, n = np.random.default_rng(14), Piece(SIZE, PIXELS), PIXELS
    seeds = loose(rng, 34)
    y, x = np.mgrid[0:n, 0:n] / n * SIZE
    x, y = x + .05 * waves(n, SIZE, .12, rng), y + .05 * waves(n, SIZE, .12, rng)
    d, _ = cKDTree(seeds, boxsize=SIZE).query(np.column_stack([x.ravel(), y.ravel()]) % SIZE, 2, workers=4)
    seam = np.exp(-(((d[:, 1] - d[:, 0]) / 2).reshape(n, n) / .018) ** 2)
    high = .035 * seam * (1 + .4 * waves(n, SIZE, .05, rng)) + .003 * waves(n, SIZE, .02, rng)
    relief(p, high, A([.66, .655, .63]) * (1 + .05 * waves(n, SIZE, .3, rng) - .16 * seam * np.clip(waves(n, SIZE, .04, rng), 0, 2))[..., None])
    return p


@surface("gravel", "Gravel of a dry stream: round stones on sand")
def gravel():
    rng, p, n = np.random.default_rng(15), Piece(SIZE, PIXELS), PIXELS
    relief(p, .002 * waves(n, SIZE, .06, rng), A([.27, .235, .185]) * (1 + .1 * waves(n, SIZE, .02, rng))[..., None])
    for many, low, high, c in ((60000, .007, .02, (.24, .22, .195)), (16000, .018, .05, (.25, .24, .22)), (1100, .05, .13, (.30, .29, .27))):
        stones(p, rng, many, low, high, c)
    return p


def trodden(seed, colour, chaff):
    rng, p, n = np.random.default_rng(seed), Piece(SIZE, PIXELS), PIXELS
    high = .004 * waves(n, SIZE, .22, rng) + .002 * waves(n, SIZE, .05, rng) + .0008 * waves(n, SIZE, .012, rng)
    relief(p, high, A(colour) * (1 + .09 * waves(n, SIZE, .35, rng) + .05 * waves(n, SIZE, .05, rng) + .05 * waves(n, SIZE, .010, rng))[..., None])
    stones(p, rng, 9000, .003, .010, A(colour) * 1.2), stones(p, rng, 1300, .008, .028, (.40, .36, .30))
    straw(p, rng, chaff, .10, .012, .3)
    return p


surface("yard", "Trodden earth of a farmyard")(lambda: trodden(16, (.205, .162, .108), 700))
surface("track", "Lanes of a farm track, pale with dust")(lambda: trodden(17, (.245, .200, .140), 60))


@surface("asphalt", "Country road: worn asphalt, its left half from the edge to the middle", size=8.0, row=4)
def asphalt():
    """Rows of the image run from the edge (0 m) to the middle of the road; both halves use it."""
    n, size = PIXELS, 8.0
    rng, p = np.random.default_rng(19), Piece(size, n)
    y = np.broadcast_to(((np.arange(n) + .5) / n * size)[:, None], (n, n))
    near = lambda at_, wide: np.exp(-((y - at_) / wide) ** 2)
    lanes = near(.95, .42) + near(2.55, .42)       # where the wheels run it is polished and pale, between them oil darkens it
    tone = .158 + .022 * lanes - .020 * near(1.75, .35) + .012 * waves(n, size, 1.3, rng) + .010 * waves(n, size, .25, rng) + .012 * waves(n, size, .012, rng)
    colour = tone[..., None] * A([1.04, 1.0, .93])
    dust = np.clip(1.1 - y / .5 + .5 * waves(n, size, .3, rng), 0, 1)[..., None] * .75      # earth creeps in from the side
    colour = colour * (1 - dust) + A([.27, .22, .155]) * (1 + .1 * waves(n, size, .03, rng))[..., None] * dust
    crack = np.minimum(np.abs(waves(n, size, 1.1, rng)), np.abs(waves(n, size, .7, rng) + .6))
    colour = colour * (1 - .5 * np.clip(1 - crack / .012, 0, 1))[..., None]
    paint = np.clip((.07 - np.abs(y - .56)) * 60, 0, 1) * np.clip(.75 + .9 * waves(n, size, .05, rng) + .5 * waves(n, size, .6, rng), 0, 1)
    colour = colour * (1 - .8 * paint[..., None]) + A([.56, .55, .52]) * .8 * paint[..., None]
    relief(p, .0016 * waves(n, size, .010, rng) + .002 * waves(n, size, .3, rng), colour)
    return p


# ---- cereals and what they leave ----

for name, title, crop, wind in (("cereal_sprout", "Cereal two weeks after sowing: thin green lines", Crop("wheat", 12, .9), 0), ("cereal_tillers", "Winter cereal in early spring", Crop("wheat", 26, .9, seed=2), 0),
                                ("cereal_stems", "Wheat in April, knee-high", Crop("wheat", 36, .85, seed=3), .5), ("wheat_green", "Wheat in ear", Crop("wheat", 65, .85, seed=4), .7),
                                ("wheat_turning", "Wheat that turns yellow", Crop("wheat", 84, .85, seed=5), .55), ("wheat_ripe", "Ripe wheat", Crop("wheat", 92, .82, seed=6), .4),
                                ("barley_green", "Barley in ear, silky with awns", Crop("barley", 59, .95, seed=7), 1), ("barley_ripe", "Ripe barley", Crop("barley", 92, .9, seed=8), .6),
                                ("cereal_poor", "Wheat of a drought: short, thin and pale", Crop("wheat", 88, .42, 230, green=.3, seed=9), .3)):
    SURFACES[name] = Surface(lambda crop=crop: cereal(crop), title, row=crop.row, wind=wind)
surface("stubble", "Stubble with chaff", row=.125)(stubble)
surface("straw", "Straw in a swath")(heap)


@surface("stubble_burnt", "Stubble that was burnt", row=.125)
def burnt():
    p = stubble(seed=31, chaff=120, weeds=0)
    rng = np.random.default_rng(31)
    ash = np.clip(.55 + .5 * waves(p.n, SIZE, .25, rng) + .3 * waves(p.n, SIZE, .05, rng), 0, 1).ravel()[:, None]
    p.colour = (p.colour * (1 - ash) + A([.028, .026, .025]) * ash + .05 * (ash > .97)).astype(np.float32)
    return p


# ---- crops in wide rows ----

def leafy(piece, rng, p, tall, leaves, long, wide, colour, start=.35, spread_=(.5, 1.25), bend=(.4, 1.0), old=.05, reach=0.0, dead=DEAD):
    """Plants with broad leaves around a stem. reach: how far branches carry the leaves away from it."""
    n = len(p)
    size = np.exp(rng.normal(0, .13, n))
    for k in range(leaves):
        share = start + (1 - start) * (k + rng.uniform(0, 1, n)) / leaves
        turn = 2.4 * k + rng.uniform(0, 6.28, n)
        go = reach * size * rng.uniform(.1, 1, n)
        base = np.column_stack([p[:, 0] + go * np.cos(turn), p[:, 1] + go * np.sin(turn), tall * size * share])
        c = np.asarray(colour) * shades(rng, n, .15) * (.86 + .28 * share[:, None])
        gone = (rng.random(n) < old * (1.6 - share))[:, None]
        piece.blades(base.astype(np.float32), turn + rng.normal(0, .5, n), rng.uniform(*spread_, n), rng.uniform(*bend, n), long * size * rng.uniform(.65, 1.15, n), wide * size * rng.uniform(.7, 1.1, n), np.where(gone, dead, c), oval=True, fold=.28)


def floor(seed, row=.25, clod=.02, stony=300):
    rng, p = np.random.default_rng(seed), Piece(SIZE, PIXELS)
    soil(p, rng, row, clod)
    p.z *= .3 if clod >= .02 else .12
    stones(p, rng, stony, .006, .025, SOIL * 1.6)
    return rng, p


MAIZE = A([.052, .105, .022])


def maize(stage, seed=41):
    """0 young, 1 with tassels, 2 dry."""
    rng, p = floor(seed)
    at_ = rows(rng, 2 / 3, .18)
    n = len(at_)
    tall = (.45, 2.35, 2.2)[stage] * np.exp(rng.normal(0, .06, n))
    c = MAIZE if stage < 2 else A([.42, .31, .16])
    p.blades(at(at_), rng.uniform(0, 6.28, n), np.abs(rng.normal(.03, .03, n)), np.zeros(n), tall, np.full(n, .02), (STEM if stage < 2 else STRAW * .9) * shades(rng, n), .1, fold=0)
    turn = rng.choice([0, np.pi], n) + rng.normal(np.pi / 2, .85, n)     # leaves stand to two sides, mostly into the gap between the rows
    for k in range((6, 12, 9)[stage]):
        share = (k + 1) / (7, 12.5, 11)[stage]
        long = (.50, .82, .62)[stage] * (.6 + .8 * np.sin(np.pi * min(share, .95)) ** .6) * rng.uniform(.8, 1.15, n)
        base = np.column_stack([at_, tall * share * .92])
        p.blades(base.astype(np.float32), turn + np.pi * (k % 2) + rng.normal(0, .25, n), rng.uniform(.35, .7, n), rng.uniform(.9, 1.9, n) * (1 if stage < 2 else 1.25), long, (.055, .085, .055)[stage] * rng.uniform(.8, 1.1, n), c * shades(rng, n, .14), .7,
                 tip=np.full(n, .04 if stage < 2 else .3), fold=.4)
    if stage:
        for k in range(9):
            p.blades(np.column_stack([at_, tall * .97]).astype(np.float32), rng.uniform(0, 6.28, n), rng.uniform(.1, .7, n), np.full(n, .4), np.full(n, .24), np.full(n, .007), (A([.38, .31, .12]) if stage == 1 else DEAD) * shades(rng, n), .3, fold=0)
    return p


surface("maize_young", "Maize, knee-high, in rows", row=2 / 3, gap=.35, wind=.1)(lambda: maize(0))
surface("maize", "Maize with tassels, higher than a man", row=2 / 3, wind=.25)(lambda: maize(1))
surface("maize_dry", "Ripe maize, dry", row=2 / 3, wind=.15)(lambda: maize(2))

SUNLEAF = A([.075, .125, .032])


def sunflower(stage, seed=42):
    """0 young, 1 in flower, 2 dry with hanging heads."""
    rng, p = floor(seed)
    at_ = rows(rng, .8, .25, .035)
    n = len(at_)
    tall = (.40, 1.55, 1.35)[stage] * np.exp(rng.normal(0, .07, n))
    if stage < 2:
        leafy(p, rng, at_, tall.mean(), (9, 24)[stage], (.16, .30)[stage], (.12, .23)[stage], SUNLEAF, .2, (.7, 1.4), (.2, .9), .02, (.05, .17)[stage])
    else:
        p.blades(at(at_), rng.uniform(0, 6.28, n), np.abs(rng.normal(.06, .05, n)), np.zeros(n), tall, np.full(n, .03), A([.26, .19, .11]) * shades(rng, n), .1, fold=0)
        leafy(p, rng, at_, 1.2, 8, .16, .09, A([.17, .115, .06]), .1, (1.3, 2.4), (.6, 1.3), 0, .03)
    if stage:
        # Heads look east as long as they flower, and hang when they ripen.
        turn, tilt = rng.normal(0, .35, n), np.clip(rng.normal(.95 if stage == 1 else 2.2, .22, n), .3, 2.7)
        head = at(at_, tall + .05) + np.column_stack([.10 * np.cos(turn), .10 * np.sin(turn), np.zeros(n)]).astype(np.float32)
        r = rng.uniform(.12, .17, n) if stage == 1 else rng.uniform(.085, .12, n)
        if stage == 1:
            p.discs(head, r, A([.76, .47, .018]) * shades(rng, n, .08), tilt, turn, A([.085, .048, .018]), .50, 17)
        else:
            p.discs(head, r, A([.23, .165, .085]) * shades(rng, n, .2), tilt, turn, A([.045, .036, .028]), .8, 13, dome=.25)
    return p


surface("sunflower_young", "Sunflowers, knee-high", row=.8, gap=.35)(lambda: sunflower(0))
surface("sunflower", "Sunflowers in flower, all looking one way", row=.8, wind=.15)(lambda: sunflower(1))
surface("sunflower_dry", "Ripe sunflowers with hanging heads", row=.8, wind=.05)(lambda: sunflower(2))


def canola(stage, seed=43):
    """0 rosettes, 1 in flower, 2 pods."""
    rng, p = floor(seed)
    at_ = rows(rng, .25, .10, .03)
    n = len(at_)
    if stage == 0:
        leafy(p, rng, at_, .16, 8, .17, .075, A([.060, .118, .050]), .1, (.8, 1.45), (.2, .6), .06)
        return p
    leafy(p, rng, at_, .95, 9, .14, .05, A([.070, .122, .045]), .3, (.4, 1.2), (.3, .9), .02, .08)
    many = n * 9
    top = np.repeat(at_, 9, 0) + rng.normal(0, .085, (many, 2))
    high = rng.normal(1.22, .09, many)
    if stage == 1:
        p.blades(at(top, high - .30), rng.uniform(0, 6.28, many), np.abs(rng.normal(.1, .1, many)), np.zeros(many), np.full(many, .3), np.full(many, .004), STEM * shades(rng, many), .1, fold=0)
        for k in range(11):       # a raceme: buds in the middle, open flowers around it
            turn, out = rng.uniform(0, 6.28, many), rng.uniform(.004, .036, many)
            c = at(top, high + .02 - 1.8 * out + rng.normal(0, .012, many)) + np.column_stack([out * np.cos(turn), out * np.sin(turn), 0 * out]).astype(np.float32)
            p.discs(c, rng.uniform(.007, .0105, many), A([.74, .575, .016]) * shades(rng, many, .10), rng.uniform(0, .9, many), turn, lobes=4)
    else:
        for k in range(14):
            p.blades(at(top, high - .02 * k), rng.uniform(0, 6.28, many), rng.uniform(.5, 1.1, many), np.full(many, -.3), np.full(many, .065), np.full(many, .005), A([.33, .285, .11]) * shades(rng, many, .2), .3, fold=0)
    return p


surface("canola_young", "Canola as rosettes in autumn and winter", row=.25)(lambda: canola(0))
surface("canola", "Canola in flower", row=.25, wind=.5)(lambda: canola(1))
surface("canola_pods", "Canola with ripe pods", row=.25, wind=.3)(lambda: canola(2))


@surface("beet", "Sugar beet, closed", row=.5, wind=.05)
def beet():
    rng, p = floor(44)
    at_ = rows(rng, .5, .20, .02)
    leafy(p, rng, at_, .20, 19, .37, .17, A([.052, .115, .026]), .05, (.25, 1.25), (.3, .9), .03, .02)
    return p


@surface("beet_young", "Rows of young beet on open soil", row=.5, gap=.6)
def beet_young():
    rng, p = floor(45)
    leafy(p, rng, rows(rng, .5, .20, .02), .06, 8, .13, .065, A([.062, .130, .030]), .05, (.4, 1.3), (.3, .8), .02, .01)
    return p


@surface("potato", "Potatoes in bloom on their ridges", row=.8, gap=.12, wind=.05)
def potato():
    rng, p = floor(46, .8, .03)
    at_ = rows(rng, .8, .30, .04)
    leafy(p, rng, at_, .50, 60, .10, .05, A([.050, .095, .026]), .1, (.4, 1.4), (.2, .9), .04, .26)
    f = np.repeat(at_, 5, 0) + rng.normal(0, .14, (len(at_) * 5, 2))
    f = f[rng.random(len(f)) < .5]
    p.discs(at(f, .53), rng.uniform(.012, .018, len(f)), A([.72, .68, .75]) * shades(rng, len(f), .1), rng.uniform(0, .7, len(f)), rng.uniform(0, 6.28, len(f)), A([.6, .4, .03]), .3, 5)
    return p


def cotton(ripe):
    rng, p = floor(47)
    at_ = rows(rng, .8, .16, .03)
    leafy(p, rng, at_, .85, 16 if ripe else 44, .11, .10, A([.10, .10, .045]) if ripe else A([.055, .110, .030]), .2, (.5, 1.4), (.2, .8), .55 if ripe else .02, .22)
    if ripe:
        b = np.repeat(at_, 11, 0) + rng.normal(0, .115, (len(at_) * 11, 2))
        p.discs(at(b, rng.uniform(.45, .92, len(b))), rng.uniform(.022, .034, len(b)), A([.80, .78, .72]) * shades(rng, len(b), .06), turn=rng.uniform(0, 6.28, len(b)), lobes=4, dome=.7, rough=.06)
    return p


surface("cotton_green", "Cotton in leaf", row=.8, gap=.12, wind=.05)(lambda: cotton(False))
surface("cotton", "Cotton ready to pick: white bolls", row=.8, gap=.15)(lambda: cotton(True))


@surface("pulses", "Chickpeas or lentils: low, fine-leaved, soil between", row=.25, wind=.05)
def pulses():
    rng, p = floor(48, stony=900)
    leafy(p, rng, rows(rng, .25, .09, .025), .28, 60, .022, .011, A([.085, .135, .050]), .1, (.3, 1.5), (0, .5), .05, .085)
    return p


@surface("alfalfa", "Alfalfa before a cut, with violet heads", wind=.35)
def alfalfa():
    rng, p = floor(49)
    at_ = loose(rng, 340 * 16)
    leafy(p, rng, at_, .52, 20, .030, .015, A([.055, .115, .028]), .35, (.3, 1.5), (0, .5), .02, .055)
    f = patchy(rng, 1500, .5, .4)
    p.discs(at(f, .56), rng.uniform(.008, .013, len(f)), A([.24, .13, .38]) * shades(rng, len(f)), turn=rng.uniform(0, 6, len(f)), dome=1.0, rough=.08)
    return p


@surface("lavender", "Lavender in flower, cushion beside cushion", row=4 / 3, gap=.42, wind=.15)
def lavender():
    rng, p = floor(50, stony=2500)
    at_ = rows(rng, 4 / 3, .5, .04)
    for x, y in at_:
        m = 650
        a, r = rng.uniform(0, 6.28, m), .34 * np.sqrt(rng.random(m)) * rng.uniform(.85, 1.1)
        base = np.column_stack([x + .35 * r * np.cos(a), y + .35 * r * np.sin(a), np.full(m, .10)])
        lean = 1.9 * r + rng.normal(0, .06, m)
        long = rng.uniform(.42, .56, m)
        p.blades(base.astype(np.float32), a, lean, np.full(m, .1), long, np.full(m, .006), A([.13, .16, .085]) * shades(rng, m), .1, fold=0)
        tip = base + np.column_stack([np.sin(lean) * np.cos(a), np.sin(lean) * np.sin(a), np.cos(lean)]) * long[:, None]
        p.blades(tip.astype(np.float32), a, lean, np.full(m, .1), np.full(m, .065), np.full(m, .013), A([.175, .115, .36]) * shades(rng, m, .2), .5, fold=0)
    return p


def vineyard(green, seed=51):
    rng, p = floor(seed, stony=1600)
    grass(p, rng, 5200, .07, A([.085, .12, .036]) if green else A([.13, .125, .05]), .004, field=None, above=.35)
    n = 5200 if green else 1500
    x, y = rng.uniform(0, 4, n), (rng.integers(2, size=n) + .5) * 2 + rng.normal(0, .17 if green else .09, n)
    if green:
        z = .55 + 1.05 * rng.random(n) ** .7
        turn = rng.uniform(0, 6.28, n)
        p.blades(np.column_stack([x, y, z]).astype(np.float32), turn, rng.uniform(.7, 1.7, n), rng.uniform(.1, .7, n), rng.uniform(.10, .16, n), rng.uniform(.10, .15, n), A([.066, .118, .028]) * shades(rng, n, .2) * (.8 + .35 * (z[:, None] - .5)), oval=True, fold=.25)
    else:
        p.blades(np.column_stack([x, y, rng.uniform(.5, .9, n)]).astype(np.float32), rng.uniform(0, 6.28, n), rng.uniform(.1, 1.2, n), rng.uniform(-.3, .5, n), rng.uniform(.3, .7, n), np.full(n, .009), A([.17, .115, .07]) * shades(rng, n), .2, fold=0)
    p.discs(at(np.column_stack([np.arange(.5, 4, 1).repeat(2), np.tile([1.0, 3.0], 4)]), 1.5), np.full(8, .035), np.tile(A([.32, .29, .25]), (8, 1)))      # posts
    return p


# ---- meadows and steppes ----

def grass(piece, rng, many, tall, colour, wide=.0035, scale=.4, field=None, above=-9, dry=0.0, lean=(.1, .8)):
    """Blades of grass; dry: the share of dead ones."""
    p = patchy(rng, many, scale, above, piece.size, field) if above > -9 else loose(rng, many, piece.size)
    n = len(p)
    spot = waves(256, piece.size, .35, rng)[(p[:, 1] / piece.size * 256).astype(int) % 256, (p[:, 0] / piece.size * 256).astype(int) % 256]
    c = np.asarray(colour) * shades(rng, n, .2) * (1 + .12 * spot[:, None]) * [1, 1, 1]
    c = np.where((rng.random(n) < dry + .10 * dry * spot)[:, None], STRAW * .75 * shades(rng, n), c)
    way = 1.2 * spot + rng.normal(0, 1.1, n) + 6.28 * (rng.random(n) < .35) * rng.random(n)
    piece.blades(at(p), way, rng.uniform(*lean, n), rng.uniform(.3, 1.3, n), tall * rng.uniform(.5, 1.25, n) * (1 + .18 * spot), np.full(n, wide) * rng.uniform(.7, 1.4, n), c, .7, tip=np.full(n, .06 + .2 * dry), fold=.2)


FLOWERS = {"daisy": ((.80, .80, .78), (.70, .45, .02), 12), "poppy": ((.62, .030, .012), (.02, .015, .015), 4), "buttercup": ((.78, .58, .02), (.62, .48, .03), 5),
           "cornflower": ((.08, .12, .55), (.10, .05, .30), 9), "clover": ((.55, .26, .36), None, 0), "vetch": ((.19, .065, .36), None, 0), "yarrow": ((.70, .69, .62), None, 0), "chamomile": ((.80, .79, .74), (.62, .45, .03), 11)}


def blossoms(piece, rng, kind, many, high, radius, scale=.6, above=.2):
    c, middle, lobes = FLOWERS[kind]
    p = patchy(rng, many, scale, above, piece.size)
    n = len(p)
    piece.discs(at(p, high * rng.uniform(.8, 1.1, n)), radius * rng.uniform(.75, 1.2, n), A(c) * shades(rng, n, .1), rng.uniform(0, .8, n), rng.uniform(0, 6.28, n), None if middle is None else A(middle), .34, lobes, dome=0 if lobes else .8)


TURF = A([.070, .118, .030])


@surface("pasture", "Grazed pasture: short turf with herbs and molehills", wind=.02)
def pasture():
    rng, p = floor(61, clod=.012)
    grass(p, rng, 150000, .055, TURF, .003, dry=.12, lean=(.3, 1.3))
    leafy(p, rng, patchy(rng, 1500, .5, .3), .03, 7, .055, .03, A([.060, .112, .032]), .1, (1.0, 1.5), (.1, .4), .03)
    blossoms(p, rng, "daisy", 500, .06, .009, .5, .6), blossoms(p, rng, "clover", 260, .07, .010, .5, .5)
    return p


@surface("meadow", "Meadow before the cut, tall grass", wind=.8)
def meadow():
    rng, p = floor(62, clod=.012)
    grass(p, rng, 80000, .25, TURF * .9, .004)
    grass(p, rng, 42000, .50, TURF * [1.15, 1.06, 1.1], .0035, dry=.14, lean=(.05, .5))
    return p


def flowery(kinds, seed, base=TURF, tall=.30):
    rng, p = floor(seed, clod=.012)
    grass(p, rng, 95000, tall, base, .0038, dry=.08)
    leafy(p, rng, patchy(rng, 1800, .5, .1), .16, 9, .07, .022, A([.062, .112, .036]), .2, (.4, 1.4), (.1, .7), .02, .04)
    for kind, many, radius, above in kinds:
        blossoms(p, rng, kind, many, tall * 1.02, radius, .34, above)
    return p


surface("meadow_flowers", "Meadow in flower: buttercups, daisies, clover", wind=.5, detail="meadow")(lambda: flowery((("buttercup", 2600, .011, .2), ("daisy", 1500, .019, .6), ("clover", 1100, .013, .5), ("vetch", 700, .011, .9)), 63))
surface("meadow_poppies", "Fallow land red with poppies", wind=.45, detail="weeds")(lambda: flowery((("poppy", 2300, .032, .25), ("chamomile", 1300, .013, .5), ("cornflower", 450, .016, .8)), 64, TURF * [1.05, 1, 1], .32))
surface("meadow_chamomile", "Fallow land white with chamomile", wind=.4, detail="weeds")(lambda: flowery((("chamomile", 7500, .013, -.1), ("poppy", 220, .03, .9), ("yarrow", 500, .012, .8)), 65, TURF * [1, 1, 1.15], .28))
surface("fallow_violet", "Fallow land violet with vetch and larkspur", wind=.4, detail="weeds")(lambda: flowery((("vetch", 8500, .012, -.45), ("buttercup", 500, .010, .8)), 66, TURF * [1.05, .98, 1.1], .3))


@surface("weeds", "Land left alone: thistles, dry stalks, bare spots", wind=.3)
def weeds():
    rng, p = floor(67, stony=1500)
    grass(p, rng, 46000, .24, TURF * [1.3, 1.08, 1.2], .004, above=-.5, dry=.45)
    leafy(p, rng, patchy(rng, 420, .4, .3), .5, 15, .16, .035, A([.105, .145, .080]), .1, (.5, 1.3), (.2, .7), .15, .05)
    blossoms(p, rng, "vetch", 260, .55, .016, .4, .4)
    return p


def tussocks(p, rng, many, tall, colour, blades_=90, radius=.07, above=-.2, dry=.3, wide=.003, scale=.7):
    base = patchy(rng, many, scale, above)
    size = np.exp(rng.normal(0, .35, len(base)))
    q, s = np.repeat(base, blades_, 0), np.repeat(size, blades_)
    n = len(q)
    turn, out = rng.uniform(0, 6.28, n), radius * s * np.sqrt(rng.random(n))
    c = np.where((rng.random(n) < dry)[:, None], STRAW * .8, colour) * shades(rng, n, .2) * np.repeat(shades(rng, len(base), .15), blades_, 0)
    p.blades(np.column_stack([q[:, 0] + out * np.cos(turn), q[:, 1] + out * np.sin(turn), np.zeros(n)]).astype(np.float32), turn, .25 + 9 * out + rng.normal(0, .15, n), rng.uniform(.3, 1.1, n), tall * s * rng.uniform(.6, 1.15, n), np.full(n, wide), c, .6, fold=.1)


def cushions(p, rng, many, colour, radius=(.05, .17), above=.0):
    """Thyme and milk vetch: round, dense and thorny."""
    b = patchy(rng, many, .8, above)
    for (x, y), r in zip(b, rng.uniform(*radius, len(b))):
        n = int(2600 * (r / .12) ** 2)
        a, s = rng.uniform(0, 6.28, n), np.sqrt(rng.random(n))
        base = np.column_stack([x + r * s * np.cos(a), y + r * s * np.sin(a), .55 * r * np.sqrt(1 - s ** 2 * .95)])
        p.blades(base.astype(np.float32), a, s * 1.2, np.zeros(n), np.full(n, .02), np.full(n, .006), np.asarray(colour) * shades(rng, n, .22), .8)


def steppe(green, seed=68, stony=2600):
    rng, p, n = np.random.default_rng(seed), Piece(SIZE, PIXELS), PIXELS
    earth = A([.27, .215, .145])
    relief(p, .004 * waves(n, SIZE, .3, rng) + .0015 * waves(n, SIZE, .03, rng), earth * (1 + .10 * waves(n, SIZE, .25, rng) + .06 * waves(n, SIZE, .015, rng))[..., None])
    stones(p, rng, stony * 3, .004, .012, (.36, .32, .26)), stones(p, rng, stony, .01, .05, (.40, .37, .32))
    c = A([.100, .135, .048]) if green else A([.36, .285, .15])
    grass(p, rng, 30000 if green else 15000, .05, c, .003, above=-.4, dry=.2 if green else .7)
    tussocks(p, rng, 330, .24, c, dry=.25 if green else .6)
    cushions(p, rng, 34, A([.120, .150, .075]) if green else A([.150, .145, .085]))
    return p


surface("steppe", "Steppe in summer: dry tussocks, thorny cushions, stones", wind=.2)(lambda: steppe(False))
surface("steppe_green", "Steppe in spring", wind=.2)(lambda: steppe(True))


@surface("grass_dry", "Dry standing grass of late summer", wind=.6)
def dry():
    rng, p = floor(70)
    grass(p, rng, 90000, .34, A([.40, .30, .15]), .0032, dry=.3, lean=(.1, .7))
    return p


@surface("reeds", "Reeds and rushes of wet ground", wind=.7)
def reeds():
    rng, p = np.random.default_rng(71), Piece(SIZE, PIXELS)
    relief(p, .01 * waves(PIXELS, SIZE, .2, rng), A([.045, .040, .028]) * np.ones((PIXELS, PIXELS, 1)))
    grass(p, rng, 9000, 1.6, A([.075, .115, .036]), .016, dry=.22, lean=(.03, .45))
    q = patchy(rng, 2200, .4, -.2)
    p.blades(at(q, 1.5), rng.uniform(0, 6.28, len(q)), rng.uniform(.3, .9, len(q)), np.full(len(q), .6), np.full(len(q), .22), np.full(len(q), .022), A([.24, .175, .12]) * shades(rng, len(q)), .5)
    return p


surface("vineyard", "Vines in leaf", row=2, gap=.62, wind=.1)(lambda: vineyard(True))
surface("vineyard_bare", "Vines in winter", row=2, gap=.80)(lambda: vineyard(False))


# ---- photographs of real ground ----


# ---- what nature leaves of a mountain ----

def rocks(piece, rng, p, r, colour, flat=.35, lean=.35, sink=.25):
    """Broken stones with edges: each a block of five to eight sides, its top tilted, half sunk in what lies below. flat: their height by their radius."""
    many, step = len(p), piece.size / piece.n
    sides = 8
    way = np.sort(rng.uniform(0, 2 * np.pi, (many, 1)) + (np.arange(sides) + rng.uniform(-.38, .38, (many, sides))) * 2 * np.pi / sides, 1)
    far = r[:, None] * rng.uniform(.58, 1.0, (many, sides)) * np.where(rng.random((many, sides)) < .25, 1.5, 1)
    tilt = rng.normal(0, lean, (many, 2)) * .6
    c = np.broadcast_to(np.asarray(colour, float), (many, 3)) * shades(rng, many, .17) * np.exp(rng.normal(0, .014, (many, 3)))
    grain = waves(1024, piece.size, .05, rng) + .8 * waves(1024, piece.size, .012, rng)
    turn, high = rng.uniform(0, 6.28, many), flat * r * rng.uniform(.6, 1.3, many)
    order = np.argsort(r)
    for a in range(0, many, 300):
        q = order[a:a + 300]
        nr = int(r[q].max() / step * 1.3) + 2
        t, w = (v.ravel() for v in np.meshgrid(np.linspace(0, 1, nr), np.linspace(0, 2 * np.pi, min(6 * nr, 500), endpoint=False)))
        edge = (far[q, None] / np.maximum(np.cos(w[None, :, None] - way[q, None]), .12)).min(-1)
        edge = np.minimum(edge, 1.25 * r[q, None])
        x, y = t * edge * np.cos(w), t * edge * np.sin(w)
        side = np.clip((t - .80) / .20, 0, 1)        # the top is a plane, its rim a bevel
        z = high[q, None] * (1 - sink - .85 * side) + tilt[q, :1] * x + tilt[q, 1:] * y + .03 * r[q, None] * np.sin(7 * x / r[q, None] + turn[q, None]) * np.sin(6 * y / r[q, None])
        n = np.stack([-tilt[q, :1] + 1.1 * side * np.cos(w), -tilt[q, 1:] + 1.1 * side * np.sin(w), np.ones_like(x)], -1)
        n /= np.linalg.norm(n, axis=-1, keepdims=True)
        g = grain[((y + turn[q, None]) / piece.size * 1024).astype(int) % 1024, ((x + 2 * turn[q, None]) / piece.size * 1024).astype(int) % 1024]
        k = c[q, None] * ((1 - .22 * side) * np.clip(1 + .09 * g, .5, 1.5))[..., None]
        z = z + .004 * g
        piece.put(np.stack([x + p[q, :1], y + p[q, 1:], z], -1).reshape(-1, 3).astype(np.float32), n.reshape(-1, 3).astype(np.float32), k.reshape(-1, 3).astype(np.float32))


def sizes(rng, many, low, high, steep=2.2):
    """Few large ones, many small ones."""
    return low * (high / low) ** (rng.random(int(many)) ** steep)


GREY = A([.37, .355, .32])


@surface("turf_grazed", "Mountain pasture that sheep keep short, with low herbs and their droppings", wind=.02)
def grazed():
    rng, p = floor(81, clod=.016)
    humps = waves(256, SIZE, .45, rng)
    grass(p, rng, 190000, .035, TURF * [1.05, 1.05, .9], .0026, dry=.16, lean=(.4, 1.4))
    grass(p, rng, 26000, .10, TURF * [.82, .92, .85], .0032, field=humps, above=.5, dry=.10, lean=(.2, 1.0))
    leafy(p, rng, patchy(rng, 1900, .4, .3), .025, 8, .045, .028, A([.062, .108, .036]), .05, (1.1, 1.5), (.1, .4), .03)
    for kind, many, r in (("daisy", 420, .008), ("buttercup", 300, .007), ("clover", 260, .009), ("vetch", 130, .006)):
        blossoms(p, rng, kind, many, .05, r, .5, .6)
    stones(p, rng, 260, .012, .035, (.065, .05, .035)), stones(p, rng, 90, .02, .06, GREY)
    return p


@surface("turf_stony", "Pasture with half sunk stones", wind=.02)
def stony_turf():
    rng, p = floor(82, clod=.016, stony=1200)
    spots = waves(256, SIZE, .7, rng)
    grass(p, rng, 120000, .045, TURF * [1.15, 1.0, .9], .0028, field=-spots, above=-.9, dry=.25, lean=(.3, 1.3))
    tussocks(p, rng, 70, .16, TURF * [1.2, 1.0, 1.0], dry=.3)
    for many, lo, hi in ((2600, .012, .04), (330, .04, .12), (26, .12, .34)):
        q = patchy(rng, many, .7, .1, SIZE, spots)
        rocks(p, rng, q, sizes(rng, len(q), lo, hi), GREY, .45, .25, .45)
    blossoms(p, rng, "yarrow", 180, .07, .010, .5, .4)
    return p


@surface("scree", "Slope of broken stones, from fist to bucket")
def scree():
    rng, p, n = np.random.default_rng(83), Piece(SIZE, PIXELS), PIXELS
    relief(p, .012 * waves(n, SIZE, .2, rng), GREY * .42 * np.ones((n, n, 1)))
    for many, lo, hi, z in ((26000, .012, .03, 0), (13000, .025, .07, 1), (3000, .06, .15, 1), (260, .13, .30, 1)):
        q = loose(rng, many)
        rocks(p, rng, q, sizes(rng, many, lo, hi), GREY * (1.0 + .03 * z), .8, .5, .1)
    return p


@surface("scree_fine", "Grit and small stones that frost broke from the rock")
def grit():
    rng, p, n = np.random.default_rng(84), Piece(SIZE, PIXELS), PIXELS
    relief(p, .006 * waves(n, SIZE, .25, rng) + .002 * waves(n, SIZE, .04, rng), GREY * .75 * (1 + .1 * waves(n, SIZE, .03, rng))[..., None])
    for many, lo, hi in ((90000, .004, .012), (26000, .010, .03), (1500, .03, .08), (50, .08, .2)):
        rocks(p, rng, loose(rng, many), sizes(rng, many, lo, hi), GREY, .6, .35, .25)
    tussocks(p, rng, 26, .12, TURF * [1.3, 1.0, 1.0], dry=.4)
    return p


@surface("stone_plates", "Stony desert: plates and stones pressed into baked earth")
def plates():
    rng, p, n = np.random.default_rng(85), Piece(SIZE, PIXELS), PIXELS
    earth = A([.33, .235, .155])
    relief(p, .006 * waves(n, SIZE, .4, rng) + .002 * waves(n, SIZE, .03, rng), earth * (1 + .10 * waves(n, SIZE, .3, rng) + .05 * waves(n, SIZE, .012, rng))[..., None])
    for many, lo, hi in ((30000, .005, .016), (5200, .015, .05), (420, .05, .14), (34, .14, .42)):
        q = patchy(rng, many, .8, .0)
        rocks(p, rng, q, sizes(rng, len(q), lo, hi), (.44, .36, .27), .32, .12, .35)
    grass(p, rng, 3500, .05, A([.36, .285, .15]), .003, above=.5, dry=.8)
    return p


def fissures(rng, n, cell, wave=.05, seeds=None, stretch=1.0):
    """Joints between blocks: how far each place is from the nearest, a number of its block, both repeating."""
    from scipy.spatial import cKDTree
    box = (SIZE, SIZE * stretch)
    seeds = np.column_stack([rng.uniform(0, b, int(SIZE * SIZE * stretch / cell ** 2)) for b in box])
    y, x = np.mgrid[0:n, 0:n] / n * SIZE
    x, y = x + wave * waves(n, SIZE, .25, rng) + .25 * wave * waves(n, SIZE, .05, rng), (y + wave * waves(n, SIZE, .25, rng) + .25 * wave * waves(n, SIZE, .05, rng)) * stretch
    d, i = cKDTree(seeds, boxsize=box).query(np.column_stack([x.ravel() % box[0], y.ravel() % box[1]]), 2, workers=4)
    return ((d[:, 1] - d[:, 0]) / 2).reshape(n, n), rng.normal(0, 1, len(seeds))[i[:, 0]].reshape(n, n)


@surface("limestone", "Bare limestone: blocks that rain furrowed, with earth and grass in the joints", wind=.02)
def limestone():
    rng, p, n = np.random.default_rng(86), Piece(SIZE, PIXELS), PIXELS
    away, block = fissures(rng, n, .85, .09)
    open_ = .018 + .035 * np.clip(.5 + .5 * waves(n, SIZE, .6, rng), 0, 1.4)
    rock = np.clip((away - open_) / .05, 0, 1)
    flutes = np.abs(np.sin(9 * (waves(n, SIZE, .30, rng) + .5 * waves(n, SIZE, .12, rng)))) ** .6        # rain cuts sharp ridges between smooth runnels
    pits = np.clip(waves(n, SIZE, .035, rng) - 1.1, 0, 1)
    high = rock ** .5 * (.16 + .035 * block + .022 * flutes + .03 * waves(n, SIZE, .35, rng) - .02 * pits) + .002 * waves(n, SIZE, .012, rng)
    grey = A([.47, .46, .43]) * (1 + .05 * block + .10 * waves(n, SIZE, .25, rng) + .07 * waves(n, SIZE, .02, rng) + .13 * (flutes - .6) - .25 * pits)[..., None]
    spots = np.clip(waves(n, SIZE, .05, rng) - .9, 0, 1)[..., None]      # lichen: black, and some orange
    grey = grey * (1 - .5 * spots)
    grey = np.where((np.clip(waves(n, SIZE, .03, rng) - 2.0, 0, 1) * rock > 0)[..., None], A([.46, .30, .09]), grey)
    earth = A([.17, .115, .070]) * (1 + .15 * waves(n, SIZE, .02, rng))[..., None]
    relief(p, high, earth + (grey - earth) * np.clip(rock * 2.2, 0, 1)[..., None])
    small = np.asarray(1.2 - 2.4 * (away > .06)).astype(np.float32)[::n // 256, ::n // 256]
    grass(p, rng, 30000, .11, TURF * [1.35, 1.1, 1.0], .003, field=small, above=.9, dry=.35)
    stones(p, rng, 1500, .006, .03, (.45, .43, .39))
    return p


@surface("clay_crust", "Clay of bare hills: a swollen crust of crumbs over fine cracks, with runnels")
def crust():
    rng, p, n = np.random.default_rng(87), Piece(SIZE, PIXELS), PIXELS
    a, k = fissures(rng, n, .055, .012)
    b, _ = fissures(rng, n, .30, .04)
    y = np.mgrid[0:n, 0:n][0] / n * SIZE
    lumps = np.clip(a / .016, 0, 1) ** .6
    high = .014 * lumps * (1 + .35 * k) + .006 * np.clip(b / .01, 0, 1) + .016 * waves(n, SIZE, .30, rng) + .0015 * waves(n, SIZE, .012, rng)
    relief(p, high, A([.45, .435, .38]) * ((.55 + .45 * lumps) * (.72 + .28 * np.clip(b / .008, 0, 1)) * (1 + .06 * k + .06 * waves(n, SIZE, .4, rng) + .04 * waves(n, SIZE, .010, rng)))[..., None])
    stones(p, rng, 2600, .004, .014, (.50, .47, .40)), stones(p, rng, 120, .012, .04, (.42, .38, .32))
    return p


@surface("wash", "Bed of a dry wash: silt with ripples, curled flakes and pebbles")
def wash():
    rng, p, n = np.random.default_rng(88), Piece(SIZE, PIXELS), PIXELS
    a, k = fissures(rng, n, .12, .02)
    y, x = np.mgrid[0:n, 0:n] / n * SIZE
    flakes = np.clip(waves(n, SIZE, .8, rng) * 1.5, 0, 1)
    ripple = .004 * np.sin(2 * np.pi * (y / (SIZE / 40) + .5 * waves(n, SIZE, .35, rng))) * (1 - flakes)
    crack = 1 - flakes * (1 - np.clip((a - .002) / .004, 0, 1))
    relief(p, .01 * crack * flakes + ripple + .008 * waves(n, SIZE, .5, rng) + .001 * waves(n, SIZE, .012, rng),
           A([.50, .445, .36]) * ((.45 + .55 * crack) * (1 + .05 * waves(n, SIZE, .3, rng) + .05 * waves(n, SIZE, .012, rng) + .03 * k * flakes + 14 * ripple))[..., None])
    q = patchy(rng, 9000, .7, .3)
    stones(p, rng, 2500, .004, .012, (.42, .38, .31)), rocks(p, rng, q, sizes(rng, len(q), .006, .05, 3), (.43, .39, .33), .6, .2, .4)
    return p


@surface("soil_red_stony", "Red earth of limestone land with pale stones and dry grass", wind=.1)
def red():
    rng, p, n = np.random.default_rng(89), Piece(SIZE, PIXELS), PIXELS
    relief(p, .006 * waves(n, SIZE, .3, rng) + .003 * waves(n, SIZE, .04, rng), A([.33, .155, .085]) * (1 + .12 * waves(n, SIZE, .35, rng) + .08 * waves(n, SIZE, .02, rng))[..., None])
    stones(p, rng, 6000, .004, .014, (.40, .24, .15))
    for many, lo, hi in ((4200, .010, .04), (420, .04, .12), (30, .12, .30)):
        q = patchy(rng, many, .7, .2)
        rocks(p, rng, q, sizes(rng, len(q), lo, hi), (.47, .41, .33), .5, .25, .4)
    grass(p, rng, 9000, .07, A([.38, .30, .155]), .003, above=.2, dry=.7), tussocks(p, rng, 70, .20, A([.37, .30, .16]), dry=.6)
    cushions(p, rng, 9, A([.15, .16, .085]))
    return p


@surface("snow_old", "Snow of last winter: cups that the sun melted, with dust in them")
def old_snow():
    rng, p, n = np.random.default_rng(90), Piece(SIZE, PIXELS), PIXELS
    a, k = fissures(rng, n, .50, .05)
    rim = np.exp(-(a / .05) ** 1.0)
    high = .07 * rim + .012 * waves(n, SIZE, .15, rng) + .002 * waves(n, SIZE, .012, rng)
    relief(p, high, A([.74, .76, .79]) * (1 + .02 * waves(n, SIZE, .02, rng) - .14 * (1 - rim) * np.clip(.5 + .5 * waves(n, SIZE, .3, rng), 0, 1))[..., None] * [1, .985, .955])
    stones(p, rng, 160, .004, .014, (.25, .23, .20))
    return p


@surface("snow_wind", "Dry snow that the wind packed: low ridges, drawn out along it")
def packed_snow():
    rng, p, n = np.random.default_rng(91), Piece(SIZE, PIXELS), PIXELS
    y, x = np.mgrid[0:n, 0:n] / n * SIZE
    ridges = np.abs(np.sin(np.pi * (x / (SIZE / 6) + .5 * waves(n, SIZE, .9, rng) + .16 * waves(n, SIZE, .22, rng)))) ** .7 * np.clip(.5 + .6 * waves(n, SIZE, 1.1, rng), 0, 1)
    high = .006 * ridges + .003 * waves(n, SIZE, .5, rng) + .0007 * waves(n, SIZE, .05, rng) + .0003 * waves(n, SIZE, .008, rng)
    relief(p, high, A([.86, .875, .90]) * (1 + .012 * waves(n, SIZE, .25, rng) + .012 * waves(n, SIZE, .01, rng) + .03 * (ridges - .4))[..., None])
    return p


@surface("ice", "Ice of a glacier: grains, old cracks that froze again, and a little dust")
def glacier_ice():
    rng, p, n = np.random.default_rng(92), Piece(SIZE, PIXELS), PIXELS
    a, k = fissures(rng, n, .9, .10)
    b, _ = fissures(rng, n, .07, .015)
    seam = np.exp(-(a / .012) ** 2)
    high = .007 * waves(n, SIZE, .7, rng) + .003 * waves(n, SIZE, .12, rng) + .002 * np.clip(b / .012, 0, 1) - .006 * seam
    relief(p, high, A([.62, .72, .78]) * ((1 + .10 * k + .05 * waves(n, SIZE, .5, rng) + .05 * np.clip(b / .012, 0, 1)) * (1 - .22 * seam))[..., None])
    stones(p, rng, 500, .002, .008, (.22, .21, .19))
    return p


@surface("sand_wind", "Sand of dunes: ripples a hand apart that fork and end")
def rippled_sand():
    rng, p, n = np.random.default_rng(93), Piece(SIZE, PIXELS), PIXELS
    y, x = np.mgrid[0:n, 0:n] / n * SIZE
    phase = x / (SIZE / round(SIZE / .11)) + .30 * waves(n, SIZE, .7, rng) + .22 * waves(n, SIZE, .28, rng)
    f = phase % 1
    ripple = np.where(f < .7, f / .7, (1 - f) / .3)                    # the lee side is the steep one
    ripple = ripple * ripple * (3 - 2 * ripple)
    high = .007 * ripple * (1 + .15 * waves(n, SIZE, .3, rng)) + .0005 * waves(n, SIZE, .01, rng)
    relief(p, high, A([.56, .42, .26]) * (1 + .05 * (ripple - .5) + .03 * waves(n, SIZE, .01, rng))[..., None])
    return p


@surface("playa", "Floor of a pan that dried: a hard, pale crust in plates")
def dry_pan():
    rng, p, n = np.random.default_rng(94), Piece(SIZE, PIXELS), PIXELS
    a, k = fissures(rng, n, .16, .012)
    b, _ = fissures(rng, n, .55, .03)
    plate = np.clip(a / .006, 0, 1) * np.clip(b / .008, 0, 1)
    relief(p, .003 * plate + .0006 * waves(n, SIZE, .01, rng),
           A([.58, .50, .385]) * ((.74 + .26 * plate) * (1 + .018 * k + .03 * waves(n, SIZE, .02, rng)))[..., None])
    stones(p, rng, 500, .003, .009, (.42, .36, .27))
    return p


@surface("lava", "Broken lava: clinker, blocks and splinters, with rust and a few lichens")
def clinker():
    rng, p, n = np.random.default_rng(95), Piece(SIZE, PIXELS), PIXELS
    black = A([.105, .098, .096])
    relief(p, .03 * waves(n, SIZE, .5, rng) + .006 * waves(n, SIZE, .05, rng), black * .5 * np.ones((n, n, 1)))
    for many, lo, hi, z in ((24000, .012, .035, 1), (9000, .03, .09, 1), (1500, .08, .20, 1), (110, .18, .42, 1)):
        q = loose(rng, many)
        c = black * np.where(rng.random((many, 1)) < .12, A([1.75, 1.15, .95]), 1.0)
        rocks(p, rng, q, sizes(rng, many, lo, hi), c, .95, .6, .05)
    return p


@surface("moss", "Thick moss over broken lava, grey-green, in cushions")
def moss_cushions():
    rng, p, n = np.random.default_rng(96), Piece(SIZE, PIXELS), PIXELS
    a, k = fissures(rng, n, .34, .06)
    lump = np.clip(a / .12, 0, 1) ** .6
    relief(p, .09 * lump * (1 + .3 * k) + .012 * waves(n, SIZE, .06, rng) + .004 * waves(n, SIZE, .012, rng), A([.225, .235, .105]) * ((.5 + .5 * lump) * (1 + .07 * k + .07 * waves(n, SIZE, .015, rng) + .07 * waves(n, SIZE, .2, rng)))[..., None])
    q = patchy(rng, 900, .5, .9)
    rocks(p, rng, q, sizes(rng, len(q), .03, .16), (.105, .098, .096), .8, .5, .3)
    return p


PHOTOS = {"rock_slope": ("rocky_terrain_02", 90, "Pasture on a slope with outcrops of rock", "pasture"), "rock_ledges": ("rocky_terrain", 90, "Blocks and ledges of bedrock", "gravel"), "rock_broken": ("aerial_rocks_02", 50, "Broken rock", "gravel"),
          "rock_boulders": ("rocky_terrain_03", 90, "Boulders and broken bedrock", "gravel"), "grass_rock": ("aerial_grass_rock", 15, "Turf with stones in it", "pasture"), "ground_rock": ("aerial_ground_rock", 20, "Stony ground", "gravel"),
          "rock_plates": ("coast_land_rocks_01", 20, "Plates of rock with sand between", "gravel"), "sand_ripples": ("aerial_beach_01", 30, "Sand with ripples of wind and water", ""), "sand": ("aerial_sand", 15, "Sand", ""),
          "mud": ("aerial_mud_1", 8, "Mud with the tracks of tyres", ""), "dirt": ("dirt_aerial_02", 20, "Trodden earth", "soil_seedbed"), "river_stones": ("ganges_river_pebbles", 2, "Pebbles of a river", ""),
          "soil_red": ("red_laterite_soil_stones", 2, "Red soil with stones", ""), "forest_soil": ("forrest_ground_01", 2, "Forest floor with twigs", ""), "rock_mossy": ("mossy_rock", 3, "Rock with moss and lichen", ""),
          "mud_cracked": ("mud_cracked_dry_riverbed_002", 2, "Bed of a river that fell dry", ""), "sandstone": ("sandstone_cracks", 2, "Sandstone with joints", ""), "tuff": ("rock_pitted_mossy", 1, "Pitted tuff", "")}


# Photographs in evening light and with strong colours beside the others: share of the colour that stays, and brightness.
CALM = {"rock_ledges": (.55, 1.35), "rock_slope": (.42, 1.45), "rock_boulders": (.6, 1.6), "rock_broken": (.6, 1.1), "ground_rock": (.75, 1.0), "grass_rock": (.6, 1.0)}


def photo(asset, size, stays=1.0, bright=1.0):
    """An asset of polyhaven.com as colour, height and shape."""
    import cv2
    from gltf import AGENT, API, CACHE, get
    folder = CACHE / f"{asset}_maps"
    listing = json.loads(get(API + asset, folder / "files.json").read_text())
    got = {}
    for kind, names in (("colour", ("Diffuse", "diff", "Color")), ("normal", ("nor_gl",)), ("height", ("Displacement", "disp"))):
        entry = next(listing[k] for k in names if k in listing)["2k"]
        item = entry.get("jpg") or entry["png"]
        got[kind] = cv2.imread(str(get(item["url"], folder / f"{kind}.{item['url'].rsplit('.', 1)[1]}")), cv2.IMREAD_COLOR if kind != "height" else cv2.IMREAD_GRAYSCALE)
    c = got["colour"][..., ::-1].astype(np.float32) / 255
    c = np.where(c < .04045, c / 12.92, ((c + .055) / 1.055) ** 2.4)
    grey = (c @ np.float32([.3, .6, .1]))[..., None]
    c = np.clip((grey + (c - grey) * stays) * bright, 0, 1)
    m = got["normal"][..., ::-1].astype(np.float32) / 127.5 - 1
    m[..., 1] *= -1      # these images have green up, ours count y down as in Unreal
    h = got["height"].astype(np.float32) / 255
    h = cv2.resize(h, c.shape[1::-1])
    shade = np.ones_like(h)
    for r in (9, 31, 81):
        shade *= 1 - np.clip((cv2.blur(h, (r, r)) - h) * 2.2, 0, .6)
    return c, (h - h.min()) * size * .02, m, shade


for name, (asset, size, title, detail) in PHOTOS.items():
    SURFACES[name] = Surface(lambda asset=asset, size=size, calm=CALM.get(name, (1, 1)): photo(asset, size, *calm), title, size=size, detail=detail)


def make(name):
    from build import OUT
    s, folder = SURFACES[name], OUT / "ground_library" / "materials"
    made = s.make()
    if isinstance(made, Piece):
        top = save(made, folder, name)
    else:
        *images, top = pictures(*made, s.size)
        write(folder, name, images)
    return name, dict(title=s.title, size=s.size, tall=round(top, 4), row=round(s.row, 5), gap=s.gap, wind=s.wind, detail=s.detail, photo=PHOTOS[name][0] if name in PHOTOS else "")


def main():
    from build import OUT
    folder = OUT / "ground_library" / "materials"
    folder.mkdir(parents=True, exist_ok=True)
    file = folder / "surfaces.json"
    known = json.loads(file.read_text()) if file.exists() else {}
    with Pool(4) as pool:
        for name, facts in pool.imap_unordered(make, sys.argv[1:] or SURFACES):
            known[name] = facts
            print(name, facts["tall"], flush=True)
            file.write_text(json.dumps({k: known[k] for k in SURFACES if k in known}, indent=1) + "\n")


if __name__ == "__main__":
    main()

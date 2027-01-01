#!/usr/bin/env python3
"""Builds the world `highland`: rolling land with narrow fields that follow the hills, banks with thorns between them, a village on a slope, a road in the valley
and dirt tracks over the hills. Run library.py and surfaces.py first."""
import re
from multiprocessing import Pool

import cv2
import numpy as np
from scipy.ndimage import gaussian_filter, map_coordinates

import fields as F
import street
from beyond import beyond
from build import OUT
from gltf import write_obj
from ground import landscape
from kit import Kit, box
from land import W, blob, grown, noise
from plants import scatter
from trees import shapes, stand
from world import World

CREDIT = "Made here plant by plant, and from images of polyhaven.com, which are CC0"
STEP, POINTS, MIDDLE = 3.0, 1025, 512
HALF, PI = STEP * MIDDLE, np.pi
rng = np.random.default_rng(44)

# The land is thought of in s (along the valley) and t (across it), and then bent: so valleys, strips and tracks all wind together.
along = lambda s: 150 * np.sin(s / 520) + 46 * np.sin(s / 190 + 1)
across = lambda t: 120 * np.sin(t / 420 + .6) + 40 * np.sin(t / 170 + 2)
O = np.array([across(0.0), along(0.0)])       # the pad is at the origin


def bent(p):
    p = np.asarray(p, float)
    return np.stack([p[..., 0] + across(p[..., 1]), p[..., 1] + along(p[..., 0])], -1) - O


def flat_(p):
    """Where a place of the world lies in s and t."""
    p = np.asarray(p, float) + O
    s, t = p[..., 0], p[..., 1]
    for _ in range(40):
        s, t = p[..., 0] - across(t), p[..., 1] - along(s)
    return np.stack([s, t], -1)


yy, xx = np.mgrid[0:POINTS, 0:POINTS].astype(float)
x, y = (xx - MIDDLE) * STEP, (MIDDLE - yy) * STEP
st = flat_(np.stack([x, y], -1))
s, t = st[..., 0], st[..., 1]
smooth = lambda a, b, v: (lambda u: u * u * (3 - 2 * u))(np.clip((v - a) / (b - a), 0, 1))

# ---- hills ----
STREAM, ROAD = -230.0, -300.0
knots = np.array([(-2400, 60), (-1700, 74), (-1250, 104), (-820, 56), (-480, 16), (-300, 4), (-230, 0), (-160, 2), (60, 14), (330, 36), (640, 74), (930, 116), (1200, 132), (1700, 84), (2400, 60)], float)
fine = np.linspace(-2400, 2400, 961)
ridge = gaussian_filter(np.interp(fine, *knots.T), 14)
base = np.interp(t, fine, ridge)
rough = smooth(560, 1000, t) + smooth(-760, -1100, t)       # above it nobody ploughs
far = np.clip(np.abs(t + 230) / 420, 0, 1)
ground = base + far * (54 * (noise(150, 1) - .5) + 13 * (noise(48, 2) - .5)) + rough * (26 * (noise(30, 3) - .5) + 9 * (noise(12, 4) - .5) + 3 * (noise(5, 5) - .5))
GULLIES = ((-760, 1, 34), (120, 1, 26), (930, 1, 38), (-300, -1, 30), (640, -1, 36))       # s, side, metres wide
gully = lambda k, tt: GULLIES[k][0] + 40 * np.sin(tt / 130 + k) + 14 * np.sin(tt / 47 + 2 * k)
for k, (_, side, wide) in enumerate(GULLIES):
    up = np.clip(side * (t - STREAM), 0, None)
    ground -= 11 * np.clip(up / 160, 0, 1) * np.clip((1150 - up) / 300, 0, 1) * np.exp(-((s - gully(k, t)) / wide) ** 2)
ground -= 2.4 * np.exp(-((t - STREAM - 8 * np.sin(s / 90)) / 9) ** 2)
ground = gaussian_filter(ground, 1.2)
roadside = np.exp(-((t - ROAD) / 11) ** 4)
ground = ground * (1 - roadside) + gaussian_filter(ground, 14) * roadside

# ---- the village: lanes and the places of its houses, in s and t ----
VILLAGE = (330, 720, 70, 330)
WALL = 3        # metres of a piece of wall_stone
LANES = [np.array(q, float) for q in (((250, 95), (380, 118), (520, 112), (700, 128), (800, 120)), ((400, 118), (430, 190), (420, 262), (470, 330), (440, 470)), ((520, 113), (560, 190), (640, 235), (740, 250)), ((428, 200), (350, 215), (300, 270)), ((422, 262), (520, 275), (600, 226)), ((318, 110), (336, 160), (352, 213)), ((470, 318), (560, 322), (650, 300)), ((640, 234), (655, 180), (648, 124)))]


def curve(points, every=6.0):
    """A line through points without corners."""
    p = np.asarray(points, float)
    long = np.append(0, np.cumsum(np.hypot(*np.diff(p, axis=0).T)))
    v = np.linspace(0, long[-1], max(int(long[-1] / every), 8))
    q = np.column_stack([np.interp(v, long, p[:, k]) for k in (0, 1)])
    return np.column_stack([gaussian_filter(q[:, k], 3, mode="nearest") for k in (0, 1)])


def strip(points, wide):
    """A polygon along a line of the world."""
    p = np.asarray(points, float)
    d = np.gradient(p, axis=0)
    n = np.column_stack([-d[:, 1], d[:, 0]]) / np.hypot(*d.T)[:, None] * wide / 2
    return np.concatenate([p + n, (p - n)[::-1]])


houses = []
for lane in LANES:
    p = curve(lane, 1.0)
    at = 8.0
    while at < len(p) - 6:
        for side in (-1, 1):
            if rng.random() < .92:
                i = int(min(at + rng.uniform(-3, 3), len(p) - 2))
                d = p[min(i + 3, len(p) - 1)] - p[max(i - 3, 0)]
                d /= np.hypot(*d)
                q = p[i] + side * np.array([-d[1], d[0]]) * rng.uniform(11, 17)
                if all(np.hypot(*(q - h[0])) > 15.5 for h in houses) and min(np.hypot(*(curve(o, 2.0) - q).T).min() for o in LANES) > 9.5 and q[1] < 335:
                    houses.append((q, np.arctan2(d[1], d[0]) + (0 if side > 0 else PI)))
        at += rng.uniform(13, 19)
MOSQUE = np.array([486.0, 150.0])
houses = [h for h in houses if np.hypot(*(h[0] - MOSQUE)) > 25]
backs = []       # what stands behind them: old houses with roofs of earth, ruins, sheds
for q, turn in houses:
    for off in rng.permutation(np.arange(-12, 13, 4.0))[:3]:
        g = q + np.array((-np.sin(turn), np.cos(turn))) * rng.uniform(12.5, 19) + np.array((np.cos(turn), np.sin(turn))) * off
        if rng.random() < .62 and min(np.hypot(*(g - h[0])) for h in houses + backs) > 11.5 and np.hypot(*(g - MOSQUE)) > 24 and min(np.hypot(*(curve(o, 2.0) - g).T).min() for o in LANES) > 7.5:
            backs.append((g, turn + rng.choice((0, PI / 2)) + rng.normal(0, .08)))


def level(place, r, soft):
    """Ground made flat for something to stand on."""
    global ground
    d = np.hypot(x - place[0], y - place[1])
    k = smooth(r + soft, r, d)
    ground = ground * (1 - k) + k * ground[d < r].mean()


for q, _ in houses:
    level(bent(q), 7.5, 7)
for q, _ in backs:
    level(bent(q), 5.5, 4)
level(bent(MOSQUE), 13, 12), level((0, 0), 30, 40)


def height(px, py, land=None):
    return map_coordinates(ground if land is None else land, [MIDDLE - np.atleast_1d(py) / STEP, MIDDLE + np.atleast_1d(px) / STEP], order=1, mode="nearest")


# ---- strips: long ones that follow the slope, each inherited by somebody ----
SHARES = {"wheat": 26, "barley": 20, "wheat_dry": 12, "pulses": 9, "black": 12, "alfalfa": 6, "hay": 5, "sunflower": 6, "fallow_poppy": 4, "fallow_white": 3, "vineyard": 4, "potato": 2, "canola": 3}
TRACKS_T = (-1000, -640, 20, 372, 700)       # tracks along the hills lie at these t
TRACKS_S = (-1330, -905, -470, -60, 215, 860, 1240)
wander = lambda s_, k: 16 * np.sin(s_ / 120 + k) + 7 * np.sin(s_ / 43 + 2 * k)
fields, strips, last = [], [], None
bands = [(-1060, -1000), (-1000, -640), (-640, -312), (-291, -254), (-208, 20), (20, 372), (372, 700), (700, 830)]
base_ = ground.copy()
for t0, t1 in bands:
    for s0, s1 in zip((-1720,) + TRACKS_S, TRACKS_S + (1720,)):
        cuts = [s0 + 5]
        while s1 - 5 - cuts[-1] > 150:
            cuts.append(cuts[-1] + rng.uniform(95, 260))
        cuts = [c for c in cuts if s1 - 5 - c > 60] + [s1 - 5]
        for a, b in zip(cuts, cuts[1:]):
            at, turned = t0 + 5, rng.random() < .16
            end = t1 - 5
            while at < end - 12:
                wide = float(np.clip(rng.lognormal(np.log(47), .42), 18, 110))
                wide = end - at if end - at - wide < 15 else wide
                lo, hi, at = at, at + wide, at + wide
                m = (a + b) / 2, (lo + hi) / 2
                if VILLAGE[0] - 40 < m[0] < VILLAGE[1] + 40 and VILLAGE[2] - 30 < m[1] < VILLAGE[3] + 25:
                    continue
                if any(side * (m[1] - STREAM) > 60 and a - w * .7 < gully(k, m[1]) < b + w * .7 and rng.random() < .8 for k, (_, side, w) in enumerate(GULLIES)):
                    # A gully cuts through: the field ends before it.
                    k = min(range(len(GULLIES)), key=lambda k: abs(gully(k, m[1]) - m[0]) + (0 if GULLIES[k][1] * (m[1] - STREAM) > 0 else 9e9))
                    g, w = gully(k, m[1]), GULLIES[k][2]
                    pieces = [(a, g - w * .8), (g + w * .8, b)]
                else:
                    pieces = [(a, b)]
                for a_, b_ in pieces:
                    if b_ - a_ < 30:
                        continue
                    v = np.linspace(0, 1, 14)
                    bank = lambda ss, tt: tt + 3.5 * np.sin(ss / 37 + tt) + 2 * np.sin(ss / 15 + 2 * tt)       # no border of these is straight
                    ss = a_ + v * (b_ - a_)
                    ring = np.concatenate([np.column_stack([ss, bank(ss, lo) + 1.3]), np.column_stack([ss[::-1], bank(ss[::-1], hi) - 1.3])])
                    p = bent(ring)
                    if np.abs(p.mean(0)).max() > HALF or np.hypot(*p.T).min() < 62:
                        continue
                    f = F.sown(p, 0, rng, (b_ - a_) * wide, last, SHARES)
                    # The rows follow the strip: a circle through three points of its middle line.
                    q = bent(np.column_stack([[a_, (a_ + b_) / 2, b_], [m[1]] * 3]))
                    d1, d2 = q[1] - q[0], q[2] - q[0]
                    cross = 2 * (d1[0] * d2[1] - d1[1] * d2[0])
                    f.angle = float(np.arctan2(*(q[2] - q[0])[::-1]))
                    if abs(cross) > 1e-3:
                        n1, n2 = d1 @ d1, d2 @ d2
                        c = q[0] + np.array([d2[1] * n1 - d1[1] * n2, d1[0] * n2 - d2[0] * n1]) / cross
                        if 60 < np.hypot(*(c - q[1])) < 4000 and abs(c).max() < 8000:
                            f.centre = tuple(c)
                    f.lines = 0 if wide < 34 or rng.random() < .6 else 18
                    f.gauge, f.uneven, f.weeds = rng.uniform(1.5, 1.8), rng.uniform(.5, .95), float(rng.choice((.1, .3, .5)))
                    if last in ("vineyard", "canola") and rng.random() < .5:
                        f.grows = "barley"
                    last = f.grows
                    fields.append(f), strips.append((a_, b_, lo, hi))
                    # Every ploughing carried soil down to the lower border: strips became steps with banks between them.
                    inside = (s > a_ - 2) & (s < b_ + 2) & (t > bank(s, lo)) & (t <= bank(s, hi))
                    slope = np.hypot(*np.gradient(base_))[inside].mean() / STEP if inside.any() else 0
                    if slope > .05:
                        c = bent(np.stack([s[inside], np.full(inside.sum(), m[1])], -1))
                        k = .62 * smooth(.05, .13, slope) * smooth(a_ - 2, a_ + 14, s[inside]) * smooth(b_ + 2, b_ - 14, s[inside])
                        ground[inside] += k * (height(*c.T, base_) - base_[inside])
ground = gaussian_filter(ground, .55)
ground -= ground[MIDDLE, MIDDLE]
print(len(fields), "strips")

# ---- what lies between and above ----
ps = np.linspace(-2100, 2100, 220)
line = lambda tt: np.column_stack([ps, np.broadcast_to(tt, len(ps))])
def edge_of(tt):
    return line(tt + 45 * np.sin(ps / 140) + 20 * np.sin(ps / 51 + 1))
wild = []
wild.append(W(bent(np.concatenate([edge_of(835), line(2600)[::-1]])), "steppe", 9, uneven=.9))
wild.append(W(bent(np.concatenate([edge_of(-1065), line(-2600)[::-1]])), "steppe", 9, uneven=.9))
wild += [W(bent(np.concatenate([line(STREAM + 15 + 4 * np.sin(ps / 31)), line(STREAM - 15 - 4 * np.sin(ps / 23))[::-1]])), "meadow", 5, uneven=.8), W(bent(np.concatenate([line(STREAM + 8 * np.sin(ps / 90) + 1.6), line(STREAM + 8 * np.sin(ps / 90) - 1.6)[::-1]])), "gravel", 3)]
for k, (_, side, w) in enumerate(GULLIES):
    tt = STREAM + side * np.linspace(30, 1000, 60)
    g = gully(k, tt)
    wild.append(W(bent(np.concatenate([np.column_stack([g - w * .8, tt]), np.column_stack([g + w * .8, tt])[::-1]])), "steppe", 7, uneven=.9))
    wild.append(W(bent(np.concatenate([np.column_stack([g - w * .16, tt]), np.column_stack([g + w * .16, tt])[::-1]])), ("rock_slope", "gravel", "weeds", "rock_broken", "gravel")[k], 5))
r2, stones = np.random.default_rng(6), []
kinds = ("rock_slope", "rock_ledges", "grass_dry", "ground_rock", "rock_slope", "rock_broken", "pasture", "soil_red", "rock_boulders", "grass_rock")
k = 0
for a in np.arange(-1500, 1501, 170):
    for b in (930, 1060, 1210, 1380, -1140, -1290, -1450):
        q = bent((a + r2.uniform(-60, 60), b + r2.uniform(-50, 50)))
        if np.abs(q).max() < HALF - 50 and r2.random() < .72:
            kind = kinds[k * 7 % len(kinds)]
            wild.append(W(blob(*q, r2.uniform(28, 95), r2.uniform(16, 50), r2.uniform(0, PI), k, .3), kind, 18, uneven=.5))
            stones.append((*q, kind))
        k += 1
wild.append(W(bent(np.column_stack([np.concatenate([np.linspace(VILLAGE[0] - 45, VILLAGE[1] + 45, 20), np.linspace(VILLAGE[1] + 45, VILLAGE[0] - 45, 20)]), np.repeat([VILLAGE[2] - 32, VILLAGE[3] + 28], 20)])), "pasture", 9, uneven=.9))
gardens = []
for q, turn in houses:       # behind the houses: beds, vines, a patch of hay
    if rng.random() < .62:
        c, d = bent(q + np.array([-np.sin(turn), np.cos(turn)]) * 15), rng.uniform(7, 13, 2)
        e = np.arctan2(*(bent(q + (np.cos(turn), np.sin(turn))) - bent(q))[::-1])
        r = np.array([[np.cos(e), -np.sin(e)], [np.sin(e), np.cos(e)]])
        gardens.append(F.Field(c + (np.array([(-1, -1), (1, -1), (1, 1), (-1, 1)]) * d) @ r.T, str(rng.choice(("potato", "vineyard", "alfalfa", "maize", "pulses", "hay"))), angle=float(e), lines=0, uneven=.8, soft=0))
    gardens.append(W(blob(*bent(q), 13, 11, 0, len(gardens), .12), "yard", 3))
wild += gardens
for lane in LANES:
    wild.append(W(strip(bent(curve(lane)), 5.4), "yard", 1.5))
road = lambda pts, wide: strip(bent(pts), wide)
for k, b in enumerate(TRACKS_T):
    wild.append(W(road(np.column_stack([ps, b + 6 * np.sin(ps / 61 + k)]), 6.4), "track", 0, lines=3.2))
tt = np.linspace(-1060, 830, 110)
for k, a in enumerate(TRACKS_S):
    m = (tt < STREAM - 40) | (tt > STREAM + 40)
    for part in (tt[tt < ROAD], tt[tt > STREAM + 12]) if k in (2, 5) else (tt[tt < ROAD],) if k % 2 else (tt[tt > STREAM + 30],):
        wild.append(W(road(np.column_stack([a + 9 * np.sin(part / 55 + k), part]), 6.4), "track", 0, lines=3.2))
wild.append(W(road(np.column_stack([440 + 60 * np.sin((np.linspace(470, 1500, 90) - 470) / 95), np.linspace(470, 1500, 90)]), 6.0), "track", 0, lines=3.0))       # over the pass
wild.append(W(road(line(ROAD), 11), "pasture", 0))
wild.append(F.Field(road(line(ROAD), 7.0), "asphalt", lines=0, uneven=.15, soft=0))
wild.append(F.Field(strip(bent(curve(((250, ROAD), (262, STREAM), (240, -60), (250, 95)))), 6.0), "asphalt", lines=0, uneven=.3, soft=0))
wild.append(W(blob(0, 0, 34, 28, 0, 9, .06), "yard", 5))
print(len(wild), "wild places", len(fields) + len(wild))

green, steppe = np.array([46, 80, 73.0]), np.array([64, 88, 92.0])       # BGR
colour = grown(green, 101)
colour = np.where((rough > .5)[..., None], steppe * (.92 + .16 * noise(5, 12))[..., None], colour)
photo = cv2.resize(colour.clip(0, 255).astype(np.uint8), (1024, 1024), interpolation=cv2.INTER_AREA)
landscape("highland_ground", ground, STEP, (MIDDLE, MIDDLE), photo, [("grass_ground", 2.5, 0), ("aerial_rocks_02", 14, 38)], CREDIT, fields=(-HALF, HALF, 2 * HALF))
used = F.write(OUT, "highland_ground", fields + wild, -HALF, HALF, 2 * HALF, 2048)
print(len(used), "surfaces:", *used)

w = World("highland", "highland.py", CREDIT, place=(39.95, 32.45, 1050), sun=(.62, .45, -.60))
w.text = w.text.replace('<robosim:weather sky="few_clouds"/>', '<robosim:weather sky="few_clouds" season="5.3"/>') + "    <robosim:dry_summer>0.9</robosim:dry_summer>\n"
w.put("highland_ground")
beyond("highland", None, None, ground, STEP, 150, 78, least=60)
w.put("highland_beyond")
taken = []


def put(name, a, b, yaw=0.0, r=0.0, sink=0.0):
    w.put(name, round(float(a), 2), round(float(b), 2), round(float(yaw), 3), round(float(height(a, b)[0]) - sink, 3))
    if r:
        taken.append((a, b, r))


turn_at = lambda q, turn: float(np.arctan2(*(bent(q + np.array((np.cos(turn), np.sin(turn)))) - bent(q))[::-1]))
put("landing_pad", 0, 0, 0, 8), put("ground_station", 6, -5, 2.5, 3), put("shed", -12, 11, .4, 4), put("hay_bales", 14, 13, .4, 4), put("tractor_trailer", -15, -10, .6, 5)
put("mosque", *bent(MOSQUE), turn_at(MOSQUE, -.9), 14, .1)
walls = Kit("highland_walls", "Dry stone walls of the village", "Fences")        # one model: a thousand would slow everything down
hard, stones_of = [], lambda: {"stone": [part for parts in street.wall_stone().parts.values() for part in parts]}
for n, (q, turn) in enumerate(houses):
    p, e = bent(q), turn_at(q, turn)
    kind = rng.choice(("house_rural_white", "house_rural_cream", "house_rural_brick", "house_rural_rough", "house_rural_blue", "house_village", "house_cottage"), p=(.24, .19, .17, .16, .09, .10, .05))
    put(kind, *p, e + (PI if rng.random() < .2 else 0), 9, .15)
    for name, share in (("shed", .35), ("hay_bales", .2), ("car_pickup", .10), ("car_saloon_80s", .14), ("tractor", .10)):
        if rng.random() < share:
            c, d = np.array((np.cos(e), np.sin(e))), rng.choice((-1, 1)) * rng.uniform(9.5, 12)
            g = p + c * d + np.array((-c[1], c[0])) * rng.uniform(-5, 5)
            if min(np.hypot(*(bent(curve(o, 2.0)) - g).T).min() for o in LANES) > 4:
                put(name, *g, e + rng.choice((0, PI / 2)) + rng.normal(0, .1), 3)
for q, turn in backs:
    put(rng.choice(("house_earth_roof", "house_ruin", "shed", "house_rural_rough"), p=(.40, .34, .16, .10)), *bent(q), turn_at(q, turn), 6.5, .1)
lanes, stand_ = [bent(curve(o, 1.0)) for o in LANES], np.array([(*bent(h[0]), r) for group, r in ((houses, 7.2), (backs, 5.6)) for h in group] + [(*bent(MOSQUE), 12)])


def wall(points, kind, gaps=.0):
    """Pieces of 3 m one behind the other, where no lane and no house is; some fell down."""
    p = curve(points, WALL * .96)
    for a, b in zip(p, p[1:]):
        g, e = (a + b) / 2, float(np.arctan2(*(b - a)[::-1]))
        if rng.random() < gaps or min(np.hypot(*(o - g).T).min() for o in lanes) < 3.5 or (np.hypot(*(stand_[:, :2] - g).T) < stand_[:, 2]).any():
            continue
        at = (*g, float(height(*g)[0]) - .12)
        walls.copy(kind, WALLS[kind], at, e, rng.uniform(.9, 1.1) if kind == "stone" else 1), hard.append(box((-WALL / 2, -.15, 0), (WALL / 2, .15, 1.1)).moved(at, e)), taken.append((*g, 1.0))


brick = lambda material: lambda: {material: [box((-WALL / 2, -.1, -.5), (WALL / 2, .1, 1.45), skip="c")], "concrete": [box((-WALL / 2, -.15, 1.45), (WALL / 2, .15, 1.52))]}
WALLS = {"stone": stones_of, "white": brick("plaster_white"), "block": brick("blocks"), "plain": brick("plaster_grey")}
for lane in LANES:       # yards lie side by side along the lanes, each behind the wall of its owner, and a wall between two of them
    p = curve(lane, 1.0)
    d = np.gradient(p, axis=0)
    n = np.column_stack([-d[:, 1], d[:, 0]]) / np.hypot(*d.T)[:, None]
    for side in (-1, 1):
        at = 3
        while at < len(p) - 14:
            wide = int(rng.uniform(15, 27))
            part, kind = slice(at, min(at + wide, len(p))), str(rng.choice(tuple(WALLS), p=(.62, .12, .14, .12)))
            deep = rng.uniform(24, 34)
            if rng.random() < .88:
                front = bent(p[part] + side * n[part] * 4.6)
                gate = len(front) // 2 + rng.integers(-3, 4)
                wall(front[:gate - 1], kind), wall(front[gate + 3:], kind)
                i = part.stop - 1
                wall(bent(p[i] + side * n[i] * np.linspace(5, deep, 12)[:, None]), "stone", .1), wall(bent(p[part] + side * n[part] * deep), "stone", .16)
            at += wide
walls.solids.append("<geometry><mesh><uri>model://highland_walls/meshes/hard.obj</uri></mesh></geometry>")
walls.save(), write_obj(OUT / "highland_walls/meshes/hard.obj", hard), (OUT / "highland_walls/library.json").unlink(), w.put("highland_walls")
for a in np.arange(-1700, 1700, 42):       # the line along the road
    p, q = bent((a, ROAD + 12)), bent((a + 40, ROAD + 12))
    if np.abs(p).max() < HALF - 30:
        put("pole_wood", *p, np.arctan2(*(q - p)[::-1]), 2)
boulders = ("rock_large", "rock_block", "rock_flat", "rock_low", "rock_round", "rock_wide", "rock_moss", "rock_needle")
for a, b, kind in stones:
    if kind.startswith("rock") or kind == "ground_rock":
        for _ in range(2):
            q = np.array([a, b]) + rng.normal(0, 32, 2)
            if abs(q).max() < HALF - 30:
                put(boulders[rng.integers(len(boulders))], *q, rng.uniform(0, 6.28), 3, .15)

# ---- trees ----
where, kind = [], []
species = (("lombardy_poplar", 17), ("white_willow", 11), ("almond", 5.5), ("oleaster", 5), ("pedunculate_oak", 9), ("walnut", 10), ("greek_juniper", 4.5), ("hazel", 3.0), ("kermes_oak", 2.1))
def tree(q, k):
    if np.abs(q).max() < HALF - 20:
        where.append(q), kind.append(k)
for a in np.arange(-1700, 1700, 6.5):       # willows and poplars on the stream
    if rng.random() < .62:
        tree(bent((a, STREAM + 8 * np.sin(a / 90) + rng.choice((-1, 1)) * rng.uniform(6, 19))), rng.choice((0, 1, 3, 7), p=(.38, .34, .10, .18)))
for a, n in ((-560, 60), (330, 45), (980, 50)):       # poplars planted for timber
    for i in range(n):
        tree(bent((a + 4.2 * (i // 5), STREAM + 34 + 4.0 * (i % 5))) + rng.normal(0, .25, 2), 0)
for a_, b_, lo, hi in strips:       # thorns on the banks
    if hi - lo > 12 and rng.random() < (.72 if hi > 372 or lo < -640 else .55):
        at, thick = a_, rng.choice((.8, 1.6, 4.5), p=(.45, .3, .25))
        while at < b_:
            at += rng.exponential(thick) + (rng.uniform(12, 60) if rng.random() < .12 else .5)
            tree(bent((min(at, b_), hi + 3.5 * np.sin(at / 37 + hi) + 2 * np.sin(at / 15 + 2 * hi))) + rng.normal(0, .9, 2), rng.choice((7, 8, 3, 2, 4), p=(.50, .38, .05, .05, .02)))
    if rng.random() < .10:
        tree(bent((rng.uniform(a_, b_), hi)), rng.choice((2, 4, 5), p=(.5, .3, .2)))
for k, (_, side, w_) in enumerate(GULLIES):
    for v in rng.uniform(40, 980, 70):
        b = STREAM + side * v
        tree(bent((gully(k, b) + rng.normal(0, w_ * .4), b)), rng.choice((7, 8, 4, 3, 1), p=(.36, .26, .16, .12, .10)))
for _ in range(1100):       # oak and juniper scrub above the fields, in groups
    b = rng.choice((rng.uniform(850, 1650), rng.uniform(-1650, -1070)), p=(.6, .4))
    a = rng.uniform(-1700, 1700)
    if .5 + .5 * np.sin(a / 130 + b / 90) * np.sin(b / 75 + 2) > rng.random() * 1.15:
        tree(bent((a, b)), rng.choice((8, 6, 4, 7), p=(.42, .30, .20, .08)))
for q, turn in houses:
    for _ in range(rng.integers(3, 9)):
        g = bent(q + rng.normal(0, 13, 2))
        if np.hypot(*(g - bent(q))) > 10:
            tree(g, rng.choice((5, 0, 2, 7, 3), p=(.30, .18, .27, .15, .10)))
for i in range(6):       # an orchard beside the pad
    for j in range(8):
        tree(np.array((-46 - 6 * i, -22 + 6 * j)), 2)
where, kind, taken = np.array(where, float), np.array(kind), np.array(taken)
near = np.min(np.hypot(where[:, None, 0] - taken[None, :, 0], where[:, None, 1] - taken[None, :, 1]) - taken[None, :, 2], 1)
q = flat_(where)
free = (near > 1.5) & (np.abs(q[:, 1] - ROAD) > 6)
for lane in LANES:
    free &= np.min(np.hypot(*(bent(curve(lane, 3.0))[None] - where[:, None]).transpose(2, 0, 1)), 1) > 4.2
where, kind = where[free], kind[free]
zs, forest, about, tones, trunks = height(*where.T), {}, {}, {}, []
with Pool(4) as pool:      # each makes the shapes of one species, and they wait in the cache
    pool.map(shapes, [name for name, _ in species])
for i, (name, high) in enumerate(species):
    m = kind == i
    size = high * rng.uniform(.65, 1.2, m.sum())
    made, more, tone, stems = stand(name, np.column_stack([where[m], zs[m]]), size, np.random.default_rng(190 + i), None)
    forest, about, tones = forest | made, about | more, tones | tone
    trunks += [(a, b, z - .3, max(q * .9, .06), h * .65) for (a, b), z, (q, h) in zip(where[m], zs[m], stems) if np.hypot(a, b) < 700 and i < 7]
print(len(where), "trees,", len(trunks), "to hit,", len(houses), "houses")
scatter(OUT, "highland_trees", forest, CREDIT, trunks, tones=tones, about=about)
w.put("highland_trees")
w.text = re.sub(r"(<uri>model://tractor(?:_trailer)?</uri>)", r"\1<static>true</static>", w.text)      # they are parked: no wheel of theirs has to be reckoned
w.save()

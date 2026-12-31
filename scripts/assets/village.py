#!/usr/bin/env python3
"""Builds the world `village` from things of the library: streets with houses, a park to fly from, a school, shops, farms, a power line, wind turbines.
Run library.py first."""
import cv2
import numpy as np
from scipy.ndimage import gaussian_filter, map_coordinates

import fields as F
from build import OUT
from ground import landscape
from plants import scatter, small, tree
from gltf import Part, merge
from trees import stand
from world import World

CREDIT = "Made from images of polyhaven.com and ambientcg.com, which are CC0"
STEP, POINTS = 2.0, 1025
ROW = COLUMN = 512  # the origin
rng = np.random.default_rng(8)
PI = np.pi


def noise(shape, cy, cx, seed):
    r = np.random.default_rng(seed)
    small_ = r.random((shape[0] // cy + 3, shape[1] // cx + 3)).astype(np.float32)
    big = cv2.resize(small_, ((small_.shape[1] - 1) * cx, (small_.shape[0] - 1) * cy), interpolation=cv2.INTER_CUBIC)
    return np.clip(big[:shape[0], :shape[1]], 0, 1)


y, x = np.mgrid[0:POINTS, 0:POINTS].astype(float)
x, y = (x - COLUMN) * STEP, (ROW - y) * STEP
# Flat where the village is; hills all around.
outside = np.hypot(np.maximum(np.abs(x - 10) - 270, 0), np.maximum(np.abs(y - 5) - 225, 0))
hills, rolling = noise((POINTS, POINTS), 190, 190, 21), noise((POINTS, POINTS), 60, 60, 22)
ground = np.clip(outside / 420, 0, 1) ** 1.6 * (70 * (hills - .25) + 14 * (rolling - .5)) + np.clip((outside - 450) / 400, 0, 1) ** 1.5 * 90 * hills
ground = gaussian_filter(ground, 3)
ground[outside < 14] = 0
ground -= ground[ROW, COLUMN]

# What the land looks like from above: lawns in the village, fields beyond, the road that leads away.
lawn, meadow = np.array([37, 69, 52.0]), np.array([43, 76, 65.0])  # BGR
u, v = (x * np.cos(.3) + y * np.sin(.3)) / 210, (-x * np.sin(.3) + y * np.cos(.3)) / 120
u = u + .35 * (np.floor(v) % 2) + .03 * np.sin(v * 5)
key = (np.floor(u).astype(int) * 73856093 ^ np.floor(v).astype(int) * 19349663) & 0xFFFF
border = np.minimum(np.minimum(u % 1, 1 - u % 1) * 210, np.minimum(v % 1, 1 - v % 1) * 120)
wood = np.clip((noise((POINTS, POINTS), 52, 52, 23) + .5 * np.clip((outside - 250) / 400, 0, 1) - .78) / .05, 0, 1) * (outside > 40)
colour = np.where((outside < 6)[..., None], lawn, meadow)
colour = colour * (1 - wood[..., None]) + np.array([26, 42, 34]) * wood[..., None]
road = (abs(y + 30 - 16 * np.sin(np.maximum(abs(x) - 270, 0) / 170) * np.sign(x)) < 4.2) & (abs(x) > 255)
colour = np.where(road[..., None], [62, 60, 60], colour)
colour *= (.80 + .4 * noise((POINTS, POINTS), 7, 7, 24))[..., None]
photo = cv2.resize(np.clip(colour, 0, 255).astype(np.uint8), (2048, 2048), interpolation=cv2.INTER_LINEAR)
landscape("village_ground", ground, STEP, (ROW, COLUMN), photo, [("grass_ground", 2.5, 0), ("aerial_rocks_02", 12, 40)], CREDIT,
          fields=(-COLUMN * STEP, ROW * STEP, (POINTS - 1) * STEP))
free = (outside > 30) & (wood < .15) & ~cv2.dilate(road.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
gardens = [F.Field([(a, c), (b, c), (b, d), (a, d)], crop, angle=turn, lines=0, uneven=.4) for a, b, c, d, crop, turn in ((-136, -56, 132, 192, "wheat", 0), (86, 146, 112, 172, "maize", PI / 2))]      # beside the farms
for g in gardens:
    (a, c), (b, d) = g.corners[0], g.corners[2]
    free |= (x > a) & (x < b) & (y > c) & (y < d)
print(len(F.write(OUT, "village_ground", F.quilt(210, 120, .3, 1100, np.random.default_rng(32)) + gardens, -COLUMN * STEP, ROW * STEP, (POINTS - 1) * STEP, free=free)), "surfaces")


def height(px, py):
    return map_coordinates(ground, [ROW - np.atleast_1d(py) / STEP, COLUMN + np.atleast_1d(px) / STEP], order=1)


w = World("village", "village.py", CREDIT, place=(39.9334, 32.8597, 890), sun=(.55, .62, -.56))
w.put("village_ground")

# ---- streets: a ring around the park, a road through the village, a lane to the south ----
Z = .0
for cx in (-84, 84):
    w.put("road_cross", cx, -30), w.put("road_tee", cx, 64, -PI / 2 if cx < 0 else PI / 2)
    for cy, piece in ((2, "road_straight_40"), (27, "road_crossing"), (42, "road_straight_20")):
        w.put(piece, cx, cy, PI / 2)
w.put("road_tee", 0, -30, PI), w.put("road_tee", 0, 64)
for side in (-1, 1):
    for y0 in (-30, 64):
        w.put("road_straight_40", side * 32, y0), w.put("road_crossing", side * 57, y0), w.put("road_straight_10", side * 67, y0)
    for cx in (116, 156, 196, 236):
        w.put("road_straight_40", side * cx, -30)
w.put("road_straight_40", 0, -62, PI / 2), w.put("road_straight_20", 0, -92, PI / 2), w.put("road_end", 0, -114.5, PI / 2)
w.put("road_straight_40", 0, 96, PI / 2), w.put("road_straight_20", 0, 126, PI / 2)
for i in range(4):
    w.put("road_dirt", 0, 146 + 20 * i, PI / 2)
for cx in (-84, 84):  # out of the ring to the north and to the south
    w.put("road_straight_40", cx, -62, -PI / 2), w.put("road_end", cx, -94.5, PI / 2)
taken = []  # circles without trees


def put(name, x, y, yaw=0.0, r=0.0, z=0.0):
    w.put(name, x, y, yaw, z)
    if r:
        taken.append((x, y, r))


NORTH, SOUTH, EAST, WEST = 0.0, PI, -PI / 2, PI / 2  # on which side of a street a house stands

# ---- the park in the middle ----
put("landing_pad", 0, 0, 0, 12), put("helipad", 34, 38, 0, 13), put("fountain", -14, 20, 0, 5), put("playground", -44, 22, 0, 8), put("target_board", 12, 40, 0, 4)
for i in range(9):
    w.put("footpath", -14, -20.5 + 6 * i, PI / 2) if abs(-20.5 + 6 * i - 20) > 5 else None
for i in range(5):
    w.put("footpath", -22 - 6 * i + 0, 10, 0)
for a, b, turn in ((-18, 14.5, .4), (-9.5, 25, 2.6), (-36, 14, 0), (-52, 14, 0), (-16.5, -4, PI / 2), (-16.5, 32, PI / 2)):
    w.put("bench", a, b, turn)
for a, b in ((-12.4, -16), (-12.4, 4), (-12.4, 34), (-24, 11.5), (-40, 11.5), (-62, 24)):
    put("park_lamp", a, b, 0, 1.5)
put("litter_bin", -16.4, -1.6), put("litter_bin", -34, 14), put("picnic_table", -60, 40, .5, 3), put("picnic_table", -66, 34, 2.2, 3), put("ground_station", 5, -5, 2.5, 4), put("drone_dock", 9, 3, -.6, 3)
for k, (a, b, turn) in enumerate(((46, 4, 0), (60, 12, 1.0), (62, 28, 2.0), (50, -8, -.4))):  # a small course
    put(("gate_square", "gate_round", "gate_arch", "gate_square")[k], a, b, turn, 3)
put("flag_race", 68, 2, 0, 2), put("flag_race", 38, -12, 0, 2)
for cx in np.arange(-72, 73, 4.15):
    if abs(cx + 14) > 4 and abs(cx - 40) > 5:
        w.put("hedge_low", cx, -21.6)

# ---- shops and flats along the road ----
put("mosque", 128, -8, NORTH, 14), put("school", -132, -8, NORTH, 26), put("flats_shop", 28, -44.5, SOUTH, 13), put("flats_shop", 52, -44.5, SOUTH, 13), put("shop_corner", 70, -45, SOUTH, 8), put("kiosk", -74, -41.4, SOUTH, 3)
put("flats_five", -30, -45.5, SOUTH, 13), put("flats_old", -54, -45.5, SOUTH, 13), put("fuel_station", 130, -51, SOUTH, 18), put("parking_lot", 170, -12, 0, 22), put("office_glass", 184, -58, SOUTH, 24)
put("flats_ten", -124, -50, SOUTH, 13), put("flats_ten", -152, -52, SOUTH, 13), put("flats_ten", -180, -50, SOUTH, 13)
put("bus_stop", 40, -36.6, SOUTH), put("bus_stop", -40, -23.4, NORTH)
# ---- houses ----
homes = ("house_family", "house_cottage", "house_village", "house_villa", "house_cottage", "house_family", "house_village")
spots = [(a, 84, NORTH) for a in (-66, -44, -22, 24, 46, 68)] + [(-105, b, WEST) for b in (30, 52)] + [(105, b, EAST) for b in (32, 54)] + [(-19, b, WEST) for b in (-72, -94)] + [(20, b, EAST) for b in (-72, -94)] + [(-20, 104, WEST), (20, 106, EAST), (-104, 76, WEST), (105, 78, EAST)]
for i, (a, b, turn) in enumerate(spots):
    put(homes[i % 7], a, b, turn, 10.5)
    side = np.array([np.cos(turn), np.sin(turn)])
    back = np.array([-np.sin(turn), np.cos(turn)])
    at = np.array([a, b]) + side * 9.2 - back * 6.5
    w.put(("wheelie_bin", "wheelie_bin_blue")[i % 2], *at, turn)
    if i % 3 == 0:
        c = np.array([a, b]) + back * 12
        put("shed", *c, turn, 3)
    if i % 3 == 1:
        c = np.array([a, b]) + back * 11
        put("garden_table", *c, turn + .4, 3)
    low = np.array([a, b]) - back * 10.4
    for s in (-7.8, -4.8, 3.2, 6.2):
        w.put("fence_wood" if i % 2 else "hedge_low", *(low + side * s), turn)
put("house_row", -88 + 46, 118, NORTH, 12), put("house_row", -88 + 28, 118, NORTH, 12), put("garage", 40, 122, SOUTH, 6)
# ---- farms, works and power at the edge ----
put("barn", 40, 160, WEST, 14), put("silo", 66, 160, 0, 10), put("greenhouse", 40, 186, 0, 14), put("greenhouse", 40, 197, 0, 14), put("hay_bales", 24, 148, 0, 4), put("house_villa", -30, 158, WEST, 13)
for i in range(4):
    for j in range(3):
        taken.append((-66 - 20 * i, 142 + 20 * j, 15))
for i in range(3):
    for j in range(3):
        taken.append((96 + 20 * i, 122 + 20 * j, 15))
put("warehouse", 206, 42, SOUTH, 26), put("site_office", 160, 60, NORTH, 6), put("building_shell", 148, 92, 0, 14), put("tower_crane", 128, 88, .5, 5), put("scaffolding", 148, 82.6, 0, 3), put("concrete_pipes", 166, 84, .3, 4), put("pallet_bricks", 162, 78, 0, 2), put("cable_drum", 160, 74, .8, 2), put("transformer_box", 96, -46, SOUTH, 3)
for i in range(4):
    w.put("site_fence", 133 + 10.6 * i, 74.0)
put("water_tower", -196, 30, 0, 8), put("cell_tower", -216, -86, 0, 6)
for i in range(4):
    for j in range(3):
        put("solar_table", -214 + 13.2 * i, 62 + 6.5 * j, 0, 8)
for cx in (-200, 0, 200):
    put("pylon_lattice", cx, -160, 0, 9, height(cx, -160)[0])
for cx in (-100, 100):
    w.put("pylon_wires_200", cx, -160)
for i in range(8):
    put("pole_wood", -160 + 40 * i, 134 - 13.5, 0, 1.5) if not -20 < -160 + 40 * i < 20 else None
for i in range(3):
    w.put("pole_wires_40", -140 + 40 * i, 120.5)
for a, b, turn in ((-420, 330, .1), (-150, 420, 0), (130, 440, -.1), (390, 360, 0)):
    put("wind_turbine", a, b, turn, 20, float(height(a, b)[0]) - .1)
# ---- lamps, signs, cars, small things ----
for cx in (-230, -200, -170, -140, -110, -57, -28, 28, 57, 110, 140, 170, 200, 230):
    w.put("street_lamp", cx, -24.9)
for cx in (-57, -28, 28, 57):
    w.put("street_lamp", cx, 69.1)
for cy in (-4, 22, 48):
    w.put("street_lamp", -79.0, cy, -PI / 2), w.put("street_lamp", 79.0, cy, PI / 2)
for cy in (-58, -84):
    w.put("street_lamp", 5.1, cy, -PI / 2)
for cx, cy, turn in ((-94, -36, 0), (74, -24, PI), (-74, -24, PI), (94, -36, 0)):
    w.put("traffic_light" if turn else "traffic_light_green", cx + (0 if turn == 0 else 0), cy, turn)
for name, a, b, turn in (("sign_speed_30", -250, -36.2, -PI / 2), ("sign_speed_50", 250, -23.8, PI / 2), ("sign_children", -160, -36.2, -PI / 2), ("sign_parking", 150, -24.4, PI / 2), ("sign_stop", 5, 58, 0), ("sign_yield", -5, -36, PI), ("sign_crossing", -64, -35.0, -PI / 2), ("sign_crossing", 64, -25, PI / 2)):
    w.put(name, a, b, turn)
put("sign_direction", -238, -37.6, -PI / 2, 3), put("billboard", 104, -40, -PI / 2 + .5, 4)
for a, b in ((34, -38.2), (-26, -38.4), (60, -38), (118, -24)):
    w.put("bench", a, b, PI if b < -30 else 0), w.put("litter_bin", a + 2, b)
for a, b in ((20, -38.4), (44, -38.6), (-36, -38.6), (-48, -38.6), (-118, -23), (-146, -23)):
    w.put("planter", a, b)
w.put("bike_stand", -112, -22), w.put("post_box", 76, -36.4, PI), w.put("fire_hydrant", 22, -35.0), w.put("fire_hydrant", -78.6, 14), w.put("charging_station", 152, -22.3, PI)
cars = ("car_hatchback", "car_saloon", "car_suv", "car_compact", "car_estate_80s", "car_pickup", "car_coupe", "robosim_van")
for i, (a, b, turn) in enumerate(((20, -32.0, 0), (-36, -27.9, PI), (-130, -32, 0), (146, -28, PI), (-85.9, 34, -PI / 2), (85.8, 12, PI / 2), (36, 62, 0), (-50, 66, PI), (1.9, -70, PI / 2), (-2, 100, -PI / 2))):
    w.put(cars[i % 8], a, b, turn, .03)
for i, cx in enumerate((-17.5, -12.5, -7.5, -2.5, 5, 12.5, 17.5)):
    w.put(cars[(i * 3 + 1) % 8], 170 + cx, -12 + (6.2 if i % 2 else -6.2), PI / 2 if i % 2 else -PI / 2, .03)
w.put("robosim_van", 200, 22, .2), w.put("car_box_truck", 212, 24, PI / 2)

# ---- trees ----
taken = np.array(taken)
roads = lambda px, py: (np.abs(py + 30) < 8.5) | ((np.abs(py - 64) < 8.5) & (np.abs(px) < 100)) | ((np.abs(np.abs(px) - 84) < 8.5) & (py > -112) & (py < 74)) | ((np.abs(px) < 8.5) & (((py < -28) & (py > -130)) | ((py > 60) & (py < 232))))


def clear_of(p, more=1.0):
    return ~roads(p[:, 0], p[:, 1]) & np.all(np.hypot(p[:, None, 0] - taken[None, :, 0], p[:, None, 1] - taken[None, :, 1]) > taken[None, :, 2] * more + 2.5, 1)


street = np.array([(a, b) for a in np.arange(-240, 241, 17.0) for b in (-20.3,)] + [(a, 55.6) for a in np.arange(-70, 71, 17.5)] + [(s * 75.3, b) for s in (-1, 1) for b in (-10, 12, 34, 50)], float)
inner = np.column_stack([rng.uniform(-255, 255, 900), rng.uniform(-150, 215, 900)])
inner = inner[clear_of(inner) & ~((np.abs(inner[:, 0]) < 72) & (inner[:, 1] > -20) & (inner[:, 1] < 54) & (rng.random(900) < .72)) & (np.hypot(*inner.T) > 26)]
keep = []
for p in inner:  # not too close to one another
    if all(np.hypot(*(p - q)) > 7.5 for q in keep):
        keep.append(p)
inner = np.array(keep[:170])
half = STEP * 505
px, py = rng.uniform(-half, half, (2, 60000))
r, c = np.round(ROW - py / STEP).astype(int), np.round(COLUMN + px / STEP).astype(int)
row = (border[r, c] < 4) & (key[r, c] % 5 < 2) & (outside[r, c] > 30)
ok = ((wood[r, c] > .5) & (rng.random(len(r)) < .55)) | row | ((rng.random(len(r)) < .006) & (outside[r, c] > 20))
ok &= ~road[r, c] & (np.hypot(px + 420, py - 330) > 25)
far = np.column_stack([px[ok], py[ok]])
forest, trunks, about, tones = {}, [], {}, {}
species = (("silver_linden", 11.3), ("norway_maple", 10.7), ("birch", 13.3), ("pedunculate_oak", 14.3), ("lombardy_poplar", 17), ("spruce", 0), ("cypress", 10.3), ("olive", 5.4), ("oriental_plane", 14), ("weeping_willow", 10))
where = np.concatenate([street, inner, far])
kind = np.concatenate([np.zeros(len(street), int), rng.choice(len(species), len(inner), p=(.14, .14, .16, .08, .08, .08, .12, .08, .08, .04)), rng.choice((3, 1, 5, 2), len(far), p=(.34, .18, .30, .18))])
zs = height(where[:, 0], where[:, 1])
for i, (name, high) in enumerate(species):
    m = kind == i
    size = rng.uniform(.82, 1.15, m.sum()) * np.where(np.arange(len(where))[m] < len(street), .78, 1)
    turn = rng.uniform(0, 6.28, m.sum())
    close = np.hypot(where[m][:, 0], where[m][:, 1]) < 330
    if high:
        many = np.arange(len(where))[m] >= len(street) + len(inner)
        kinds, more, tone, stems = stand(name, np.column_stack([where[m], zs[m]]), high * size, np.random.default_rng(60 + i), many if many.any() else None)
        forest, about, tones = forest | kinds, about | more, tones | tone
        trunks += [(a, b, z - .3, max(q * .9, .06), h * .65) for (a, b), z, (q, h) in zip(where[m][close], zs[m][close], stems[close])]
        continue
    parts, natural, radius, levels = tree(name)
    forest[name] = (parts, np.column_stack([where[m], zs[m], turn, size]), levels)
    trunks += [(a, b, z - .3, max(radius * k * .9, .06), natural * k * .65) for (a, b), z, k in zip(where[m][close], zs[m][close], size[close])]
print(len(where), "trees,", len(trunks), "to hit")
scatter(OUT, "village_trees", forest, CREDIT, trunks, tones=tones, about=about)
w.put("village_trees")

# ---- grass in the park and in the gardens ----
tufts = [g["all"] for g in small("grass_medium_01", [f"grass_medium_01_{n}_LOD0" for n in ("tall_a", "tall_b", "tall_c")]).values()]
grass = {}
for i in range(4):
    patch = []
    for k in range(24):
        q = tufts[k % 3][0].moved((0, 0, 0), rng.uniform(0, 6.28))
        q.p = q.p * [1, 1, .42] * rng.uniform(.6, 1.1)
        patch.append(q.moved((*rng.uniform(-.8, .8, 2), -.02)))
    few = [Part(q.material, (q.p - q.p.mean(0) * [1, 1, 0]) * [2.1, 2.1, 1.1] + q.p.mean(0) * [1, 1, 0], q.n, q.uv, q.index) for q in patch[:7]]
    g = np.column_stack([rng.uniform(-120, 120, 8200), rng.uniform(-60, 112, 8200)])
    hard = np.array([(0, 0, .9), (34, 38, 10.3), (-14, 20, 2.8), (12, 40, 2.6), (-44, 22, 5.8)])
    ok = ~roads(g[:, 0] * 1.0, g[:, 1]) & np.all(np.hypot(g[:, None, 0] - hard[:, 0], g[:, None, 1] - hard[:, 1]) > hard[:, 2] + .6, 1) & ~((np.abs(g[:, 0] + 14) < 1.9) & (g[:, 1] > -24) & (g[:, 1] < 34)) & ~((np.abs(g[:, 1] - 10) < 1.9) & (g[:, 0] < -18) & (g[:, 0] > -50))
    solid = np.array([(a, b, r_ * .62) for a, b, r_ in taken if r_ > 5 and not (abs(a) < 70 and -20 < b < 55)])
    ok &= np.all(np.hypot(g[:, None, 0] - solid[:, 0], g[:, None, 1] - solid[:, 1]) > solid[:, 2] + .5, 1)
    g = g[ok]
    grass[f"patch{i}"] = ({"all": (merge(patch), tufts[0][1])}, np.column_stack([g, np.zeros(len(g)), rng.uniform(0, 6.28, len(g)), rng.uniform(.8, 1.15, len(g))]), {"all": [(15, merge(few)), (50, None)]})
scatter(OUT, "village_grass", grass, CREDIT)
w.put("village_grass")
w.save()

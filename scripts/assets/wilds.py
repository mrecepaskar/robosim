"""Builds a world of untouched land from its heights and a list of what lies on it: the picture from above, the surfaces near by, stones, and plants."""
import sys
from multiprocessing import Pool

import cv2
import numpy as np
from scipy.ndimage import gaussian_filter, map_coordinates

import fields as F
from beyond import beyond
from build import OUT
from erode import light
from ground import landscape
from plants import scatter
from trees import shapes, stand
from wild import A, boulders, crisp, dusty, fbm, hollow, over, picture, slope, smooth, strewn
from world import World

CREDIT = "Shaped here by running water, wind and ice, with surfaces made plant by plant and stone by stone; images of rock from polyhaven.com, which are CC0"


class Land:
    def __init__(self, name, h, metres, pixels=6144, seed=5):
        """h: heights, north up; the world begins at the middle, which becomes height 0."""
        self.name, self.metres, self.pixels, self.n = name, metres, pixels, len(h)
        self.step, self.m = metres / (self.n - 1), self.n // 2
        self.zero = float(h[self.m, self.m])
        self.h = h - self.zero
        self.y, self.x = np.mgrid[0:self.n, 0:self.n] * self.step - metres / 2
        self.y = -self.y
        self.steep, self.low, self.wide_low = slope(h, metres), hollow(h, metres, 7), hollow(h, metres, 40)
        self.colour, self.edges, self.kinds = np.zeros((self.n, self.n, 3), np.float32), [], []
        self.which, self.grain = np.zeros((self.n, self.n), np.uint8), np.full((self.n, self.n), .06, np.float32)
        self.rng, self.places, self.models, self.cover = np.random.default_rng(seed), None, [], None

    def noise(self, widest, seed, *more):
        return fbm(self.n, self.metres, widest, seed, *more)

    def look(self, a, x, y):
        k = (self.n - 1) / self.metres
        return map_coordinates(np.float32(a), [(self.metres / 2 - y) * k, (x + self.metres / 2) * k], order=1, mode="nearest")

    def lay(self, colour, share, surface=None, grain=.06, sharp=False, **more):
        """Something on what is there: its colour (one, or a picture), how much of a place it covers, the surface of the library that it shows near by (None: the images of the ground,
        for cliffs; "": as what is below); sharp: its border is ragged at each stone, not soft; more: of a Field, and `height` in metres where it is not that of the library."""
        colour = np.broadcast_to(np.float32(colour), self.colour.shape)
        share = np.broadcast_to(np.float32(share), self.h.shape)
        for edge in self.edges:
            edge[1][:] *= 1 - share
        if sharp:
            self.edges.append((colour.copy(), share.copy()))
        self.colour = over(self.colour, colour, share)
        self.grain += (grain - self.grain) * share
        if surface != "":
            number = 0
            if surface:
                kind = (surface, tuple(sorted(more.items())))
                if kind not in self.kinds:
                    self.kinds.append(kind)
                number = self.kinds.index(kind) + 1
            self.which[share > .5] = number

    def paint(self):
        n = (self.pixels, self.pixels)
        big = lambda a, how=cv2.INTER_LINEAR: cv2.resize(np.float32(a), n, interpolation=how)
        three = lambda a: np.dstack([big(a[..., k], cv2.INTER_CUBIC) for k in range(3)])
        self.photo, fine = three(self.colour), fbm(self.pixels, self.metres, 4, 21, 1.3, .8)
        for colour, share in self.edges:
            self.photo = over(self.photo, three(colour), crisp(share, fine, self.pixels) * big(share > .02))
        self.edges = []
        self.photo *= np.exp(big(self.grain) * fine)[..., None]
        return self.photo

    def stones(self, sets, kinds, pick=None):
        """sets: (number tried, odds as a picture, least, most metres across); kinds: colours; pick: gives the kind from x, y, z."""
        rows, half = [], self.metres / 2 - 4
        for number, odds, least, most in sets:
            x, y = self.rng.uniform(-half, half, (2, number))
            ok = (self.rng.random(number) < self.look(odds, x, y)) & (np.hypot(x, y) > 14) & (self.look(self.steep, x, y) < 50)        # nothing lies on a wall
            x, y = x[ok], y[ok]
            r, z = least * (most / least) ** (self.rng.random(len(x)) ** 2.8), self.look(self.h, x, y)
            rows.append(np.column_stack([x, y, z - .15 * r, r, pick(x, y, z) if pick else self.rng.integers(0, len(kinds), len(x))]))
        self.places, self.stone_kinds = np.concatenate(rows), kinds
        self.photo = strewn(self.photo, self.metres, self.places, kinds)

    def grow(self, species, close, number, clear=22, shade=.55):
        """species: (name, usual height, share or a picture of it); close: how densely they stand, 0 to 1."""
        half = self.metres / 2 - 20
        x, y = self.rng.uniform(-half, half, (2, number))
        ok = (self.rng.random(number) < self.look(close, x, y)) & (np.hypot(x, y) > clear)
        self.where, self.species = np.column_stack([x, y])[ok], species
        odds = np.stack([np.full(len(self.where), float(s[2])) if np.isscalar(s[2]) else self.look(s[2], *self.where.T) for s in species], 1)
        odds = np.cumsum(odds / odds.sum(1, keepdims=True), 1)
        self.kind = (self.rng.random(len(odds))[:, None] > odds).sum(1).clip(0, len(species) - 1)
        self.shade = shade

    def seen(self, file, water=None, at=None):
        """Only a picture from above, to look at while one works on it. water: (depth as a picture, colour of light that it takes per metre)."""
        lit = .35 + .8 * cv2.resize(light(self.h, self.metres), (self.pixels, self.pixels))[..., None]
        seen = self.photo
        if hasattr(self, "where"):
            w = self.where
            seen = strewn(seen, self.metres, np.column_stack([w, w[:, 0] * 0, 3.6 + 0 * w[:, 0], 0 * w[:, 0]]), [(.045, .06, .025)])
        if water:
            deep = cv2.resize(np.float32(water[0]), (self.pixels, self.pixels)).clip(0, 40)[..., None]
            seen = seen * np.exp(-deep * A(water[1])) * np.where(deep > 0, .8, 1)
        seen = picture(seen * lit)
        k = self.pixels // 2 - 500
        u, v = (k, k) if at is None else (int(k + at[0] * self.pixels / self.metres), int(k - at[1] * self.pixels / self.metres))
        cv2.imwrite(file, np.hstack([cv2.resize(seen, (1000, 1000), interpolation=cv2.INTER_AREA), seen[v:v + 1000, u:u + 1000]]))
        sys.exit()

    def write(self, rocks=(("aerial_rocks_02", 14, 0), ("rock_face_03", 9, 46)), dust=True, rock_image="rock_face_03"):
        name, half, n = self.name, self.metres / 2, self.pixels
        if hasattr(self, "where") and len(self.where):
            stands = np.histogram2d(-self.where[:, 1], self.where[:, 0], n // 4, [[-half, half]] * 2)[0] > 0
            self.photo = over(self.photo, self.photo * self.shade, .6 * gaussian_filter(cv2.resize(stands.astype(np.float32), (n, n)), 2))
        landscape(f"{name}_ground", self.h, self.step, (self.m, self.m), picture(self.photo), list(rocks), CREDIT, fields=(-half, half, self.metres))
        kinds = [F.Field([], {1: F.Look(what, dict(more).get("height", 0))}, lines=0, drawn=True, wild=True, **{"uneven": .5, "soft": 1.5, **{k: v for k, v in more if k != "height"}}) for what, more in self.kinds]
        print(*F.paint(OUT, f"{name}_ground", kinds, self.which[:-1, :-1], -half, half, self.metres))
        self.models.append(f"{name}_ground")
        if self.places is not None and len(self.places):
            print("stones", *boulders(f"{name}_stones", self.places, self.stone_kinds, CREDIT, image=rock_image))
            self.models.append(f"{name}_stones")
        if hasattr(self, "where") and len(self.where):
            zs, forest, about, tones, trunks = self.look(self.h, *self.where.T), {}, {}, {}, []
            with Pool(3) as pool:
                pool.map(shapes, [s[0] for s in self.species])
            for i, (tree, high, _) in enumerate(self.species):
                k = self.kind == i
                if not k.any():
                    continue
                size = high * self.rng.uniform(.55, 1.3, k.sum())
                made, more, tone, stems = stand(tree, np.column_stack([self.where[k], zs[k]]), size, np.random.default_rng(290 + i), None)
                forest, about, tones = forest | made, about | more, tones | tone
                trunks += [(a, b, z - .3, max(r * .9, .06), t * .65) for (a, b), z, (r, t) in zip(self.where[k], zs[k], stems) if np.hypot(a, b) < 500 and high > 3]
            scatter(OUT, f"{name}_trees", forest, CREDIT, trunks, tones={k: (1, 1, 1) for k in tones}, about=about)
            if dust:
                dusty(OUT / f"{name}_trees")
            self.models.append(f"{name}_trees")

    def world(self, place, sun=(.66, .40, -.58), season=7.2, sky="few_clouds", dry=None, hills=(190, 81, 170), more=(), pad=True, rim=None, sea=None, seen=None, above=None, real=None):
        """hills: how high they are beyond the square, their seed, the least height; more: models that were written besides."""
        w = World(self.name, f"{self.name}.py", CREDIT, place=place, sun=sun)
        w.text = w.text.replace('<robosim:weather sky="few_clouds"/>', f'<robosim:weather sky="{sky}" season="{season}"/>')
        if dry is not None:
            w.text += f"    <robosim:dry_summer>{dry}</robosim:dry_summer>\n"
        beyond(self.name, None, None, self.h if rim is None else rim, self.step, hills[0], hills[1], least=hills[2], seen=self.photo if seen is None else seen, sea=sea, above=above, real=real)
        for model in (*self.models, f"{self.name}_beyond", *more):
            w.put(model)
        if pad:
            w.put("landing_pad", 0, 0, 0, 0), w.put("ground_station", 6, 5, 2.5, 0)
        w.save()

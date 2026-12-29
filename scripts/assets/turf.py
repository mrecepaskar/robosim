"""The plants of a meadow: tufts of blades with stalks, herbs and what is dry, drawn on cards that stand so close that they hide the ground."""
import cv2
import numpy as np
from PIL import Image

from gltf import CACHE, Part, merge

SIZE, CELLS = 2048, 2           # four kinds of tufts in a picture
WIDE, HIGH = .62, .46           # metres that one of them shows


def picture(name, colour, seed=1):
    """An image with holes. colour: of the meadow, 0 to 255, red first."""
    file = CACHE / "baked" / f"turf_{name}.png"
    file.parent.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(seed)
    n = SIZE // CELLS
    whole = np.zeros((SIZE, SIZE, 4), np.float32)
    base = (np.array(colour, float) / 255) ** 2.2
    green, dry = base * [.95, 1.15, .75], base.mean() * np.array([2.5, 2.1, 1.25])
    for kind in range(CELLS * CELLS):
        cell = np.zeros((n, n, 4), np.uint8)
        blades = []
        for _ in range((150, 120, 130, 95)[kind]):
            foot, high = rng.normal(.5, .19), rng.beta(2.2, 2.6) * (.95, .8, .75, .9)[kind]
            lean, bend = rng.normal(0, .16), rng.normal(0, .30)
            old = rng.random() < (.10, .16, .10, .55)[kind]
            tone = (dry if old else green * [rng.uniform(.75, 1.3), 1, rng.uniform(.7, 1.3)]) * rng.uniform(.55, 1.35)
            blades.append((rng.random(), "blade", foot, high, lean, bend, rng.uniform(.0035, .0075), tone))
        for _ in range((5, 16, 5, 9)[kind]):                                        # stalks with ears
            blades.append((rng.uniform(.3, 1), "ear", rng.normal(.5, .19), rng.uniform(.6, .97), rng.normal(0, .10), rng.normal(0, .16), .0028, dry * rng.uniform(.6, 1.05)))
        for _ in range((0, 2, 11, 1)[kind]):                                        # herbs with a flower: white, yellow, violet
            blades.append((rng.uniform(.5, 1), "flower", rng.normal(.5, .2), rng.uniform(.35, .85), rng.normal(0, .12), rng.normal(0, .15), .003, green * .8))
        for _ in range((8, 8, 34, 5)[kind]):                                        # broad leaves near the ground
            blades.append((rng.random(), "leaf", rng.normal(.5, .2), rng.uniform(.10, .42), rng.normal(0, .35), rng.normal(0, .3), rng.uniform(.012, .024), green * rng.uniform(.5, 1.1)))
        tint = lambda c: tuple(int(v) for v in np.clip(np.asarray(c), 0, 1) ** (1 / 2.2) * 255) + (255,)
        for depth, what, foot, high, lean, bend, wide, tone in sorted(blades, key=lambda b: b[0]):
            t = np.linspace(0, 1, 15)
            x = foot + lean * high * t + bend * high * t ** 2.2
            y = high * t * (1 - .25 * abs(bend) * t)
            shape = {"blade": 1 - t ** 1.7, "leaf": np.sin(np.pi * np.clip(t * .97, 0, 1)) ** .7, "ear": np.full(15, .5), "flower": np.full(15, .5)}[what] * wide
            way = np.column_stack([np.gradient(x), np.gradient(y)])
            way /= np.linalg.norm(way, axis=1, keepdims=True)
            side = np.column_stack([-way[:, 1], way[:, 0]]) * shape[:, None]
            at = np.column_stack([x, y])
            put = lambda p: np.round((np.asarray(p) * [1, -1] + [0, .995]) * n * 16).astype(np.int32)
            for k in range(14):             # dark at the foot, where the others stand around it
                light = (.30 + .85 * min(1, y[k] / .38)) * (.8 + .3 * depth)
                for half, more in ((side, 1.12), (-side, .84)):     # folded along the middle
                    cv2.fillPoly(cell, [put([at[k], at[k + 1], at[k + 1] + half[k + 1], at[k] + half[k]])], tint(tone * light * more), cv2.LINE_8, 4)
            if what == "ear":
                for u in np.linspace(.72, 1, 16):
                    i = u * 14
                    p = [np.interp(i, range(15), x) + rng.normal(0, .006), np.interp(i, range(15), y)]
                    cv2.ellipse(cell, tuple(int(v) for v in put(p)), (int(n * .0075 * 16), int(n * .0032 * 16)), 60 * rng.choice([-1, 1]), 0, 360, tint(tone * rng.uniform(.8, 1.3)), -1, cv2.LINE_8, 4)
            if what == "flower":
                colour_ = ((.75, .75, .70), (.72, .50, .03), (.30, .16, .42))[rng.choice(3, p=(.5, .35, .15))]
                for _ in range(9):
                    a = rng.uniform(0, 6.28)
                    cv2.circle(cell, tuple(int(v) for v in put([x[-1] + .009 * np.cos(a), y[-1] + .006 * np.sin(a)])), int(n * .0055 * 16), tint(np.array(colour_) * rng.uniform(.6, 1)), -1, cv2.LINE_8, 4)
        r, c = divmod(kind, CELLS)
        whole[r * n:(r + 1) * n, c * n:(c + 1) * n] = cell
    solid = whole[..., 3] > 0
    rgb = whole[..., :3]
    rgb[~solid] = rgb[solid].mean(0)
    Image.fromarray(np.dstack([rgb, whole[..., 3]]).astype(np.uint8), "RGBA").resize((SIZE // 2, SIZE // 2), Image.BOX).save(file)
    return file


def card(rng, kind, size, high):
    """One tuft, bent back a little, standing on the origin; it takes the light of the ground."""
    turn, back = rng.uniform(0, 6.28), rng.uniform(.10, .55)
    along, away = np.array([np.cos(turn), np.sin(turn), 0]), np.array([-np.sin(turn), np.cos(turn), 0])
    r, c = divmod(kind, CELLS)
    flip = rng.random() < .5
    p, uv, n = [], [], []
    for t in (0, .5, 1):
        for x in (0, 1):
            p.append(along * (x - .5) * WIDE * size + away * back * t ** 1.6 * HIGH * high + [0, 0, HIGH * high * t * (1 - .12 * back * t) - .015])
            uv.append(((c + .01 + .98 * (1 - x if flip else x)) / CELLS, (r + .995 - .985 * t) / CELLS))
            normal = np.array([0, 0, 1]) + .22 * along * (x - .5) - .18 * away
            n.append(normal / np.linalg.norm(normal))
    return Part("", np.array(p), np.array(n), np.array(uv), np.array([[0, 1, 3], [0, 3, 2], [2, 3, 5], [2, 5, 4]]))


def patches(file, high=1.0, seed=1, wide=1.5):
    """Three patches of tufts with a simpler one for the distance: [(near, far)], and what scatter() takes as their image."""
    rng = np.random.default_rng(seed)
    out = []
    for _ in range(3):
        make = lambda many, size, tall: merge([card(rng, int(rng.choice(4, p=(.46, .20, .20, .14))), size * rng.uniform(.8, 1.2), high * tall * rng.uniform(.55, 1.15)).moved((*rng.uniform(-wide / 2, wide / 2, 2), 0)) for _ in range(many)])
        out.append((make(30, 1, 1), make(9, 2.1, 1.05)))
    return out, {"color": file}

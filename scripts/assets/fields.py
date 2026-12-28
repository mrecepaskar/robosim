"""Fields on a ground: what grows where, how it was sown, driven through and cut. Writes what M_Terrain reads:
map.png   one pixel a metre or less: number of the field, distance to its edge
data.png  a column for each field: where it lies, its rows, its crop, its colours
N_colour.png, N_shape.png  the crops from above, see crops.py"""
from dataclasses import dataclass, field

import cv2
import numpy as np

STANDING, STUBBLE, BARE, RIDGES = 0, 1, 2, 3
FAR = 200.0  # m, distances to the edge end here


@dataclass
class Field:
    corners: list                 # x, y in metres, north up
    crop: int                     # number of its picture
    height: float = .9            # m
    angle: float = 0.0            # of the rows, radians from the x axis
    state: int = STANDING
    lines: float = 24.0           # m between the tramlines, the width of the sprayer; 0: none
    gauge: float = 1.9            # m from wheel to wheel
    wheel: float = .42            # m
    lodged: float = 0.0           # share that lies flat
    uneven: float = .5            # 0 a carpet .. 1 poor and patchy
    tint: tuple = (1, 1, 1)
    worn: float = .5              # how bare the wheels leave the ground, 0..1
    soil: tuple = (1, 1, 1)
    weeds: float = .0             # share of the stubble that is green again, 0..1


def pack(value, low, high):
    n = int(round(np.clip((value - low) / (high - low), 0, 1) * 65535))
    return n >> 8, n & 255


def write(folder, fields, west, north, size, pixels=2048):
    """west, north: the corner of the square of `size` metres that the map shows."""
    k = pixels / size
    number, away = np.zeros((pixels, pixels), np.uint8), np.zeros((pixels, pixels), np.float32)
    data = np.zeros((8, 256, 4), np.uint8)  # red, green, blue, alpha
    fine = 4
    for i, f in enumerate(fields, 1):
        c = np.array(f.corners, float)
        at = np.column_stack([(c[:, 0] - west) * k, (north - c[:, 1]) * k])
        yy, xx = np.mgrid[0:pixels, 0:pixels] + .5
        inside = np.zeros((pixels, pixels), np.uint8)
        cv2.fillPoly(inside, [np.round((at - .5) * 256).astype(np.int32)], 1, shift=8)
        rows, cols = np.nonzero(cv2.dilate(inside, np.ones((3, 3), np.uint8)))
        p = np.column_stack([xx[rows, cols], yy[rows, cols]])
        best = np.full(len(p), 1e9)
        for a, b in zip(at, np.roll(at, -1, 0)):
            t = np.clip(((p - a) @ (b - a)) / ((b - a) @ (b - a)), 0, 1)
            best = np.minimum(best, np.linalg.norm(p - a - t[:, None] * (b - a), axis=1))
        best = np.where(inside[rows, cols] > 0, best, -best) / k
        take = (inside[rows, cols] > 0) | (number[rows, cols] == 0)
        number[rows[take], cols[take]], away[rows[take], cols[take]] = i, best[take]
        m = c.mean(0)
        data[0, i] = (*pack(m[0], -8192, 8192), *pack(m[1], -8192, 8192))
        data[1, i] = (*pack(f.angle % (2 * np.pi), 0, 2 * np.pi), round(min(f.height, 5.1) * 50), f.state)
        data[2, i] = (f.crop, round(f.lines * 5), round(f.gauge * 50), round(f.wheel * 200))
        data[3, i] = (*np.clip(np.round(np.array(f.tint) * 100), 0, 255), round(f.lodged * 255))
        data[4, i] = (*np.clip(np.round(np.array(f.soil) * 100), 0, 255), round(f.uneven * 255))
        data[5, i] = (round(f.worn * 255), round(f.weeds * 255), 0, 255)
    d = np.round((np.clip(away, -4, FAR - 4) + 4) / FAR * 65535).astype(np.uint16)
    cv2.imwrite(f"{folder}/map.png", np.dstack([d & 255, d >> 8, number]).astype(np.uint8))
    cv2.imwrite(f"{folder}/data.png", data[..., [2, 1, 0, 3]])

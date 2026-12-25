#!/usr/bin/env python3
"""Puts the many boxes and cylinders of a model that never moves into one mesh for collisions. The physics engine looks at every shape in
every step, at those that stand still, too: a city of 2500 of them cost 1.6 ms a step.
usage: solid.py MODEL_NAME..."""
import re
import sys
from pathlib import Path

import numpy as np

MODELS = Path(__file__).resolve().parents[2] / "assets/models"
SHAPE = re.compile(r'\n?[ \t]*<collision name="[^"]*">\s*<pose>([^<]*)</pose>\s*<geometry>\s*(?:<box>\s*<size>([^<]*)</size>\s*</box>|'
                   r'<cylinder>\s*<radius>([^<]*)</radius>\s*<length>([^<]*)</length>\s*</cylinder>)\s*</geometry>\s*</collision>')


def prism(corners, height):
    """Upright, closed, seen from outside counter-clockwise."""
    n = len(corners)
    points = np.vstack([np.column_stack([corners, np.full(n, z)]) for z in (-height / 2, height / 2)])
    sides = [f for i in range(n) for j in [(i + 1) % n] for f in ((i, j, n + j), (i, n + j, n + i))]
    ends = [f for i in range(1, n - 1) for f in ((0, i + 1, i), (n, n + i, n + i + 1))]
    return points, np.array(sides + ends)


def merge(name):
    folder = MODELS / name
    file = folder / "model.sdf"
    text = file.read_text()
    points, faces, count = [], [], 0
    for pose, box, radius, length in SHAPE.findall(text):
        x, y, z, roll, pitch, yaw = map(float, pose.split())
        if roll or pitch:
            raise SystemExit(f"{name}: a shape that is not upright")
        if box:
            a, b, height = map(float, box.split())
            corners = np.array([(-a, -b), (a, -b), (a, b), (-a, b)]) / 2
        else:
            around, height = np.arange(8) * np.pi / 4, float(length)
            corners = float(radius) * 1.04 * np.column_stack([np.cos(around), np.sin(around)])  # as wide as the circle in the mean
        p, f = prism(corners, height)
        c, s = np.cos(yaw), np.sin(yaw)
        points.append(p @ np.array([(c, s, 0), (-s, c, 0), (0, 0, 1)]) + (x, y, z))
        faces.append(f + count + 1)
        count += len(p)
    if len(points) < 2:
        return
    (folder / "meshes").mkdir(exist_ok=True)
    with open(folder / "meshes/solid.obj", "w") as out:
        p, f = np.vstack(points), np.vstack(faces)
        out.writelines("v %.3f %.3f %.3f\n" % tuple(v) for v in p)
        n = np.cross(p[f[:, 1] - 1] - p[f[:, 0] - 1], p[f[:, 2] - 1] - p[f[:, 0] - 1])  # the physics engine wants normals
        out.writelines("vn %.4f %.4f %.4f\n" % tuple(v) for v in n / np.linalg.norm(n, axis=1)[:, None])
        out.writelines("f %d//%d %d//%d %d//%d\n" % (a, i, b, i, c, i) for i, (a, b, c) in enumerate(f, 1))
    whole = f'\n      <collision name="solid"><geometry><mesh><uri>model://{name}/meshes/solid.obj</uri></mesh></geometry></collision>'
    first = SHAPE.search(text).start()
    file.write_text(text[:first] + whole + SHAPE.sub("", text[first:]))
    print(name, len(points), "shapes in one mesh")


if __name__ == "__main__":
    for model in sys.argv[1:]:
        merge(model)

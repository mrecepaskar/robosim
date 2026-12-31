"""Training data: a host that draws one colour, and what the files say about things in known places.

dataset_test.py CORE SOURCE_FOLDER OUTPUT_FOLDER"""
import ctypes as C
import json
import math
import os
import re
import shutil
import sys

import numpy as np
from PIL import Image

core, source, out = sys.argv[1:4]
failures = 0


def near(what, got, want, tolerance):
    global failures
    ok = abs(got - want) <= tolerance
    failures += not ok
    print(f"{'ok  ' if ok else 'FAIL'} {what}: {got:.4f}, expected {want:.4f}")


class Config(C.Structure):
    _fields_ = [("abi", C.c_uint32), ("world", C.c_char_p), ("server", C.c_char_p), ("record", C.c_char_p)]


class Camera(C.Structure):
    _fields_ = [("id", C.c_uint64), ("color", C.c_int32), ("depth", C.c_int32), ("width", C.c_uint32), ("height", C.c_uint32),
                ("numbers", C.c_double * 6), ("topic", C.c_char * 256), ("side_count", C.c_uint32), ("sides", C.c_double * 24),
                ("version", C.c_uint32), ("manual_exposure", C.c_int32), ("glass", C.c_double * 7)]


class Pose(C.Structure):
    _fields_ = [("id", C.c_uint64), ("pose", C.c_double * 7), ("frame", C.c_uint32)]


lib = C.CDLL(core)
lib.rs_open.restype = C.c_void_p
lib.rs_cameras.restype = lib.rs_poses.restype = C.c_size_t
lib.rs_collected.restype = C.c_uint64
err = C.create_string_buffer(512)
abi = int(re.search(r"RS_ABI_VERSION (\d+)", open(source + "/include/robosim/core.h").read()).group(1))
world = lib.rs_open(C.byref(Config(abi, (source + "/tests/dataset.sdf").encode(), (source + "/config/server.config").encode(), None)), err, 512)
assert world, err.value
world = C.c_void_p(world)
shutil.rmtree(out, ignore_errors=True)
every = C.c_double(0.2)
near("a folder that is in use is refused", lib.rs_collect(world, (source + "/tests").encode(), every, err, 512), -1, 0)
assert lib.rs_collect(world, out.encode(), every, err, 512) == 0, err.value
near("twice at once is refused", lib.rs_collect(world, (out + "2").encode(), every, err, 512), -1, 0)

lib.rs_step(world, 1)
cameras = (Camera * 8)()
count = lib.rs_cameras(world, cameras, 8)
near("cameras", count, 3, 0)
poses, now = (Pose * 256)(), C.c_int64()

def run(steps):
    for step in range(steps):
        lib.rs_poses(world, poses, 256, C.byref(now))
        shot = [(c, now.value) for c in cameras[:count] if lib.rs_camera_wanted(world, C.c_uint64(c.id))]
        lib.rs_step(world, 1)  # pictures come later than the moment they show
        for c, time in shot:
            size = c.width * c.height * 3
            pixels = b"\x40\x80\xc0" * (c.width * c.height)
            for side in range(max(1, c.side_count)):
                if c.side_count:
                    r = lib.rs_publish_side(world, C.c_uint64(c.id), side, C.c_int64(time), pixels, C.c_size_t(size), err, 512)
                else:
                    r = lib.rs_publish_image(world, C.c_uint64(c.id), 1, C.c_int64(time), pixels, C.c_size_t(size), err, 512)
                assert r == 0, err.value


run(100)  # to 1.01 s
lib.rs_collect(world, None, every, err, 512)
data = json.load(open(out + "/annotations.json"))
near("pictures, one every 0.2 s", len(data["images"]), 3 * 6, 0)
names = {c["id"]: c["name"] for c in data["categories"]}
near("kinds: balls and crates, not the hall, the floor or the robot itself", sorted(names.values()) == ["ball", "crate"], 1, 0)
yaml = open(out + "/data.yaml").read()

BALLS = {"ball_1": lambda t: (10, 1 - t, 0), "ball_2": lambda t: (12, 3, 0)}


def pixel(camera, p):
    """Where OpenCV's models put a point."""
    x, y, k = -p[1] / p[0], -p[2] / p[0], camera["distortion"]
    if camera["model"] == "equidistant":
        r = math.hypot(x, y)
        t = math.atan(r)
        far = t * (1 + sum(k[i] * t ** (2 * i + 2) for i in range(4)))
        x, y = (x * far / r, y * far / r) if r else (0, 0)
    else:
        r = x * x + y * y
        f = 1 + k[0] * r + k[1] * r * r + k[4] * r ** 3
        x, y = x * f + 2 * k[2] * x * y + k[3] * (r + 2 * x * x), y * f + k[2] * (r + 2 * y * y) + 2 * k[3] * x * y
    return camera["fx"] * x + camera["cx"], camera["fy"] * y + camera["cy"]


for camera in data["cameras"]:
    print(camera["name"], camera["model"])
    image = [i for i in data["images"] if i["camera"] == camera["name"]][-1]
    time = image["sim_time"]
    near("  time", time, 1.0, 0.011)
    size = (image["width"], image["height"])
    color, instances, depth = (np.array(Image.open(f"{out}/{image[k]}")) for k in ("file_name", "instances", "depth"))
    near("  colour in the middle", int(color[size[1] // 2, size[0] // 2, 2]), 0xC0, 0)
    seen = {a["name"]: a for a in data["annotations"] if a["image_id"] == image["id"]}
    near("  things", len(seen), 3, 0)
    lines = open(f"{out}/{image['file_name'].replace('images', 'labels').replace('.png', '.txt')}").read().split("\n")
    for name, place in BALLS.items():
        a, p = seen[name], place(time)
        mask = instances == a["instance"]
        near(f"  {name}: pixels in mask and list", int(mask.sum()), a["area"], 0)
        x, y, w, h = a["bbox"]
        ys, xs = np.nonzero(mask)
        near("    box around the mask", abs(xs.min() - x) + abs(ys.min() - y) + abs(xs.max() + 1 - x - w) + abs(ys.max() + 1 - y - h), 0, 0)
        u, v = pixel(camera, p)
        near("    across", (xs.mean() + 0.5), u, 0.6)
        near("    down", (ys.mean() + 0.5), v, 0.6)
        ray = math.dist(p, (0, 0, 0)) if camera["model"] == "equidistant" else p[0]
        near("    nearest depth", depth[mask].min() / 256, ray - 0.5, 0.03)
        near("    place", math.dist(a["center_3d"], p), 0, 0.001)
        counts = a["segmentation"]["counts"]
        flat = np.repeat(np.arange(len(counts)) % 2, counts).reshape(size[0], size[1]).T
        near("    run lengths equal the mask", int((flat != mask).sum()), 0, 0)
        kind = int(re.search(rf"(\d+): \"{names[a['category_id']]}\"", yaml).group(1))
        want = [kind, (x + w / 2) / size[0], (y + h / 2) / size[1], w / size[0], h / size[1]]
        near("    line for YOLO", min(sum(abs(float(f) - g) for f, g in zip(l.split(), want)) for l in lines if l), 0, 1e-5)
    sorts = np.array(Image.open(f"{out}/{image['semantic']}"))
    near("  what pixels are: nothing, ground, wood, crowns, things, other", np.unique(sorts).tolist() == [0, 1, 2, 3, 5, 6] or camera["model"] != "equidistant" and np.unique(sorts).tolist() == [1, 2, 3, 5, 6], 1, 0)
    near("  things in both", int(((sorts == 5) != (instances > 0)).sum()), 0, 0)
    crate = seen["crate"]
    near("  crate: size", math.dist(crate["size_3d"], (1, 2, 0.6)), 0, 1e-4)
    near("    turn", 2 * math.atan2(crate["rotation_3d"][3], crate["rotation_3d"][0]), 0.6, 1e-4)
# Trees as things of their own, up to 25 m away.
print("trees")
lib.rs_collect_trees(world, C.c_double(25))
grove = out + "_trees"
shutil.rmtree(grove, ignore_errors=True)
assert lib.rs_collect(world, grove.encode(), every, err, 512) == 0, err.value
run(5)
lib.rs_collect(world, None, every, err, 512)
lib.rs_collect_trees(world, C.c_double(0))
data = json.load(open(grove + "/annotations.json"))
near("  kinds", sorted(c["name"] for c in data["categories"]) == ["ball", "black_pine", "crate"], 1, 0)
image = next(i for i in data["images"] if i["camera"].endswith("plain"))
pines = sorted((a for a in data["annotations"] if a["image_id"] == image["id"] and "tree" in a), key=lambda a: a["track_id"])
near("  the two near ones, each by itself", len(pines), 2, 0)
instances, sorts = (np.array(Image.open(f"{grove}/{image[k]}")) for k in ("instances", "semantic"))
for a, p, scale in zip(pines, ((18, 8, -3), (18, -9, -3)), (1, 0.8)):
    near("  foot", math.dist(a["tree"]["place"], p), 0, 0.001)
    near("    height", a["tree"]["height"], 5 * scale, 0.001)
    near("    crown", a["tree"]["crown_diameter"], 2 * scale, 0.001)
    near("    trunk", a["tree"]["trunk_diameter"], 0.3 * scale, 0.001)
    near("    middle of the box", math.dist(a["center_3d"], (p[0], p[1], p[2] + 2.5 * scale)), 0, 0.001)
    mask = instances == a["instance"]
    near("    wood and crown in one mask", sorted(np.unique(sorts[mask]).tolist()) == [2, 3], 1, 0)
    top = pixel(next(c for c in data["cameras"] if c["name"] == image["camera"]), (p[0] - scale, p[1], p[2] + 5 * scale))
    near("    its top in the picture", a["bbox"][1], top[1], 1.5)
far = (sorts == 3) & (instances == 0)
near("  the far one is part of the landscape", far.sum() > 20, 1, 0)
rows = open(grove + "/trees.csv").read().split()
near("  all three in the list of trees", len(rows), 4, 0)
near("  with the numbers of the annotations", int(rows[1].split(",")[0]), pines[0]["track_id"], 0)
# Fog in which one sees 11 m: the ball at 12.4 m is no part of the picture any more.
print("fog")
assert lib.rs_set_weather(world, (C.c_double * 7)(11), err, 512) == 0, err.value  # all of rs_weather, the rest 0
lib.rs_step(world, 1)
fog = out + "_fog"
shutil.rmtree(fog, ignore_errors=True)
assert lib.rs_collect(world, fog.encode(), every, err, 512) == 0, err.value
run(5)
lib.rs_collect(world, None, every, err, 512)
data = json.load(open(fog + "/annotations.json"))
near("  things, no far ball", sorted({a["name"] for a in data["annotations"]}) == ["ball_1", "crate"], 1, 0)
near("  contrast of the near ball", [a["contrast"] for a in data["annotations"] if a["name"] == "ball_1"][0], math.exp(-3.912 / 11 * 9.5), 0.002)
lib.rs_close(world)
sys.exit(failures > 0)

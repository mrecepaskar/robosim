"""Training data: what the ground is, seen from straight above: sand, a field that is ripe in July and bare in November, a pond, and snow on all but the pond.

ground_kinds_test.py CORE SOURCE_FOLDER OUTPUT_FOLDER"""
import ctypes as C
import json
import re
import shutil
import sys
from pathlib import Path

import numpy as np
from PIL import Image

core, source, out = sys.argv[1], Path(sys.argv[2]), Path(sys.argv[3])
failures = 0
SOIL, GRASS, CROPS, ROCK, SAND, SNOW, WATER, UNKNOWN = 1, 2, 3, 4, 6, 7, 8, 10


def check(what, good):
    global failures
    failures += not good
    print("ok  " if good else "FAIL", what)


shutil.rmtree(out, ignore_errors=True)
(out / "fields").mkdir(parents=True)
# A plain with a steep step in the north-east.
high = np.zeros((65, 65), np.uint8)
high[:20, 50:] = 255
Image.fromarray(high).save(out / "hills.png")
places = np.zeros((64, 64, 4), np.uint8)
places[..., 3] = 255
places[:32, :32, 0], places[32:, :32, 0], places[32:, 32:, 0] = 1, 2, 3        # north-west, south-west, south-east
Image.fromarray(places).save(out / "fields/map.png")
numbers = np.full((8 * 24, 1023, 4), 255, np.uint8)
for step in range(24):
    numbers[8 * step + 2, 1:4, 0] = 0, 1 if step < 14 else 2, 3
Image.fromarray(numbers).save(out / "fields/data.png")
(out / "fields/pictures.txt").write_text("library/sand_wind\nlibrary/wheat_ripe\nlibrary/soil_ploughed\nlibrary/pasture\n")
(out / "pond.obj").write_text("v -4 -4 0\nv 4 -4 0\nv 4 4 0\nv -4 4 0\nvn 0 0 1\nf 1//1 2//1 3//1 4//1\n")
(out / "pond.obj.finish").write_text("water clear 8 fetch 100")
(out / "world.sdf").write_text(f"""<?xml version="1.0"?>
<sdf version="1.9" xmlns:robosim="https://robosim.dev"><world name="kinds"><physics name="p" type="ode"><max_step_size>0.01</max_step_size><real_time_factor>1</real_time_factor></physics>
<gravity>0 0 0</gravity><robosim:weather season="7.2"/>
<model name="land"><static>true</static><link name="l"><visual name="v"><geometry><heightmap><uri>{out}/hills.png</uri><size>64 64 10</size>
<robosim:fields>{out}/fields/map.png</robosim:fields><robosim:fields_place>-32 32 64</robosim:fields_place></heightmap></geometry></visual></link></model>
<model name="pond"><static>true</static><pose>-16 -16 0.5 0 0 0</pose><link name="l"><visual name="v"><geometry><mesh><uri>{out}/pond.obj</uri></mesh></geometry></visual></link></model>
<model name="eye"><static>true</static><pose>0 0 40 0 1.570796 0</pose><link name="l"><sensor name="down" type="camera"><update_rate>10</update_rate><camera><horizontal_fov>1.5708</horizontal_fov>
<image><width>160</width><height>160</height></image><clip><near>0.1</near><far>100</far></clip></camera></sensor></link></model>
</world></sdf>""")


class Pose(C.Structure):
    _fields_ = [("id", C.c_uint64), ("pose", C.c_double * 7), ("frame", C.c_uint32)]


class Config(C.Structure):
    _fields_ = [("abi", C.c_uint32), ("world", C.c_char_p), ("server", C.c_char_p), ("record", C.c_char_p)]


class Camera(C.Structure):
    _fields_ = [("id", C.c_uint64), ("color", C.c_int32), ("depth", C.c_int32), ("width", C.c_uint32), ("height", C.c_uint32),
                ("numbers", C.c_double * 6), ("topic", C.c_char * 256), ("side_count", C.c_uint32), ("sides", C.c_double * 24),
                ("version", C.c_uint32), ("manual_exposure", C.c_int32), ("glass", C.c_double * 7)]


lib = C.CDLL(core)
lib.rs_open.restype = C.c_void_p
lib.rs_cameras.restype = C.c_size_t
lib.rs_poses.restype = C.c_size_t
err = C.create_string_buffer(512)
abi = int(re.search(r"RS_ABI_VERSION (\d+)", (source / "include/robosim/core.h").read_text()).group(1))
world = lib.rs_open(C.byref(Config(abi, str(out / "world.sdf").encode(), str(source / "config/server.config").encode(), None)), err, 512)
assert world, err.value
world = C.c_void_p(world)
lib.rs_step(world, 1)
cameras, poses, time = (Camera * 2)(), (Pose * 64)(), C.c_int64()
assert lib.rs_cameras(world, cameras, 2) == 1


def shot(name):
    """What the ground is, by the metres east and north of the middle; and the classes of semantic/."""
    folder = out / name
    assert lib.rs_collect(world, str(folder).encode(), C.c_double(0.1), err, 512) == 0, err.value
    c = cameras[0]
    for _ in range(30):
        lib.rs_poses(world, poses, 64, C.byref(time))
        wanted = lib.rs_camera_wanted(world, C.c_uint64(c.id))
        lib.rs_step(world, 1)
        if wanted:
            assert lib.rs_publish_image(world, C.c_uint64(c.id), 1, time, bytes(c.width * c.height * 3), C.c_size_t(c.width * c.height * 3), err, 512) == 0, err.value
    lib.rs_collect(world, None, C.c_double(0.1), err, 512)
    image = json.loads((folder / "annotations.json").read_text())["images"][-1]
    ground, sorts = (np.array(Image.open(folder / image[k])) for k in ("ground", "semantic"))
    at = lambda picture: lambda x, y: int(picture[int(80 - 2 * x), int(80 - 2 * y)])
    return at(ground), at(sorts)


ground, sorts = shot("july")
check("sand in the north-west", ground(-20, 20) == SAND)
check("ripe wheat in the south-west", ground(-25, -25) == CROPS)
check("grass in the south-east", ground(20, -20) == GRASS)
check("a pond in the wheat, and water in semantic/ as well", ground(-16, -16) == WATER and sorts(-16, -16) == 7)
check("nothing said on the flat of the north-east", ground(8, 12) == UNKNOWN)
check("the rest is ground as before", sorts(-20, 20) == 1)
assert lib.rs_tell(world, b"weather", b"season=11.2", err, 512) == 0, err.value
lib.rs_step(world, 2)
ground, _ = shot("november")
check("soil where wheat was", ground(-25, -25) == SOIL)
assert lib.rs_tell(world, b"weather", b"season=1.5 snow_cover=1", err, 512) == 0, err.value
lib.rs_step(world, 2)
ground, _ = shot("january")
check("snow on sand and field, none on the pond", ground(-20, 20) == SNOW and ground(-25, -25) == SNOW and ground(-16, -16) == WATER)
lib.rs_close(world)
sys.exit(failures > 0)

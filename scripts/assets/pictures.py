#!/usr/bin/env python3
"""Photographs models one after the other, each on its own spot of a plain floor: the pictures of the library.

usage: pictures.py [--size 480x360] [--view AZIMUTH,HEIGHT] [--package DIR] [--sheet FILE] OUT_FOLDER MODEL_FOLDER...
"""
import argparse
import json
import math
import os
import pathlib
import re
import struct
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image

ROOT = pathlib.Path(__file__).resolve().parents[2]
FIRST = 3.0  # seconds before the first picture


def dwell(i):
    """Seconds that one is looked at: the light of a new view has to settle. No two after another take as long, so that the film can be matched."""
    return 1.05 + 0.13 * (i * 7 % 4) + 0.05 * (i * 5 % 3)


def pose(text):
    v = [float(t) for t in (text or "0 0 0 0 0 0").split()]
    (cr, sr), (cp, sp), (cy, sy) = ((math.cos(a), math.sin(a)) for a in v[3:6])
    m = np.eye(4)
    m[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]]
    m[:3, 3] = v[:3]
    return m


def box(low, high):
    return np.array([[x, y, z, 1.0] for x in (low[0], high[0]) for y in (low[1], high[1]) for z in (low[2], high[2])])


def glb(file):
    raw = file.read_bytes()
    data = json.loads(raw[20 : 20 + struct.unpack("<I", raw[12:16])[0]]) if raw[:4] == b"glTF" else json.loads(raw)
    found = []

    def walk(index, frame):
        node = data["nodes"][index]
        m = np.array(node["matrix"]).reshape(4, 4).T if "matrix" in node else np.eye(4)
        if "matrix" not in node:
            x, y, z, w = node.get("rotation", [0, 0, 0, 1])
            m[:3, :3] = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]) * np.array(node.get("scale", [1, 1, 1]))
            m[:3, 3] = node.get("translation", [0, 0, 0])
        m = frame @ m
        for p in data["meshes"][node["mesh"]]["primitives"] if "mesh" in node else []:
            a = data["accessors"][p["attributes"]["POSITION"]]
            found.append(box(a["min"], a["max"]) @ m.T)
        for child in node.get("children", []):
            walk(child, m)

    for n in data["scenes"][data.get("scene", 0)]["nodes"]:
        walk(n, np.eye(4))
    return np.concatenate(found) @ np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1.0]]).T  # y is up in glTF


def obj(file):
    points = np.array([line.split()[1:4] for line in file.read_text().splitlines() if line.startswith("v ")], float)
    return np.column_stack([points, np.ones(len(points))])


def stl(file):
    raw = file.read_bytes()
    count = struct.unpack("<I", raw[80:84])[0]
    if len(raw) != 84 + 50 * count:  # as text
        p = np.array([line.split()[1:4] for line in raw.decode(errors="replace").splitlines() if line.strip().startswith("vertex")], float)
    else:
        p = np.frombuffer(raw[84:], np.dtype([("n", "<3f4"), ("p", "<9f4"), ("a", "<u2")]))["p"].reshape(-1, 3).astype(float)
    return np.column_stack([p, np.ones(len(p))])


def dae(file):
    root = ET.fromstring(re.sub(r' xmlns="[^"]+"', "", file.read_text(errors="replace"), count=1))
    unit = float(root.find("asset/unit").get("meter")) if root.find("asset/unit") is not None else 1
    rows = {}
    for g in root.iter("geometry"):
        found = [a for a in g.iter("float_array") if "osition" in a.get("id", "")]
        if found:
            rows[g.get("id")] = np.array(found[0].text.split(), float).reshape(-1, 3)
    points = []

    def visit(node, frame):
        for m in node.findall("matrix"):
            frame = frame @ np.array(m.text.split(), float).reshape(4, 4)
        for g in node.findall("instance_geometry"):
            if (r := rows.get(g.get("url", "")[1:])) is not None:
                points.append((np.column_stack([r, np.ones(len(r))]) @ frame.T)[:, :3])
        for inner in node.findall("node"):
            visit(inner, frame)

    for scene in root.iter("visual_scene"):
        for node in scene.findall("node"):
            visit(node, np.eye(4))
    p = np.concatenate(points or list(rows.values())) * unit
    p = np.column_stack([p[:, 0], -p[:, 2], p[:, 1]]) if (root.findtext("asset/up_axis") or "").strip() == "Y_UP" else p
    return np.column_stack([p, np.ones(len(p))])


SHELVES = [ROOT / "vehicles", ROOT / "assets/models", ROOT / "dist/robosim/px4/models"]


def bounds(folder):
    """The model's own pose, and the box around everything that is drawn."""
    model = ET.parse(folder / "model.sdf").getroot().find("model")
    points = []

    def visit(element, frame, folder=folder):
        for link in element.findall("link"):
            at = frame @ pose(link.findtext("pose"))
            for visual in link.findall("visual"):
                here, g = at @ pose(visual.findtext("pose")), visual.find("geometry")
                if (m := g.find("mesh")) is not None:
                    path = m.findtext("uri").replace("model://", "")
                    file = next((f for f in (folder.parent / path, folder / path, *(d / path for d in SHELVES)) if f.is_file()), None)
                    if file is None:
                        continue
                    p = {".obj": obj, ".dae": dae, ".stl": stl}.get(file.suffix.lower(), glb)(file)
                    p[:, :3] *= [float(s) for s in (m.findtext("scale") or "1 1 1").split()]
                    places = pathlib.Path(str(file) + ".instances")
                    if places.is_file():
                        low, high = p[:, :3].min(0), p[:, :3].max(0)
                        rows = np.array([[float(t) for t in r.split()[:3]] for r in places.read_text().splitlines() if r.strip() and not r.startswith("#")])
                        p = np.concatenate([box(low, high) + np.append(r, 0) for r in (rows.min(0), rows.max(0))])
                elif (b := g.find("box")) is not None:
                    s = np.array([float(t) for t in b.findtext("size").split()]) / 2
                    p = box(-s, s)
                elif (c := g.find("cylinder")) is not None:
                    r, h = float(c.findtext("radius")), float(c.findtext("length")) / 2
                    p = box((-r, -r, -h), (r, r, h))
                elif (c := g.find("sphere")) is not None:
                    r = float(c.findtext("radius"))
                    p = box((-r, -r, -r), (r, r, r))
                else:
                    continue
                points.append(p @ here.T)
        for other in element.findall("include"):
            name = other.findtext("uri").replace("model://", "")
            file = next((f for f in (d / name / "model.sdf" for d in (folder.parent, *SHELVES)) if f.is_file()), None)
            if file is not None:
                inside = ET.parse(file).getroot().find("model")
                visit(inside, frame @ pose(other.findtext("pose") or inside.findtext("pose")), file.parent)
        for inner in element.findall("model"):
            visit(inner, frame @ pose(inner.findtext("pose")), folder)

    own = model.findtext("pose") or "0 0 0 0 0 0"
    visit(model, pose(own))
    if not points:
        return None
    p = np.concatenate(points)[:, :3]
    return own, p[:: max(1, len(p) // 20000)], p.min(0), p.max(0)


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--size", default="480x360")
    a.add_argument("--view", default="38,24")
    a.add_argument("--package", default=str(ROOT / "dist/robosim"))
    a.add_argument("--sheet")
    a.add_argument("--floor", default="0.30 0.31 0.33")
    a.add_argument("--zoom", type=float, default=1)
    a.add_argument("--first", type=float, default=FIRST, help="seconds before the first picture; heavy models take longer to load")
    a.add_argument("--thumbnails", action="store_true", help="also a small one into the folder of each model, for the library of the window")
    a.add_argument("out", type=pathlib.Path)
    a.add_argument("models", nargs="+", type=pathlib.Path)
    a = a.parse_args()
    SHELVES.append(pathlib.Path(a.package) / "px4/models")
    width, height = (int(v) for v in a.size.split("x"))
    turn, up = (math.radians(float(v)) for v in a.view.split(","))
    away = np.array([math.cos(up) * math.cos(turn), math.cos(up) * math.sin(turn), math.sin(up)])
    side = np.array([-math.sin(turn), math.cos(turn), 0])
    top = np.cross(away, side)
    fov = 24.0  # degrees, from left to right
    models, path, names, starts, x, t = [], [], [], [], 0.0, a.first
    for folder in a.models:
        found = bounds(folder.resolve()) if (folder / "model.sdf").is_file() else None
        if found is None:
            print("nothing to see:", folder)
            continue
        own, p, low, high = found
        middle, size = (low + high) / 2, np.linalg.norm(high - low)
        # As near as everything still is in the picture, with as much room on the left as on the right.
        half = np.array([math.tan(math.radians(fov / 2)) * min(1, width / height * 9 / 16)] * 2) * [1, height / width]  # the middle of a 16:9 film
        aim, far = middle.copy(), size
        for _ in range(30):
            c = p - aim
            deep = far - c @ away
            seen = np.column_stack([c @ side, c @ top]) / deep[:, None] / half
            aim = aim + (side * (seen[:, 0].max() + seen[:, 0].min()) * half[0] + top * (seen[:, 1].max() + seen[:, 1].min()) * half[1]) / 2 * far * .7
            far *= 1 + .7 * (np.abs(seen).max() / (.93 * a.zoom) - 1)
        middle = aim
        x += size * 3 + far * 0.8
        v = [float(n) for n in own.split()]
        lift = max(0.0, -low[2])  # stands on the floor
        models.append(f"<include><uri>model://{folder.resolve().name}</uri><name>m{len(names)}</name><static>true</static><pose>{x} {v[1]} {v[2] + lift} {v[3]} {v[4]} {v[5]}</pose></include>")
        at = np.array([x - v[0], 0, lift]) + middle
        path.append(f"{t:.2f} " + " ".join(f"{n:.4f}" for n in (*(at + away * far), *at)) + f" {fov}")
        names.append(folder.resolve().name)
        starts.append(t)
        t += dwell(len(starts))
        x += size * 3 + far * 0.8
    path.append(f"{t:.2f} 0 0 60 9 9 60 {fov}")  # and a last cut
    sun = -(away * 0.75 - side * 0.8 + np.array([0, 0, 0.75]))
    world = f"""<?xml version="1.0"?>
<sdf version="1.9"><world name="pictures">
<physics name="p" type="ignored"><max_step_size>0.004</max_step_size><real_time_factor>1</real_time_factor></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/><plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/><plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
<light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 10 0 0 0</pose><diffuse>1 0.98 0.95 1</diffuse><direction>{sun[0]:.3f} {sun[1]:.3f} {sun[2]:.3f}</direction></light>
<model name="floor"><static>true</static><link name="l"><visual name="v"><geometry><plane><normal>0 0 1</normal><size>{4 * x + 2000:.0f} {4 * x + 2000:.0f}</size></plane></geometry><material><ambient>{a.floor} 1</ambient><diffuse>{a.floor} 1</diffuse><pbr><metal><roughness>.9</roughness><metalness>0</metalness></metal></pbr></material></visual></link></model>
{chr(10).join(models)}
</world></sdf>
"""
    a.out.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as work:
        work = pathlib.Path(work)
        (work / "pictures.sdf").write_text(world)
        (work / "path.txt").write_text("\n\n".join(path) + "\n")
        video = work / "v.mp4"
        paths = ":".join(sorted({str(f.resolve().parent) for f in a.models} | {str(ROOT / "vehicles"), str(ROOT / "assets/models")}))
        environment = dict(os.environ, GZ_PARTITION="robosim_pictures", GZ_IP="127.0.0.1", XDG_STATE_HOME=str(work / "state"), GZ_SIM_RESOURCE_PATH=paths)
        run = subprocess.Popen([a.package + "/robosim", str(work / "pictures.sdf"), "--", "-RenderOffscreen", "-ResX=640", "-ResY=360", "-nosound", "-unattended", "-stdout",
                                f"-RobosimPath={work / 'path.txt'}", f"-RobosimVideo={video}", "-RobosimVideoLines=1080"], env=environment, stdin=subprocess.DEVNULL,
                               stdout=open(work / "log.txt", "w"), stderr=subprocess.STDOUT)
        try:
            for _ in range(int(40 + 2 * t)):  # until the film is long enough
                if run.poll() is not None or "did not load the world" in (work / "log.txt").read_text(errors="replace"):
                    sys.exit("the simulator ended:\n" + "\n".join((work / "log.txt").read_text(errors="replace").splitlines()[-15:]))
                try:
                    run.wait(1)
                except subprocess.TimeoutExpired:
                    pass
                try:
                    clock = subprocess.run([a.package + "/bin/gz", "topic", "-e", "-n1", "-t", "/clock", "--json-output"], capture_output=True, text=True, env=environment, timeout=3).stdout
                    now = float(json.loads(clock)["sim"].get("sec", 0))
                except (subprocess.TimeoutExpired, ValueError, KeyError):  # not there yet
                    continue
                if now > t + 1.5:
                    break
            else:
                sys.exit("no pictures in time:\n" + "\n".join((work / "log.txt").read_text(errors="replace").splitlines()[-15:]))
        finally:
            run.terminate()
            run.wait(30)
        # The film begins after the world does, and may leave out some of it: the simulator tells when.
        said = [(float(x), float(y)) for x, y in re.findall(r"Video: second ([0-9.]+) is ([0-9.]+) of the simulation", (work / "log.txt").read_text(errors="replace"))]
        late = said[0][1] - said[0][0]
        for i, name in enumerate(names):
            big = work / f"{i}.png"
            moment = [*starts, t][i + 1] - .15
            film, world_time = [q for q in said if q[1] <= moment][-1] if moment >= said[0][1] else said[0]
            subprocess.run(["ffmpeg", "-v", "error", "-y", "-ss", f"{film + max(moment - world_time, 0):.2f}", "-i", str(video), "-frames:v", "1", str(big)], check=True)
            picture = Image.open(big).convert("RGB")
            wide = min(picture.width, int(picture.height * width / height))
            left = (picture.width - wide) // 2  # the path's field of view is that of the whole width
            picture = picture.crop((left, 0, left + wide, picture.height)).resize((width, height), Image.LANCZOS)
            picture.point([round(255 * (v / 255) ** 0.8) for v in range(256)] * 3).save(a.out / f"{name}.jpg", quality=88)
    if a.thumbnails:
        for folder in a.models:
            (folder / "thumbnails").mkdir(exist_ok=True)
            Image.open(a.out / f"{folder.name}.jpg").resize((320, round(320 * height / width)), Image.LANCZOS).save(folder / "thumbnails/1.jpg", quality=84)
    if a.sheet:
        columns = min(4, len(names))
        sheet = Image.new("RGB", (columns * width, -(-len(names) // columns) * height))
        for i, name in enumerate(names):
            sheet.paste(Image.open(a.out / f"{name}.jpg"), (i % columns * width, i // columns * height))
        sheet.save(a.sheet, quality=90)
    print(len(names), "pictures in", a.out, f"(film {late:.2f} s late)")


main()

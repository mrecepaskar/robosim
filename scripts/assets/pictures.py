#!/usr/bin/env python3
"""Photographs models one after the other, each on its own spot of a plain floor: the pictures of the library.

usage: pictures.py [--size 480x360] [--view AZIMUTH,HEIGHT] [--package DIR] [--sheet FILE] OUT_FOLDER MODEL_FOLDER...
"""
import argparse
import json
import math
import os
import pathlib
import struct
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image

ROOT = pathlib.Path(__file__).resolve().parents[2]
DWELL, FIRST = 1.2, 3.0  # seconds: the light of a new view has to settle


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


def bounds(folder):
    """The model's own pose, and the box around everything that is drawn."""
    model = ET.parse(folder / "model.sdf").getroot().find("model")
    points = []

    def visit(element, frame):
        for link in element.findall("link"):
            at = frame @ pose(link.findtext("pose"))
            for visual in link.findall("visual"):
                here, g = at @ pose(visual.findtext("pose")), visual.find("geometry")
                if (m := g.find("mesh")) is not None:
                    path = m.findtext("uri").replace("model://", "")
                    file = next((f for f in (folder.parent / path, folder / path, ROOT / "vehicles" / path, ROOT / "assets/models" / path) if f.is_file()), None)
                    if file is None:
                        continue
                    p = obj(file) if file.suffix == ".obj" else glb(file)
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
        for inner in element.findall("model"):
            visit(inner, frame @ pose(inner.findtext("pose")))

    own = model.findtext("pose") or "0 0 0 0 0 0"
    visit(model, pose(own))
    if not points:
        return None
    p = np.concatenate(points)[:, :3]
    return own, p.min(0), p.max(0)


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--size", default="480x360")
    a.add_argument("--view", default="38,24")
    a.add_argument("--package", default=str(ROOT / "dist/robosim"))
    a.add_argument("--sheet")
    a.add_argument("--floor", default="0.30 0.31 0.33")
    a.add_argument("--zoom", type=float, default=1.15)
    a.add_argument("out", type=pathlib.Path)
    a.add_argument("models", nargs="+", type=pathlib.Path)
    a = a.parse_args()
    width, height = (int(v) for v in a.size.split("x"))
    turn, up = (math.radians(float(v)) for v in a.view.split(","))
    away = np.array([math.cos(up) * math.cos(turn), math.cos(up) * math.sin(turn), math.sin(up)])
    side = np.array([-math.sin(turn), math.cos(turn), 0])
    top = np.cross(away, side)
    fov = 24.0  # degrees, from left to right
    models, path, names, x, t = [], [], [], 0.0, FIRST
    for folder in a.models:
        found = bounds(folder.resolve()) if (folder / "model.sdf").is_file() else None
        if found is None:
            print("nothing to see:", folder)
            continue
        own, low, high = found
        middle, size = (low + high) / 2, np.linalg.norm(high - low)
        corners = box(low, high)[:, :3] - middle
        # as near as every corner of the box still is in the picture
        half = math.tan(math.radians(fov / 2)) * min(1, width / height * 9 / 16)  # the middle of a 16:9 film
        far = max(max(abs(c @ side) / half, abs(c @ top) / (half * height / width)) + c @ away for c in corners) * 1.06 / a.zoom
        x += size * 3 + far * 0.6
        v = [float(n) for n in own.split()]
        lift = max(0.0, -low[2])  # stands on the floor
        models.append(f"<include><uri>model://{folder.resolve().name}</uri><name>m{len(names)}</name><static>true</static><pose>{x} {v[1]} {v[2] + lift} {v[3]} {v[4]} {v[5]}</pose></include>")
        at = np.array([x - v[0], 0, lift]) + middle
        path.append(f"{t:.2f} " + " ".join(f"{n:.4f}" for n in (*(at + away * far), *at)) + f" {fov}")
        names.append(folder.resolve().name)
        t += DWELL
        x += size * 3 + far * 0.6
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
                except subprocess.TimeoutExpired:
                    continue
                if clock.strip() and float(json.loads(clock)["sim"].get("sec", 0)) > t + 1.5:
                    break
            else:
                sys.exit("no pictures in time:\n" + "\n".join((work / "log.txt").read_text(errors="replace").splitlines()[-15:]))
        finally:
            run.terminate()
            run.wait(30)
        # The film begins a little after the world does: the cuts tell how much.
        small = np.frombuffer(subprocess.run(["ffmpeg", "-v", "error", "-i", str(video), "-vf", "fps=30,scale=64:36", "-f", "rawvideo", "-pix_fmt", "gray", "-"], stdout=subprocess.PIPE, check=True).stdout, np.uint8).reshape(-1, 36, 64).astype(float)
        change = np.append(np.abs(np.diff(small, axis=0)).mean((1, 2)), np.zeros(300))
        cuts = [int(round((FIRST + DWELL * i) * 30)) for i in range(len(names) + 1)]
        late = max(range(0, int(FIRST * 30)), key=lambda d: sum(change[max(c - d - 2, 0) : c - d + 2].max() for c in cuts)) / 30
        for i, name in enumerate(names):
            big = work / f"{i}.png"
            subprocess.run(["ffmpeg", "-v", "error", "-y", "-ss", f"{FIRST + DWELL * (i + 0.85) - late:.2f}", "-i", str(video), "-frames:v", "1", str(big)], check=True)
            picture = Image.open(big).convert("RGB")
            wide = min(picture.width, int(picture.height * width / height))
            left = (picture.width - wide) // 2  # the path's field of view is that of the whole width
            picture = picture.crop((left, 0, left + wide, picture.height)).resize((width, height), Image.LANCZOS)
            picture.point([round(255 * (v / 255) ** 0.8) for v in range(256)] * 3).save(a.out / f"{name}.jpg", quality=88)
    if a.sheet:
        columns = min(4, len(names))
        sheet = Image.new("RGB", (columns * width, -(-len(names) // columns) * height))
        for i, name in enumerate(names):
            sheet.paste(Image.open(a.out / f"{name}.jpg"), (i % columns * width, i // columns * height))
        sheet.save(a.sheet, quality=90)
    print(len(names), "pictures in", a.out, f"(film {late:.2f} s late)")


main()

"""Downloads CC0 assets from Poly Haven and reads their glTF geometry."""
import json
import os
import re
import urllib.request
from pathlib import Path

import numpy as np
from PIL import Image

API = "https://api.polyhaven.com/files/"
AGENT = {"User-Agent": "asset-fetch/1.0"}
CACHE = Path(os.environ.get("ROBOSIM_CACHE", Path.home() / ".cache/robosim-assets"))
TYPES = {5120: np.int8, 5121: np.uint8, 5122: np.int16, 5123: np.uint16, 5125: np.uint32, 5126: np.float32}
WIDTH = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}


def get(url, path):
    if not path.exists():
        path.parent.mkdir(parents=True, exist_ok=True)
        with urllib.request.urlopen(urllib.request.Request(url, headers=AGENT), timeout=120) as r:
            part = path.with_name(path.name + ".part")
            part.write_bytes(r.read())
            part.rename(path)
    return path


def fetch(name, size="2k"):
    """Returns the folder with NAME.gltf and its files."""
    folder = CACHE / f"{name}_{size}"
    listing = json.loads(get(API + name, folder / "files.json").read_text())
    entry = listing["gltf"][size]["gltf"]
    get(entry["url"], folder / f"{name}.gltf")
    for relative, item in entry["include"].items():
        target = (folder / relative).resolve()
        if folder.resolve() not in target.parents:
            raise ValueError(f"unsafe path in {name}: {relative}")
        get(item["url"], target)
    return folder


class Part:
    """Triangles of one material: positions and normals z up, uv origin top left."""

    def __init__(self, material, p, n, uv, index):
        self.material, self.p, self.n, self.uv, self.index = material, p, n, uv, index

    def moved(self, offset=(0, 0, 0), turn=0.0):
        c, s = np.cos(turn), np.sin(turn)
        r = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        return Part(self.material, self.p @ r.T + np.array(offset), self.n @ r.T, self.uv, self.index)


class Gltf:
    def __init__(self, name, size="2k"):
        self.folder = fetch(name, size)
        self.doc = json.loads((self.folder / f"{name}.gltf").read_text())
        self.buffers = [(self.folder / b["uri"]).read_bytes() for b in self.doc["buffers"]]

    def accessor(self, i):
        a = self.doc["accessors"][i]
        view = self.doc["bufferViews"][a["bufferView"]]
        kind, width = np.dtype(TYPES[a["componentType"]]), WIDTH[a["type"]]
        start = view.get("byteOffset", 0) + a.get("byteOffset", 0)
        stride = view.get("byteStride", kind.itemsize * width)
        raw = np.frombuffer(self.buffers[view["buffer"]], np.uint8)
        rows = np.lib.stride_tricks.as_strided(raw[start:], (a["count"], kind.itemsize * width), (stride, 1))
        out = np.ascontiguousarray(rows).view(kind).reshape(a["count"], width)
        if a.get("normalized"):
            out = out.astype(np.float64) / np.iinfo(kind).max
        return out

    def names(self):
        return [n.get("name", "") for n in self.doc["nodes"]]

    def parts(self, name, keep_place=False):
        """The parts of a node and its children. Without keep_place, relative to the node."""
        out = []

        def visit(i, m):
            node = self.doc["nodes"][i]
            if i != root or keep_place:
                m = m @ matrix(node)
            else:
                m = m @ matrix({k: v for k, v in node.items() if k != "translation"})
            if "mesh" in node:
                for prim in self.doc["meshes"][node["mesh"]]["primitives"]:
                    at = prim["attributes"]
                    p = self.accessor(at["POSITION"]).astype(float) @ m[:3, :3].T + m[:3, 3]
                    n = self.accessor(at["NORMAL"]).astype(float) @ np.linalg.inv(m[:3, :3])
                    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-9)
                    index = self.accessor(prim["indices"]).reshape(-1, 3).astype(int)
                    if np.linalg.det(m[:3, :3]) < 0:
                        index = index[:, ::-1]
                    up = lambda v: np.stack([v[:, 0], -v[:, 2], v[:, 1]], 1)  # y up -> z up
                    out.append(Part(self.doc["materials"][prim["material"]]["name"], up(p), up(n),
                                    self.accessor(at["TEXCOORD_0"]).astype(float) if "TEXCOORD_0" in at else np.zeros((len(p), 2)), index))
            for child in node.get("children", []):
                visit(child, m)

        root = self.names().index(name)
        visit(root, np.eye(4))
        return out

    def maps(self, material):
        """Files of a material: color, normal, arm (occlusion, roughness, metalness)."""
        m = next(x for x in self.doc["materials"] if x["name"] == material)
        pbr = m.get("pbrMetallicRoughness", {})
        wanted = {"color": pbr.get("baseColorTexture"), "normal": m.get("normalTexture"),
                  "arm": pbr.get("metallicRoughnessTexture")}
        return {k: self.folder / self.doc["images"][self.doc["textures"][v["index"]]["source"]]["uri"]
                for k, v in wanted.items() if v}


def matrix(node):
    if "matrix" in node:
        return np.array(node["matrix"], float).reshape(4, 4).T
    x, y, z, w = node.get("rotation", [0, 0, 0, 1])
    r = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    m = np.eye(4)
    m[:3, :3] = r * np.array(node.get("scale", [1, 1, 1]))
    m[:3, 3] = node.get("translation", [0, 0, 0])
    return m


def merge(parts):
    base = np.cumsum([0] + [len(q.p) for q in parts])
    return Part(parts[0].material, np.concatenate([q.p for q in parts]), np.concatenate([q.n for q in parts]),
                np.concatenate([q.uv for q in parts]), np.concatenate([q.index + b for q, b in zip(parts, base)]))


def write_obj(file, parts):
    """Points that several triangles share are written once."""
    q = merge(parts)
    corner = np.column_stack([np.round(q.p, 5), np.round(q.n, 3), np.round(q.uv, 5)]) + 0.0
    index = q.index.reshape(-1)
    place, back = np.unique(corner[index], axis=0, return_inverse=True)
    faces = back.reshape(-1, 3)
    faces = faces[(faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) & (faces[:, 0] != faces[:, 2])] + 1
    columns = []
    for data, form in ((place[:, :3], "v {:.5f} {:.5f} {:.5f}"), (np.column_stack([place[:, 6], 1 - place[:, 7]]), "vt {:.5f} {:.5f}"), (place[:, 3:6], "vn {:.3f} {:.3f} {:.3f}")):
        rows, at = np.unique(data, axis=0, return_inverse=True)
        columns.append(at.reshape(-1) + 1)
        text_rows = [form.format(*r) for r in rows]
        columns.append(text_rows)
    v, vt, vn = columns[0][faces - 1], columns[2][faces - 1], columns[4][faces - 1]
    lines = [f"o {file.stem}"] + columns[1] + columns[3] + columns[5]
    lines += ["f %d/%d/%d %d/%d/%d %d/%d/%d" % t for t in zip(v[:, 0], vt[:, 0], vn[:, 0], v[:, 1], vt[:, 1], vn[:, 1], v[:, 2], vt[:, 2], vn[:, 2])]
    text = "\n".join(lines) + "\n"
    file.write_text(re.sub(r"(\.\d*?)0+(?=[ \n])", r"\1", text).replace(". ", " ").replace(".\n", "\n"))


class ModelWriter:
    """Writes parts as a plain SDF model: one OBJ and one PBR visual per material."""

    def __init__(self, root, name):
        self.name, self.folder = name, Path(root) / name
        (self.folder / "meshes").mkdir(parents=True, exist_ok=True)
        (self.folder / "textures").mkdir(exist_ok=True)
        self.visuals, self.collisions = [], []

    def texture(self, source, suffix="", change=None):
        target = self.folder / "textures" / (source.stem + suffix + (".png" if change else source.suffix))
        if change:
            change(Image.open(source).convert("RGB")).save(target)
        else:
            target.write_bytes(source.read_bytes())
        return f"model://{self.name}/textures/{target.name}"

    def add(self, name, parts, maps=None, tint=None, diffuse=(1, 1, 1), roughness=0.5, metalness=0.0):
        """maps: files, or the <material> of a model that has them already."""
        write_obj(self.folder / "meshes" / f"{name}.obj", parts)
        metal = [f"<roughness>{roughness}</roughness>", f"<metalness>{metalness}</metalness>"]
        if maps and not isinstance(maps, str):
            metal = [f"<albedo_map>{self.texture(maps['color'], tint[0] if tint else '', tint[1] if tint else None)}</albedo_map>"]
            if "normal" in maps:
                metal.append(f"<normal_map>{self.texture(maps['normal'])}</normal_map>")
            if "arm" in maps:
                metal.append(f"<roughness_map>{self.texture(maps['arm'], '_rough', lambda i: i.split()[1])}</roughness_map>")
                metal.append(f"<metalness_map>{self.texture(maps['arm'], '_metal', lambda i: i.split()[2])}</metalness_map>")
            if "rough" in maps:
                metal += [f"<roughness_map>{self.texture(maps['rough'])}</roughness_map>", f"<metalness>{metalness}</metalness>"]
            elif "arm" not in maps:       # or it would be half a metal: so SDF fills the gap
                metal += [f"<roughness>{roughness}</roughness>", f"<metalness>{metalness}</metalness>"]
        color = " ".join(f"{c:.3f}" for c in diffuse)
        material = maps if isinstance(maps, str) else (f"<material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse>"
                                                       f"<pbr><metal>{''.join(metal)}</metal></pbr></material>")
        self.visuals.append(f'<visual name="{name}"><geometry><mesh><uri>model://{self.name}/meshes/{name}.obj</uri></mesh></geometry>{material}</visual>')

    def box(self, lo, hi):
        c, s = [(a + b) / 2 for a, b in zip(lo, hi)], [b - a for a, b in zip(lo, hi)]
        self.collisions.append(
            f'<collision name="c{len(self.collisions)}"><pose>{c[0]:.3f} {c[1]:.3f} {c[2]:.3f} 0 0 0</pose>'
            f"<geometry><box><size>{s[0]:.3f} {s[1]:.3f} {s[2]:.3f}</size></box></geometry></collision>")

    def save(self, credit):
        body = "\n      ".join(self.visuals + self.collisions)
        (self.folder / "model.sdf").write_text(
            f'<?xml version="1.0"?>\n<!-- {credit} -->\n<sdf version="1.9">\n  <model name="{self.name}">\n    <static>true</static>\n'
            f'    <link name="link">\n      {body}\n    </link>\n  </model>\n</sdf>\n')
        (self.folder / "model.config").write_text(
            f'<?xml version="1.0"?>\n<model><name>{self.name}</name><version>1.0</version>'
            f'<sdf version="1.9">model.sdf</sdf><description>{credit}</description></model>\n')

"""Meshes that are drawn many times: the mesh, the places of its copies, and simpler meshes for the distance."""
from gltf import Gltf, merge, write_obj
from simple import simplify


def many(w, name, near, rows, levels=(), **look):
    """rows: x y z yaw scale of each copy; levels: [(metres, Part, or None for nothing)]."""
    w.add(name, near, **look)
    folder = w.folder / "meshes"
    (folder / f"{name}.obj.instances").write_text("".join("%.2f %.2f %.2f %.4f %.3f\n" % tuple(r) for r in rows))
    text = ""
    for k, (metres, part) in enumerate(levels):
        text += f"{metres} " + (f"{name}_far{k}.obj" if part else "-") + "\n"
        if part:
            write_obj(folder / f"{name}_far{k}.obj", [part])
    levels_file = folder / f"{name}.obj.levels"
    levels_file.write_text(text) if text else levels_file.unlink(missing_ok=True)


def thing(w, asset, nodes, rows, triangles, far, scale=1.0, turn=0.0, shift=(0, 0, 0), near=25, size="1k"):
    """Copies of an asset of polyhaven.com with fewer triangles; nothing is drawn beyond `far` metres."""
    g = Gltf(asset, size)
    parts = [q for node in nodes or g.names() for q in g.parts(node, keep_place=nodes is None or len(nodes) > 1)]
    for material in sorted({q.material for q in parts}):
        q = merge([v for v in parts if v.material == material]).moved(shift).moved((0, 0, 0), turn)
        q.p = q.p * scale
        glass = material.endswith(("_glass", "_bulb"))
        look = {"diffuse": (0.9, 0.88, 0.8), "roughness": 0.2} if glass else {"maps": g.maps(material)}
        n = triangles // (4 if glass else 1)
        many(w, material, [simplify(q, n, hard=False)], rows, [(near, simplify(q, n // 5, hard=False)), (far, None)], **look)

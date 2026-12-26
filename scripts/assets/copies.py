"""Meshes that are drawn many times: the mesh, the places of its copies, and simpler meshes for the distance."""
from gltf import Gltf, merge, write_obj
from simple import simplify


def many(w, name, near, rows, levels=(), glow=None, **look):
    """rows: x y z yaw scale of each copy; levels: [(metres, Part, or None for nothing)]; glow: what shines at night,
    (r, g, b, cd/m2, share of the copies) and with a light around it also (candela, range, x, y, z)."""
    w.add(name, near, **look)
    folder = w.folder / "meshes"
    (folder / f"{name}.obj.instances").write_text("".join("%.2f %.2f %.2f %.4f %.3f\n" % tuple(r) for r in rows))
    text = ""
    for k, (metres, part) in enumerate(levels):
        text += f"{metres} " + (f"{name}_far{k}.obj" if part else "-") + "\n"
        if part:
            write_obj(folder / f"{name}_far{k}.obj", [part])
    glow_file = folder / f"{name}.obj.glow"
    glow_file.write_text(" ".join(f"{v:g}" for v in glow) + "\n") if glow else glow_file.unlink(missing_ok=True)
    levels_file = folder / f"{name}.obj.levels"
    levels_file.write_text(text) if text else levels_file.unlink(missing_ok=True)


def thing(w, asset, nodes, rows, triangles, far, scale=1.0, turn=0.0, shift=(0, 0, 0), near=25, size="1k", light=None):
    """Copies of an asset of polyhaven.com with fewer triangles; nothing is drawn beyond `far` metres.
    light: colour, cd/m2, candela and range of its bulb at night."""
    g = Gltf(asset, size)
    parts = [q for node in nodes or g.names() for q in g.parts(node, keep_place=nodes is None or len(nodes) > 1)]
    for material in sorted({q.material for q in parts}):
        q = merge([v for v in parts if v.material == material]).moved(shift).moved((0, 0, 0), turn)
        q.p = q.p * scale
        glass = material.endswith(("_glass", "_bulb"))
        look = {"diffuse": (0.9, 0.88, 0.8), "roughness": 0.2} if glass else {"maps": g.maps(material)}
        n = triangles // (4 if glass else 1)
        if light and glass:  # the panes hide the bulb, so they shine, and the light sits below them and beside
            # the post, on the side of the street (+x), or the lantern and the post would keep it for themselves
            color, luminance, candela, reach = light
            look["glow"] = (*color, luminance, 1) + ((candela, reach, 0.25, 0.25, q.p[:, 2].min() - 0.25) if material.endswith("_bulb") else ())
        many(w, material, [simplify(q, n, hard=False)], rows, [(near, simplify(q, n // 5, hard=False)), (far, None)], **look)

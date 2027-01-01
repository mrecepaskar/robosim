"""Water of a sea, a lake or a river as a model: one surface, and a map of how it flows, how far the shore is and where it is white. See rs_mesh_water in core.h."""
import cv2
import numpy as np

from build import OUT
from gltf import CACHE, ModelWriter, Part


def steps(fine, reach, far, grow=1.16):
    """Places along an axis: `fine` metres apart up to `reach` from the middle, then farther and farther apart up to `far`."""
    a = list(np.arange(0, reach + fine / 2, fine))
    gap = fine
    while a[-1] < far:
        gap *= grow
        a.append(min(a[-1] + gap, far))
    a = np.array(a)
    return np.concatenate([-a[:0:-1], a])


def shore(depth, metres):
    """How far each place is from land, in metres. depth: of the water, below 0 on land."""
    wet = (depth > 0).astype(np.uint8)
    return cv2.distanceTransform(wet, cv2.DIST_L2, 5) * metres / (len(depth) - 1)


def water(name, land, metres, level, credit, colour, clear, fetch=300000, swell=None, flow=None, white=None, far=0, fine=3.0, reach=600.0, pixels=2048, middle=(0.0, 0.0), surface=None, leave=None, open_=None):
    """Writes the model `name`. land: heights of a square of `metres`, north up; level: height of the water, or `surface`: the height at each place of that square (a river).
    colour: of deep water, light that comes back; clear: metres down to which one sees; flow: (east, north) in m/s as pictures of the square; white: 0 to 1, where it foams; open_: 0 to 1, how much of wind and swell comes there, 1 when not given;
    leave: where the mesh has a hole, for a fall. far: how far a sea goes on beyond the square. The mesh is `fine` up to `reach` from `middle`, so there the waves move it."""
    half = metres / 2
    level = np.full_like(land, level) if surface is None else surface
    size = lambda a: cv2.resize(np.float32(a), (pixels, pixels), interpolation=cv2.INTER_AREA if len(a) > pixels else cv2.INTER_LINEAR)
    d = cv2.GaussianBlur(size(shore(level - land, metres)), (0, 0), 1.2)
    zero = np.zeros((pixels, pixels), np.float32)
    u, v = (zero, zero) if flow is None else map(size, flow)
    alpha = .5 + .5 * (1 if open_ is None else size(open_)) + zero
    if white is not None:
        alpha = .5 - .5 * size(white)
    byte = lambda a: (np.clip(a, 0, 1) * 255).round().astype(np.uint8)
    picture = CACHE / "baked" / f"{name}.png"
    picture.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(picture), np.dstack([byte(d / 64), byte(128 / 255 + v / 8), byte(128 / 255 + u / 8), byte(alpha)]))
    edge = max(far, half)
    x, y = (np.unique(np.clip(np.concatenate([steps(fine, reach, edge + abs(c)) + c, [-half, half]]), -edge, edge).round(3)) for c in middle)
    gx, gy = np.meshgrid(x, y)
    at = [(half - gy) * (len(land) - 1) / metres, (gx + half) * (len(land) - 1) / metres]
    look = lambda a: cv2.remap(np.float32(a), np.float32(at[1]), np.float32(at[0]), cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    z, deep = look(level), look(level - land)
    inside = (abs(gx) <= half) & (abs(gy) <= half)
    wet = np.where(inside, deep > -1.5, far > 0)             # a wave runs up that far
    if leave is not None:
        wet &= look(leave) < .5
    i = np.arange(gx.size).reshape(gx.shape)
    cell = wet[:-1, :-1].astype(int) + wet[1:, 1:] + wet[1:, :-1] + wet[:-1, 1:] > (0 if surface is None else 3)      # a river lies between what it has dug
    a, b, c, e = i[:-1, :-1][cell], i[:-1, 1:][cell], i[1:, 1:][cell], i[1:, :-1][cell]
    index = np.concatenate([np.column_stack([a, b, c]), np.column_stack([a, c, e])])
    used, index = np.unique(index, return_inverse=True)
    p = np.column_stack([gx.ravel(), gy.ravel(), z.ravel()])[used]
    uv = np.clip(np.column_stack([.5 + p[:, 0] / metres, .5 - p[:, 1] / metres]), .5 / pixels, 1 - .5 / pixels)
    w = ModelWriter(OUT, name)
    w.add("water", [Part("", p, np.tile([0, 0, 1.0], (len(p), 1)), uv, index.reshape(-1, 3))], {"color": picture}, diffuse=colour, roughness=.06)
    w.save(credit)
    words = [f"water clear {clear:g} fetch {fetch:g} mesh {fine:g} {reach:g}"] + (["swell {:g} {:g} {:g}".format(*swell)] if swell else [])
    (w.folder / "meshes/water.obj.finish").write_text(" ".join(words) + "\n")
    print(f"{name}: {len(p)} points, {100 * (deep[inside] > 0).mean():.0f}% of the square is water")


def fall(name, lip, towards, wide, high, low, credit, colour, speed=2.2):
    """Writes the model `name`: a curtain of water that leaves the edge at `lip` (x, y) with `speed` in the direction `towards`, `wide` metres, from the height `high` to `low`."""
    t = np.linspace(-.35, np.sqrt(2 * (high - low + .3) / 9.81), 30)
    u, v = np.meshgrid(np.linspace(-1, 1, 19), t)
    rng = np.random.default_rng(3)
    lumps = sum(a * np.sin(u * k + rng.uniform(0, 6)) for k, a in ((5, .22), (11, .12), (23, .05)))
    side = np.array([-towards[1], towards[0]])
    out = np.where(v < 0, v * speed, speed * v * (1 + .22 * lumps)) + .25 * lumps * np.clip(v, 0, 1)
    z = high + .06 - .5 * 9.81 * np.clip(v, 0, None) ** 2
    across = u * wide / 2 * (1 + .16 * np.clip(v, 0, None))
    p = np.stack([lip[0] + across * side[0] + out * towards[0], lip[1] + across * side[1] + out * towards[1], z], -1)
    n = np.cross(np.gradient(p, axis=0), np.gradient(p, axis=1))
    n /= np.linalg.norm(n, axis=-1, keepdims=True)
    n *= np.sign((n[..., :2] @ np.asarray(towards) + n[..., 2]).mean())
    i = np.arange(u.size).reshape(u.shape)
    a, b, c, e = (q.ravel() for q in (i[:-1, :-1], i[:-1, 1:], i[1:, 1:], i[1:, :-1]))
    index = np.concatenate([np.column_stack([a, b, c]), np.column_stack([a, c, e])])
    q = p.reshape(-1, 3)
    if (np.cross(q[index[:, 1]] - q[index[:, 0]], q[index[:, 2]] - q[index[:, 0]]) * n.reshape(-1, 3)[index[:, 0]]).sum() < 0:
        index = index[:, ::-1]
    w = ModelWriter(OUT, name)
    w.add("water", [Part("", q, n.reshape(-1, 3), np.column_stack([(u.ravel() + 1) / 2, v.ravel()]), index)], diffuse=colour, roughness=.3)
    w.save(credit)
    (w.folder / "meshes/water.obj.finish").write_text("water clear 2 fetch 5\n")

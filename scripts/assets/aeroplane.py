"""What the makers of aeroplanes share: weighing, small parts, and the pieces of the SDF. Millimetres and grams until `Frame` turns them into SI."""
import re
from pathlib import Path

import numpy as np

from build import lathe
from gltf import Part, write_obj
from shapes import loft, smooth

PX4 = Path.home() / "PX4-Autopilot/Tools/simulation/gz/models"


class Scales:
    """Adds up parts: mass, place and second moments of each, so that the centre of gravity and the inertia follow from what is built in."""

    def __init__(self):
        self.rows = []  # name, grams, centre, second moments about the origin (g mm2)

    def _add(self, name, grams, centre, own):
        c = np.array(centre, float)
        self.rows.append((name, float(grams), c, np.array(own, float) + grams * np.outer(c, c)))
        return self.rows[-1]

    def box(self, name, grams, centre, size):
        return self._add(name, grams, centre, np.diag(grams / 12 * np.square(np.array(size, float))))

    def rod(self, name, grams, a, b):
        d = np.subtract(b, a).astype(float)
        return self._add(name, grams, np.add(a, b) / 2, grams / 12 * np.outer(d, d))

    def cylinder(self, name, grams, centre, axis, radius, length):
        a = np.array(axis, float) / np.linalg.norm(axis)
        return self._add(name, grams, centre, grams * (length ** 2 / 12 * np.outer(a, a) + radius ** 2 / 4 * (np.eye(3) - np.outer(a, a))))

    def solid(self, name, parts, density):
        """Closed skins full of a material of so many kg/m3."""
        t = np.concatenate([q.p[q.index] for q in parts])
        v = np.einsum("ij,ij->i", t[:, 0], np.cross(t[:, 1], t[:, 2])) / 6
        s = t.sum(1)
        centre = (v[:, None] * s / 4).sum(0) / v.sum()
        second = (np.einsum("n,ni,nj->ij", v, s, s) + np.einsum("n,nki,nkj->ij", v, t, t)) / 20
        grams = v.sum() * density * 1e-6
        second *= density * 1e-6
        return self._add(name, grams, centre, second - grams * np.outer(centre, centre))

    def shell(self, name, parts, thickness, density=None, grams=None):
        """A skin of that thickness; `grams` instead of the density, when the mass is known."""
        t = np.concatenate([q.p[q.index] for q in parts])
        a = np.linalg.norm(np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]), axis=1) / 2
        s = t.sum(1)
        m = a * thickness * (density or 0) * 1e-6
        if grams is not None:
            m = a / a.sum() * grams
        centre = (m[:, None] * s / 3).sum(0) / m.sum()
        second = (np.einsum("n,ni,nj->ij", m, s, s) + np.einsum("n,nki,nkj->ij", m, t, t)) / 12
        return self._add(name, m.sum(), centre, second - m.sum() * np.outer(centre, centre))

    def total(self, names=None, leave=()):
        """grams, centre, inertia matrix about the centre in g mm2."""
        rows = [r for r in self.rows if (names is None or r[0] in names) and r[0] not in leave]
        m = sum(r[1] for r in rows)
        c = sum(r[1] * r[2] for r in rows) / m
        j = sum(r[3] for r in rows) - m * np.outer(c, c)
        return m, c, np.trace(j) * np.eye(3) - j


def skin(sections, ends=(False, False)):
    """Over rings, open where no end is asked for. It may turn back inside itself, as the skin of a tube does; its outside is on the side of the first piece."""
    p = np.array(sections, float)
    rows, k = p.shape[:2]
    i, j = np.meshgrid(np.arange(rows - 1), np.arange(k), indexing="ij")
    a, b, c, d = i * k + j, (i + 1) * k + j, (i + 1) * k + (j + 1) % k, i * k + (j + 1) % k
    faces = np.stack([a, b, c, a, c, d], -1).reshape(-1, 3)
    q = np.vstack([p.reshape(-1, 3), p[0].mean(0), p[-1].mean(0)])
    j = np.arange(k)
    if ends[0]:
        faces = np.concatenate([faces, np.stack([np.full(k, rows * k), j, (j + 1) % k], 1)])
    if ends[1]:
        faces = np.concatenate([faces, np.stack([np.full(k, rows * k + 1), (rows - 1) * k + (j + 1) % k, (rows - 1) * k + j], 1)])
    t = q[faces]
    if np.einsum("ij,ij->i", t[:, 0] - q.mean(0), np.cross(t[:, 1] - q.mean(0), t[:, 2] - q.mean(0))).sum() < 0:
        faces = faces[:, ::-1]
    return smooth(q, faces)


def turned(part, axis):
    """Moves what stands along z to lie along x or y."""
    order = {"x": [2, 0, 1], "y": [1, 2, 0]}[axis]
    return Part(part.material, part.p[:, order], part.n[:, order], part.uv, part.index)


def round_part(profile, at, axis="x", sides=28, back=False):
    """A turned part: (radius, place along the axis) from one end to the other."""
    out = []
    for q in lathe(profile, 1, sides):
        q = turned(q, axis) if axis != "z" else q
        out.append(Part("", q.p * ([-1, -1, 1] if back else 1) + np.array(at, float), q.n * ([-1, -1, 1] if back else 1), q.uv, q.index))
    return out


def rod(a, b, radius, sides=8):
    a, b = np.array(a, float), np.array(b, float)
    d = (b - a) / np.linalg.norm(b - a)
    u = np.cross(d, [0, 0, 1.0] if abs(d[2]) < 0.9 else [1.0, 0, 0])
    u /= np.linalg.norm(u)
    v = np.cross(d, u)
    t = np.linspace(0, 2 * np.pi, sides, endpoint=False)
    ring = radius * (np.cos(t)[:, None] * u + np.sin(t)[:, None] * v)
    return loft([a + ring, b + ring])


def plate(outline, normal, thickness):
    """A flat piece: its outline (points in space) pushed out along the normal."""
    p = np.array(outline, float)
    n = np.array(normal, float) / np.linalg.norm(normal) * thickness / 2
    return loft([p - n, p + n])


def ribbon(points, normals, width, lift=0.25):
    """A thin line that lies on a surface."""
    p, n = np.array(points, float), np.array(normals, float)
    n /= np.linalg.norm(n, axis=1, keepdims=True)
    along = np.gradient(p, axis=0)
    side = np.cross(along, n)
    side *= width / 2 / np.maximum(np.linalg.norm(side, axis=1, keepdims=True), 1e-9)
    q = np.concatenate([p + side + lift * n, p - side + lift * n])
    k = len(p)
    i = np.arange(k - 1)
    faces = np.concatenate([np.stack([i, i + 1, i + k + 1], 1), np.stack([i, i + k + 1, i + k], 1)])
    t = q[faces[0]]
    if np.cross(t[1] - t[0], t[2] - t[0]) @ n[0] < 0:
        faces = faces[:, ::-1]
    return Part("", q, np.concatenate([n, n]), np.zeros((2 * k, 2)), faces)


def cube_map(part, size):
    """Image coordinates from the place itself, seen along the axis that a triangle faces: for foam and such."""
    t, n = part.p[part.index], part.n[part.index].mean(1)
    k = np.abs(n).argmax(1)
    uv = np.stack([np.take_along_axis(t, np.array([1, 0, 0])[k][:, None, None], 2)[..., 0], np.take_along_axis(t, np.array([2, 2, 1])[k][:, None, None], 2)[..., 0]], -1) / size
    return Part(part.material, t.reshape(-1, 3), part.n[part.index].reshape(-1, 3), uv.reshape(-1, 2), np.arange(3 * len(t)).reshape(-1, 3))


class Frame:
    """From millimetres in the frame of the drawing to metres from the origin of a link."""

    def __init__(self, folder, name, origin):
        self.folder, self.name, self.origin = folder, name, np.array(origin, float)
        (folder / "meshes").mkdir(parents=True, exist_ok=True)

    def at(self, p):
        return (np.array(p, float) - self.origin) / 1000

    def visual(self, mesh, parts, about=None, diffuse=(1, 1, 1), roughness=0.5, metalness=0.0, finish=None, maps="", shadows=True):
        """Writes a mesh and returns its SDF. about: the origin of its link in the drawing, when that is not the one of the body."""
        o = self.origin if about is None else np.array(about, float)
        write_obj(self.folder / "meshes" / f"{mesh}.obj", [Part("", (q.p - o) / 1000, q.n, q.uv, q.index) for q in parts])
        if finish:
            (self.folder / "meshes" / f"{mesh}.obj.finish").write_text(finish + "\n")
        c = " ".join(f"{v:.3f}" for v in diffuse)
        return (f'<visual name="{mesh}">{"" if shadows else "<cast_shadows>false</cast_shadows>"}<geometry><mesh><uri>model://{self.name}/meshes/{mesh}.obj</uri></mesh></geometry><material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse>'
                f"<pbr><metal><roughness>{roughness}</roughness><metalness>{metalness}</metalness>{maps}</metal></pbr></material></visual>")


def inertial(kg, inertia, at=(0, 0, 0)):
    i = np.array(inertia, float)
    if i.ndim == 1:
        i = np.diag(i)
    pose = f"<pose>{at[0]:.5g} {at[1]:.5g} {at[2]:.5g} 0 0 0</pose>" if np.any(at) else ""
    return (f"<inertial>{pose}<mass>{kg:.5g}</mass><inertia><ixx>{i[0, 0]:.4g}</ixx><iyy>{i[1, 1]:.4g}</iyy><izz>{i[2, 2]:.4g}</izz>"
            f"<ixy>{i[0, 1]:.3g}</ixy><ixz>{i[0, 2]:.3g}</ixz><iyz>{i[1, 2]:.3g}</iyz></inertia></inertial>")


def link(name, at, weight, inside):
    return f'    <link name="{name}">\n      <pose>{" ".join(f"{v:.5g}" for v in at)} 0 0 0</pose>\n      {weight}\n      ' + "\n      ".join(inside) + "\n    </link>\n"


def joint(name, child, axis, limits=None, damping=0.0, friction=0.0, parent="base_link", effort=4):
    a = " ".join(f"{v:.5g}" for v in axis) if not isinstance(axis, str) else axis
    lim = f"<limit><lower>{limits[0]:.4g}</lower><upper>{limits[1]:.4g}</upper><effort>{effort}</effort></limit>" if limits else ""
    return (f'    <joint name="{name}" type="revolute"><parent>{parent}</parent><child>{child}</child><axis><xyz>{a}</xyz>{lim}'
            f"<dynamics><damping>{damping}</damping><friction>{friction}</friction></dynamics></axis></joint>\n")


def fixed(name, child, parent="base_link"):
    return f'    <joint name="{name}" type="fixed"><parent>{parent}</parent><child>{child}</child></joint>\n'


def servo(joint_name, topic, speed=8.0):
    """Turns at the speed of the servo (rad/s), however light the surface is."""
    return (f'    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController"><joint_name>{joint_name}</joint_name>'
            f"<sub_topic>{topic}</sub_topic><use_velocity_commands>true</use_velocity_commands><cmd_max>{speed}</cmd_max><cmd_min>-{speed}</cmd_min></plugin>\n")


def collision(name, at, size):
    return f'<collision name="{name}"><pose>{at[0]:.4g} {at[1]:.4g} {at[2]:.4g} 0 0 0</pose><geometry><box><size>{size[0]:.4g} {size[1]:.4g} {size[2]:.4g}</size></box></geometry></collision>'


def tyre(radius, width):
    return (f'<collision name="wheel"><pose>0 0 0 1.5708 0 0</pose><geometry><cylinder><radius>{radius:.4g}</radius><length>{width:.4g}</length></cylinder></geometry>'
            "<surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode></friction><contact><ode><kp>30000</kp><kd>60</kd><max_vel>1</max_vel><min_depth>0.001</min_depth></ode></contact></surface></collision>")


def autopilot_sensors():
    """IMU, GPS, barometer and compass as PX4's own aeroplane has them."""
    text = (PX4 / "rc_cessna/model.sdf").read_text()
    return text[text.index('<sensor name="imu_sensor"'):text.index("</link>")].rstrip()


def range_finder():
    text = (PX4 / "x500_lidar_down/model.sdf").read_text()
    at = text.index("<sensor name='lidar'")
    return text[at:text.index("</link>", at)].rstrip()


def stand(body, height):
    """Lifts links so that the model's own origin lies on the ground under it: whoever places a model, as PX4 does, tells where that goes."""
    return re.sub(r'(<(?:link name="[^"]+"|include)>(?:(?!<pose|</include|</link).)*?<pose>\S+ \S+ )(\S+)', lambda m: f"{m[1]}{float(m[2]) + height:.6g}", body, flags=re.S)


def model(folder, name, script, description, body, height):
    (folder / "model.sdf").write_text(f"""<?xml version="1.0"?>
<!-- Written by scripts/assets/{script}. -->
<sdf version="1.9" xmlns:robosim="https://robosim.dev">
  <model name="{name}">
    <self_collide>false</self_collide>
{stand(body, height)}  </model>
</sdf>
""")
    (folder / "model.config").write_text(f'<?xml version="1.0"?>\n<model><name>{name}</name><version>1.0</version><sdf version="1.9">model.sdf</sdf><description>{description}</description></model>\n')

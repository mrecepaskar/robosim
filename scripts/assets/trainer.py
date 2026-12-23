#!/usr/bin/env python3
"""Makes vehicles/robosim_trainer: a high-wing aeroplane of 2 m span with an electric motor, made for PX4.
What makes it fly is the system in src/flight; the numbers for it are written here. usage: trainer.py"""
from pathlib import Path

import numpy as np

from build import block, lathe
from gltf import ModelWriter, Part, merge

ROOT = Path(__file__).resolve().parents[2]
PX4 = Path.home() / "PX4-Autopilot/Tools/simulation/gz/models"
NAME = "robosim_trainer"
SPAN, CHORD, HINGE = 2.0, 0.27, 0.74  # hinge of flaps and ailerons, share of the chord
WING = np.array([0.013, 0, 0.105])  # quarter chord; the origin is the centre of gravity
TAIL_X, TAIL_Z = -0.84, 0.05


def airfoil(chord, thick=0.12, camber=0.02, share=(0.0, 1.0), n=22):
    """Points around a NACA 4 digit section between two shares of the chord: x back from the nose, z up."""
    t = share[0] + (share[1] - share[0]) * (1 - np.cos(np.linspace(0, np.pi, n))) / 2
    half = 5 * thick * (0.2969 * np.sqrt(t) - 0.126 * t - 0.3516 * t ** 2 + 0.2843 * t ** 3 - 0.1036 * t ** 4)
    mean = np.where(t < 0.4, camber / 0.16 * (0.8 * t - t ** 2), camber / 0.36 * (0.2 + 0.8 * t - t ** 2))
    return np.concatenate([np.column_stack([t, mean + half])[::-1], np.column_stack([t, mean - half])[1:]]) * chord


def smooth(p, faces, hard=0.7):
    """Triangles with normals that are shared where the surface is round."""
    faces = np.array([f for f in faces if len({tuple(np.round(p[i], 6)) for i in f}) == 3])
    t = p[faces]
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    size = np.linalg.norm(n, axis=1)
    unit = n / np.maximum(size[:, None], 1e-12)
    key = np.unique(np.round(p, 5), axis=0, return_inverse=True)[1].reshape(-1)
    at = [[] for _ in range(key.max() + 1)]
    for i, f in enumerate(faces):
        for j in f:
            at[key[j]].append(i)
    out = np.zeros((len(faces), 3, 3))
    for i, f in enumerate(faces):
        for k, j in enumerate(f):
            near = [m for m in at[key[j]] if unit[m] @ unit[i] > hard]
            v = n[near].sum(0)
            out[i, k] = v / max(np.linalg.norm(v), 1e-12)
    return Part("", t.reshape(-1, 3), out.reshape(-1, 3), np.zeros((3 * len(faces), 2)), np.arange(3 * len(faces)).reshape(-1, 3))


def loft(sections, closed=True):
    """A skin over rings with the same number of points, with flat ends, facing outwards."""
    p = np.array(sections, float)
    rows, k = p.shape[:2]
    faces = []
    for i in range(rows - 1):
        for j in range(k if closed else k - 1):
            a, b, c, d = i * k + j, (i + 1) * k + j, (i + 1) * k + (j + 1) % k, i * k + (j + 1) % k
            faces += [[a, b, c], [a, c, d]]
    flat = p.reshape(-1, 3)
    q = np.vstack([flat, p[0].mean(0), p[-1].mean(0)])
    for j in range(k):
        faces += [[len(flat), j, (j + 1) % k], [len(flat) + 1, (rows - 1) * k + (j + 1) % k, (rows - 1) * k + j]]
    part = smooth(q, faces)
    if (part.n * (part.p - q.mean(0))).sum() < 0:
        part = smooth(q, [f[::-1] for f in faces])
    return part


def wing_piece(y0, y1, share, chord=CHORD, thick=0.12, camber=0.02, steps=2, tip=False, at=(0, 0, 0)):
    """A piece of a wing along y; its quarter chord lies at `at`."""
    rings = []
    ys = list(np.linspace(y0, y1, steps))
    scale = [1.0] * steps
    if tip:  # rounded end
        a = np.linspace(0, np.pi / 2, 7)[1:]
        ys += list(y1 + 0.035 * np.sin(a) * np.sign(y1 - y0))
        scale += list(np.maximum(np.cos(a), 0.03))
    for y, s in zip(ys, scale):
        o = airfoil(chord, thick, camber, share)
        middle = np.array([chord * 0.45, 0])
        o = middle + (o - middle) * [0.6 + 0.4 * s, s]
        rings.append(np.column_stack([at[0] + 0.25 * chord - o[:, 0], np.full(len(o), at[1] + y), at[2] + o[:, 1]]))
    return loft(rings)


def dihedral(part, angle=0.052, root=0.08):
    q = part.moved()
    q.p = q.p.copy()
    q.p[:, 2] += np.maximum(np.abs(q.p[:, 1]) - root, 0) * np.tan(angle)
    return q


folder = ROOT / "vehicles"
w = ModelWriter(folder, NAME)
WHITE, RED, DARK = (0.86, 0.86, 0.84), (0.62, 0.03, 0.03), (0.03, 0.03, 0.035)

# The body: rings of a rounded box from the nose to the tail. x, half width, bottom, top, roundness.
rings = []
for x, half, low, high, power in ((0.395, 0.034, -0.030, 0.038, 2.0), (0.385, 0.042, -0.040, 0.047, 2.1), (0.33, 0.058, -0.062, 0.058, 2.6), (0.24, 0.068, -0.078, 0.066, 3.0), (0.16, 0.073, -0.084, 0.072, 3.4),
                                  (0.085, 0.074, -0.086, 0.118, 3.6), (0.0, 0.073, -0.086, 0.122, 3.6), (-0.12, 0.071, -0.084, 0.108, 3.6), (-0.22, 0.062, -0.076, 0.090, 3.0), (-0.38, 0.048, -0.055, 0.076, 2.6),
                                  (-0.58, 0.033, -0.026, 0.066, 2.4), (-0.78, 0.020, 0.004, 0.062, 2.2), (-0.93, 0.009, 0.026, 0.058, 2.0)):
    a = np.linspace(0, 2 * np.pi, 33)[:-1]
    c, s = np.cos(a), np.sin(a)
    rings.append(np.column_stack([np.full(32, x), half * np.sign(c) * np.abs(c) ** (2 / power), (low + high) / 2 + (high - low) / 2 * np.sign(s) * np.abs(s) ** (2 / power)]))
w.add("body", [loft(rings)], diffuse=WHITE, roughness=0.28)
glass = []
for s in (-1, 1):
    for x0, x1 in ((0.062, -0.005), (-0.02, -0.095)):
        glass.append(loft([[(x0, s * 0.0745, 0.02), (x1, s * 0.0745, 0.02), (x1, s * 0.0725, 0.088), (x0 - 0.012, s * 0.0725, 0.088)], [(x0, s * 0.070, 0.02), (x1, s * 0.070, 0.02), (x1, s * 0.069, 0.088), (x0 - 0.012, s * 0.069, 0.088)]]))
glass.append(loft([[(0.158, -0.052, 0.0745), (0.158, 0.052, 0.0745), (0.088, 0.055, 0.116), (0.088, -0.055, 0.116)], [(0.15, -0.052, 0.066), (0.15, 0.052, 0.066), (0.08, 0.055, 0.108), (0.08, -0.055, 0.108)]]))
w.add("glass", glass, diffuse=(0.02, 0.03, 0.04), roughness=0.05)
stripe = []
for s in (-1, 1):
    ring = lambda x, y, z: [(x, s * y, z - 0.012), (x, s * (y + 0.0015), z - 0.012), (x, s * (y + 0.0015), z + 0.012), (x, s * y, z + 0.012)]
    stripe.append(loft([ring(0.33, 0.0575, -0.002), ring(0.24, 0.068, -0.004), ring(0.16, 0.0732, -0.005), ring(0.0, 0.0735, -0.005), ring(-0.12, 0.0712, 0.0), ring(-0.22, 0.0622, 0.005), ring(-0.38, 0.0482, 0.012), ring(-0.58, 0.0332, 0.022), ring(-0.78, 0.0202, 0.033)]))

# The wing: the front part all along, the rear part where nothing moves; flaps and ailerons are links.
H, half = HINGE, SPAN / 2
fixed, red = [], []
for s in (-1, 1):
    fixed += [dihedral(wing_piece(s * a, s * b, (0, H), steps=6, at=WING)) for a, b in ((0, 0.72),)]
    red.append(dihedral(wing_piece(s * 0.72, s * (half - 0.035), (0, H), steps=3, tip=True, at=WING)))
    fixed.append(dihedral(wing_piece(0, s * 0.09, (H, 1), at=WING)))
    red.append(dihedral(wing_piece(s * 0.965, s * 0.966, (H, 1), tip=True, at=WING)))
    # Struts between wing and body.
    stripe.append(dihedral(loft([[(WING[0] + dx * 0.02, s * 0.45, 0.112 + dz * 0.003) for dx, dz in ((-1, 0), (0, 1), (1, 0), (0, -1))], [(0.02 + dx * 0.014, s * 0.068, -0.062 + dz * 0.003) for dx, dz in ((-1, 0), (0, 1), (1, 0), (0, -1))]]), 0))
# Tail: a flat section.
TAIL = dict(thick=0.08, camber=0.0)
fixed.append(wing_piece(-0.31, 0.31, (0, 0.62), chord=0.18, steps=2, at=(TAIL_X, 0, TAIL_Z), **TAIL))
up = lambda q: Part("", np.column_stack([q.p[:, 0], -(q.p[:, 2] - 0), q.p[:, 1]]), np.column_stack([q.n[:, 0], -q.n[:, 2], q.n[:, 1]]), q.uv, q.index)
fin = up(wing_piece(0, 0.20, (0, 0.6), chord=0.19, tip=True, **TAIL))
red.append(fin.moved((TAIL_X, 0, TAIL_Z)))
w.add("wing", fixed, diffuse=WHITE, roughness=0.3)
w.add("red", red + stripe, diffuse=RED, roughness=0.3)
legs = []
for s in (-1, 1):
    legs.append(loft([[(-0.075 + dx * 0.018, s * 0.05, -0.08 + dz * 0.004) for dx, dz in ((-1, 0), (0, 1), (1, 0), (0, -1))], [(-0.075 + dx * 0.010, s * 0.185, -0.205 + dz * 0.004) for dx, dz in ((-1, 0), (0, 1), (1, 0), (0, -1))]]))
    legs += block((-0.079, min(s * 0.183, s * 0.215), -0.209), (-0.071, max(s * 0.183, s * 0.215), -0.201))
w.add("legs", legs, diffuse=(0.55, 0.56, 0.58), roughness=0.3, metalness=0.8)
LIDAR = (-0.16, 0, -0.092)
w.add("dark", block((LIDAR[0] - 0.02, -0.015, LIDAR[2] - 0.004), (LIDAR[0] + 0.02, 0.015, -0.075)) + block((0.09, 0.548, 0.128), (0.165, 0.552, 0.132)), diffuse=DARK)

# Parts that move, each in the frame of its hinge.
z_at = lambda y: WING[2] + (abs(y) - 0.08) * np.tan(0.052)
hinge_x = WING[0] + (0.25 - H) * CHORD
moving = {}
for s, side in ((1, "left"), (-1, "right")):
    for kind, a, b in (("flap", 0.095, 0.50), ("aileron", 0.505, 0.96)):
        middle = (a + b) / 2
        q = dihedral(wing_piece(s * a, s * b, (H, 1), at=WING))
        moving[f"{side}_{kind}"] = ([q.moved((-hinge_x, -s * middle, -z_at(middle)))], (hinge_x, s * middle, z_at(middle)), RED if kind == "aileron" else WHITE)
elevator_x = TAIL_X + (0.25 - 0.62) * 0.18
moving["elevator"] = ([wing_piece(-0.30, 0.30, (0.62, 1), chord=0.18, at=(TAIL_X - elevator_x, 0, 0), **TAIL)], (elevator_x, 0, TAIL_Z), RED)
rudder_x = TAIL_X + (0.25 - 0.6) * 0.19
moving["rudder"] = ([up(wing_piece(0.03, 0.20, (0.6, 1), chord=0.19, **TAIL)).moved((TAIL_X - rudder_x, 0, 0))], (rudder_x, 0, TAIL_Z), WHITE)

DIAMETER, PITCH = 0.3048, 0.2032  # 12 x 8 inches
HUB = (0.418, 0, 0.004)
blade = []
for turn in (0, np.pi):
    rows = []
    for r in np.linspace(0.12, 1, 12):
        c = np.interp(r, [0.12, 0.3, 0.5, 0.75, 1.0], [0.11, 0.19, 0.195, 0.13, 0.03]) * DIAMETER / 2
        beta = np.arctan(PITCH / (2 * np.pi * r * DIAMETER / 2))
        o = airfoil(c, 0.11, 0.03, n=9) - [c * 0.4, 0]
        across, along = -o[:, 0] * np.cos(beta) + o[:, 1] * np.sin(beta) * 0, o[:, 0] * -np.sin(beta) + o[:, 1] * np.cos(beta)
        rows.append(np.column_stack([along, -across * np.cos(turn) - r * DIAMETER / 2 * np.sin(turn) * 0, np.full(len(o), r * DIAMETER / 2)]) * ([1, 1, 1] if turn == 0 else [1, -1, -1]))
    blade.append(loft(rows))
spinner = lathe([(0.0, 0.045), (0.012, 0.040), (0.021, 0.028), (0.026, 0.012), (0.027, -0.008), (0.0, -0.008)][::-1], 1, 24)
to_x = lambda q: Part("", q.p[:, [2, 0, 1]], q.n[:, [2, 0, 1]], q.uv, q.index)
wheel = lathe([(0.0, -0.011), (0.022, -0.012), (0.024, -0.010)], 1, 24) + lathe([(0.024, 0.010), (0.022, 0.012), (0.0, 0.011)], 1, 24)
tyre = lathe([(0.024, -0.012), (0.036, -0.013), (0.043, -0.008), (0.045, 0.0), (0.043, 0.008), (0.036, 0.013), (0.024, 0.012)], 1, 24)
to_y = lambda q: Part("", q.p[:, [1, 2, 0]], q.n[:, [1, 2, 0]], q.uv, q.index)

body_visuals = list(w.visuals)


def visual(name, parts, **look):
    w.visuals = []
    w.add(name, parts, **look)
    return w.visuals[0]


def link(name, at, mass, inertia, visuals, extra="", relative=""):
    i = "".join(f"<{k}>{v:g}</{k}>" for k, v in zip(("ixx", "iyy", "izz"), inertia)) + "<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>"
    return (f'    <link name="{name}">\n      <pose{relative}>{" ".join(f"{v:.5g}" for v in at)} 0 0 0</pose>\n      <inertial><mass>{mass}</mass><inertia>{i}</inertia></inertial>\n      '
            + "\n      ".join(visuals) + extra + "\n    </link>\n")


def joint(name, child, axis, limit=None, damping=0.02, friction=0.0, parent="base_link"):
    lim = f"<limit><lower>{-limit}</lower><upper>{limit}</upper><effort>4</effort></limit>" if limit else ""
    return (f'    <joint name="{name}" type="revolute"><parent>{parent}</parent><child>{child}</child><axis><xyz>{axis}</xyz>{lim}'
            f"<dynamics><damping>{damping}</damping><friction>{friction}</friction></dynamics></axis></joint>\n")


def box(name, at, size):
    return (f'\n      <collision name="{name}"><pose>{at[0]:g} {at[1]:g} {at[2]:g} 0 0 0</pose><geometry><box><size>{size[0]:g} {size[1]:g} {size[2]:g}</size></box></geometry></collision>')


cessna = (PX4 / "rc_cessna/model.sdf").read_text()
sensors = cessna[cessna.index('<sensor name="imu_sensor"'):cessna.index("</link>")].rstrip()
text = link("base_link", (0, 0, 0), 2.55, (0.155, 0.19, 0.325), body_visuals,
            box("body", (-0.03, 0, 0), (0.8, 0.13, 0.15)) + box("wing", (-0.02, 0, 0.13), (CHORD * 0.9, SPAN, 0.02)) + box("tail", (TAIL_X, 0, 0.11), (0.15, 0.5, 0.14)) + "\n      " + sensors)
SERVOS = {"left_aileron": ("servo_0", "0 1 0", 0.44), "right_aileron": ("servo_1", "0 1 0", 0.44), "elevator": ("servo_2", "0 1 0", 0.44), "rudder": ("servo_3", "0 0 1", 0.44),
          "left_flap": ("servo_4", "0 -1 0", 0.6), "right_flap": ("servo_5", "0 -1 0", 0.6)}
plugins = ""
for name, (parts, at, color) in moving.items():
    text += link(name, at, 0.01, (2e-4, 2e-4, 2e-4), [visual(name, parts, diffuse=color, roughness=0.3)])
    servo, axis, limit = SERVOS[name]
    text += joint(servo, name, axis, limit)
servo_plugin = lambda j, topic: (f'    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">'
                                 f"<joint_name>{j}</joint_name><sub_topic>{topic}</sub_topic><p_gain>2.0</p_gain><d_gain>0.01</d_gain><cmd_max>4</cmd_max><cmd_min>-4</cmd_min></plugin>\n")
for servo, *_ in SERVOS.values():
    plugins += servo_plugin(servo, servo)
text += link("propeller", HUB, 0.03, (4e-5, 2e-5, 2e-5), [visual("blades", blade, diffuse=(0.05, 0.05, 0.055), roughness=0.4), visual("spinner", [to_x(q) for q in spinner], diffuse=RED, roughness=0.2)])
text += joint("propeller_joint", "propeller", "1 0 0", damping=0.0005)
WHEEL = ("\n      <collision name=\"wheel\"><pose>0 0 0 1.5708 0 0</pose><geometry><cylinder><radius>0.045</radius><length>0.022</length></cylinder></geometry>"
         "<surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode></friction><contact><ode><kp>30000</kp><kd>60</kd><max_vel>1</max_vel><min_depth>0.001</min_depth></ode></contact></surface></collision>")
tyres = [visual("tyre", [to_y(q) for q in tyre], diffuse=DARK, roughness=0.9), visual("rim", [to_y(q) for q in wheel], diffuse=(0.7, 0.7, 0.7), roughness=0.3, metalness=0.7)]
for name, at in (("left_wheel", (-0.075, 0.215, -0.205)), ("right_wheel", (-0.075, -0.215, -0.205))):
    text += link(name, at, 0.04, (3e-5, 4e-5, 3e-5), tyres, WHEEL) + joint(name + "_joint", name, "0 1 0", friction=0.013, damping=0.0002)
fork = [q for s in (-1, 1) for q in block((-0.006, s * 0.018 - 0.002, -0.005), (0.006, s * 0.018 + 0.002, 0.055))] + block((-0.006, -0.02, 0.052), (0.006, 0.02, 0.058)) + block((-0.005, -0.005, 0.055), (0.005, 0.005, 0.14))
nose = (0.265, 0, -0.205)
text += link("fork", nose, 0.03, (3e-5, 3e-5, 3e-5), [visual("fork", fork, diffuse=(0.55, 0.56, 0.58), roughness=0.3, metalness=0.8)]) + joint("steering_joint", "fork", "0 0 -1", 0.35)
text += link("nose_wheel", nose, 0.04, (3e-5, 4e-5, 3e-5), tyres, WHEEL) + joint("nose_wheel_joint", "nose_wheel", "0 1 0", friction=0.013, damping=0.0002, parent="fork")
# With the rudder, as in small aeroplanes. PX4's own nose wheel output holds the heading that the plane had
# when it turned towards the runway, and leaves the runway.
plugins += servo_plugin("steering_joint", "servo_3")
lidar = (PX4 / "x500_lidar_down/model.sdf").read_text()
sensor = lidar[lidar.index("<sensor name='lidar'"):lidar.index("</link>", lidar.index("<sensor name='lidar'"))].rstrip()
text += (f'    <link name="lidar_sensor_link"><pose>{LIDAR[0]} 0 {LIDAR[2] - 0.006:.4f} 0 1.5708 0</pose><inertial><mass>0.001</mass><inertia><ixx>1e-5</ixx><iyy>1e-5</iyy><izz>1e-5</izz>'
         f'<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>\n      {sensor}\n    </link>\n    <joint name="lidar_joint" type="fixed"><parent>base_link</parent><child>lidar_sensor_link</child></joint>\n')
text += ('    <include merge="true"><uri>model://airspeed</uri><pose>0.165 0.55 0.13 0 0 0</pose></include>\n    <joint name="airspeed_joint" type="fixed"><parent>base_link</parent><child>airspeed_link</child></joint>\n')

ratio = SPAN / CHORD
surface = ""
for s, side, tilt in ((1, "left", 0.052), (-1, "right", -0.052)):
    y = s * half / 2
    a, b = (0.505, 0.96) if s > 0 else (1 - 0.96, 1 - 0.505)
    c, d = (0.095, 0.50) if s > 0 else (1 - 0.50, 1 - 0.095)
    surface += f"""      <surface>
        <name>{side}_wing</name><main>true</main>
        <pose>{WING[0]} {y} {z_at(y):.4f} {tilt} -0.03 0</pose>
        <span>{half}</span><chord>{CHORD}</chord><aspect_ratio>{ratio:.2f}</aspect_ratio><strips>8</strips>
        <zero_lift_angle>-0.036</zero_lift_angle><stall_angle>0.25</stall_angle><drag>0.013</drag><moment>-0.045</moment>
        <control><joint>servo_{0 if s > 0 else 1}</joint><chord_share>{1 - H:.2f}</chord_share><from>{a:.3f}</from><to>{b:.3f}</to><gain>-1</gain></control>
        <control><joint>servo_{4 if s > 0 else 5}</joint><chord_share>{1 - H:.2f}</chord_share><from>{c:.3f}</from><to>{d:.3f}</to><gain>1</gain></control>
      </surface>
"""
surface += f"""      <surface>
        <name>tailplane</name>
        <pose>{TAIL_X} 0 {TAIL_Z} 0 0.02 0</pose>
        <span>0.62</span><chord>0.18</chord><strips>6</strips><zero_lift_angle>0</zero_lift_angle><stall_angle>0.24</stall_angle><drag>0.012</drag><moment>0</moment>
        <control><joint>servo_2</joint><chord_share>0.38</chord_share><gain>-1</gain></control>
      </surface>
      <surface>
        <name>fin</name>
        <pose>{TAIL_X} 0 {TAIL_Z + 0.115:.3f} 1.5708 0 0</pose>
        <span>0.23</span><chord>0.19</chord><aspect_ratio>2.2</aspect_ratio><strips>4</strips><zero_lift_angle>0</zero_lift_angle><stall_angle>0.3</stall_angle><drag>0.012</drag><moment>0</moment>
        <control><joint>servo_3</joint><chord_share>0.4</chord_share><gain>-1</gain></control>
      </surface>
"""
plugins += f"""    <plugin filename="robosim-aircraft" name="robosim::Aircraft">
      <link_name>base_link</link_name>
{surface}      <propeller>
        <joint>propeller_joint</joint><pose>{HUB[0]} 0 {HUB[2]} 0 0.03 0</pose><turning_direction>cw</turning_direction>
        <diameter>{DIAMETER}</diameter><pitch>{PITCH}</pitch><blades>2</blades><motor_number>0</motor_number><max_command>1000</max_command>
        <kv>700</kv><resistance>0.045</resistance><idle_current>0.9</idle_current><battery_voltage>14.8</battery_voltage><inertia>8e-5</inertia>
      </propeller>
      <body_drag>0.014 0.07 0.05</body_drag>
      <body_centre>-0.08 0 0</body_centre>
      <turbulence>0</turbulence>
    </plugin>
"""
(w.folder / "model.sdf").write_text(f"""<?xml version="1.0"?>
<!-- Written by scripts/assets/trainer.py. -->
<sdf version="1.9">
  <model name="{NAME}">
    <pose>0 0 0.252 0 0 0</pose>
    <self_collide>false</self_collide>
{text}{plugins}  </model>
</sdf>
""")
(w.folder / "model.config").write_text(f'<?xml version="1.0"?>\n<model><name>{NAME}</name><version>1.0</version><sdf version="1.9">model.sdf</sdf>'
                                       "<description>High-wing aeroplane of 2 m span for PX4; flown by the system robosim::Aircraft</description></model>\n")
(w.folder / "px4.params").write_text("""# PX4 for this vehicle: the airframe it starts from, and what differs.
AIRFRAME=4003
SENS_EN_ARSPDSIM=0
TRIM_PITCH=0
FW_AIRSPD_STALL=9
FW_AIRSPD_MIN=11.5
FW_AIRSPD_TRIM=16
FW_AIRSPD_MAX=24
FW_PR_P=0.10
FW_PR_I=0.15
FW_PR_FF=0.35
FW_RR_P=0.06
FW_RR_I=0.1
FW_RR_FF=0.35
FW_YR_P=1.0
FW_YR_I=0.5
FW_YR_FF=0.3
FW_PSP_OFF=1
FW_P_LIM_MIN=-20
FW_THR_TRIM=0.5
FW_SPOILERS_LND=0
""")
try:
    (w.folder / "textures").rmdir()
except OSError:
    pass
print(w.folder, sum(f.stat().st_size for f in w.folder.rglob("*") if f.is_file()) // 1000, "kB")

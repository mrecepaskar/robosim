#!/usr/bin/env python3
"""Makes the multicopters of vehicles/: a 27 g nano, folding camera drones, racers, lifters and a sprayer, all for PX4.
Size, weight, battery, speed and time in the air are those that the makers publish (docs/vehicles.md); the rest follows from them here.
usage: copters.py [NAME ...]"""
import sys
from pathlib import Path

import numpy as np

from aeroplane import Frame, Scales, autopilot_sensors, collision, inertial, joint, link, model
from craft import (OUT, UP, Craft, arm, body, lens, mirrored, motor, pill, plate, propeller, rod, smooth_stations, tube, turned, turned_to)
from shapes import loft

ROOT = Path(__file__).resolve().parents[2]
AIR, G = 1.225, 9.81
MAKERS = {}


def craft(f):
    MAKERS[f.__name__] = f
    return f


class Spec:
    """What a maker below fills in. Millimetres and grams."""
    title = ""            # one line for the library
    weight = 1000         # ready to fly
    battery = (4, 5.0)    # cells in series, Ah
    battery_grams = 300
    battery_box = ((0, 0, 0), (100, 50, 40))
    airborne = None       # minutes that it hovers
    speed = 15            # m/s, the most
    tilt = 35             # degrees at that speed
    climb = (5, 3)        # m/s up and down
    thrust = 2.0          # all motors together, times the weight
    prop = dict(diameter=254, pitch=114, blades=2)
    prop_look = "prop"
    motor_grams = 50
    motor_size = (14, 24)
    camera = None         # (place, width, height, degrees across, pitch in degrees)
    feet = 0              # the lowest point
    static = .11          # thrust coefficient of its propellers

    def __init__(self):
        self.look, self.rotors, self.weights, self.boxes, self.extra = Craft(), [], Scales(), [], ""

    def cross(self, x, y, z, back=None, back_z=None):
        """Four rotors as PX4 numbers them: front right and back left turn counter-clockwise."""
        bx, by = back or (-x, y)
        bz = z if back_z is None else back_z
        self.rotors = [((x, -y, z), 1), ((bx, by, bz), 1), ((x, y, z), -1), ((bx, -by, bz), -1)]


def number(v):
    return f"{v:.5g}"


def write(name, s):
    folder = ROOT / "vehicles" / name
    n, D = len(s.rotors), s.prop["diameter"] / 1000
    c = s.weights
    others = sum(r[1] for r in c.rows)
    rest = s.weight - others - s.battery_grams - n * s.motor_grams
    if rest < 0:
        raise SystemExit(f"{name}: its parts weigh {-rest:.0f} g more than the whole")
    c.box("battery", s.battery_grams, *s.battery_box)
    points = s.look.points()
    lo, hi = points.min(0), points.max(0)
    core = np.percentile(points, [12, 88], axis=0)
    c.box("rest", rest, core.mean(0), core[1] - core[0])
    # A tenth of a motor's weight is the propeller and what turns with it.
    for (at, _), i in zip(s.rotors, range(n)):
        c.cylinder(f"motor{i}", s.motor_grams * .85, np.array(at) - [0, 0, s.motor_size[1] / 2], (0, 0, 1), s.motor_size[0], s.motor_size[1])
    grams, cg, J = c.total()
    cg = np.array([cg[0], 0, cg[2]])
    middle = np.mean([r[0][:2] for r in s.rotors], axis=0)[0]
    cg[0] = middle + np.clip(cg[0] - middle, -.03 * D * 1000, .03 * D * 1000)  # the battery is pushed to where it balances
    F = Frame(folder, name, cg)
    F.folder.joinpath("meshes").mkdir(parents=True, exist_ok=True)
    for old in (folder / "meshes").glob("*"):
        old.unlink()

    # What its propellers must do.
    k = s.static * AIR * D ** 4 / (4 * np.pi ** 2)            # N per (rad/s)^2
    each = s.weight / 1000 * G / n
    top = np.sqrt(s.thrust * each / k)
    hover = np.sqrt(each / k)
    km = .062 * D                                             # torque over thrust, m
    lag = .012 + .045 * D
    slope_ = 2 * k * hover * (top - .15 * top)                 # N per unit of PX4's command
    rotor = s.motor_grams * .15 / 1000
    blades = max(rotor * (D / 2) ** 2 / 6, 1e-9)
    drag = 8.06e-5 * (D / .254) ** 3
    push = s.weight / 1000 * G * np.tan(np.radians(s.tilt))     # what a level flight at that tilt has over for the drag
    area = max((push - n * drag * hover * s.speed) / (.5 * AIR * s.speed ** 2), 2e-5)

    visuals = s.look.visuals(F)
    a, b = F.at(lo), F.at(hi)
    boxes = s.boxes or [("body", (lo + hi) / 2, (hi - lo) * [.6, .6, 1])]
    solids = [collision(q, F.at(at), np.array(size) / 1000) for q, at, size in boxes]
    whole = J * 1e-9 + np.eye(3) * 1e-7
    # The rate of turning that a body has with the least of everything must not run away from the physics' steps.
    sdf = link("base_link", (0, 0, 0), inertial((grams) / 1000, whole), visuals + solids + [autopilot_sensors()])
    parts = Craft()
    for turn in {t for _, t in s.rotors}:
        q = Craft()
        q.add(s.prop_look, propeller(turn=turn, **s.prop))
        r = s.motor_size[0]
        q.add("dark_metal", turned([(0, -r * .12), (r * .42, -r * .12), (r * .42, r * .16), (r * .2, r * .3), (0, r * .32)], sides=16))
        parts.groups[turn] = q.visuals(F, "ccw_" if turn > 0 else "cw_", (0, 0, 0))
    plugins = ""
    for i, (at, turn) in enumerate(s.rotors):
        p = F.at(np.array(at) + [0, 0, s.motor_size[1] * .16])
        sdf += link(f"rotor_{i}", p, inertial(rotor, (1.02 * blades, 1.02 * blades, 2 * blades)), parts.groups[turn])
        sdf += (f'    <joint name="rotor_{i}_joint" type="revolute"><parent>base_link</parent><child>rotor_{i}</child><axis><xyz>0 0 1</xyz><limit><lower>-1e+16</lower><upper>1e+16</upper></limit></axis></joint>\n')
        plugins += (f'    <plugin filename="gz-sim-multicopter-motor-model-system" name="gz::sim::systems::MulticopterMotorModel"><jointName>rotor_{i}_joint</jointName><linkName>rotor_{i}</linkName>'
                    f'<turningDirection>{"ccw" if turn > 0 else "cw"}</turningDirection><timeConstantUp>{number(lag)}</timeConstantUp><timeConstantDown>{number(1.5 * lag)}</timeConstantDown><maxRotVelocity>{number(top)}</maxRotVelocity>'
                    f"<motorConstant>{number(k)}</motorConstant><momentConstant>{number(km)}</momentConstant><commandSubTopic>command/motor_speed</commandSubTopic><motorNumber>{i}</motorNumber>"
                    f"<rotorDragCoefficient>{number(drag)}</rotorDragCoefficient><rollingMomentCoefficient>{number(1e-6 * (D / .254) ** 4)}</rollingMomentCoefficient><rotorVelocitySlowdownSim>10</rotorVelocitySlowdownSim><motorType>velocity</motorType>"
                    f"<robosim:diameter>{number(D)}</robosim:diameter><robosim:zero_thrust_advance>{number(s.prop['pitch'] / s.prop['diameter'] + .15)}</robosim:zero_thrust_advance>"
                    + (f"<robosim:body_drag_area>{number(area)}</robosim:body_drag_area>" if i == 0 else "") + "</plugin>\n")
    if s.camera:
        at, width, height, wide, pitch = s.camera
        p = F.at(at)
        sdf += (f'    <link name="camera_link"><pose>{" ".join(number(v) for v in p)} 0 {np.radians(pitch):.4g} 0</pose>{inertial(max(s.weight * 1e-6, 1e-4), (1e-7 + s.weight * 1e-9,) * 3)}\n'
                f'      <sensor name="camera" type="camera"><update_rate>30</update_rate><camera><horizontal_fov>{np.radians(wide):.4f}</horizontal_fov><image><width>{width}</width><height>{height}</height></image>'
                f'<clip><near>{number(max(.01, D * .04))}</near><far>5000</far></clip><robosim:optics vignetting="0.2"/></camera></sensor>\n    </link>\n'
                '    <joint name="camera_joint" type="fixed"><parent>base_link</parent><child>camera_link</child></joint>\n')
    cells, capacity = s.battery
    watts = n * km * each * hover
    idle = min(2 + s.weight / 1000 * 2.5, 40) if s.weight > 100 else .35
    energy = cells * 3.75 * capacity
    works = .7
    if s.airborne:
        works = float(np.clip(watts / (energy * .93 / (s.airborne / 60) - idle), .2, 1))
    sdf += f'    <robosim:battery name="battery" cells="{cells}" capacity="{capacity}" charge="1" idle="{idle:.3g}" efficiency="{works:.3f}" push="no"/>\n'
    sdf += s.extra
    height = -F.at((0, 0, min(s.feet, lo[2])))[2]
    model(folder, name, "copters.py", s.title, sdf + plugins, height + .004)

    # PX4: as brisk as its motors allow, measured by those of the X500, which PX4 is tuned for.
    crossover = 49 * (.019 + .02) / (1.25 * lag + .02)
    y = np.mean([abs(r[0][1]) for r in s.rotors]) / 1000
    x = np.mean([abs(r[0][0] - cg[0]) for r in s.rotors]) / 1000
    reach = max(max(np.hypot(r[0][0] - cg[0], r[0][1]) for r in s.rotors) / 1000, 1e-3)
    spin = [2 * blades * n + rotor * sum((r[0][1] / 1000) ** 2 for r in s.rotors), rotor * sum(((r[0][0] - cg[0]) / 1000) ** 2 for r in s.rotors), rotor * n * reach ** 2]
    gains = {}
    for axis, lever, inert in (("ROLL", y, whole[0, 0] + spin[0]), ("PITCH", x, whole[1, 1] + spin[1])):
        p = crossover / (n * lever * slope_ / inert)
        gains[f"MC_{axis}RATE_P"], gains[f"MC_{axis}RATE_I"], gains[f"MC_{axis}RATE_D"] = p, 1.33 * p, .018 * p * (lag / .023) ** .5
        gains[f"MC_{axis}_P"] = min(crossover / 7, 8)
    yaw = min(3.4 / (n * km * slope_ / (whole[2, 2] + spin[2])), 1.2)
    gains["MC_YAWRATE_P"], gains["MC_YAWRATE_I"], gains["MC_YAW_P"] = yaw, yaw * .5, 2.4
    calm = float(np.clip((crossover / 49) ** .7, .35, 1.15))
    gains.update({"MPC_XY_VEL_P_ACC": 1.8 * calm, "MPC_XY_VEL_I_ACC": .4 * calm, "MPC_XY_VEL_D_ACC": .2 * calm, "MPC_XY_P": .95 * calm, "MPC_Z_P": 1.0 * calm, "MPC_Z_VEL_P_ACC": 4 * calm, "MPC_Z_VEL_I_ACC": 2 * calm,
                  "MPC_THR_HOVER": (hover / top - .15) / .85, "MPC_THR_MIN": .06, "MPC_TILTMAX_AIR": min(s.tilt + 5, 60), "MPC_XY_VEL_MAX": s.speed, "MPC_XY_CRUISE": min(s.speed * .55, 12),
                  "MPC_Z_VEL_MAX_UP": s.climb[0], "MPC_Z_VEL_MAX_DN": s.climb[1], "MPC_ACC_HOR": 3 * calm, "MPC_ACC_HOR_MAX": 5 * calm, "MPC_JERK_AUTO": 4 * calm, "MPC_TKO_SPEED": min(1.5, s.climb[0] * .5), "MPC_LAND_SPEED": .5 if s.weight > 60 else .35})
    lines = ["# PX4 for this vehicle: the airframe it starts from, and what differs. Written by scripts/assets/copters.py.", "AIRFRAME=4001", f"MAV_TYPE={dict([(4, 2), (6, 13), (8, 14)])[n]}", f"CA_ROTOR_COUNT={n}"]
    for i, (at, turn) in enumerate(s.rotors):
        px, py = (at[0] - cg[0]) / 1000, -at[1] / 1000  # PX4 counts y to the right
        lines += [f"CA_ROTOR{i}_PX={px:.4f}", f"CA_ROTOR{i}_PY={py:.4f}", f"CA_ROTOR{i}_KM={.05 * turn}", f"SIM_GZ_EC_FUNC{i + 1}={101 + i}", f"SIM_GZ_EC_MIN{i + 1}={.15 * top:.0f}", f"SIM_GZ_EC_MAX{i + 1}={top:.0f}"]
    lines += [f"{key}={value:.4g}" for key, value in gains.items()]
    (folder / "px4.params").write_text("\n".join(lines) + "\n")
    size = sum(f.stat().st_size for f in folder.rglob("*") if f.is_file()) // 1000
    print(f"{name:16s} {s.weight / 1000:7.3f} kg  rotors {n} x {D * 1000:4.0f} mm  hover {hover * 9.55:6.0f} rpm at {gains['MPC_THR_HOVER']:.2f}  {watts:6.1f} W in the air, motors {works:.2f}  drag area {area * 1e4:6.1f} cm2  inertia {whole[0, 0]:.3g} {whole[2, 2]:.3g}  {size} kB")


# ---- Shapes that several share

def gimbal(c, at, size, look="graphite", ring="dark_metal", lenses=1):
    """A camera on three axes below or before `at`: its yaw arm, its roll arm, the camera itself. Returns where it looks from."""
    x, y, z = at
    s = size
    c.add(look, turned([(0, 0), (.42 * s, 0), (.42 * s, .16 * s), (0, .16 * s)], (x - .5 * s, y, z - .16 * s)))
    c.add(look, arm([(x - .5 * s, y, z - .1 * s), (x - .62 * s, y + .25 * s, z - .35 * s), (x - .6 * s, y + .3 * s, z - .75 * s)], [(.3 * s, .18 * s), (.26 * s, .2 * s), (.3 * s, .24 * s)]))
    c.add(look, arm([(x - .6 * s, y + .3 * s, z - .75 * s), (x - .55 * s, y + .68 * s, z - .75 * s), (x - .1 * s, y + .7 * s, z - .75 * s)], [(.26 * s, .26 * s), (.24 * s, .26 * s), (.3 * s, .34 * s)]))
    c.add(look, pill((x, y, z - .75 * s), (.95 * s, 1.1 * s, .85 * s), 4.5, .2 * s))
    if lenses == 1:
        lens(c, (x + .5 * s, y, z - .75 * s), .34 * s)
    else:
        lens(c, (x + .5 * s, y + .2 * s, z - .75 * s), .3 * s), lens(c, (x + .5 * s, y - .26 * s, z - .6 * s), .17 * s), lens(c, (x + .5 * s, y - .28 * s, z - .95 * s), .14 * s)
    return np.array([x + .62 * s, y, z - .75 * s])


def bolts(c, places, radius, height=1.5, axis=UP, look="dark_metal"):
    for p in places:
        c.add(look, turned([(0, height), (radius, height), (radius, 0)][::-1], p, axis, 10))


def folder(s, long, wide, high, front, rear, prop_z, arm_size, look, eye, cam):
    """A folding camera drone: a slim body, front arms from the shoulders, rear arms from below, a camera under the nose. front, rear: motors (x, y)."""
    c, L, W, H = s.look, long, wide / 2, high
    top, low = H / 2, -H / 2
    c.add(look, body(smooth_stations([(L * .5, W * .55, low * .15, top * .35, 3.2), (L * .47, W * .74, low * .5, top * .6, 3.4), (L * .36, W * .92, low * .72, top * .82, 3.8), (L * .1, W, low, top * .98, 4.2),
                                      (-L * .2, W * .98, low, top, 4.2), (-L * .42, W * .9, low * .92, top * .92, 3.8), (-L * .5, W * .74, low * .66, top * .66, 3.2)])))
    # The battery at the back with its four lights, the seam of the lid, vents, eyes that look ahead, back and down.
    c.add("dark", pill((-L * .2, 0, top * .99), (L * .5, W * 1.25, H * .06), 7))
    for i in range(4):
        c.add("green_light" if i == 0 else "white_light", turned([(0, 0), (W * .035, 0), (W * .035, .6), (0, .6)], (-L * .34, (i - 1.5) * W * .16, top * 1.02), UP, 8))
    c.add("light_grey", turned([(W * .14, 0), (W * .17, 0), (W * .17, .8), (W * .14, .8)], (-L * .34, W * .48, top * 1.02), UP, 20))
    for side in (-1, 1):
        for k in range(5):
            c.add("black", pill((-L * .3 - k * L * .028, side * W * .985, H * .02), (L * .012, 1.6, H * .34), 6))
        lens(c, (L * .475, side * W * .52, top * .3), eye, (1, side * .35, .12), .35), lens(c, (-L * .485, side * W * .5, top * .25), eye * .85, (-1, side * .3, 0), .35)
        lens(c, (L * .02 * side, side * W * .4, low * .995), eye * .8, (0, 0, -1), .3)
    c.add("white_light", pill((-L * .12, 0, low * 1.0), (L * .05, W * .3, 1.5), 4))
    aw, ah = arm_size
    fx, fy = front
    rx, ry = rear
    for look_, x, y, x0, y0, z0, dz in ((look, fx, fy, L * .30, W * .86, top * .42, -ah * .2), (look, rx, ry, -L * .16, W * .80, low * .45, ah * .1)):
        z1 = prop_z - s.motor_size[1]
        c.both(look_, turned([(0, z0 - ah * .75), (aw * .72, z0 - ah * .75), (aw * .8, z0 - ah * .5), (aw * .8, z0 + ah * .6), (aw * .7, z0 + ah * .78), (0, z0 + ah * .78)], (x0, y0, 0), UP, 24))
        mid_ = np.array([x0 + (x - x0) * .5, y0 + (y - y0) * .5, z0 + (z1 - z0) * .6 + dz])
        c.both(look_, arm([(x0, y0, z0), mid_, (x, y, z1 - ah * .3)], [(aw * 1.1, ah), (aw * .85, ah * .9), (aw * .95, ah * .75)], 3))
        r = s.motor_size[0]
        c.both(look_, turned([(0, z1 - ah * .8), (r * .8, z1 - ah * .8), (r * 1.12, z1 - ah * .4), (r * 1.12, z1), (0, z1)], (x, y, 0), UP, 28))
    fz = prop_z - s.motor_size[1]
    foot = low - s.feet_below
    c.both(look, arm([(fx, fy, fz - ah * .5), (fx + 2, fy + 1, (fz + foot) / 2), (fx + 1, fy + 1, foot + 2)], [(aw * .7, aw * .5), (aw * .5, aw * .34), (aw * .55, aw * .4)], 3))
    c.both("rubber", turned([(0, foot), (aw * .3, foot), (aw * .34, foot + 3), (0, foot + 5)], (fx + 1, fy + 1, 0), UP, 14))
    c.both("dark", turned([(0, foot * .82), (aw * .3, foot * .82), (aw * .34, foot * .82 + 3), (aw * .3, fz)], (rx, ry, 0), UP, 14))
    c.both("red_light", pill((fx + aw * .42, fy, fz - ah * .45), (1.6, aw * .3, ah * .22), 4)), c.both("green_light", pill((rx - s.motor_size[0] * 1.12, ry, fz - ah * .45), (1.6, aw * .3, ah * .22), 4))
    m = Craft()
    motor(m, (fx, fy, fz), *s.motor_size, base="dark"), motor(m, (rx, ry, fz), *s.motor_size, base="dark")
    for k, q in m.groups.items():
        c.both(k, q)
    s.cross(fx, fy, prop_z, (rx, ry))
    s.feet = foot
    s.camera = (gimbal(c, (L * .5 + cam * .15, 0, low * .1 + cam * .45), cam, "grey" if look == "light_grey" else "graphite"), *s.picture, 0)
    s.boxes = [("body", (0, 0, 0), (L, wide, H)), ("front_legs", (fx, 0, (fz + foot) / 2), (aw, 2 * fy + aw, fz - foot)), ("rear_legs", (rx, 0, (fz + foot * .82) / 2), (aw, 2 * ry + aw, fz - foot))]


# ---- The vehicles

@craft
def nano_27g():
    s = Spec()
    s.title = "Nano quadrotor of 27 g and 92 mm for indoors, with the size and weight of a Crazyflie 2.1"
    s.weight, s.battery, s.battery_grams, s.battery_box = 27, (1, .25), 7.1, ((0, 0, 7.2), (26, 20, 5))
    s.airborne, s.speed, s.tilt, s.climb, s.thrust = 7, 4, 25, (1.5, 1), 2.1
    s.prop, s.prop_look = dict(diameter=46, pitch=26, blades=2, chord=.17, shape="wide", hub=.12), "black"
    s.motor_grams, s.motor_size, s.static = 2.7, (3.5, 10), .13
    c, r = s.look, 32.5
    board = [(15, 11), (11, 15), (-11, 15), (-15, 11), (-15, -11), (-11, -15), (11, -15), (15, -11)]
    c.add("black_board", plate([(x, y, 0) for x, y in board], UP, 1.6))
    for a, b in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
        d = np.array([a, b, 0]) / np.sqrt(2)
        n = np.array([-d[1], d[0], 0])
        c.add("black_board", plate([d * 16 + n * 5, d * 41 + n * 3.4, d * 41 - n * 3.4, d * 16 - n * 5], UP, 1.6))
        for k in (22, 27, 32):
            c.add("gold", plate([d * k + n * 1.2 + UP * .9, d * (k + 2.4) + n * 1.2 + UP * .9, d * (k + 2.4) - n * 1.2 + UP * .9, d * k - n * 1.2 + UP * .9], UP, .15))
        at = np.array([a * r, b * r, 0])
        c.add("white", turned([(4.6, -5.5), (4.9, -5.5), (4.9, 4), (3.6, 4), (3.6, -5.5)], at, UP, 18))
        c.add("white", rod(at + [0, 0, -5], at + [a * 3, b * 3, -12.5], 1.1)), c.add("white", rod(at + d * 4, at + d * 8 + [0, 0, -12.5], .9))
        c.add("metal", turned([(0, -6), (3.45, -6), (3.45, 6), (1, 6.5), (.45, 6.5), (.45, 10), (0, 10)], at, UP, 20))
        c.add("blue" if a > 0 else "red_light", pill(d * 13.5 + [0, 0, 1.2], (1.6, 1.6, .8), 5))
    c.add("black", pill((0, 0, 1.7), (7, 7, 1), 9)), c.add("black", pill((8, -4, 1.6), (4, 4, .9), 9)), c.add("metal", pill((-14, 0, 2.2), (6, 7.5, 2.6), 8))
    for side in (-1, 1):
        c.add("black", pill((0, side * 11.5, 5), (21, 2.4, 7), 9))
        for i in range(10):
            c.add("gold", pill((-9 + 2 * i, side * 11.5, 9.5), (.5, .5, 5), 9)), c.add("gold", pill((-9 + 2 * i, side * 11.5, -3), (.5, .5, 5), 9))
    c.add("light_grey", pill((0, 0, 7.2), (26, 20, 5), 5)), c.add("white", plate([(-7, -8, 9.8), (9, -8, 9.8), (9, 8, 9.8), (-7, 8, 9.8)], UP, .1))
    c.add("red", rod((-13, 2, 7.5), (-17, 3, 3), .55)), c.add("black", rod((-13, -2, 7.5), (-17, -3, 3), .55))
    s.cross(r, r, 10)
    s.boxes = [("body", (0, 0, 2), (76, 76, 28))]
    return s


@craft
def mini_249g():
    s = Spec()
    s.title = "Folding camera drone below 250 g, with the size, weight and speed of a DJI Mini 4 Pro"
    s.weight, s.battery, s.battery_grams, s.battery_box = 249, (2, 2.59), 77.9, ((-22, 0, 0), (75, 40, 30))
    s.airborne, s.speed, s.tilt, s.climb, s.thrust = 30, 16, 35, (5, 5), 2.3
    s.prop, s.prop_look = dict(diameter=152, pitch=76, chord=.115, swept=.12), "prop_grey"
    s.motor_grams, s.motor_size, s.picture, s.feet_below = 10, (9.5, 13), (1920, 1080, 71), 30
    folder(s, 145, 62, 50, (62, 128), (-68, 102), 31, (14, 13), "light_grey", 4.4, 27)
    return s


@craft
def camera_folder():
    s = Spec()
    s.title = "Folding camera drone of 0.9 kg, with the size, weight and speed of a DJI Mavic 3"
    s.weight, s.battery, s.battery_grams, s.battery_box = 895, (4, 5.0), 335, ((-45, 0, 0), (110, 58, 42))
    s.airborne, s.speed, s.tilt, s.climb, s.thrust = 40, 21, 35, (8, 6), 2.3
    s.prop = dict(diameter=239, pitch=135, chord=.115, swept=.14)
    s.motor_grams, s.motor_size, s.picture, s.feet_below = 32, (14, 17), (1920, 1080, 73), 48
    folder(s, 221, 92, 68, (108, 156), (-104, 128), 44, (22, 20), "graphite", 7, 44)
    return s


@craft
def quad_phantom():
    s = Spec()
    s.title = "White camera quadrotor of 1.4 kg on fixed legs, with the size and weight of a DJI Phantom 4 Pro"
    s.weight, s.battery, s.battery_grams, s.battery_box = 1388, (4, 5.87), 468, ((-20, 0, 8), (130, 80, 45))
    s.airborne, s.speed, s.tilt, s.climb, s.thrust = 27, 20, 42, (6, 4), 2.2
    s.prop, s.prop_look = dict(diameter=239, pitch=127, chord=.125), "white"
    s.motor_grams, s.motor_size = 56, (14, 20)
    c, r = s.look, 350 / 2 / np.sqrt(2)
    # The shell: a round body that flows into four arms.
    a = np.linspace(0, 2 * np.pi, 145)[:-1]
    lobe = np.abs(np.cos(2 * (a - np.pi / 4))) ** 1
    reach = 78 + 108 * np.maximum(np.cos(4 * (a - np.pi / 4)), 0) ** 7 + 8 * np.cos(4 * (a - np.pi / 4))
    along = np.array([.0, .15, .3, .45, .6, .72, .83, .92, .97, 1.0])
    crown = lambda t, m: np.interp(t * m, [0, 50, 78, 110, 190], [38, 35, 27, 21, 18])
    keel = lambda t, m: np.interp(t * m, [0, 50, 78, 110, 190], [-32, -31, -20, -7, -3])
    rings = []
    for t in along[::-1]:
        edge = np.sqrt(max(1 - ((t - .8) / .2) ** 2, 0)) if t > .8 else 1
        z = np.array([keel(t, m) * edge + 7 * (1 - edge) for m in reach])
        rings.append(np.column_stack([reach * t * np.cos(a), reach * t * np.sin(a), z]))
    down = rings[::-1]
    up = []
    for t in along[::-1]:
        edge = np.sqrt(max(1 - ((t - .8) / .2) ** 2, 0)) if t > .8 else 1
        z = np.array([crown(t, m) * edge + 7 * (1 - edge) for m in reach])
        up.append(np.column_stack([reach * t * np.cos(a), reach * t * np.sin(a), z]))
    c.add("gloss_white", loft([q for q in down[1:]] + up[1:-1]))
    for x, y in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
        d = np.array([x, y]) / np.sqrt(2)
        c.add("gloss_white", turned([(0, -2), (17, -2), (19, 3), (19, 18), (15, 21), (0, 21)], (x * r, y * r, 0), UP, 32))
        motor(c, (x * r, y * r, 20), *s.motor_size, bell="metal", base="dark")
        c.add("red" if x > 0 else "gold", plate([(x * r * .56 - d[1] * 5, y * r * .56 + d[0] * 5, 24.6), (x * r * .72 - d[1] * 5, y * r * .72 + d[0] * 5, 21.3), (x * r * .72 + d[1] * 5, y * r * .72 - d[0] * 5, 21.3), (x * r * .56 + d[1] * 5, y * r * .56 - d[0] * 5, 24.6)], UP, 1.2))
        c.add("red_light" if x > 0 else "green_light", pill((x * (r + 13), y * (r + 13), 2), (12, 12, 5), 3))
    c.add("light_grey", pill((-72, 0, 6), (26, 74, 38), 5)), c.add("green_light", turned([(0, 0), (4, 0), (4, 1), (0, 1)], (-85, 0, 6), (-1, 0, 0), 14))
    for side in (-1, 1):
        for x in (38, -46):
            c.add("gloss_white", arm([(x, side * 62, -16), (x + (6 if x > 0 else -4), side * 76, -70), (x + (4 if x > 0 else -2), side * 84, -128)], [(17, 15), (12, 11), (12, 11)], 3))
        c.add("gloss_white", arm([(52, side * 84, -128), (-4, side * 85, -131), (-58, side * 84, -128)], [(11, 12), (11, 10), (11, 12)], 3)), c.add("rubber", pill((-4, side * 85, -136.5), (90, 9, 3), 5))
        lens(c, (74, side * 32, -6), 7, (1, 0, 0), .4), lens(c, (-86, side * 26, -8), 5.5, (-1, 0, 0), .4)
    s.cross(r, r, 40)
    s.feet = -138
    at = gimbal(c, (30, 0, -36), 52, "light_grey")
    s.camera = (at, 1920, 1080, 73, 0)
    s.boxes = [("body", (0, 0, 2), (190, 190, 66)), ("left_skid", (0, 85, -80), (120, 14, 116)), ("right_skid", (0, -85, -80), (120, 14, 116))]
    return s


@craft
def quad_inspire():
    s = Spec()
    s.title = "Film quadrotor of 4 kg with raised carbon arms, with the size, weight and speed of a DJI Inspire 2"
    s.weight, s.battery, s.battery_grams, s.battery_box = 4000, (6, 8.56), 1030, ((-70, 0, 6), (150, 130, 62))
    s.airborne, s.speed, s.tilt, s.climb, s.thrust = 22, 26, 40, (6, 4), 2.2
    s.prop = dict(diameter=381, pitch=127, chord=.10)
    s.motor_grams, s.motor_size = 130, (21, 30)
    c = s.look
    x, y = 200, 227
    c.add("light_grey", body(smooth_stations([(225, 22, -12, 14, 2.6), (205, 40, -28, 26, 3), (150, 58, -40, 38, 3.4), (60, 74, -46, 44, 3.8), (-60, 78, -46, 46, 4.4), (-170, 74, -42, 44, 4.4), (-208, 60, -32, 36, 3.6)])))
    c.add("dark", pill((-105, 0, 43), (150, 118, 10), 6)), c.add("black", pill((168, 0, 30), (70, 66, 12), 4))
    for k in range(4):
        c.add("white_light" if k < 3 else "green_light", pill((-196, -18 + 12 * k, 40), (3, 5, 3), 4))
    for side in (-1, 1):
        # A strong tube goes up and out to a bar that holds both motors of that side.
        c.add("carbon", arm([(-10, side * 60, 12), (-10, side * 140, 62), (-10, side * y, 104)], [(74, 30), (60, 24), (54, 24)], 4))
        c.add("light_grey", pill((-10, side * 66, 12), (92, 34, 44), 5)), c.add("carbon", tube((x + 16, side * y, 104), (-x - 16, side * y, 104), 13))
        c.add("light_grey", pill((-10, side * y, 104), (76, 34, 34), 4))
        for q in (x, -x):
            c.add("light_grey", turned([(0, 86), (22, 86), (25, 92), (25, 118), (0, 118)], (q, side * y, 0), UP, 28))
            motor(c, (q, side * y, 118), *s.motor_size, base="dark")
            c.add("carbon", tube((q, side * y, 100), (q * 1.02, side * (y + 26), -118), 8)), c.add("rubber", pill((q * 1.02, side * (y + 27), -120), (34, 18, 8), 3))
            c.add("red_light" if q > 0 else "green_light", pill((q + np.sign(q) * 26, side * y, 104), (3, 14, 6), 4))
        lens(c, (218, side * 16, 8), 8, (1, side * .2, 0), .4), lens(c, (60, side * 30, -45), 8, (0, 0, -1), .3)
    lens(c, (208, 0, 24), 9, (1, 0, -.1), .6)
    s.cross(x, y, 148)
    s.feet = -124
    s.camera = (gimbal(c, (150, 0, -42), 78, "graphite"), 1920, 1080, 72, 0)
    s.weights.box("camera", 460, (150, 0, -100), (80, 90, 80))
    s.boxes = [("body", (0, 0, 0), (430, 156, 90)), ("left_legs", (0, y + 20, -10), (2 * x + 30, 20, 224)), ("right_legs", (0, -y - 20, -10), (2 * x + 30, 20, 224))]
    return s


@craft
def quad_matrice():
    s = Spec()
    s.title = "Industrial quadrotor of 6.5 kg for inspection, with the size, weight and speed of a DJI Matrice 350 RTK"
    s.weight, s.battery, s.battery_grams, s.battery_box = 7300, (12, 11.76), 2700, ((-105, 0, 0), (130, 170, 110))
    s.airborne, s.speed, s.tilt, s.climb, s.thrust = 42, 23, 30, (6, 5), 2.0
    s.prop = dict(diameter=533, pitch=254, chord=.085)
    s.motor_grams, s.motor_size = 210, (31, 34)
    c = s.look
    x, y = 272, 355
    c.add("graphite", body(smooth_stations([(205, 58, -28, 34, 3.4), (190, 74, -44, 50, 3.8), (120, 88, -56, 62, 4.6), (-40, 92, -58, 64, 5), (-60, 92, -58, 64, 5)])))
    c.add("dark", pill((-105, 0, 2), (96, 176, 112), 8))
    for side in (-1, 1):
        c.add("light_grey", pill((-118, side * 44, 4), (118, 82, 100), 7))
        for k in range(4):
            c.add("white_light" if k else "green_light", pill((-178, side * 44 - 15 + 10 * k, 30), (2, 5, 5), 3))
        c.add("black", pill((-178, side * 44, -6), (3, 46, 14), 5))
        for sx, x0 in ((1, 130), (-1, -50)):
            root, tip = np.array([x0, side * 88, 26.0]), np.array([sx * x, side * y, 62.0])
            c.add("dark", pill(root + [0, side * 4, 0], (58, 40, 52), 4))
            d = (tip - root) / np.linalg.norm(tip - root)
            c.add("dark_metal", tube(root, root + d * 74, 24)), c.add("carbon", tube(root + d * 50, tip, 17))
            c.add("dark", turned([(0, 40), (30, 40), (36, 50), (36, 80), (30, 84), (0, 84)], (tip[0], tip[1], 0), UP, 32))
            motor(c, (tip[0], tip[1], 84), *s.motor_size, base="black")
            c.add("red_light" if sx > 0 else "green_light", pill((tip[0] + sx * 36, tip[1], 60), (4, 22, 10), 3))
        c.add("carbon", tube((10, side * 70, -50), (0, side * 200, -262), 13)), c.add("dark_metal", pill((10, side * 76, -52), (46, 34, 32), 4))
        c.add("carbon", tube((190, side * 202, -266), (-190, side * 202, -266), 11))
        for q in (188, 60, -60, -188):
            c.add("rubber", turned([(14, -14), (14, 14), (11, 14), (11, -14)], (q, side * 202, -266), OUT, 18))
        c.add("carbon", tube((-46, side * 60, 58), (-52, side * 74, 168), 7)), c.add("light_grey", turned([(0, 168), (24, 168), (34, 174), (34, 186), (22, 196), (0, 199)], (-52, side * 74, 0), UP, 28))
        lens(c, (204, side * 36, 14), 11, (1, side * .15, 0), .4), lens(c, (90, side * 34, -56), 11, (0, 0, -1), .35)
        c.add("white_light", pill((40, side * 40, -57), (30, 30, 4), 4))
    c.add("black", pill((198, 0, 30), (12, 60, 20), 4)), lens(c, (206, 0, 30), 9, (1, 0, 0), .5)
    c.add("dark_metal", pill((150, 0, -60), (70, 60, 16), 5))
    s.cross(x, y, 118)
    s.feet = -280
    s.camera = (gimbal(c, (172, 0, -66), 118, "graphite", lenses=3), 1920, 1080, 74, 0)
    s.weights.box("camera", 830, (172, 0, -150), (120, 130, 120))
    s.boxes = [("body", (10, 0, 0), (380, 190, 124)), ("left_skid", (0, 202, -165), (390, 26, 228)), ("right_skid", (0, -202, -165), (390, 26, 228))]
    return s


@craft
def racer_5inch():
    s = Spec()
    s.title = "Five-inch racing and freestyle quadrotor of 650 g: a carbon frame, three-bladed propellers, seven times its weight in thrust"
    s.weight, s.battery, s.battery_grams, s.battery_box = 650, (6, 1.3), 215, ((-4, 0, 50), (78, 38, 48))
    s.airborne, s.speed, s.tilt, s.climb, s.thrust = 7, 40, 60, (15, 8), 7.0
    s.prop, s.prop_look = dict(diameter=130, pitch=109, blades=3, chord=.12, shape="racing", hub=.14), "purple"
    s.motor_grams, s.motor_size, s.static = 33, (14, 17), .16
    c, r = s.look, 225 / 2 / np.sqrt(2)
    c.add("carbon", plate([(62, 16, 0), (74, 9, 0), (74, -9, 0), (62, -16, 0), (-66, -16, 0), (-78, -9, 0), (-78, 9, 0), (-66, 16, 0)], UP, 2.5))
    for a, b in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
        d = np.array([a * r - a * 14, b * r - b * 5, 0])
        d /= np.linalg.norm(d)
        n = np.array([-d[1], d[0], 0])
        tip = np.array([a * r, b * r, -4.0])
        c.add("carbon", plate([np.array([a * 14, b * 5, -4]) + n * 11, tip - d * 14 + n * 7, tip - d * 6 + n * 13, tip + d * 14 + n * 9, tip + d * 14 - n * 9, tip - d * 6 - n * 13, tip - d * 14 - n * 7, np.array([a * 14, b * 5, -4]) - n * 11], UP, 5))
        motor(c, tip + [0, 0, 2.5], *s.motor_size, bell="purple", base="dark_metal")
        for k in range(3):
            c.add(("red", "black", "copper")[k], rod(tip - d * 14 + n * (k - 1) * 2.4 + [0, 0, 3.6], np.array([a * 20, b * 9, 0]) + n * (k - 1) * 2.4 + [0, 0, 3.6], .9, 6))
        bolts(c, [tip + n * 8 * k + d * 8 * j + [0, 0, -6.5] for k, j in ((1, 0), (-1, 0), (0, 1), (0, -1))], 2.2, 2, (0, 0, -1))
    c.add("carbon", plate([(64, 14, 27), (64, -14, 27), (-58, -14, 27), (-72, -9, 27), (-72, 9, 27), (-58, 14, 27)], UP, 2))
    for x in (60, 34, -34, -62):
        for side in (-1, 1):
            c.add("purple", turned([(2.6, 1), (2.6, 26)], (x, side * 11, 0), UP, 10))
    for k, z in enumerate((6, 12, 18)):
        c.add("black_board" if k != 1 else "board", pill((0, 0, z), (36, 36, 1.6), 12)), c.add("black", pill((4, 5, z + 1.8), (9, 9, 1.6), 9)), c.add("metal", pill((-9, -8, z + 1.8), (6, 5, 1.8), 8))
    for side in (-1, 1):
        c.add("black", plate([(75, side * 12, 3), (52, side * 12, 3), (52, side * 12, 26), (66, side * 12, 28), (78, side * 12, 20)], (0, 1, 0), 2))
    c.add("black", pill((66, 0, 15), (18, 19, 19), 6)), lens(c, (80, 0, 18), 7.5, (1, 0, .45), .8)
    c.add("graphite", pill((-4, 0, 53), (78, 38, 46), 7)), c.add("purple", pill((8, 0, 53), (20, 38.8, 46.8), 7)), c.add("yellow", pill((-24, 0, 53), (17, 40, 48.6), 7))
    c.add("red", rod((-43, 5, 60), (-66, 6, 34), 2.2)), c.add("black", rod((-43, -2, 60), (-66, 0, 34), 2.2)), c.add("yellow", pill((-70, 3, 32), (15, 16, 8), 6))
    c.add("purple", pill((58, 0, 36), (34, 34, 14), 3)), c.add("graphite", pill((60, 0, 55), (30, 40, 38), 7)), lens(c, (75, -8, 62), 9, (1, 0, .35), .5, "black"), c.add("black", pill((75.4, 10, 50), (1.4, 14, 14), 9))
    for side in (-1, 1):
        c.add("black", rod((-74, side * 5, 20), (-104, side * 34, 44), 1.1)), c.add("black", rod((-104, side * 34, 44), (-112, side * 42, 51), 2.4))
    c.add("red_light", pill((-79, 0, 12), (2, 22, 6), 5))
    s.cross(r, r, 15.5)
    s.camera = ((86, 0, 20), 1280, 720, 120, -22)
    s.boxes = [("body", (0, 0, 32), (150, 40, 84)), ("arms", (0, 0, 2), (170, 170, 18))]
    return s


@craft
def cinewhoop():
    s = Spec()
    s.title = "Ducted quadrotor of 300 g to film indoors and between people, of the kind called cinewhoop"
    s.weight, s.battery, s.battery_grams, s.battery_box = 310, (4, .85), 98, ((-6, 0, 36), (60, 30, 28))
    s.airborne, s.speed, s.tilt, s.climb, s.thrust = 6, 14, 40, (6, 3), 3.4
    s.prop, s.prop_look = dict(diameter=76, pitch=61, blades=5, chord=.17, shape="racing", hub=.2), "orange"
    s.motor_grams, s.motor_size, s.static = 13, (9, 12), .2
    c, x, y = s.look, 53, 53
    for a, b in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
        at = np.array([a * x, b * y, 0.0])
        c.add("black", turned([(41, -12), (43.5, -12), (45, -4), (46, 8), (45.5, 13), (43, 14.5), (41, 12), (40, 6), (40, -8), (41, -12)], at, UP, 56))
        c.add("orange", turned([(45.4, 0), (47.2, 1), (47.2, 5), (46, 6)], at, UP, 56))
        for k in range(3):
            t = 2 * np.pi * k / 3 + np.arctan2(-b, -a)
            c.add("black", arm([at + [6 * np.cos(t), 6 * np.sin(t), -9], at + [41 * np.cos(t), 41 * np.sin(t), -9]], [(5, 3.5), (4, 3.5)], 4))
        c.add("black", turned([(0, -11), (9, -11), (9, -8), (0, -8)], at, UP, 20))
        motor(c, at + [0, 0, -8], *s.motor_size, bell="orange", base="dark_metal", arms=9)
        c.add("foam_grey", turned([(40.5, -16), (43.5, -16), (43.5, -12), (40.5, -12)], at, UP, 40))
    c.add("carbon", plate([(64, 13, 14), (64, -13, 14), (-64, -13, 14), (-64, 13, 14)], UP, 2)), c.add("carbon", plate([(50, 14, -9), (50, -14, -9), (-50, -14, -9), (-50, 14, -9)], UP, 2))
    for z in (-2, 4):
        c.add("black_board", pill((-4, 0, z), (30, 30, 1.6), 12)), c.add("black", pill((0, 3, z + 1.6), (8, 8, 1.6), 9))
    c.add("graphite", pill((-6, 0, 30), (62, 31, 28), 7)), c.add("orange", pill((6, 0, 30), (18, 32, 29), 7)), c.add("red", rod((-37, 4, 34), (-52, 5, 10), 1.6)), c.add("black", rod((-37, -2, 34), (-52, -1, 10), 1.6))
    c.add("black", pill((66, 0, 4), (15, 15, 15), 6)), lens(c, (77, 0, 5), 6, (1, 0, .2), .8)
    c.add("black", rod((-60, 6, 10), (-78, 12, 40), 1)), c.add("orange", rod((-78, 12, 40), (-81, 13, 46), 3.4))
    s.cross(x, y, 4)
    s.feet = -16
    s.camera = ((84, 0, 6), 1920, 1080, 110, -8)
    s.boxes = [("body", (0, 0, 14), (200, 200, 60))]
    return s


@craft
def quad_80g():
    s = Spec()
    s.title = "Small quadrotor of 80 g for lessons, with the size, weight and speed of a Ryze Tello"
    s.weight, s.battery, s.battery_grams, s.battery_box = 87, (1, 1.1), 26, ((-10, 0, 0), (58, 26, 11))
    s.airborne, s.speed, s.tilt, s.climb, s.thrust = 11, 8, 25, (3, 2), 1.9
    s.prop, s.prop_look = dict(diameter=76, pitch=43, chord=.15, shape="wide", hub=.12), "black"
    s.motor_grams, s.motor_size, s.static = 4.2, (4.4, 14), .125
    c, r = s.look, 41
    c.add("white", body(smooth_stations([(48, 11, -8, 6, 3), (42, 15, -11, 11, 3.4), (20, 17.5, -12, 14, 4), (-25, 17.5, -12, 14, 4), (-44, 14, -10, 10, 3.6)])))
    c.add("dark", pill((-12, 0, 12.6), (44, 27, 4), 5)), c.add("graphite", pill((-45, 0, 1), (4, 24, 13), 5))
    for a, b in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
        at = np.array([a * r, b * r, 0.0])
        c.add("white", arm([(a * 20, b * 14, 2), (a * 32, b * 30, 1), at + [0, 0, 1]], [(11, 9), (7, 7), (9, 8)], 3))
        c.add("white", turned([(0, -6), (5.6, -6), (6, -3), (6, 8), (5.2, 9), (0, 9)], at, UP, 22)), c.add("metal", turned([(0, 9), (4.4, 9), (4.4, 12), (.5, 12.5), (.5, 15), (0, 15)], at, UP, 16))
        c.add("rubber", rod(at + [0, 0, -5], at + [a * 2, b * 2, -23], 1.7))
        guard = [at + [42 * np.cos(t), 42 * np.sin(t), 8] for t in np.linspace(np.arctan2(b, a) - 1.5, np.arctan2(b, a) + 1.5, 17)]
        c.add("black", arm(guard, [(2.2, 3.2)] * 17, 3, 8))
        for k in (0, 8, 16):
            c.add("black", arm([at + [0, 0, -2], guard[k]], [(2.4, 2.4), (2, 2)], 3, 8))
    lens(c, (48, 0, 1), 5.5, (1, 0, 0), .5), c.add("green_light", pill((47, 8, 4), (2, 3, 2), 3)), lens(c, (-2, 6, -11.6), 3.2, (0, 0, -1), .3), lens(c, (-2, -6, -11.6), 3.2, (0, 0, -1), .3)
    s.cross(r, r, 16)
    s.feet = -23
    s.camera = ((52, 0, 1), 1280, 720, 71, 0)
    s.boxes = [("body", (0, 0, -3), (100, 90, 40))]
    return s


@craft
def hexa_550():
    s = Spec()
    s.title = "Hexacopter of 550 mm to build oneself, in the size of a DJI F550, with a bay for a computer"
    s.weight, s.battery, s.battery_grams, s.battery_box = 2100, (4, 6.0), 590, ((0, 0, -30), (140, 46, 40))
    s.airborne, s.speed, s.tilt, s.climb, s.thrust = 15, 15, 30, (5, 3), 2.1
    s.prop, s.prop_look = dict(diameter=239, pitch=127, chord=.12), "black"
    s.motor_grams, s.motor_size = 56, (14, 26)
    c, r = s.look, 275
    hexagon = lambda R, z: [(R * np.cos(t), R * np.sin(t), z) for t in np.arange(6) * np.pi / 3 + np.pi / 6]
    c.add("black_board", plate(hexagon(82, -14), UP, 1.8)), c.add("black_board", plate(hexagon(82, 14), UP, 1.8)), c.add("carbon", plate(hexagon(58, 52), UP, 2))
    # As PX4 counts six rotors in an X: right, left, front left, back right, front right, back left.
    s.rotors = []
    order = [(-90, -1), (90, 1), (30, -1), (-150, 1), (-30, 1), (150, -1)]
    for deg, turn in order:
        t = np.radians(deg)
        d, n = np.array([np.cos(t), np.sin(t), 0]), np.array([-np.sin(t), np.cos(t), 0])
        look = "red" if abs(deg) < 40 else "white"
        tip = d * r + [0, 0, 8]
        for side in (-1, 1):  # two rails with a lattice, as those arms have
            c.add(look, arm([d * 42 + n * side * 17, d * 120 + n * side * 14, d * (r - 16) + n * side * 8 + [0, 0, 6]], [(6, 27), (5, 22), (5, 11)], 5, 12))
            c.add(look, arm([d * 100 + n * side * 14 - [0, 0, 8], d * 150 + n * side * 12 - [0, 0, 30], d * 172 + n * side * 10 - [0, 0, 62]], [(6, 14), (6, 9), (8, 7)], 4, 10))
        for k in range(5):
            u, v = 60 + 38 * k, 98 + 38 * k
            w = lambda q: np.interp(q, [42, 120, r - 16], [17, 14, 8])
            c.add(look, arm([d * u + n * w(u) + [0, 0, 1], d * v - n * w(v) + [0, 0, 1]], [(4, 9 - k), (4, 9 - k)], 5, 8)), c.add(look, arm([d * u - n * w(u) + [0, 0, 1], d * v + n * w(v) + [0, 0, 1]], [(4, 9 - k), (4, 9 - k)], 5, 8))
        c.add(look, turned([(0, 0), (17, 0), (18, 4), (18, 10), (0, 10)], (tip[0], tip[1], 0), UP, 28))
        motor(c, (tip[0], tip[1], 10), *s.motor_size, bell="metal")
        c.add("dark", pill(d * 150 + [0, 0, -4], (22, 22, 9), 5).moved()), c.add("green_light" if abs(deg) > 100 else "red_light", pill(d * (r - 30) + [0, 0, -2], (9, 9, 4), 4))
        bolts(c, [d * 62 + n * 12 + [0, 0, 15], d * 62 - n * 12 + [0, 0, 15], d * 72 + [0, 0, 15]], 3)
        s.rotors.append(((tip[0], tip[1], 37), turn))
    for q in hexagon(50, 0):
        c.add("metal", tube((q[0], q[1], 15), (q[0], q[1], 51), 3, 10))
    c.add("dark", pill((0, 0, 26), (52, 78, 18), 6)), c.add("black", pill((0, 0, 60), (92, 62, 16), 7)), c.add("metal", pill((0, 0, 70), (56, 44, 7), 8)), c.add("graphite", pill((0, 0, -36), (140, 46, 40), 7)), c.add("yellow", pill((20, 0, -36), (20, 48, 42), 7))
    c.add("carbon", tube((-52, 0, 52), (-52, 0, 128), 3.5)), c.add("white", turned([(0, 128), (27, 128), (31, 133), (31, 140), (26, 145), (0, 146)], (-52, 0, 0), UP, 32))
    c.add("black", pill((66, 0, 40), (16, 90, 25), 6))
    for y in (-35, 0, 35):
        lens(c, (75, y, 40), 6, (1, 0, 0), .4)
    s.feet = -66
    s.camera = ((82, 0, 40), 1280, 720, 86, 0)
    s.boxes = [("body", (0, 0, 10), (164, 164, 100)), ("legs", (0, 0, -40), (320, 320, 50))]
    return s


@craft
def octo_1000():
    s = Spec()
    s.title = "Octocopter of 1045 mm that lifts a film camera of 3 kg, with the size and weight of a DJI S1000+"
    s.weight, s.battery, s.battery_grams, s.battery_box = 9500, (6, 15.0), 1930, ((-10, 0, 62), (180, 78, 60))
    s.airborne, s.speed, s.tilt, s.climb, s.thrust = 15, 16, 25, (4, 3), 2.0
    s.prop = dict(diameter=381, pitch=132, chord=.085)
    s.motor_grams, s.motor_size = 158, (24, 30)
    c, r = s.look, 522.5
    ring = lambda R, z, n=8, o=np.pi / 8: [(R * np.cos(t), R * np.sin(t), z) for t in np.arange(n) * 2 * np.pi / n + o]
    c.add("carbon", plate(ring(142, 0), UP, 2)), c.add("carbon", plate(ring(142, 30), UP, 2)), c.add("carbon", plate(ring(74, 92), UP, 2))
    s.rotors = []
    # As PX4 counts eight in an X: front right, back left, right front, back right ... see CA_ROTOR in the parameters.
    for i, (deg, turn) in enumerate([(-22.5, -1), (157.5, -1), (-67.5, 1), (-157.5, 1), (22.5, 1), (112.5, 1), (67.5, -1), (-112.5, -1)]):
        t = np.radians(deg)
        d, n = np.array([np.cos(t), np.sin(t), 0]), np.array([-np.sin(t), np.cos(t), 0])
        tip = d * r + [0, 0, 48]
        c.add("red" if abs(deg) < 40 else "dark", pill((0, 0, 0), (62, 38, 30), 4).moved(d * 142 + [0, 0, 16], t))
        c.add("carbon", tube(d * 120 + [0, 0, 16], d * (r - 22) + [0, 0, 44], 12.5)), c.add("red" if abs(deg) < 40 else "dark", turned([(0, -20), (25, -20), (28, -14), (28, 0), (0, 0)], tip, UP, 28))
        c.add("dark", pill((0, 0, 0), (58, 30, 14), 5).moved(d * (r - 34) + [0, 0, 28], t))
        motor(c, tip, *s.motor_size)
        c.add("red_light" if abs(deg) < 40 else "green_light", pill(d * (r + 29) + [0, 0, 38], (6, 6, 8), 3))
        s.rotors.append(((tip[0], tip[1], tip[2] + 31), turn))
    for q in ring(70, 0):
        c.add("metal", tube((q[0], q[1], 31), (q[0], q[1], 91), 3.5, 10))
    c.add("graphite", pill((-10, 0, 62), (180, 78, 56), 7)), c.add("yellow", pill((28, 0, 62), (24, 80, 58), 7)), c.add("dark", pill((0, 0, 101), (92, 64, 16), 6))
    c.add("carbon", tube((-60, 0, 92), (-60, 0, 172), 4)), c.add("white", turned([(0, 172), (28, 172), (32, 177), (32, 186), (26, 191), (0, 192)], (-60, 0, 0), UP, 30))
    for side in (-1, 1):
        c.add("carbon", tube((0, side * 86, 0), (0, side * 244, -330), 12)), c.add("dark", pill((0, side * 92, -6), (52, 40, 40), 4)), c.add("carbon", tube((200, side * 244, -332), (-200, side * 244, -332), 9.5))
        for q in (190, -190):
            c.add("foam_grey", tube((q + 34, side * 244, -332), (q - 34, side * 244, -332), 14))
        # The film camera hangs below on dampers and rails.
        c.add("carbon", tube((130, side * 38, -34), (-130, side * 38, -34), 6))
        for q in (70, -70):
            c.add("rubber", turned([(0, -28), (8, -28), (11, -18), (8, -8), (0, -8)], (q, side * 38, 0), UP, 14))
    c.add("dark", turned([(0, -86), (34, -86), (38, -78), (38, -46), (30, -40), (0, -40)], (30, 0, 0), UP, 28)), c.add("carbon", arm([(30, 0, -74), (-30, 0, -86), (-62, 0, -150)], [(38, 20), (36, 18), (34, 18)], 4))
    c.add("dark", turned([(0, -20), (30, -20), (30, 14), (0, 14)], (-58, 0, -166), OUT, 26))
    c.add("carbon", arm([(-46, 0, -166), (-40, 88, -166), (32, 96, -166)], [(26, 30), (26, 30), (26, 30)], 4)), c.add("carbon", arm([(-46, 0, -166), (-40, -88, -166), (32, -96, -166)], [(26, 30), (26, 30), (26, 30)], 4))
    c.add("black", pill((30, 0, -168), (62, 142, 92), 5)), c.add("black", pill((30, 0, -118), (44, 52, 18), 4)), c.add("black", turned([(0, 0), (38, 0), (38, 20), (41, 22), (41, 76), (37, 80), (33, 80), (31, 58)], (60, 0, -170), OUT, 36)), lens(c, (122, 0, -170), 33, OUT, .3, "black")
    s.weights.box("film camera", 2700, (20, 0, -150), (120, 180, 130))
    s.feet = -346
    s.camera = ((146, 0, -170), 1920, 1080, 54, 0)
    s.boxes = [("body", (0, 0, 40), (290, 290, 110)), ("left_skid", (0, 244, -170), (460, 28, 352)), ("right_skid", (0, -244, -170), (460, 28, 352)), ("camera", (30, 0, -160), (180, 200, 110))]
    return s


@craft
def hexa_sprayer():
    s = Spec()
    s.title = "Farm hexacopter of 66 kg with a tank of 30 litres and spray nozzles, in the class of a DJI Agras T30"
    s.weight, s.battery, s.battery_grams, s.battery_box = 66500, (14, 29.0), 10100, ((-250, 0, 60), (170, 260, 330))
    s.airborne, s.speed, s.tilt, s.climb, s.thrust = 8, 10, 18, (3, 2), 1.65
    s.prop, s.prop_look = dict(diameter=965, pitch=406, chord=.082), "prop"
    s.motor_grams, s.motor_size = 1500, (56, 50)
    c, r = s.look, 1075
    # The frame: two carbon rails, cross tubes, the tank between them.
    for side in (-1, 1):
        c.add("carbon", tube((470, side * 190, 40), (-430, side * 190, 40), 22)), c.add("carbon", tube((380, side * 190, -90), (-380, side * 190, -90), 18))
        for x in (330, -330):
            c.add("dark_metal", tube((x, side * 190, 40), (x, side * 190, -90), 14))
            c.add("carbon", tube((x, side * 200, -90), (x * 1.12, side * 330, -520), 17)), c.add("dark", pill((x, side * 196, -84), (60, 50, 60), 4))
        c.add("carbon", tube((480, side * 334, -530), (-480, side * 334, -530), 17))
        for x in (440, -440):
            c.add("rubber", tube((x + 50, side * 334, -530), (x - 50, side * 334, -530), 24))
    c.add("tank", body(smooth_stations([(300, 120, -260, 90, 3), (280, 168, -340, 130, 3.6), (150, 178, -380, 150, 4.4), (-80, 178, -380, 150, 4.4), (-140, 160, -330, 130, 3.6)])))
    c.add("dark", turned([(0, 0), (74, 0), (78, 8), (78, 32), (70, 40), (0, 40)], (120, 0, 146), UP, 40)), c.add("green", plate([(200, 179, -40), (-60, 179, -40), (-60, 179, -140), (200, 179, -140)], (0, 1, 0), 2)), c.add("green", plate([(200, -179, -40), (-60, -179, -40), (-60, -179, -140), (200, -179, -140)], (0, 1, 0), 2))
    c.add("graphite", pill((-255, 0, 60), (180, 270, 330), 6)), c.add("light_grey", pill((-262, 0, 232), (90, 150, 22), 4))
    for k in range(4):
        c.add("white_light" if k else "green_light", pill((-346, -45 + 30 * k, 180), (4, 16, 8), 4))
    c.add("graphite", body(smooth_stations([(520, 60, 0, 60, 3), (500, 110, -20, 95, 3.4), (420, 150, -30, 120, 4), (320, 150, -20, 110, 4)]))), lens(c, (522, 0, 40), 17, OUT, .5)
    c.add("dark", turned([(0, -40), (62, -40), (66, -34), (66, 30), (56, 40), (0, 40)], (400, 0, -92), UP, 36))  # radar
    s.rotors = []
    for deg, turn in [(-90, -1), (90, 1), (30, -1), (-150, 1), (-30, 1), (150, -1)]:
        t = np.radians(deg)
        d = np.array([np.cos(t), np.sin(t), 0])
        root = np.array([260 * np.sign(round(np.cos(t), 3)), 190 * np.sign(np.sin(t)), 40.0])
        tip = d * r + [0, 0, 120]
        u = (tip - root) / np.linalg.norm(tip - root)
        c.add("dark", pill((0, 0, 0), (150, 80, 74), 4).moved(root + u * 30, np.arctan2(u[1], u[0]))), c.add("carbon", tube(root + u * 40, tip - u * 30 - [0, 0, 24], 25))
        c.add("orange", turned([(27, -14), (31, -14), (31, 14), (27, 14)], root + u * 190, u, 22))
        c.add("dark", turned([(0, -62), (48, -62), (58, -50), (58, 0), (0, 0)], tip, UP, 34)), motor(c, tip, *s.motor_size, arms=18)
        c.add("red_light" if abs(deg) < 40 else "green_light", pill(tip + d * 60 - [0, 0, 34], (14, 14, 18), 3))
        if abs(deg) != 90:  # nozzles below four of the motors
            for e in (-1, 1):
                q = tip - [0, 0, 60] + np.array([-d[1], d[0], 0]) * 70 * e
                c.add("black", tube(tip - [0, 0, 50], q, 7)), c.add("orange", turned([(0, -60), (9, -60), (13, -44), (13, 0), (0, 0)], q, UP, 14))
            c.add("black", tube(root + [0, 0, -34], tip - [0, 0, 66], 6, 8))
        s.rotors.append(((tip[0], tip[1], tip[2] + 52), turn))
    c.add("carbon", tube((-120, 0, 150), (-120, 0, 330), 8))
    for side in (-1, 1):
        c.add("white", turned([(0, 330), (44, 330), (50, 338), (50, 352), (38, 362), (0, 364)], (-120, side * 60, 0), UP, 32))
    c.add("carbon", tube((-120, -60, 322), (-120, 60, 322), 8))
    s.weights.box("liquid", 30000, (90, 0, -130), (400, 320, 440))
    s.feet = -556
    s.camera = ((545, 0, 40), 1280, 720, 98, 15)
    s.boxes = [("body", (0, 0, -80), (900, 380, 480)), ("left_skid", (0, 334, -420), (980, 50, 270)), ("right_skid", (0, -334, -420), (980, 50, 270))]
    return s


if __name__ == "__main__":
    for name in sys.argv[1:] or MAKERS:
        write(name, MAKERS[name]())

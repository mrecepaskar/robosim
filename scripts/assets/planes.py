"""Aeroplanes from a few numbers: shape, weight, motor. What they look like, how they fly (robosim::Aircraft) and how PX4 has to steer them follow.

The aeroplanes themselves are in fleet.py. Each is in millimetres, x forwards from the leading edge of the wing's middle, y to the left, z up, and grams. The centre of gravity is put where the
plane is stable by `margin` of its chord, by sliding the battery; scripts/aero/trim.cpp measures the flight for that and for PX4's numbers."""
import json
import pathlib
import subprocess
from dataclasses import dataclass, field

import numpy as np

from aeroplane import Frame, Scales, autopilot_sensors, collision, fixed, inertial, joint, link, model, range_finder, servo, tyre
from craft import OUT, UP, Craft, arm, body, lens, mirrored, motor, pill, propeller, smooth_stations, tube, turned, turned_to
from gltf import Part
from shapes import loft

ROOT = pathlib.Path(__file__).resolve().parents[2]
FORWARDS = np.array([1.0, 0, 0])
# Sections in the wind tunnel: angle without lift, highest and lowest lift, their angles, drag, moment, slope, the Reynolds number of that drag.
FOILS = {
    "clark": (-.0593, 1.33, .8, .27, .19, .012, -.085, 5.9, 2e5), "reflex": (-.008, 1.12, .8, .22, .17, .0115, .012, 5.9, 2e5), "flat": (0, 1.0, 1.0, .21, .21, .012, 0, 6.2, 2e5),
    "aerobatic": (0, 1.2, 1.2, .25, .25, .011, 0, 6.1, 3e5), "glider": (-.045, 1.25, .75, .24, .17, .0085, -.06, 6.0, 2e5), "bush": (-.07, 1.45, .8, .30, .19, .013, -.09, 5.9, 3e5),
    "large": (-.07, 1.6, .9, .30, .2, .0065, -.09, 6.1, 1.5e6),
}


@dataclass
class Panel:
    """A wing, a fin or half of a tail, along its span from the root; `rows`: leading edge x, y, z, chord, twist in degrees (nose up), thickness."""
    name: str
    rows: list
    foil: str = "flat"
    camber: float = 0.0
    both: bool = True
    main: bool = False
    look: str = "white"
    controls: list = field(default_factory=list)  # kind, from, to (shares of the span), share of the chord
    control_look: str = None
    strips: int = 8
    grams: float = 50  # of both sides together
    tip: float = .02
    bands: list = field(default_factory=list)  # look, from, to: painted parts of the span

    def __post_init__(self):
        r = np.array(self.rows, float)
        self.r = r
        self.along = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(r[:, 1:3], axis=0).T))])
        self.span = self.along[-1]

    def at(self, u):
        d = u * self.span
        q = np.array([np.interp(d, self.along, self.r[:, k]) for k in range(6)])
        i = int(np.clip(np.searchsorted(self.along, d, "right") - 1, 0, len(self.r) - 2))
        way = self.r[i + 1, 1:3] - self.r[i, 1:3]
        return q, np.array([0, *(way / np.linalg.norm(way))])

    def place(self, u, share, height=0.0):
        """A point of the chord line, or `height` chords above it."""
        (x, y, z, chord, twist, _), way = self.at(u)
        up = np.cross(way, -FORWARDS)
        a = np.radians(twist)
        dx, dz = -(share - .25) * chord, height * chord
        return np.array([x - .25 * chord, y, z]) + (dx * np.cos(a) - dz * np.sin(a)) * FORWARDS + (dz * np.cos(a) + dx * np.sin(a)) * up

    def surface(self, s, thick):
        t = np.clip(s, 0, 1)
        half = 5 * thick * (.2969 * np.sqrt(t) - .126 * t - .3516 * t ** 2 + .2843 * t ** 3 - .1015 * t ** 4)
        c = self.camber
        mean = np.where(t < .4, c / .16 * (.8 * t - t ** 2), c / .36 * (.2 + .8 * t - t ** 2))
        if self.foil == "reflex":
            mean = mean * (1 - 1.35 * np.clip(t - .55, 0, 1) / .45)
        return mean + half, mean - half

    def ring(self, u, s0, s1, slim=1.0, gap=0.0):
        """The section from one share of the chord to another; one that begins behind the nose gets a round nose of its own."""
        thick = self.at(u)[0][5] * slim
        n = 13
        s = s0 + (s1 - s0) * (1 - np.cos(np.linspace(0, np.pi if s0 == 0 and s1 == 1 else np.pi / (2 if s0 == 0 else 1), n))) if s0 == 0 and s1 < 1 else s0 + (s1 - s0) * (1 - np.cos(np.linspace(0, np.pi, n))) / 2
        s = np.clip(s, s0, s1)
        top, low = self.surface(s, thick)
        points = [(a, b) for a, b in zip(s[::-1], top[::-1])] + [(a, b) for a, b in zip(s[1:], low[1:])]
        if s0 > 0:  # half a circle
            r, mid = (top[0] - low[0]) / 2 - gap, (top[0] + low[0]) / 2
            nose = [(s0 - r * np.sin(t), mid + r * np.cos(t)) for t in np.linspace(0, np.pi, 7)]
            points = [(a, b) for a, b in zip(s[::-1], top[::-1])][:-1] + nose + [(a, b) for a, b in zip(s[1:], low[1:])]
        (x, y, z, chord, twist, _), way = self.at(u)
        up = np.cross(way, -FORWARDS)
        a = np.radians(twist)
        p = np.array(points)
        dx, dz = -(p[:, 0] - .25) * chord, p[:, 1] * chord
        return np.array([x - .25 * chord, y, z]) + (dx * np.cos(a) - dz * np.sin(a))[:, None] * FORWARDS + (dz * np.cos(a) + dx * np.sin(a))[:, None] * up

    def rows_between(self, a, b):
        inner = [v / self.span for v in self.along if a + 1e-6 < v / self.span < b - 1e-6]
        return np.unique(np.concatenate([[a, b], inner, np.linspace(a, b, max(2, int((b - a) * 14)))]))

    def skin(self, a, b, s0, s1, gap=0.0):
        rings = []
        last = 1 - self.tip
        for u in self.rows_between(a, min(b, last)):
            rings.append(self.ring(u, s0, s1, gap=gap))
        if b >= 1:  # a round end
            for t in (.35, .6, .8, .92, .985):
                u = last + self.tip * t
                k = np.sqrt(1 - t ** 2)
                q = self.ring(u, s0, s1, slim=k, gap=gap)
                middle = self.place(u, s0 + (s1 - s0) * .45)
                q[:, 0] = middle[0] + (q[:, 0] - middle[0]) * (.55 + .45 * k)
                rings.append(q)
        return loft(rings)

    def solid(self):
        """The fixed parts, and for each control its part and its hinge from the root to the tip."""
        edges, still, moving = [0.0], [], []
        for kind, a, b, share in self.controls:
            hinge = 1 - share
            thick = lambda u: np.ptp(np.array(self.surface(np.array([hinge]), self.at(u)[0][5]))) / 2
            still.append(self.skin(a, b, 0, hinge - 1.1 * thick((a + b) / 2) - .004))
            g = 1.2 / self.span
            q = self.skin(a + g, min(b - g, 1 - g), hinge, 1, gap=.0012)
            moving.append((kind, q, self.place(a + g, hinge), self.place(b - g, hinge)))
            edges += [a, b]
        edges = edges + [1.0]
        for a, b in zip(edges[::2], edges[1::2]):
            if b - a > 1e-3:
                still.append(self.skin(a, b, 0, 1))
        return still, moving


@dataclass
class Prop:
    at: tuple
    diameter: float  # inches
    pitch: float
    kv: float
    volts: float
    resistance: float = .05
    idle: float = 1.0
    most: float = 60
    blades: int = 2
    turn: int = 1  # clockwise seen from behind
    pusher: bool = False
    motor: tuple = (18, 30)  # radius, height
    look: str = "prop"
    chord: float = .085
    spinner: float = 0  # radius
    spinner_look: str = "dark"
    down: float = 0  # degrees that the thrust points down
    grams: float = 0  # with the motor; 0: guessed from the size
    ramp: float = .15
    shape: str = "slim"


@dataclass
class Lift:
    """A rotor that only lifts, of a plane that takes off upright."""
    at: tuple
    turn: int
    diameter: float
    pitch: float
    thrust: float  # N at full throttle


@dataclass
class Plane:
    title: str
    weight: float  # g, ready to fly
    span: float
    cruise: float  # m/s
    panels: list
    props: list
    look: Craft
    boxes: list  # collisions: name, middle, size
    stations: list  # of the body in the air: x, half width, low, high, power
    battery: tuple  # grams, z, size, cells, Ah
    equipment: list = field(default_factory=list)  # name, grams, middle, size
    skin_grams: float = 200  # of the body
    wheels: list = field(default_factory=list)  # name, middle, radius, width, grams
    margin: float = .1
    drag: float = 0  # m2 of what is not lifting, 0: guessed from the skin
    launch: str = ""  # "hand", "catapult", or from the runway
    camera: tuple = None  # place, pixels, degrees, pitch
    range: tuple = None
    limit: float = 25  # degrees of the controls
    lifts: list = field(default_factory=list)
    bodies: list = field(default_factory=list)  # stations of further bodies, such as booms: y, z shift included
    fastest: float = 0
    idle: float = 0  # W
    params: dict = field(default_factory=dict)
    strength: float = 0
    servo_speed: float = 8
    landing: float = 0

ROLLING = .02  # of the load: small tyres on a runway
STEERS = .26  # rad that a tail wheel turns to each side
SIDE_SLIP = .17  # of a tyre that bears its share of the load: the tangent of the angle at which it slips sideways, by the friction it gives


def number(v):
    return f"{v:.5g}"


def build(name, s):
    folder = ROOT / "vehicles" / name
    (folder / "meshes").mkdir(parents=True, exist_ok=True)
    # ---- Weights ----
    w, movers, controls = Scales(), [], []
    for p in s.panels:
        still, moving = p.solid()
        share = sum((b - a) * c for _, a, b, c in p.controls)
        sides = (1, -1) if p.both else (1,)
        for side in sides:
            flip = (lambda q: q) if side > 0 else mirrored
            s.look.add(p.look, [flip(q) for q in still])
            for look, a, b in p.bands:
                band = p.skin(a, b, 0, 1 - max([c for _, _, _, c in p.controls] + [0]) - (.02 if p.controls else 0))
                middle = np.mean([p.place(a, .4), p.place(b, .4)], axis=0)
                s.look.add(look, flip(Part("", middle + (band.p - middle) * [1.0, 1, 1] + band.n * .5, band.n, band.uv, band.index)))
            w.shell("wing", [flip(q) for q in still], 1, grams=p.grams / len(sides) * (1 - share))
            for (kind, q, a, b), (_, u0, u1, c) in zip(moving, p.controls):
                f = np.array([1, side, 1.0])
                controls.append(dict(kind=kind, part=flip(q), root=a * f, tip=b * f, side=side, panel=p, grams=max(p.grams / len(sides) * (u1 - u0) * c, .3), name=f"{'left_' if side > 0 else 'right_'}{kind}" if p.both else kind, share=c, u=(u0, u1)))
    order = {"aileron": 0, "elevon": 0, "elevator": 1, "vtail": 1, "rudder": 2, "flap": 3}
    controls.sort(key=lambda c: (order[c["kind"]], -c["side"]))
    names = {}
    for c in controls:  # two panels may each have a rudder
        names[c["name"]] = names.get(c["name"], 0) + 1
        if names[c["name"]] > 1:
            c["name"] += f"_{names[c['name']]}"
    skins = [body(smooth_stations(st)) for st in [s.stations] + s.bodies]
    w.shell("body", skins, 1, grams=s.skin_grams)
    for n, g, at, size in s.equipment:
        w.box(n, g, at, size)
    for p in s.props:
        inch = p.diameter * 25.4
        p.blade_grams = 9 * (p.diameter / 10) ** 2.6 * p.blades / 2
        g = p.grams or 60 * (p.motor[0] / 14) ** 2 * p.motor[1] / 28
        w.cylinder("motor", g, np.array(p.at) + [(1 if p.pusher else -1) * p.motor[1] * .6, 0, 0], (1, 0, 0), p.motor[0], p.motor[1])
        movers.append((p.blade_grams, np.array(p.at, float)))
        p.spin = (p.blade_grams * inch ** 2 / 13 + g * .4 * p.motor[0] ** 2 * .8) * 1e-9
    for q in s.lifts:
        movers.append((9 * (q.diameter / 10) ** 2.6 + 0, np.array(q.at, float)))
    for c in controls:
        movers.append((c["grams"], c["part"].p.mean(0)))
    for n, at, r, wide, g in s.wheels:
        movers.append((g, np.array(at, float)))
    grams, z, size, cells, capacity = s.battery
    rest = s.weight - grams - sum(r[1] for r in w.rows) - sum(g for g, _ in movers)
    if rest < 0:
        print(f"  {name}: its parts weigh {-rest:.0f} g more than the whole")
    mid_body = np.array([np.mean([st[0] for st in s.stations[:3]]), 0, np.mean([s.stations[1][2], s.stations[1][3]])])
    length = s.stations[0][0] - s.stations[-1][0]
    w.box("electronics", max(rest, 1), s.params.pop("electronics", mid_body), (length * .25, size[1], size[2]))

    chords = np.array([(p.at((a + b) / 2)[0][3], p.at((a + b) / 2)[0][0], (b - a) * p.span * abs(p.at((a + b) / 2)[1][1])) for p in s.panels if p.main for a, b in zip(np.linspace(0, 1, 41), np.linspace(0, 1, 41)[1:])])
    area = 2 * (chords[:, 0] * chords[:, 2]).sum()
    mean = 2 * (chords[:, 0] ** 2 * chords[:, 2]).sum() / area
    edge = 2 * (chords[:, 0] * chords[:, 1] * chords[:, 2]).sum() / area
    cg_x = edge - .30 * mean
    flight = None
    for turn in range(3):
        # The battery goes where it brings the centre of gravity to that place.
        others = sum(r[1] * r[2] for r in w.rows if r[0] != "battery") + sum(g * at for g, at in movers)
        x = (cg_x * s.weight - others[0]) / grams
        w.rows = [r for r in w.rows if r[0] != "battery"]
        # It has to stay inside; what then is missing the rest does, which has its place anywhere in the body.
        inside = float(np.clip(x, max(s.stations[-1][0] + .12 * length, cg_x - .4 * length) + size[0] / 2, s.stations[1][0] - size[0] / 2))
        if abs(inside - x) > 1:
            e = next(k for k, r in enumerate(w.rows) if r[0] == "electronics")
            g, centre = w.rows[e][1], w.rows[e][2]
            g = max(g, 1)
            to = float(np.clip(centre[0] + (x - inside) * grams / g, s.stations[-1][0] + 20, s.stations[0][0] - 20))
            if abs(to - centre[0] - (x - inside) * grams / g) > 1 and turn == 2:
                print(f"  {name}: the battery would have to be at {x:.0f}")
            w.rows.pop(e)
            w.box("electronics", g, (to, centre[1], centre[2]), (length * .2, size[1], size[2]))
            x = inside
        w.box("battery", grams, (x, 0, z), size)
        total = sum(r[1] for r in w.rows) + sum(g for g, _ in movers)
        cg = (sum(r[1] * r[2] for r in w.rows) + sum(g * at for g, at in movers)) / total
        cg[1] = 0
        F = Frame(folder, name, cg)
        text = write(name, s, F, w, controls, total, area, mean, folder, flight, drawn=turn == 2)
        flight = fly(folder, s, total, controls)
        if turn < 2:
            cg_x = cg[0] + flight["neutral"] * 1000 + s.margin * mean
    tune(name, s, folder, w, controls, movers, cg, flight, area, mean)
    back = s.stations[0][0] - s.stations[-1][0]
    kb = sum(f.stat().st_size for f in folder.rglob("*") if f.is_file()) // 1000
    pressure = .5 * 1.225 * s.cruise ** 2 * area * 1e-6 * s.span / 1000
    root = max(p.r[0, 0] for p in s.panels if p.main)
    print(f"{name:14s}{s.weight / 1000:8.2f} kg {s.span / 1000:5.2f} m, {area * 1e-6:.3f} m2, chord {mean:4.0f}; centre {root - cg[0]:4.0f} mm behind the leading edge, {s.stations[0][0] - cg[0]:4.0f} behind the nose, battery at {x:5.0f}; "
          f"stall {flight['stall']:4.1f}, trim {s.cruise:4.1f} m/s at {np.degrees(flight['alpha']):4.1f} deg, stick {flight['pitch']:+.2f}, throttle {flight['throttle']:.2f}, {flight['current'] * s.props[0].volts:6.0f} W, fastest {flight['fastest']:4.1f}, "
          f"climb {flight['climb']:4.1f}, sink {flight['sink']:3.1f}, Cn {flight['yaw_beta'] / pressure:+.3f} Cl {flight['roll_beta'] / pressure:+.3f} per rad of slip{'' if flight['good'] else '  NO LEVEL FLIGHT'}  {kb} kB")
    return text


def torque(c, cg):
    """What a control does with its trailing edge up, as PX4 counts: roll to the right, nose up, nose to the right."""
    along = c["tip"] - c["root"]
    if along[1] < -1e-3 or (abs(along[1]) <= 1e-3 and along[2] < 0):
        along = -along  # towards the left, or up
    along = along / np.linalg.norm(along)
    n = np.cross(along, -FORWARDS)
    m = np.cross((c["root"] + c["tip"]) / 2 - cg, -n)
    return along, np.array([m[0], -m[1], -m[2]])


def matrix(controls, cg):
    rows = np.array([torque(c, cg)[1] for c in controls])
    for c, r in zip(controls, rows):
        if c["kind"] in ("aileron",):
            r[1:] = 0
        elif c["kind"] == "elevon":
            r[2] = 0
        elif c["kind"] == "elevator":
            r[[0, 2]] = 0
        elif c["kind"] == "vtail":
            r[0] = 0
        elif c["kind"] == "rudder":
            r[:2] = 0
        elif c["kind"] == "flap":
            r[:] = 0
    whole = np.abs(rows).sum(0)
    return np.where(whole > 0, rows / np.maximum(whole, 1e-9), 0)


def fly(folder, s, total, controls):
    subprocess.run([str(ROOT / "scripts/aero/build_trim.sh")], check=True)
    sticks = [f"servo_{i}:{np.radians(s.limit):.4f}:{r[0]:.4f}:{r[1]:.4f}:{r[2]:.4f}" for i, r in enumerate(s.matrix)]
    out = subprocess.run([str(ROOT / "build/tools/trim"), str(folder / "model.sdf"), f"{total / 1000:.5f}", str(s.cruise), *sticks], capture_output=True, text=True)
    if not out.stdout.strip():
        raise SystemExit(out.stderr[-800:])
    return json.loads(out.stdout.strip().splitlines()[-1])


def write(name, s, F, w, controls, total, area, mean, folder, flight, drawn):
    cg = F.origin
    s.matrix = matrix(controls, cg)
    grams, middle, j = w.total()
    ratio = s.span ** 2 / area
    air, plugins, sdf = "", "", ""
    for p in s.panels:
        zero, high, low, stall, back, drag, moment, slope, number_ = FOILS[p.foil]
        cuts = sorted({0.0, 1.0, *(v for _, a, b, _ in p.controls for v in (a, b))})
        edges = [0.0]
        for a, b in zip(cuts, cuts[1:]):
            n = max(1, round((b - a) * p.strips))
            edges += list(np.linspace(a, b, n + 1)[1:])
        area_p = 2 * np.trapezoid([p.at(u)[0][3] for u in np.linspace(0, 1, 50)], np.linspace(0, p.span, 50)) if hasattr(np, "trapezoid") else 2 * np.trapz([p.at(u)[0][3] for u in np.linspace(0, 1, 50)], np.linspace(0, p.span, 50))
        own = ratio if p.main else (2 * p.span) ** 2 / area_p if p.both or p.name.startswith("fin") else p.span ** 2 / (area_p / 2)
        for side in ((1, -1) if p.both else (1,)):
            for a, b in zip(edges, edges[1:]):
                u = (a + b) / 2
                q, way = p.at(u)
                c = next((c for c in controls if c["panel"] is p and c["side"] == side and c["u"][0] <= u <= c["u"][1]), None)
                at = F.at(p.place(u, .25) * [1, side, 1])
                roll = np.arctan2(way[2], way[1]) * side
                same = torque(c, cg)[0] @ [0, np.cos(roll), np.sin(roll)] > 0 if c else True  # does the span of the surface run the way of the hinge?
                flap = f"<control><joint>servo_{next(k for k, o in enumerate(controls) if o is c)}</joint><chord_share>{c['share']}</chord_share><gain>{-1 if same else 1}</gain></control>" if c else ""
                air += (f"      <surface><name>{p.name}_{'l' if side > 0 else 'r'}{u:.2f}</name><main>{str(p.main).lower()}</main><pose>{' '.join(number(v) for v in at)} {roll:.4f} {-np.radians(q[4]):.4f} 0</pose><span>{(b - a) * p.span / 1000:.4f}</span>"
                        f"<chord>{q[3] / 1000:.4f}</chord><aspect_ratio>{own:.2f}</aspect_ratio><strips>1</strips><slope>{slope}</slope><zero_lift_angle>{zero}</zero_lift_angle><highest_lift>{high}</highest_lift><lowest_lift>{low}</lowest_lift>"
                        f"<stall_angle>{stall}</stall_angle><low_stall_angle>{back}</low_stall_angle><drag>{drag}</drag><reynolds>{number_:.0f}</reynolds><moment>{moment}</moment>{flap}</surface>\n")
    # Bodies: their cross-sections in air from the side and from below, their volume, their skin.
    volume = wet = 0
    for st in [s.stations] + s.bodies:
        st = np.array([r[:5] for r in smooth_stations(st, 13)])
        for a, b in zip(st, st[1:]):
            r, d = (a + b) / 2, a[0] - b[0]
            at = F.at((r[0], 0, (r[2] + r[3]) / 2))
            two = 2 if st is not None and len(s.bodies) and r is not None and np.any([np.allclose(st[0, 0], np.array(q)[0, 0]) and np.allclose(st[0, 2], np.array(q)[0, 2]) for q in s.bodies]) else 1
            air += f"      <body_station><at>{at[0]:.4f} 0 {at[2]:.4f}</at><side>{two * .65 * (r[3] - r[2]) * d * 1e-6:.6f}</side><top>{two * .6 * 2 * r[1] * d * 1e-6:.6f}</top></body_station>\n"
            volume += two * 2 * r[1] * (r[3] - r[2]) * .82 * d * 1e-9
            wet += two * (2 * r[1] + (r[3] - r[2])) * 1.75 * d * 1e-6
    drag = s.drag or wet * .009
    for i, p in enumerate(s.props):
        at = F.at(p.at)
        air += (f"      <propeller><joint>propeller_{i}_joint</joint><pose>{' '.join(number(v) for v in at)} 0 {np.radians(p.down):.4f} 0</pose><turning_direction>{'cw' if p.turn > 0 else 'ccw'}</turning_direction><diameter>{p.diameter * .0254:.4f}</diameter>"
                f"<pitch>{p.pitch * .0254:.4f}</pitch><blades>{p.blades}</blades><chord>{p.chord / .085:.2f}</chord><motor_number>{i + len(s.lifts)}</motor_number><max_command>1000</max_command><kv>{p.kv}</kv><resistance>{p.resistance}</resistance>"
                f"<idle_current>{p.idle}</idle_current><highest_current>{p.most}</highest_current><ramp>{p.ramp}</ramp><battery_voltage>{p.volts}</battery_voltage><inertia>{p.spin:.3g}</inertia></propeller>\n")
    half = sum(r[1] for r in w.rows if r[0] == "wing") / 2000
    plugins += (f'    <plugin filename="robosim-aircraft" name="robosim::Aircraft">\n      <link_name>base_link</link_name>\n{air}      <body_drag>{drag:.5f} 0 0</body_drag>\n'
                f'      <body_centre>{F.at((np.mean([r[0] for r in s.stations]), 0, 0))[0]:.4f} 0 {F.at((0, 0, np.mean([r[2] + r[3] for r in s.stations]) / 2))[2]:.4f}</body_centre>\n      <body_volume>{volume:.5f}</body_volume>\n'
                f"      <wing_strength>{s.strength or 6 * total / 1000 * 9.8 * s.span / 1000 / 8 * 1.5:.0f}</wing_strength><wing_mass>{half:.3f}</wing_mass>\n      <turbulence>0</turbulence>\n    </plugin>\n")
    # ---- Links ----
    visuals = s.look.visuals(F) if drawn else []
    solids = [collision(n, F.at(at), np.array(size) / 1000) for n, at, size in s.boxes]
    if s.camera:
        at, (wide, high), angle, pitch = s.camera
        at = F.at(at)
        visuals.append(f'<sensor name="camera" type="camera"><pose>{" ".join(number(v) for v in at)} 0 {np.radians(pitch):.4f} 0</pose><update_rate>30</update_rate><camera><horizontal_fov>{np.radians(angle):.4f}</horizontal_fov>'
                       f'<image><width>{wide}</width><height>{high}</height></image><clip><near>{max(.02, s.span * 1e-5):.3f}</near><far>12000</far></clip><robosim:optics vignetting="0.2"/></camera></sensor>')
    sdf += link("base_link", (0, 0, 0), inertial(grams / 1000, j * 1e-9, (middle - cg) / 1000), visuals + solids + [autopilot_sensors()])
    for i, c in enumerate(controls):
        origin = (c["root"] + c["tip"]) / 2
        along, _ = torque(c, cg)
        one = Scales()
        one.solid("foam", [c["part"]], 30)
        own, centre, jj = one.total()
        k = c["grams"] / max(abs(own), 1e-9)
        least = np.eye(3) * max(c["grams"] * 1e-3 * 1e-5, 2e-8)
        c["origin"] = origin
        c["mesh"] = f"{c['name']}"
        looks = []
        if drawn:
            q = Craft()
            q.add(c["panel"].control_look or c["panel"].look, c["part"])
            chord = c["panel"].at(np.mean(c["u"]))[0][3]
            size = chord * c["share"]
            low = origin + np.array([-size * .12, 0, 0]) - np.cross(along, -FORWARDS) * chord * .03
            if c["kind"] != "flap":  # a horn and its rod
                down = -np.cross(along, -FORWARDS)
                q.add("dark", loft([[low + along * d + down * h + FORWARDS * x for x, h in ((-size * .1, -size * .03), (size * .1, -size * .03), (size * .03, size * .22), (-size * .02, size * .22))] for d in (-chord * .004, chord * .004)]))
            looks = q.visuals(F, c["name"] + "_", origin)
        inertia = np.abs(jj) * k * 1e-9
        sdf += link(c["name"], F.at(origin), inertial(c["grams"] / 1000, np.diag(np.diag(inertia)) * 1.02 + least, (centre - origin) / 1000), looks or ["<visual name='v'><geometry><sphere><radius>.001</radius></sphere></geometry></visual>"])
        rad = np.radians(s.limit)
        heavy = max(c["grams"] / 1000, .003)
        sdf += joint(f"servo_{i}", c["name"], along, (-rad, rad), damping=max(.0005, heavy * .05), effort=s.params.get("servo_effort", max(.3, s.weight / 1000 * .12)))
        plugins += servo(f"servo_{i}", f"servo_{i}", s.servo_speed)
    for i, p in enumerate(s.props):
        looks = []
        if drawn:
            q = Craft()
            q.add(p.look, [turned_to(v, FORWARDS) for v in propeller(p.diameter * 25.4, p.pitch * 25.4, p.blades, p.chord, hub=.07, turn=-p.turn, shape=p.shape)])
            r = p.spinner or p.diameter * .45
            ends = [(0, r * 1.5), (r * .35, r * 1.42), (r * .7, r * 1.05), (r * .93, r * .5), (r, 0), (r, -r * .25), (0, -r * .25)][::-1] if p.spinner else [(0, -r * .5), (r * .8, -r * .5), (r * .8, r * .35), (r * .35, r * .45), (r * .35, r * .8), (0, r * .85)]
            q.add(p.spinner_look, turned(ends, (0, 0, 0), -FORWARDS if p.pusher else FORWARDS, 28))
            looks = q.visuals(F, f"propeller_{i}_", (0, 0, 0))
        b = p.blade_grams * (p.diameter * 25.4) ** 2 / 13 * 1e-9
        sdf += link(f"propeller_{i}", F.at(p.at), inertial(max(p.blade_grams, .5) / 1000, (max(b, 1e-7) * 1.0, max(b, 1e-7) * .52, max(b, 1e-7) * .52)), looks or ["<visual name='v'><geometry><sphere><radius>.001</radius></sphere></geometry></visual>"])
        sdf += joint(f"propeller_{i}_joint", f"propeller_{i}", (1, 0, 0), damping=.0005)
    if s.lifts:
        sdf, plugins = lifters(s, F, sdf, plugins, drawn)
    for n, at, r, wide, g in s.wheels:
        jj = g * 1e-3 * (r * 1e-3) ** 2 * np.array([.35, .6, .35]) + 2e-6
        looks = []
        if drawn:
            q = Craft()
            q.add("rubber", turned([(r * .55, -wide * .42), (r * .8, -wide * .5), (r * .96, -wide * .34), (r, 0), (r * .96, wide * .34), (r * .8, wide * .5), (r * .55, wide * .42)], (0, 0, 0), (0, 1, 0), 36))
            q.add("light_grey", turned([(0, -wide * .46), (r * .2, -wide * .46), (r * .24, -wide * .25), (r * .5, -wide * .25), (r * .57, -wide * .42), (r * .57, wide * .42), (r * .5, wide * .25), (r * .24, wide * .25), (r * .2, wide * .46), (0, wide * .46)], (0, 0, 0), (0, 1, 0), 32))
            looks = q.visuals(F, n + "_", (0, 0, 0))
        k = total / 1000
        stiff = f"<kp>{max(30000, k * 9000):.0f}</kp><kd>{max(60, k * 60):.0f}</kd>"
        steers = next((i for i, c in enumerate(controls) if c["kind"] == "rudder"), None) if n == "tail_wheel" else None
        if steers is not None:  # it turns with the rudder, about an upright axis above the wheel: without that a tail dragger swings round when it has landed
            sdf += link("tail_steering", F.at(at), inertial(.01, (4e-6, 4e-6, 4e-6)), []) + joint("tail_steering_joint", "tail_steering", (0, 0, 1), (-STEERS, STEERS), damping=.001, effort=max(.5, k * .2))
            plugins += servo("tail_steering_joint", f"servo_{steers}", s.servo_speed)
        sdf += link(n, F.at(at), inertial(g / 1000, np.maximum(jj, 2e-6)), looks + [tyre(r / 1000, wide / 1000).replace("<kp>30000</kp><kd>60</kd>", stiff)]) + joint(
            n + "_joint", n, (0, 1, 0), friction=round(ROLLING * (.1 if n in ("tail_wheel", "nose_wheel") else .45) * k * 9.8 * r / 1000, 5), damping=2e-5 * k / 2.5,
            parent="base_link" if steers is None else "tail_steering")
    drags = any(n == "tail_wheel" for n, *_ in s.wheels)
    if drags:  # tyres that grip fully at the least slip would throw it round
        sdf = sdf.replace("<mu2>0.9</mu2></ode>", "<mu2>0.9</mu2><fdir1>0 0 1</fdir1></ode>")
        each = "".join(f'<wheel link_name="{n}"><slip_compliance_lateral>{SIDE_SLIP}</slip_compliance_lateral><slip_compliance_longitudinal>0</slip_compliance_longitudinal>'
                       f"<wheel_normal_force>{total / 1000 * 9.8 * (.16 if n == 'tail_wheel' else .42):.3g}</wheel_normal_force><wheel_radius>{r / 1000:.4g}</wheel_radius></wheel>" for n, _, r, _, _ in s.wheels)
        plugins += f'    <plugin filename="gz-sim-wheel-slip-system" name="gz::sim::systems::WheelSlip">{each}</plugin>\n'
    if s.range:
        r = F.at(s.range)
        sdf += f'    <link name="lidar_sensor_link"><pose>{r[0]:.4f} 0 {r[2]:.4f} 0 1.5708 0</pose>{inertial(.001, (1e-6, 1e-6, 1e-6))}\n      {range_finder()}\n    </link>\n' + fixed("lidar_joint", "lidar_sensor_link")
    q = F.at(next(p for p in s.panels if p.main).place(.6, -.1))
    sdf += link("airspeed_link", q, inertial(.001, (1e-6, 1e-6, 1e-6)), ['<sensor name="air_speed" type="air_speed"><gz_frame_id>airspeed_link</gz_frame_id><update_rate>5</update_rate><always_on>1</always_on></sensor>']) + fixed("airspeed_joint", "airspeed_link")
    cells, capacity = s.battery[3:]
    sdf += f'    <robosim:battery name="battery" cells="{cells}" capacity="{capacity}" charge="1" idle="{s.idle or min(3 + total / 1000 * 1.5, 60):.3g}"/>\n'
    if s.launch:
        speed = max(1.15 * flight["stall"], .8 * s.cruise) if flight else s.cruise
        sdf += f'    <robosim:launch speed="{speed:.1f}" pitch="{12 if s.launch == "catapult" else 15}" height="{1.7 if s.launch == "hand" else 2.2}" length="{1.6 if s.launch == "hand" else 4}"/>\n'
    low = min([at[2] - r for _, at, r, _, _ in s.wheels] + [at[2] - size[2] / 2 for _, at, size in s.boxes])
    model(folder, name, "planes.py", s.title, sdf + plugins, (cg[2] - low) / 1000 + .003)
    return sdf


def lifters(s, F, sdf, plugins, drawn):
    """Rotors that lift, as those of the multicopters."""
    for i, q in enumerate(s.lifts):
        D = q.diameter * .0254
        top = np.sqrt(q.thrust / (.118 * 1.225 * D ** 4)) * 2 * np.pi
        k = q.thrust / top ** 2
        km = .068 * D * (q.pitch / q.diameter / .45) ** .6 / (2 * np.pi) * 2 * np.pi / 5.3
        g = 9 * (q.diameter / 10) ** 2.6
        b = g * 1e-3 * D ** 2 / 13
        looks = []
        if drawn:
            c = Craft()
            c.add("prop", propeller(D * 1000, q.pitch * 25.4, 2, .1, hub=.07, turn=q.turn))
            c.add("dark_metal", turned([(0, -4), (10, -4), (10, 4), (5, 9), (0, 9)], sides=20))
            looks = c.visuals(F, "lift_ccw_" if q.turn > 0 else "lift_cw_", (0, 0, 0))
        sdf += link(f"rotor_{i}", F.at(q.at), inertial(g / 1000, (b * .52, b * .52, b)), looks or ["<visual name='v'><geometry><sphere><radius>.001</radius></sphere></geometry></visual>"])
        sdf += f'    <joint name="rotor_{i}_joint" type="revolute"><parent>base_link</parent><child>rotor_{i}</child><axis><xyz>0 0 1</xyz><limit><lower>-1e+16</lower><upper>1e+16</upper></limit></axis></joint>\n'
        plugins += (f'    <plugin filename="gz-sim-multicopter-motor-model-system" name="gz::sim::systems::MulticopterMotorModel"><jointName>rotor_{i}_joint</jointName><linkName>rotor_{i}</linkName><turningDirection>{"ccw" if q.turn > 0 else "cw"}</turningDirection>'
                    f"<timeConstantUp>.04</timeConstantUp><timeConstantDown>.06</timeConstantDown><maxRotVelocity>{number(top)}</maxRotVelocity><motorConstant>{number(k)}</motorConstant><momentConstant>{number(km)}</momentConstant><commandSubTopic>command/motor_speed</commandSubTopic>"
                    f"<motorNumber>{i}</motorNumber><rotorDragCoefficient>{number(k * .12 / 2)}</rotorDragCoefficient><rollingMomentCoefficient>{number(1e-6 * (D / .254) ** 4)}</rollingMomentCoefficient><rotorVelocitySlowdownSim>10</rotorVelocitySlowdownSim><motorType>velocity</motorType>"
                    f"<robosim:diameter>{number(D)}</robosim:diameter><robosim:zero_thrust_advance>{q.pitch / q.diameter + .15:.3f}</robosim:zero_thrust_advance></plugin>\n")
        q.top, q.k, q.km = top, k, km
    return sdf, plugins


def tune(name, s, folder, w, controls, movers, cg, f, area, mean):
    """PX4's numbers from what the plane does in the air."""
    _, middle, j = w.total()
    inertia = np.diag(j) * 1e-9 + sum(g * np.array([d[1] ** 2 + d[2] ** 2, d[0] ** 2 + d[2] ** 2, d[0] ** 2 + d[1] ** 2]) for g, d in ((g, at - cg) for g, at in movers)) * 1e-9
    m, V = s.weight / 1000, s.cruise
    lag = .05 + np.radians(s.limit) * .3 / s.servo_speed  # s of the servos and the loop
    quick = min(1 / (3 * lag), 9.0)
    # Roll: a turning rate that settles by itself. The loop is made as quick as the servos allow, no quicker than the plane needs.
    roll_ff = -f["roll_rate"] / f["roll_control"]
    own = -f["roll_rate"] / inertia[0]
    roll_p = max(quick - own * .5, .25 * quick) * inertia[0] / f["roll_control"]
    # Pitch: the steady rate after an elevator step at the same speed.
    Za, Zd = f["lift_alpha"] / (m * V), f["lift_pitch"] / (m * V)
    Ma, Mq, Md = f["pitch_alpha"] / inertia[1], -f["pitch_rate"] / inertia[1], f["pitch_control"] / inertia[1]
    Mq = -abs(Mq)
    gain = (Md * Za - Ma * Zd) / max(-Mq * Za - Ma, 1e-6)
    pitch_ff = 1 / max(gain, 1e-3)
    pitch_p = max(.6 * quick + Mq * .5, .3 * quick) / Md
    yaw = any(c["kind"] in ("rudder", "vtail") for c in controls)
    stall = f["stall"]
    limit = 1.0
    values = {
        "SENS_EN_ARSPDSIM": 0, "TRIM_PITCH": round(float(np.clip(f["pitch"], -.5, .5)), 3), "FW_PSP_OFF": round(np.degrees(f["alpha"]), 1), "FW_THR_TRIM": round(min(f["throttle"], .9), 2),
        "FW_AIRSPD_STALL": round(stall * 1.02, 1), "FW_AIRSPD_MIN": round(max(1.22 * stall, .7 * V), 1), "FW_AIRSPD_TRIM": round(V, 1), "FW_AIRSPD_MAX": round(min(s.fastest or .9 * f["fastest"], .95 * f["fastest"]), 1),
        "FW_RR_FF": min(roll_ff, limit), "FW_RR_P": min(roll_p, limit), "FW_RR_I": min(.35 * roll_ff + .3 * roll_p, limit), "FW_PR_FF": min(pitch_ff, limit), "FW_PR_P": min(pitch_p, limit), "FW_PR_I": min(.35 * pitch_ff + .5 * pitch_p, limit),
        "FW_R_TC": round(max(.4, 3 / quick), 2), "FW_P_TC": round(max(.4, 3.4 / quick), 2), "FW_P_LIM_MIN": -20, "FW_P_LIM_MAX": 25, "FW_SPOILERS_LND": 0,
        "FW_T_CLMB_MAX": round(float(np.clip(.75 * f["climb"], 1.5, 8)), 1), "FW_T_SINK_MIN": round(max(f["sink"], .3), 2), "FW_T_SINK_MAX": round(max(1.8 * f["sink"], 2.5), 1), "FW_T_CLMB_R_SP": round(float(np.clip(.45 * f["climb"], 1, 3)), 1), "FW_T_SINK_R_SP": round(float(np.clip(.8 * f["sink"], .8, 2)), 1),
        "FW_LND_AIRSPD": round(s.landing or max(1.3 * stall, .75 * V), 1), "FW_LND_ANG": 5, "NAV_LOITER_RAD": round(max(40, 1.6 * V ** 2 / 9.8 / np.tan(np.radians(35))), 0), "FW_THR_SLEW_MAX": 0, "MIS_TAKEOFF_ALT": 40 if s.weight < 50000 else 80,
    }
    if yaw:
        yaw_p = min(max(.5 * quick, 2) * inertia[2] / max(f["yaw_control"], 1e-6), limit)
        values.update(FW_YR_P=yaw_p, FW_YR_I=yaw_p * .3, FW_YR_FF=min(-f["yaw_rate"] / f["yaw_control"], limit))
    if any(n == "tail_wheel" for n, *_ in s.wheels):  # touches down slowly, nose up; a pilot's feet are quick then
        values.update(FW_AIRSPD_MIN=round(1.3 * stall, 1), FW_LND_AIRSPD=round(s.landing or 1.3 * stall, 1), FW_LND_FL_TIME=2, FW_LND_FLALT=1.5, FW_LND_FL_PMIN=5, FW_YR_P=min(2 * values["FW_YR_P"], limit))
    if s.launch:
        values.update(RWTO_TKOFF=0, FW_LAUN_DETCN_ON=1, FW_LAUN_AC_THLD=18 if s.launch == "catapult" else 15, FW_LAUN_AC_T=.05, FW_TKO_PITCH_MIN=10, FW_THR_IDLE=.06)  # a motor that idles tells the launcher that the autopilot is armed
    values["CA_ROTOR_COUNT"] = len(s.props) + len(s.lifts)
    lines = [f"# PX4 for this vehicle: the airframe it starts from, and what differs. Written by scripts/assets/planes.py.", f"AIRFRAME={4004 if s.lifts else 4003}"]
    n0 = len(s.lifts)
    for i, p in enumerate(s.props):
        k = i + n0
        values.update({f"CA_ROTOR{k}_PX": round((p.at[0] - cg[0]) / 1000, 3), f"CA_ROTOR{k}_PY": round(-p.at[1] / 1000, 3), f"CA_ROTOR{k}_AX": 1, f"CA_ROTOR{k}_AZ": 0, f"CA_ROTOR{k}_KM": .05 * -p.turn if False else 0, f"SIM_GZ_EC_FUNC{k + 1}": 101 + k, f"SIM_GZ_EC_MIN{k + 1}": 10 if s.launch else 0, f"SIM_GZ_EC_MAX{k + 1}": 1000})
    types = {"aileron": (1, 2), "elevon": (5, 6), "vtail": (7, 8), "elevator": (3, 3), "rudder": (4, 4), "flap": (9, 10)}
    values["CA_SV_CS_COUNT"] = len(controls)
    for i, (c, r) in enumerate(zip(controls, s.matrix)):
        values.update({f"CA_SV_CS{i}_TYPE": types[c["kind"]][0 if c["side"] > 0 else 1], f"CA_SV_CS{i}_TRQ_R": round(r[0], 3), f"CA_SV_CS{i}_TRQ_P": round(r[1], 3), f"CA_SV_CS{i}_TRQ_Y": round(r[2], 3), f"SIM_GZ_SV_FUNC{i + 1}": 201 + i, f"SIM_GZ_SV_MAXA{i + 1}": s.limit, f"SIM_GZ_SV_MINA{i + 1}": -s.limit})
    if s.lifts:
        hover(s, values, inertia, cg)
    values.update({k: v for k, v in s.params.items() if k.isupper()})
    lines += [f"{k}={v if isinstance(v, (int, str)) else f'{v:.4g}'}" for k, v in values.items()]
    (folder / "px4.params").write_text("\n".join(lines) + "\n")


def hover(s, values, inertia, cg):
    m = s.weight / 1000
    n = len(s.lifts)
    share = m * 9.81 / n / s.lifts[0].thrust  # of the full thrust
    speed = np.sqrt(share)
    low = .15
    top = s.lifts[0].top
    slope = 2 * s.lifts[0].k * speed * top * top * (1 - low)
    y, x = np.mean([abs(q.at[1]) for q in s.lifts]) / 1000, np.mean([abs(q.at[0] - cg[0]) for q in s.lifts]) / 1000
    quick = 16
    for i, q in enumerate(s.lifts):
        values.update({f"CA_ROTOR{i}_PX": round((q.at[0] - cg[0]) / 1000, 3), f"CA_ROTOR{i}_PY": round(-q.at[1] / 1000, 3), f"CA_ROTOR{i}_KM": .05 * q.turn, f"SIM_GZ_EC_FUNC{i + 1}": 101 + i, f"SIM_GZ_EC_MIN{i + 1}": round(low * top), f"SIM_GZ_EC_MAX{i + 1}": round(top)})
    p, q, r = (quick * inertia[0] / (n * y * slope), quick * inertia[1] / (n * x * slope), min(2.0 * inertia[2] / (n * s.lifts[0].km * slope), 1.0))
    values.update({"FW_THR_MAX": 1.0, "MC_ROLLRATE_P": p, "MC_ROLLRATE_I": p, "MC_ROLLRATE_D": .02 * p, "MC_ROLL_P": 4, "MC_PITCHRATE_P": q, "MC_PITCHRATE_I": q, "MC_PITCHRATE_D": .02 * q, "MC_PITCH_P": 4, "MC_YAWRATE_P": r, "MC_YAWRATE_I": .3 * r, "MC_YAW_P": 1.6,
                   "MPC_THR_HOVER": (speed - low) / (1 - low), "MPC_XY_P": .6, "MPC_XY_VEL_P_ACC": 1.6, "MPC_XY_VEL_I_ACC": .5, "MPC_XY_VEL_D_ACC": .1, "MPC_Z_VEL_P_ACC": 4, "MPC_Z_VEL_I_ACC": 2, "VT_ARSP_TRANS": values["FW_AIRSPD_MIN"], "VT_ARSP_BLEND": round(.7 * values["FW_AIRSPD_MIN"], 1),
                   "VT_F_TRANS_THR": .8, "VT_B_TRANS_DUR": 12, "MIS_TAKEOFF_ALT": 15, "VT_FW_MIN_ALT": 0})

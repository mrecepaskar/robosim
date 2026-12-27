#!/usr/bin/env python3
"""Measures the physics engines against the laws of mechanics, each test in a process of its own.

usage: compare_physics.py [--api FOLDER_OF_ROBOSIM_PY] [--engines dart,mujoco] [--steps 0.004,0.001] [--tests fall,slide] [--jobs 3]
Prints one table per step size. Smaller is better everywhere but in the last rows (steps per second)."""
import argparse
import json
import math
import os
import pathlib
import subprocess
import sys
import tempfile
import time

ENGINES = ("dart", "bullet", "bullet-featherstone", "mujoco", "jolt")
G = 9.8


def box(name, at, size=(0.4, 0.4, 0.4), mass=2.0, mu=0.5, static=False, turn="0 0 0"):
    i = [mass / 12 * (size[1] ** 2 + size[2] ** 2), mass / 12 * (size[0] ** 2 + size[2] ** 2), mass / 12 * (size[0] ** 2 + size[1] ** 2)]
    s = " ".join(map(str, size))
    return f"""<model name="{name}"><static>{str(static).lower()}</static><pose>{at[0]} {at[1]} {at[2]} {turn}</pose><link name="link">
<inertial><mass>{mass}</mass><inertia><ixx>{i[0]}</ixx><iyy>{i[1]}</iyy><izz>{i[2]}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
<collision name="c"><geometry><box><size>{s}</size></box></geometry><surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode><bullet><friction>{mu}</friction><friction2>{mu}</friction2></bullet></friction></surface></collision>
</link></model>"""


def ground(mu=0.5):
    return box("ground", (0, 0, -0.5), (400, 400, 1), 1, mu, True)


def arm(name, parent, z, length=1.0, mass=1.0):
    """A thin rod that hangs on a hinge at its upper end, turning about y."""
    i = mass * length ** 2 / 12
    return (f"""<link name="{name}"><pose>0 0 {z - length / 2} 0 0 0</pose><inertial><mass>{mass}</mass><inertia><ixx>{i}</ixx><iyy>{i}</iyy><izz>0.001</izz>
<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial></link><joint name="{name}_joint" type="revolute"><parent>{parent}</parent><child>{name}</child>
<pose>0 0 {length / 2} 0 0 0</pose><axis><xyz>0 1 0</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit><dynamics><damping>0</damping><friction>0</friction></dynamics></axis></joint>""")


def world(step, inside):
    return f'<sdf version="1.9"><world name="law"><physics type="ode"><max_step_size>{step}</max_step_size><real_time_factor>0</real_time_factor></physics><gravity>0 0 -{G}</gravity>{inside}</world></sdf>'


def length(v):
    return math.sqrt(sum(x * x for x in v))


# Each test: (what the world holds, what is measured in it)

def fall(w, step):
    """error of the way after 2 s of free fall, mm"""
    m = w.model("a")
    n = round(2 / step)
    w.step(n)
    return abs(m.position[2] - (100 - G * 4 / 2)) * 1000


def slide(w, step):
    """error of the braking distance of a box at 5 m/s with friction 0.5, %"""
    m = w.model("a")
    w.step(round(0.5 / step))
    x = m.position[0]
    m.place(m.position, m.rotation, velocity=(5, 0, 0))
    w.step(round(3 / step))
    want = 25 / (2 * 0.5 * G)
    return abs(m.position[0] - x - want) / want * 100


def slope(w, step):
    """way that a box creeps in 5 s on a slope of 20 degrees, where friction 0.5 should hold it, mm"""
    m = w.model("a")
    w.step(round(1 / step))
    a = m.position
    w.step(round(5 / step))
    return length([p - q for p, q in zip(m.position, a)]) * 1000


def tumble(w, step):
    """drift of the angular momentum of a box that tumbles freely for 10 s, %"""
    m = w.model("a")
    m.place(m.position, m.rotation, spin=(0.05, 8, 0.05))
    inertia = [2 / 12 * (0.3 ** 2 + 0.1 ** 2), 2 / 12 * (0.6 ** 2 + 0.1 ** 2), 2 / 12 * (0.6 ** 2 + 0.3 ** 2)]

    def momentum():  # in the world, from two turns that lie one step apart
        q0 = m.rotation
        w.step(1)
        q1 = m.rotation
        a, b = q0, (q1[0], q1[1], q1[2], q1[3])
        c = (a[0], -a[1], -a[2], -a[3])  # inverse of a times b: the turn of the step, in the body
        d = (c[0] * b[0] - c[1] * b[1] - c[2] * b[2] - c[3] * b[3], c[0] * b[1] + c[1] * b[0] + c[2] * b[3] - c[3] * b[2],
             c[0] * b[2] - c[1] * b[3] + c[2] * b[0] + c[3] * b[1], c[0] * b[3] + c[1] * b[2] - c[2] * b[1] + c[3] * b[0])
        s = -1 if d[0] < 0 else 1
        l = [i * 2 * s * x / step for i, x in zip(inertia, d[1:])]
        u = a[1:]
        t = [2 * (u[1] * l[2] - u[2] * l[1]), 2 * (u[2] * l[0] - u[0] * l[2]), 2 * (u[0] * l[1] - u[1] * l[0])]
        return [l[0] + a[0] * t[0] + u[1] * t[2] - u[2] * t[1], l[1] + a[0] * t[1] + u[2] * t[0] - u[0] * t[2], l[2] + a[0] * t[2] + u[0] * t[1] - u[1] * t[0]]

    before = momentum()
    w.step(round(10 / step))
    after = momentum()
    return length([p - q for p, q in zip(before, after)]) / length(before) * 100


def pendulum(w, step):
    """error of the period of a pendulum, %"""
    j = next(iter(w.model("arm").joints.values()))
    j.place(math.radians(30))
    crossings, last, t = [], j.position, 0.0
    while len(crossings) < 9 and t < 20:
        w.step(1)
        t += step
        now = j.position
        if last > 0 >= now or last < 0 <= now:
            crossings.append(t - step * abs(now) / (abs(now) + abs(last) or 1))
        last = now
    if len(crossings) < 9:
        return math.nan
    k2, a, b = math.sin(math.radians(15)), 1.0, math.cos(math.radians(15))
    while abs(a - b) > 1e-12:
        a, b = (a + b) / 2, math.sqrt(a * b)
    want = 2 * math.pi / math.sqrt(1.5 * G) / a  # exact, by the arithmetic-geometric mean
    return abs((crossings[-1] - crossings[0]) / 4 - want) / want * 100


def chain(w, step):
    """energy that a swinging chain of two rods gains or loses in 10 s, % of the fall"""
    joints = w.model("arm").joints
    a, b = joints["one_joint"], joints["two_joint"]
    a.place(math.radians(90))
    w.step(1)

    def energy():
        p, q, dp, dq = a.position, a.position + b.position, a.velocity, a.velocity + b.velocity
        # two uniform rods, 1 m and 1 kg each
        moving = 0.5 * (1 / 3 + 1) * dp ** 2 + 0.5 / 3 * dq ** 2 + 0.5 * dp * dq * math.cos(p - q)
        return moving - G * (1.5 * math.cos(p) + 0.5 * math.cos(q))

    first, worst = energy(), 0
    for _ in range(100):
        w.step(round(0.1 / step))
        worst = max(worst, abs(energy() - first))
    return worst / (2 * G) * 100


def stack(w, step):
    """way that the top of a tower of six boxes moves in 10 s, mm"""
    m = w.model("b5")
    w.step(round(1 / step))
    a = m.position
    w.step(round(10 / step))
    return length([p - q for p, q in zip(m.position, a)]) * 1000


def sink(w, step):
    """depth of a resting box of 200 kg in the ground, mm"""
    m = w.model("a")
    w.step(round(2 / step))
    return abs(m.position[2] - 0.2) * 1000


def heavy(w, step):
    """depth of a box of 1 kg below one of 100 kg, mm"""
    m = w.model("a")
    w.step(round(3 / step))
    top = w.model("b")
    return max(abs(m.position[2] - 0.2), abs(top.position[2] - 0.6)) * 1000


def speed(w, step):
    """steps per second with 100 boxes that fall on a heap"""
    n, begun = round(4 / step), time.perf_counter()
    w.step(n)
    return n / (time.perf_counter() - begun)


def alone(w, step):
    """steps per second with one box in the air"""
    begun = time.perf_counter()
    w.step(3000)
    return 3000 / (time.perf_counter() - begun)


TESTS = {
    "fall": (fall, lambda: box("a", (0, 0, 100))),
    "tumble": (tumble, lambda: box("a", (0, 0, 2000), (0.6, 0.3, 0.1))),
    "pendulum": (pendulum, lambda: '<model name="arm"><joint name="base" type="fixed"><parent>world</parent><child>foot</child></joint><link name="foot"><pose>0 0 5 0 0 0</pose></link>' + arm("one", "foot", 5) + "</model>"),
    "chain": (chain, lambda: '<model name="arm"><joint name="base" type="fixed"><parent>world</parent><child>foot</child></joint><link name="foot"><pose>0 0 5 0 0 0</pose></link>' + arm("one", "foot", 5) + arm("two", "one", 4) + "</model>"),
    "slide": (slide, lambda: ground() + box("a", (0, 0, 0.2))),
    "slope": (slope, lambda: box("ground", (0, 0, 0), (20, 20, 1), static=True, turn="0 0.349066 0") + box("a", (0.7 * math.sin(0.349066), 0, 0.7 * math.cos(0.349066) + 0.001), turn="0 0.349066 0")),
    "sink": (sink, lambda: ground() + box("a", (0, 0, 0.2), mass=200)),
    "heavy": (heavy, lambda: ground() + box("a", (0, 0, 0.2), mass=1) + box("b", (0, 0, 0.6), mass=100)),
    "stack": (stack, lambda: ground() + "".join(box(f"b{i}", (0, 0, 0.2 + 0.4 * i)) for i in range(6))),
    "speed": (speed, lambda: ground() + "".join(box(f"b{i}", (0.45 * (i % 5) + 0.05 * (i // 25), 0.45 * (i // 5 % 5), 0.5 + 0.5 * (i // 25))) for i in range(100))),
    "alone": (alone, lambda: box("a", (0, 0, 1e5))),
}


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--api", default=str(pathlib.Path(__file__).resolve().parents[1] / "api"))
    a.add_argument("--engines", default=",".join(ENGINES))
    a.add_argument("--steps", default="0.004,0.001")
    a.add_argument("--tests", default=",".join(TESTS))
    a.add_argument("--jobs", type=int, default=3)
    a.add_argument("--one", nargs=3, help=argparse.SUPPRESS)
    a = a.parse_args()
    if a.one:
        engine, name, step = a.one[0], a.one[1], float(a.one[2])
        os.environ["GZ_PARTITION"], os.environ["GZ_IP"], os.environ["ROBOSIM_VIDEO_PORT"] = f"physics_{os.getpid()}", "127.0.0.1", "0"
        sys.path.insert(0, a.api)
        import robosim
        with tempfile.NamedTemporaryFile("w", suffix=".sdf") as f:
            f.write(world(step, TESTS[name][1]()))
            f.flush()
            w = robosim.World(f.name, sensors=False, physics=engine)
            print("RESULT", TESTS[name][0](w, step), flush=True)
        os._exit(0)
    engines, steps, tests = a.engines.split(","), [float(s) for s in a.steps.split(",")], a.tests.split(",")
    # The speeds alone at the end: the others would disturb them.
    work = sorted(((t in ("speed", "alone"), e, t, s) for e in engines for t in tests for s in steps), key=lambda x: x[0])
    running, results = [], {}

    def gather(most):
        while len(running) > most:
            for job in [j for j in running if j[0].poll() is not None or time.monotonic() > j[2] + 60]:
                running.remove(job)
                job[0].kill()
                got = [line.split()[1] for line in job[0].communicate()[0].splitlines() if line.startswith("RESULT")]
                results[job[1]] = float(got[0]) if got else None
            time.sleep(0.02)

    for lonely, e, t, s in work:
        gather(0 if lonely else a.jobs - 1)
        running.append((subprocess.Popen([sys.executable, __file__, "--api", a.api, "--one", e, t, str(s)], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True), (e, t, s), time.monotonic()))
    gather(0)
    for s in steps:
        print(f"\nstep {s * 1000:g} ms{'':42}" + "".join(f"{e:>21}" for e in engines))
        for t in tests:
            cells = [results[e, t, s] for e in engines]
            print(f"{t:9} {TESTS[t][0].__doc__[:200]:.200}\n{'':52}" + "".join(f"{'broke off' if c is None else format(c, ',.0f' if c >= 1000 else '.3g'):>21}" for c in cells))


main()

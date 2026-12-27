#!/usr/bin/env python3
"""What must hold with each physics engine that robosim recommends: hollow meshes, friction, height maps, sensors, joints.
usage: physics_test.py FOLDER ENGINE..."""
import math
import os
import pathlib
import sys
import time

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "api"))
os.environ.setdefault("GZ_IP", "127.0.0.1")
os.environ.setdefault("GZ_PARTITION", f"robosim_physics_{os.getpid()}")
import robosim  # noqa: E402

BOX = [(0, 1, 2), (0, 2, 3), (4, 6, 5), (4, 7, 6), (0, 4, 5), (0, 5, 1), (1, 5, 6), (1, 6, 2), (2, 6, 7), (2, 7, 3), (3, 7, 4), (3, 4, 0)]


def box(lo, hi):
    (a, b, c), (d, e, f) = lo, hi
    return [(a, b, c), (a, e, c), (d, e, c), (d, b, c), (a, b, f), (a, e, f), (d, e, f), (d, b, f)], BOX


def obj(file, parts):
    lines, n = [], 1
    for points, faces in parts:
        lines += [f"v {x} {y} {z}" for x, y, z in points] + ["f " + " ".join(str(i + n) for i in f) for f in faces]
        n += len(points)
    file.write_text("\n".join(lines) + "\n")
    return file


def bucket():
    """Without a lid: an open surface, 1 m wide and 1 m high, whose front is inside."""
    points, faces = box((-.5, -.5, 0), (.5, .5, 1))
    return points, [f[::-1] for f in faces if not all(i >= 4 for i in f)]


def ring():
    """One closed skin: a square slab, 2 m wide and 0.4 m thick, with a square hole of 1 m."""
    points = [(x * r, y * r, z) for z in (0, 0.4) for r in (1, 0.5) for x, y in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    faces = []

    def quad(a, b, c, d):
        faces.extend([(a, b, c), (a, c, d)])
    for i in range(4):
        j = (i + 1) % 4
        quad(8 + i, 8 + j, 12 + j, 12 + i)  # top
        quad(j, i, 4 + i, 4 + j)            # bottom
        quad(i, j, 8 + j, 8 + i)            # outside
        quad(4 + j, 4 + i, 12 + i, 12 + j)  # inside
    return points, faces


def solid(name, file, at):
    return (f'<model name="{name}"><static>true</static><pose>{at} 0 0 0</pose><link name="link"><collision name="c"><geometry><mesh><uri>file://{file}</uri></mesh>'
            "</geometry></collision></link></model>")


def thing(name, at, shape, mu=0.5, sensor="", mass=1):
    return (f'<model name="{name}"><pose>{at} 0 0 0</pose><link name="link"><inertial><mass>{mass}</mass><inertia><ixx>.01</ixx><iyy>.01</iyy><izz>.01</izz></inertia></inertial>'
            f'<collision name="c"><geometry>{shape}</geometry><surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface></collision>{sensor}</link></model>')


BALL = "<sphere><radius>0.1</radius></sphere>"
CUBE = "<box><size>0.4 0.4 0.4</size></box>"
IMU = '<sensor name="imu" type="imu"><always_on>true</always_on><update_rate>100</update_rate><topic>/imu</topic></sensor>'


def check(folder, engine):
    folder.mkdir(parents=True, exist_ok=True)
    two = obj(folder / "two.obj", [box((-2, -.5, 0), (-1, .5, 1)), box((1, -.5, 0), (2, .5, 1))])
    parts = [
        '<physics type="ode"><max_step_size>0.002</max_step_size><real_time_factor>0</real_time_factor></physics><gravity>0 0 -9.8</gravity>',
        '<plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>',
        '<model name="floor"><static>true</static><link name="link"><collision name="c"><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>'
        "</collision></link></model>",
        solid("two", two, "0 0 0"), solid("bucket", obj(folder / "bucket.obj", [bucket()]), "0 10 1"), solid("ring", obj(folder / "ring.obj", [ring()]), "0 20 1"),
        thing("between", "0 0 0.5", BALL), thing("on_top", "1.5 0 1.4", BALL),
        thing("in_bucket", "0.1 10 2.5", BALL), thing("in_hole", "0.1 20 2", BALL), thing("on_ring", "0.75 20 2", BALL),
        thing("slider", "0 30 0.2", CUBE, 0.3), thing("still", "0 40 0.2", CUBE, 0.5, IMU)]
    file = folder / f"{engine}.sdf"
    file.write_text(f'<sdf version="1.9"><world name="law">{"".join(parts)}</world></sdf>')

    from gz.msgs10.imu_pb2 import IMU as Imu
    from gz.transport13 import Node
    node, felt = Node(), []
    node.subscribe(Imu, "/imu", lambda m: felt.append(m.linear_acceleration.z))
    bad = []

    def near(what, value, wanted, most):
        fine = abs(value - wanted) <= most
        print(f"{'ok  ' if fine else 'FAIL'} {engine:8s} {what}: {value:.3f} ({wanted:.3f})", flush=True)
        if not fine:
            bad.append(what)

    with robosim.World(str(file), physics=engine) as w:
        w.step(1)
        w.model("slider").place((0, 30, 0.2), velocity=(3, 0, 0))
        w.step(1500)

        def z(name):
            return w.model(name).position[2]
        near("a ball between two blocks of one mesh", z("between"), 0.1, 0.01)
        near("a ball on one of them", z("on_top"), 1.1, 0.01)
        near("a ball in a bucket, m above its bottom", z("in_bucket"), 1.1, 0.02)
        near("a ball through the hole of a ring", z("in_hole"), 0.1, 0.01)
        near("a ball on that ring", z("on_ring"), 1.5, 0.03)
        near("the way of a sliding box", w.model("slider").position[0], 3 ** 2 / (2 * 0.3 * 9.8), 0.03)
        near("what an IMU at rest feels", felt[-1] if felt else math.nan, 9.8, 0.01)
    if (ROOT / "assets/models/airfield_ground").exists():  # made by scripts/assets
        os.environ["GZ_SIM_RESOURCE_PATH"] = str(ROOT / "assets/models")
        with robosim.World(str(ROOT / "worlds/airfield.sdf"), physics=engine) as w:
            # Smaller than a triangle of the ground, and on two rails, as a drone stands.
            rails = "".join(f'<collision name="c{y}"><pose>0 {y} 0 0 0 0</pose><geometry><box><size>0.3 0.02 0.02</size></box></geometry></collision>' for y in (-.15, .15))
            table = ('<sdf version="1.9"><model name="NAME"><link name="link"><inertial><pose>0 0 0.2 0 0 0</pose><mass>2</mass><inertia><ixx>.02</ixx><iyy>.02</iyy><izz>.04</izz></inertia>'
                     f"</inertial>{rails}</link></model></sdf>")
            models = [w.spawn(table.replace("NAME", f"t{i}"), f"t{i}", (-60 + 7.3 * i, -40 - 3.1 * i, 0.05)) for i in range(8)]
            w.step(1500)
            fastest = 0
            for _ in range(100):
                w.step(1)
                fastest = max(fastest, *(abs(v) for m in models for part in m.velocity for v in part))
            near("things on a height map stand still, m/s and rad/s", fastest, 0, 0.001)
            near("  at the height of the ground", max(abs(m.position[2] - 0.01) for m in models), 0, 0.03)
    return not bad and not math.isnan(felt[-1] if felt else math.nan)


def jointed(name, y, kind, axis, plugins="", sensor="", com="0.2 0 0", mass=1):
    """A post that stands in the world and a link that a joint holds to it, 5 m high."""
    return (f'<model name="{name}"><pose>0 {y} 5 0 0 0</pose><link name="post"><inertial><mass>5</mass></inertial></link><joint name="stand" type="fixed"><parent>world</parent><child>post</child></joint>'
            f'<link name="arm"><inertial><pose>{com} 0 0 0</pose><mass>{mass}</mass><inertia><ixx>.01</ixx><iyy>.01</iyy><izz>.01</izz></inertia></inertial></link>'
            f'<joint name="j" type="{kind}"><parent>post</parent><child>arm</child>{axis}{sensor}</joint>'
            f'<plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher"/>{plugins}</model>')


def axis(xyz="0 1 0", low="", high="", dynamics=""):
    limit = f"<limit><lower>{low}</lower><upper>{high}</upper></limit>" if low else ""
    return f"<axis><xyz>{xyz}</xyz>{limit}<dynamics>{dynamics}</dynamics></axis>"


def joints(folder, engine):
    motor = '<plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController"><joint_name>j</joint_name><initial_velocity>5</initial_velocity></plugin>'
    push = '<plugin filename="gz-sim-apply-joint-force-system" name="gz::sim::systems::ApplyJointForce"><joint_name>j</joint_name></plugin>'
    felt = ('<sensor name="ft" type="force_torque"><always_on>true</always_on><update_rate>100</update_rate><topic>/ft</topic>'
            "<force_torque><frame>child</frame><measure_direction>parent_to_child</measure_direction></force_torque></sensor>")
    parts = [
        '<physics type="ode"><max_step_size>0.002</max_step_size><real_time_factor>0</real_time_factor></physics><gravity>0 0 -9.8</gravity>',
        '<plugin filename="gz-sim-forcetorque-system" name="gz::sim::systems::ForceTorque"/>',
        jointed("motor", 0, "revolute", axis(), motor),
        jointed("wheel", 2, "revolute", axis("0 0 1", dynamics="<damping>0.1</damping>"), push, com="0 0 0"),
        jointed("spring", 4, "revolute", axis(dynamics="<damping>0.5</damping><spring_stiffness>10</spring_stiffness>")),
        jointed("stop", 6, "revolute", axis(low="-2", high="0.5")),
        jointed("late_stop", 8, "revolute", axis("0 0 1", low="-1", high="15"), push, com="0 0 0"),
        jointed("slide", 10, "prismatic", axis("0 0 1", low="-0.3", high="1")),
        jointed("scale", 12, "fixed", "", "", felt, "0.5 0 0", 2)]
    file = folder / f"{engine}_joints.sdf"
    file.write_text(f'<sdf version="1.9"><world name="joints">{"".join(parts)}</world></sdf>')
    from gz.msgs10.double_pb2 import Double
    from gz.msgs10.model_pb2 import Model
    from gz.msgs10.wrench_pb2 import Wrench
    from gz.transport13 import Node
    node, now, scale, bad = Node(), {}, [], []

    def state(m):
        for j in m.joint:
            if j.name == "j":
                now[m.name] = j.axis1.position, j.axis1.velocity
    for name in ("motor", "wheel", "spring", "stop", "late_stop", "slide"):
        node.subscribe(Model, f"/world/joints/model/{name}/joint_state", state)
    node.subscribe(Wrench, "/ft", lambda m: scale.append((m.force.z, m.torque.y)))
    pushes = [node.advertise(f"/model/{name}/joint/j/cmd_force", Double) for name in ("wheel", "late_stop")]

    def near(what, value, wanted, most):
        fine = abs(value - wanted) <= most
        print(f"{'ok  ' if fine else 'FAIL'} {engine:8s} {what}: {value:.3f} ({wanted:.3f})", flush=True)
        if not fine:
            bad.append(what)

    with robosim.World(str(file), physics=engine) as w:
        w.step(1)
        for p in pushes:
            p.publish(Double(data=1.0))
        time.sleep(0.5)  # until the messages are there
        w.step(2500)
        time.sleep(0.5)
        gone = (math.nan, math.nan)
        near("a motor that turns an arm, rad/s", now.get("motor", gone)[1], 5, 0.02)
        near("a wheel under 1 Nm with a damping of 0.1, rad/s", now.get("wheel", gone)[1], 10, 0.1)
        near("an arm on a spring, rad", now.get("spring", gone)[0], 0.1925, 0.002)
        near("an arm that falls to its stop, rad", now.get("stop", gone)[0], 0.5, 0.01)
        near("a wheel that stops after two turns, rad", now.get("late_stop", gone)[0], 15, 0.05)
        near("a slide that falls to its end, m", now.get("slide", gone)[0], -0.3, 0.005)
        force, torque = scale[-1] if scale else gone
        near("the force that holds 2 kg, N", force, 19.6, 0.05)
        near("  its torque with an arm of 0.5 m, Nm", torque, -9.8, 0.05)
    return not bad


if __name__ == "__main__":
    good = [test(pathlib.Path(sys.argv[1]).resolve(), e) for e in sys.argv[2:] for test in (check, joints)]
    print("ok" if all(good) else "FAIL")
    sys.stdout.flush()
    os._exit(0 if all(good) else 1)

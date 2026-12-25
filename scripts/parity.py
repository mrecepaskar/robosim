#!/usr/bin/env python3
"""Runs the example worlds of Gazebo, with the commands their comments suggest, in robosim and in Gazebo as installed, and compares
where everything is afterwards and what was said on the topics.

usage: scripts/parity.py [--out FOLDER] [--jobs N] [WORLD ...]     writes FOLDER/table.md
Gazebo's renderer is left out (cameras are compared elsewhere: docs/sensors.md), so this needs no graphics card."""
import argparse
import concurrent.futures
import math
import os
import re
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORLDS = "/usr/share/gz/gz-sim8/worlds"
TWIST, DOUBLE, EMPTY, MOTORS = "gz.msgs.Twist", "gz.msgs.Double", "gz.msgs.Empty", "gz.msgs.Actuators"
BLUE = "/model/vehicle_blue/cmd_vel"


def cmd(topic, kind, text, step=100):
    return f"{step}|{topic}|{kind}|{text}"


def trajectory(joints, *points):
    names = " ".join(f'joint_names: "{j}"' for j in joints)
    return names + "".join(" points { %s time_from_start { sec: %d nsec: %d } }" % (p, int(t), int(t % 1 * 1e9)) for t, p in points)


COMMANDS = {
    "ackermann_steering": [cmd(BLUE, TWIST, "linear: {x: 0.5}, angular: {z: 0.1}")],
    "advanced_lift_drag_system": [cmd("/advanced_lift_drag_demo_model/command/motor_speed", MOTORS, "velocity:[2000]")],
    "apply_joint_force": [cmd("/model/joint_force_example/joint/j1/cmd_force", DOUBLE, "data: 0.001")],
    "apply_link_wrench": [cmd("/world/apply_link_wrench/wrench", "gz.msgs.EntityWrench", "entity: {name: 'cylinder', type: MODEL}, wrench: {force: {y: 1000, z: 10000}}")],
    "auv_controls": [cmd("/model/tethys/joint/vertical_fins_joint/0/cmd_pos", DOUBLE, "data: -0.17"), cmd("/model/tethys/joint/propeller_joint/cmd_thrust", DOUBLE, "data: -31")],
    "breadcrumbs": [cmd(BLUE, TWIST, "linear: {x: 0.5}"), cmd("/B1/deploy", EMPTY, "unused: true", 1000), cmd("/B2/deploy", EMPTY, "unused: true", 2000)],
    "buoyancy_engine": [cmd("/model/buoyant_box/buoyancy_engine/", DOUBLE, "data: 0.003")],
    "buoyancy": [cmd("/model/submarine/joint/propeller_joint/cmd_force", DOUBLE, "data: 1.2")],
    "conveyor": [cmd("/model/conveyor/link/base_link/track_cmd_vel", DOUBLE, "data: 1.0")],
    "detachable_joint": [cmd(BLUE, TWIST, "linear: {x: 0.5}"), cmd("/B1/detach", EMPTY, "unused: true", 1000), cmd("/B2/detach", EMPTY, "unused: true", 2000)],
    "diff_drive": [cmd(BLUE, TWIST, "linear: {x: 0.5}, angular: {z: 0.05}"), cmd("/model/vehicle_green/cmd_vel", TWIST, "linear: {x: 1.0}, angular: {z: -0.1}")],
    "diff_drive_skid": [cmd(BLUE, TWIST, "linear: {x: 0.5}, angular: {z: 0.05}")],
    "dvl_world": [cmd("/model/tethys/joint/propeller_joint/cmd_thrust", DOUBLE, "data: -31")],
    "elevator": [cmd("/model/elevator/cmd", "gz.msgs.Int32", "data: 2")],
    "empty": [cmd("/world/empty/create", "gz.msgs.EntityFactory->gz.msgs.Boolean", "sdf: '<sdf version=\"1.6\"><model name=\"ball\"><pose>0 0 3 0 0 0</pose><link name=\"l\"><collision name=\"c\"><geometry><sphere><radius>0.5</radius></sphere></geometry></collision></link></model></sdf>'")],
    "ground_spacecraft_testbed": [cmd("/kth_freeflyer/command/duty_cycle", MOTORS, "normalized:[1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]")],
    "joint_controller": [cmd("/model/joint_controller_demo/joint/j1/cmd_vel", DOUBLE, "data: 10.0"), cmd("/model/joint_controller_demo_2/joint/j1/cmd_vel", DOUBLE, "data: -1.0")],
    "joint_position_controller": [cmd("/rotor_cmd", DOUBLE, "data: 1.0")],
    "joint_trajectory_controller": [
        cmd("/model/RR_position_control/joint_trajectory", "gz.msgs.JointTrajectory", trajectory(["RR_position_control_joint1", "RR_position_control_joint2"], (0.6, "positions: -0.7854 positions: 1.5708"), (1.6, "positions: 1.5708 positions: -0.7854"))),
        cmd("/model/RR_velocity_control/joint_trajectory", "gz.msgs.JointTrajectory", trajectory(["RR_velocity_control_joint1", "RR_velocity_control_joint2"], (0.6, "velocities: 1 velocities: 1"), (2.4, "velocities: 2 velocities: -1")))],
    "levels": [cmd(BLUE, TWIST, "linear: {x: 4.0}")],
    "lift_drag": [cmd("/model/lift_drag_demo_model/joint/rod_1_joint/cmd_force", DOUBLE, "data: 0.7")],
    "lift_drag_nested": [cmd("/model/lift_drag_demo_model/joint/rod_1_joint/cmd_force", DOUBLE, "data: 0.7")],
    "lift_drag_battery": [cmd("/model/lift_drag_demo_model/joint/rod_1_joint/cmd_force", DOUBLE, "data: 0.7")],
    "linear_battery_demo": [cmd(BLUE, TWIST, "linear: {x: 6.0} angular: {z: 0.4}"), cmd("/model/vehicle_blue/battery/linear_battery/recharge/start", "gz.msgs.Boolean->gz.msgs.Empty", "data: true", 2000)],
    "logical_audio_sensor_plugin": [cmd("/model/blue_box/sensor/source_1/play", "gz.msgs.Empty->gz.msgs.Boolean", "unused: false")],
    "mecanum_drive": [cmd(BLUE, TWIST, "linear: {x: 0.5, y: 0.5}")],
    "multicopter_velocity_control": [cmd("/X3/gazebo/command/twist", TWIST, "linear: {z: 0.5}"), cmd("/X4/gazebo/command/twist", TWIST, "linear: {x: 0.3 z: 0.5}")],
    "nested_model_joint_positions": [cmd(f"/{m}/cmd_rotor", DOUBLE, "data: 1") for m in ("model1", "model2", "model21", "model3", "model31", "model32")],
    "optical_tactile_sensor_plugin": [cmd("/optical_tactile_plugin/enable", "gz.msgs.Boolean->gz.msgs.Empty", "data: false")],
    "pendulum_links": [cmd("/model/double_pendulum_with_base/link/lower_link/cmd_vel", TWIST, "angular: {x: 0.5}")],
    "performer_detector": [cmd(BLUE, TWIST, "linear: {x: 2}")],
    "plane_propeller_demo": [cmd("/model/propeller_plane/joint/rod_1_joint/cmd_force", DOUBLE, "data: 70")],
    "quadcopter": [cmd("/X3/gazebo/command/motor_speed", MOTORS, "velocity:[700, 700, 700, 700]")],
    "skid_steer_mecanum": [cmd(BLUE, TWIST, "linear: {x: 0.5}, angular: {z: 0.05}")],
    "spacecraft": [cmd("/dart/command/duty_cycle", MOTORS, "normalized:[1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]")],
    "spherical_coordinates": [cmd("/world/spherical_coordinates/set_spherical_coordinates", "gz.msgs.SphericalCoordinates->gz.msgs.Boolean", "surface_model: EARTH_WGS84, latitude_deg: 35.6, longitude_deg: 140.1, elevation: 10.0")],
    "touch_plugin": [cmd("/white_touches_only_green/enable", "gz.msgs.Boolean->gz.msgs.Empty", "data: true")],
    "track_drive": [cmd(BLUE, TWIST, "linear: {x: 0.5}, angular: {z: 0.7}"), cmd("/model/vehicle_green/cmd_vel", TWIST, "linear: {x: 1.0}, angular: {z: -0.8}")],
    "tracked_vehicle_simple": [cmd("/model/simple_tracked/cmd_vel", TWIST, "linear: {x: 0.5}, angular: {z: 0.2}")],
    "trajectory_follower": [cmd("/model/box/trajectory_follower/pause", "gz.msgs.Boolean", "data: true", 1500)],
    "triggered_publisher": [cmd("/start", EMPTY, "unused: true")],
    "trisphere_cycle_wheel_slip": [cmd("/model/trisphere_cycle0/cmd_vel", TWIST, "linear: {x: 2}"), cmd("/model/trisphere_cycle1/cmd_vel", TWIST, "linear: {x: 2}")],
    "velocity_control": [cmd(BLUE, TWIST, "linear: {x: 0.5}, angular: {z: 0.05}"), cmd("/model/vehicle_green/cmd_vel", TWIST, "linear: {x: 1.0}, angular: {z: -0.1}")],
    "wind": [cmd("/world/wind_demo/wind/", "gz.msgs.Wind", "linear_velocity: {x:-50, y:50}, enable_wind: true")],
}
# Topics and pictures of a renderer or of the window, and those that say how fast the computer is.
QUIET = re.compile(r"/(stats|clock|state|changed_state|performance_metrics|state_async|scene/\w+|material_color|light_config|playback|gui/.*|pose/info|dynamic_pose/info|tf|deletion|lift)$|^/(gui|stats|clock|gazebo/resource)")
SLOW = {"boxes_stack": 300, "3k_shapes": 300, "shapes_population": 500, "actors_population": 500, "multi_lrauv_race": 1500}


def run(side, name, folder, steps):
    text = open(f"{WORLDS}/{name}.sdf").read()
    # Without the renderer.
    text = text.replace('<sdf version="1.12">', '<sdf version="1.11">')  # Harmonic's own reader does not know it
    text = re.sub(r"<plugin[^>]*?gz-sim-sensors-system[^>]*?/>|<plugin[^>]*?gz-sim-sensors-system.*?</plugin>", "", text, flags=re.S)
    world, orders = f"{folder}/{name}.sdf", f"{folder}/{name}.txt"
    if side == "gazebo":
        open(world, "w").write(text)
        open(orders, "w").write("\n".join(COMMANDS.get(name, [])))
    # A home of its own, since some worlds write logs there; the models that were fetched once are shared.
    home = f"{folder}/home_{side}_{name}"
    os.makedirs(f"{home}/.gz", exist_ok=True)
    if not os.path.lexists(f"{home}/.gz/fuel"):
        os.symlink(os.path.expanduser("~/.gz/fuel"), f"{home}/.gz/fuel")
    env = {"HOME": home, "PATH": "/usr/bin:/bin", "GZ_PARTITION": f"parity_{side}_{name}", "GZ_IP": "127.0.0.1", "GZ_SIM_RESOURCE_PATH": WORLDS, "ROBOSIM_VIBRATION": "0",
           "GZ_SIM_SERVER_CONFIG_PATH": "/usr/share/gz/gz-sim8/server.config"}  # what `gz sim` loads when a world names no systems
    try:
        got = subprocess.run([f"{ROOT}/build/parity", side, world, str(steps), orders], env=env, cwd=folder, capture_output=True, text=True, timeout=150)
        out, errors, code = got.stdout, got.stderr, got.returncode
    except subprocess.TimeoutExpired as late:
        out, errors, code = "", str(late), "timeout"
    open(f"{folder}/{name}.{side}.log", "w").write(out + "\n--- stderr\n" + errors)
    links, topics = {}, {}
    for line in out.splitlines():
        part = line.split("|", 4)
        if part[0] == "link":
            links[part[1]] = [float(v) for v in part[2].split()]
        elif part[0] == "topic":
            topics[part[1]] = (part[2], int(part[3]), part[4])
    return code, links, topics, errors


def numbers(text):
    text = re.sub(r"(header|stamp) \{(?:[^{}]|\{(?:[^{}]|\{[^{}]*\})*\})*\}", "", text)
    text = re.sub(r"\bid: \d+", "", text)
    return [float(v) for v in re.findall(r"(?<=: )-?\d+\.?\d*(?:e[-+]?\d+)?", text)]


def compare(name, folder, other):
    steps = SLOW.get(name, 3000)
    a, b = run("gazebo", name, folder, steps), run(other, name, folder, steps)
    notes = []
    if a[0] or b[0]:
        return name, None, f"gazebo: {a[0]}, robosim: {b[0]}"
    lost = sorted(set(a[1]) - set(b[1]))
    if lost:
        notes.append(f"links missing: {', '.join(lost[:4])}")
    away, where = 0, ""
    for link in set(a[1]) & set(b[1]):
        d = math.dist(a[1][link][:3], b[1][link][:3])
        if not d <= away:
            away, where = d, link
    said = [t for t in a[2] if not QUIET.search(t)]
    silent = [t for t in said if t not in b[2]]
    if silent:
        notes.append("topics missing: " + ", ".join(silent[:4]))
    same = 0
    for t in said:
        if t not in b[2]:
            continue
        (kind, count, text), (kind2, count2, text2) = a[2][t], b[2][t]
        if kind != kind2:
            notes.append(f"{t}: {kind2} instead of {kind}")
        elif abs(count - count2) > max(3, 0.05 * count):
            notes.append(f"{t}: {count2} messages instead of {count}")
        else:
            x, y = numbers(text), numbers(text2)
            worst = max((abs(p - q) / max(1, abs(p)) for p, q in zip(x, y)), default=0)
            if len(x) != len(y):
                notes.append(f"{t}: {len(y)} numbers instead of {len(x)}")
            elif worst > 0.02:
                notes.append(f"{t}: differs by {worst:.3g}")
            else:
                same += 1
    if where and not away < 0.02:
        notes.insert(0, f"{where} is {away:.3g} m away")
    bad = [l for l in b[3].splitlines() if re.search(r"\[Err\]|Error|Could not|Failed", l) and l not in a[3]]
    if bad:
        notes.append("says: " + re.sub(r"\x1b\[[0-9;]*m", "", bad[0])[:160])
    return name, (len(a[1]), away, len(said), same), "; ".join(notes)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", default=f"{ROOT}/logs/parity")
    p.add_argument("--jobs", type=int, default=5)
    p.add_argument("--itself", action="store_true", help="compare Gazebo with itself: what differs then is chance")
    p.add_argument("worlds", nargs="*")
    a = p.parse_args()
    os.makedirs(a.out, exist_ok=True)
    names = a.worlds or sorted(f[:-4] for f in os.listdir(WORLDS) if f.endswith(".sdf") and os.path.getsize(f"{WORLDS}/{f}"))
    rows, wrong = [], 0
    with concurrent.futures.ThreadPoolExecutor(a.jobs) as pool:
        for name, numbers_, notes in pool.map(lambda n: compare(n, os.path.abspath(a.out), "gazebo" if a.itself else "robosim"), names):
            if numbers_:
                rows.append(f"| {name} | {numbers_[0]} | {numbers_[1] * 1000:.2g} | {numbers_[3]}/{numbers_[2]} | {notes} |")
            else:
                rows.append(f"| {name} | | | | {notes} |")
            wrong += bool(notes)
            print(rows[-1], flush=True)
    with open(f"{a.out}/table.md", "w") as f:
        f.write("| World | Links | Furthest apart (mm) | Topics alike | Remarks |\n|---|---|---|---|---|\n" + "\n".join(rows) + "\n")
    print(f"{len(rows)} worlds, {len(rows) - wrong} without remarks")
    return 0


if __name__ == "__main__":
    sys.exit(main())

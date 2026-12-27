#!/usr/bin/env python3
"""Flies vehicles with PX4, all at once in one world without pictures: take off, hover, go somewhere fast, come back, land.

usage: vehicle_test.py [--package DIR] [--world airfield] [--height 10] [--far 60] [--first 20] [--keep FOLDER] VEHICLE...
Prints for each what it did, and PASS or FAIL. Needs pymavlink. A vehicle with AIRFRAME 4003 in its px4.params is an aeroplane: it takes off
along the runway, or from the hand or a catapult where its model says so, circles, and lands there."""
import argparse
import json
import math
import os
import pathlib
import subprocess
import sys
import tempfile
import threading
import time

os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil  # noqa: E402

M = mavutil.mavlink
a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
a.add_argument("--package", default=str(pathlib.Path(__file__).resolve().parents[1] / "dist/robosim"))
a.add_argument("--world", default="airfield")
a.add_argument("--height", type=float, default=10)
a.add_argument("--far", type=float, default=60)
a.add_argument("--first", type=int, default=20, help="number of the first PX4")
a.add_argument("--speed", type=float, default=1, help="times real time")
a.add_argument("--keep", type=pathlib.Path)
a.add_argument("--speeds", default="", help="for aeroplanes: circle at each of these airspeeds (m/s, 13,16,20), then glide at them with the motor off, and leave the log for compare_planes.py")
a.add_argument("vehicles", nargs="+")
a = a.parse_args()
package = pathlib.Path(a.package).resolve()
work = a.keep.resolve() if a.keep else pathlib.Path(tempfile.mkdtemp(prefix="vehicle_test_"))
work.mkdir(parents=True, exist_ok=True)
environment = dict(os.environ, GZ_PARTITION=f"robosim_vehicle_test_{a.first}", GZ_IP="127.0.0.1", XDG_STATE_HOME=str(work / "state"), PATH=f"{package}/bin:/usr/bin:/bin", ROBOSIM_VIDEO_PORT="0")
environment.pop("LD_LIBRARY_PATH", None)
trees = os.environ.get("PX4_BUILD", str(package / "px4"))
px4, etc = (f"{trees}/bin/px4", f"{trees}/etc")


def gz(*words, timeout=6):
    try:
        return subprocess.run([f"{package}/bin/gz", *words], env=environment, capture_output=True, text=True, timeout=timeout).stdout
    except subprocess.TimeoutExpired:
        return ""


def tell(what, words):
    out = gz("service", "-s", f"/world/{a.world}/{what}/set", "--reqtype", "gz.msgs.StringMsg", "--reptype", "gz.msgs.StringMsg", "--timeout", "2000", "--req", f'data: "{words}"')
    return dict(w.split("=", 1) for w in out.replace('"', " ").split() if "=" in w)


class Vehicle:
    def __init__(self, name, number, x, y):
        self.name, self.number, self.at = name, number, (x, y)
        folder = package / "vehicles" / name
        ours = (folder / "px4.params").is_file()
        self.parameters = {}
        if ours:
            rows = [r.split("#")[0].strip() for r in (folder / "px4.params").read_text().splitlines()]
            self.parameters = dict(r.split("=", 1) for r in rows if "=" in r)
        self.frame = self.parameters.pop("AIRFRAME", None)
        if self.frame is None:
            self.frame = next(f.name.split("_")[0] for f in pathlib.Path(etc, "init.d-posix/airframes").iterdir() if f.name.endswith(f"_gz_{name}"))
        self.models = folder.parent if ours else package / "px4/models"
        self.own_battery = ours and "<robosim:battery" in (folder / "model.sdf").read_text()
        self.home = work / f"px4_{number}"
        self.home.mkdir(exist_ok=True)
        self.model = f"{name}_{number}"
        self.notes, self.said, self.ok = [], [], False
        self.port = 15000 + 2 * number

    def start(self):
        e = dict(environment, PX4_GZ_STANDALONE="1", PX4_GZ_WORLD=a.world, PX4_GZ_MODELS=str(self.models), PX4_GZ_WORLDS=str(package / "worlds"), PX4_SYS_AUTOSTART=self.frame,
                 PX4_SIM_MODEL=f"gz_{self.name}", PX4_GZ_NO_FOLLOW="1", PX4_GZ_MODEL_POSE=f"{self.at[0]},{self.at[1]},0.02", PX4_PARAM_NAV_DLL_ACT="0", PX4_PARAM_COM_RC_IN_MODE="4", PX4_PARAM_FW_LND_USETER="0")
        for key, value in self.parameters.items():
            e.setdefault(f"PX4_PARAM_{key.strip()}", value.strip())
        if self.own_battery:
            e["PX4_PARAM_SIM_BAT_DRAIN"] = "0"
        self.log = open(self.home / "px4.log", "w")
        self.process = subprocess.Popen([px4, "-i", str(self.number), "-d", etc], cwd=self.home, env=e, stdin=subprocess.DEVNULL, stdout=self.log, stderr=subprocess.STDOUT)

    def shell(self, program, *words):
        try:
            return subprocess.run([f"{trees}/bin/px4-{program}", "--instance", str(self.number), *words], env=environment, capture_output=True, text=True, timeout=10).stdout
        except subprocess.TimeoutExpired:
            return ""

    def connect(self):
        end = time.time() + 60
        while "Ready for takeoff" not in (self.home / "px4.log").read_text(errors="replace"):
            if time.time() > end or self.process.poll() is not None:
                self.connected = False
                raise RuntimeError("PX4 is not ready: " + " | ".join((self.home / "px4.log").read_text(errors="replace").splitlines()[-4:]))
            time.sleep(0.5)
        if self.own_battery:
            self.check("cells" in tell("battery", f"model={self.model} px4={self.number}"), "its battery does not answer")
        self.shell("mavlink", "start", "-x", "-u", str(self.port), "-o", str(self.port + 1), "-t", "127.0.0.1", "-m", "onboard", "-r", "60000")
        self.link = mavutil.mavlink_connection(f"udpin:127.0.0.1:{self.port + 1}", source_system=250, source_component=190)
        self.link.wait_heartbeat(timeout=10)
        self.last, self.track = {}, []
        for kind, rate in ((M.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 20), (M.MAVLINK_MSG_ID_ATTITUDE, 20), (M.MAVLINK_MSG_ID_VFR_HUD, 5), (M.MAVLINK_MSG_ID_EXTENDED_SYS_STATE, 5), (M.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 5)):
            self.command(M.MAV_CMD_SET_MESSAGE_INTERVAL, kind, 1e6 / rate)
        self.look(1.5)
        g = self.last["GLOBAL_POSITION_INT"]
        self.start_at = (g.lat, g.lon, g.alt / 1000)

    def look(self, seconds, until=None):
        """Receives for so long, of simulated time, or until something is true; the rows of the track."""
        begin, first, wall = None, len(self.track), time.time()
        while time.time() < wall + seconds * 3 / min(a.speed, 1) + 5:
            m = self.link.recv_match(blocking=True, timeout=0.5)
            if m is None:
                continue
            self.last[m.get_type()] = m
            if m.get_type() == "STATUSTEXT":
                self.said.append(m.text)
            if m.get_type() == "LOCAL_POSITION_NED" and "ATTITUDE" in self.last:
                t, r = m.time_boot_ms / 1000, self.last["ATTITUDE"]
                throttle = self.last["VFR_HUD"].throttle if "VFR_HUD" in self.last else 0
                begin = begin or t
                self.track.append((t, m.x, m.y, -m.z, math.hypot(m.vx, m.vy), -m.vz, r.roll, r.pitch, throttle, math.degrees(math.acos(max(-1, min(1, math.cos(r.roll) * math.cos(r.pitch)))))))
                if until and until(self.track[-1]):
                    return self.track[first:]
                if t > begin + seconds:
                    break
        return self.track[first:] if until is None else None

    def command(self, number, *values):
        values = (list(values) + [0] * 7)[:7]
        self.link.mav.command_long_send(self.number + 1, 1, number, 0, *values)

    def go(self, north, east, height, speed=-1):
        lat = self.start_at[0] + north / 6371000 * 180 / math.pi * 1e7
        lon = self.start_at[1] + east / 6371000 / math.cos(math.radians(lat / 1e7)) * 180 / math.pi * 1e7
        self.link.mav.command_int_send(self.number + 1, 1, M.MAV_FRAME_GLOBAL, M.MAV_CMD_DO_REPOSITION, 0, 0, speed, 1, 0, math.nan, int(lat), int(lon), self.start_at[2] + height)

    def fly(self):
        try:
            self.connect()
            {"4003": self.aeroplane, "4004": self.convertible}.get(self.frame, self.copter)()
            self.ok = not self.notes
        except Exception as error:  # noqa: BLE001: one that fails must not stop the others
            self.notes.append(f"{type(error).__name__}: {error}")

    def check(self, true, words):
        if not true:
            self.notes.append(words)

    def leave(self):
        for _ in range(12):  # its filter needs a while after the start; until then PX4 refuses
            self.shell("commander", "takeoff")
            self.look(1)
            if self.last["HEARTBEAT"].base_mode & 128:
                return
            self.look(4)
        raise RuntimeError("PX4 does not arm: " + (self.home / "px4.log").read_text(errors="replace").strip().splitlines()[-1])

    def copter(self):
        self.shell("param", "set", "MIS_TAKEOFF_ALT", str(a.height))
        self.leave()
        climbed = self.look(40, lambda r: r[3] > a.height - 0.5)
        if climbed is None:
            self.notes.append(f"did not climb: {self.track[-1][3]:.1f} m")
            return
        self.look(5)
        rows = self.look(8)
        middle = [sum(r[k] for r in rows) / len(rows) for k in range(10)]
        self.wobble = max(math.dist(r[1:4], middle[1:4]) for r in rows)
        self.shake = math.degrees(math.sqrt(sum((r[6] - middle[6]) ** 2 + (r[7] - middle[7]) ** 2 for r in rows) / len(rows)))
        self.throttle = middle[8]
        battery = tell("battery", f"model={self.model}")
        self.watts = float(battery.get("power", "nan").rstrip("W"))
        self.left = battery
        self.go(0, 0, a.height + 0.01)
        self.look(1)
        self.go(a.far, 0, a.height)
        away = self.look(60, lambda r: r[1] > a.far - 1 and r[4] < 0.7)
        self.check(away is not None, f"did not arrive: {self.track[-1][1]:.0f} of {a.far:.0f} m")
        rows = away or self.track[-200:]
        self.fast, self.tilt = max(r[4] for r in rows), max(r[9] for r in rows)
        rows = rows + self.look(4)
        self.over = max(r[1] for r in rows) - a.far
        self.sag = a.height - min(r[3] for r in rows)
        self.go(0, 0, a.height)
        self.look(60, lambda r: abs(r[1]) < 1 and r[4] < 0.7)
        self.shell("commander", "land")
        down = self.look(60, lambda r: self.last.get("EXTENDED_SYS_STATE") is not None and self.last["EXTENDED_SYS_STATE"].landed_state == 1)
        self.check(down is not None, "did not land")
        self.look(3)
        self.check(self.wobble < 0.5, f"hovers within {self.wobble:.2f} m")
        self.check(self.shake < 1.5, f"shakes by {self.shake:.1f} degrees")
        self.check(self.over < 3, f"{self.over:.1f} m too far")
        self.check(self.sag < 2.5, f"sank {self.sag:.1f} m")
        self.check(self.track[-1][9] < 15, f"lies at {self.track[-1][9]:.0f} degrees")

    def sum(self, rows, k):
        return sum(r[k] for r in rows) / len(rows)

    def circle(self, seconds=25):
        """How well it keeps its height, speed and attitude on its way."""
        rows = self.look(seconds)
        heights = [r[3] for r in rows]
        self.words += f"flies {self.sum(rows, 4):4.1f} m/s at {self.sum(rows, 8):3.0f} % within {max(heights) - min(heights):.1f} m of height; "
        rate = [math.degrees(math.hypot(b[6] - a_[6], b[7] - a_[7])) / max(b[0] - a_[0], 1e-3) for a_, b in zip(rows, rows[1:])]
        rough = math.sqrt(sum(r * r for r in rate) / len(rate))
        self.words += f"turns at {rough:.1f} deg/s rms; "
        self.check(max(heights) - min(heights) < 14, f"height goes up and down by {max(heights) - min(heights):.0f} m")
        self.check(rough < 12, f"shakes: {rough:.0f} deg/s")
        return rows

    def aeroplane(self):
        self.words = ""
        self.leave()
        height = float(self.parameters.get("MIS_TAKEOFF_ALT", 30))
        first = self.track[-1]
        up = self.look(120, lambda r: r[3] > height * .8)
        if up is None:
            self.notes.append(f"did not climb: {self.track[-1][3]:.1f} m, {math.hypot(self.track[-1][1] - first[1], self.track[-1][2] - first[2]):.0f} m away, {self.track[-1][9]:.0f} degrees")
            return
        air = next(r for r in self.track if r[3] > first[3] + 5)
        self.words += f"5 m up after {math.hypot(air[1] - first[1], air[2] - first[2]):.0f} m; "
        self.look(12)
        # A circle beside the field; `go` counts north and east, the runway lies to the east.
        self.go(150 - 250 * self.lane, 100, max(45, height) + 12 * self.lane)
        self.look(18)
        self.circle()
        if a.speeds:
            self.speeds([float(v) for v in a.speeds.split(",")])
        self.mission(self.landing())
        down = self.look(180, lambda r: self.last.get("EXTENDED_SYS_STATE") is not None and self.last["EXTENDED_SYS_STATE"].landed_state == 1)
        self.check(down is not None, f"did not land: {self.track[-1][3]:.0f} m up")
        if down:
            touch = next((k for k in range(len(self.track) - 1, 0, -1) if self.track[k][3] > first[3] + 1.0), 0)
            q = self.track[touch]
            self.words += f"comes down at {q[4]:.0f} m/s and {-q[5]:.1f} m/s, stops after {math.hypot(self.track[-1][1] - q[1], self.track[-1][2] - q[2]):.0f} m"
            self.check(-q[5] < 3, f"hits the ground with {-q[5]:.1f} m/s")
            self.check(self.track[-1][9] < 45, f"lies at {self.track[-1][9]:.0f} degrees")

    def speeds(self, speeds):
        """Level flight at each speed, then a glide at each: what compare_planes.py takes the drag and the power from."""
        north, east, base = 150 - 250 * self.lane, 100, max(110, float(self.parameters.get("MIS_TAKEOFF_ALT", 30)) + 60)
        # Speed before height, and any speed that is asked for.
        self.shell("param", "set", "FW_AIRSPD_MIN", str(min(speeds + [float(self.parameters.get("FW_AIRSPD_MIN", 10))]) - 1))
        self.shell("param", "set", "FW_AIRSPD_MAX", str(max(speeds + [float(self.parameters.get("FW_AIRSPD_MAX", 20))]) + 2))
        motor = lambda low, high: (self.shell("param", "set", "SIM_GZ_EC_MIN1", low), self.shell("param", "set", "SIM_GZ_EC_MAX1", high))  # both 0: off, and the log tells it
        fast = lambda v: self.command(M.MAV_CMD_DO_CHANGE_SPEED, 0, v, -1)
        self.go(north, east, base)
        self.look(60, lambda r: r[3] > base - 5)
        for v in speeds:
            fast(v)
            self.look(30)
        for v in speeds:
            fast(max(v, float(self.parameters.get("FW_AIRSPD_TRIM", 15))))
            self.go(north, east, base + 130)
            self.look(90, lambda r: r[3] > base + 120)
            fast(v)
            self.look(4)
            self.go(north, east, base - 60)
            self.shell("param", "set", "FW_T_SPDWEIGHT", "2")
            motor("0", "0")
            self.look(60, lambda r: r[3] < base - 40)
            motor(self.parameters.get("SIM_GZ_EC_MIN1", "0"), self.parameters.get("SIM_GZ_EC_MAX1", "1000"))
            self.shell("param", "set", "FW_T_SPDWEIGHT", "1")
            self.go(north, east, base)
            fast(max(v, float(self.parameters.get("FW_AIRSPD_TRIM", 15))))
            self.look(6)
        fast(float(self.parameters.get("FW_AIRSPD_TRIM", 15)))
        self.look(8)

    def place(self, ahead, left, height):
        """Beside where it started, whose runway lies to the east."""
        return (int(self.start_at[0] + left / 6371000 * 180 / math.pi * 1e7), int(self.start_at[1] + ahead / 6371000 / math.cos(math.radians(self.start_at[0] / 1e7)) * 180 / math.pi * 1e7), height)

    def landing(self):
        """In line with the runway and down, as the tool `land` of the MCP server does it."""
        slope = math.tan(math.radians(float(self.parameters.get("FW_LND_ANG", 5))))
        height = 25
        out = height / slope
        return [(M.MAV_CMD_DO_LAND_START, None), (M.MAV_CMD_NAV_WAYPOINT, self.place(-out - 170, 130, height + 8)), (M.MAV_CMD_NAV_WAYPOINT, self.place(-out, 0, height)), (M.MAV_CMD_NAV_LAND, self.place(0, 0, 0))]

    def mission(self, items):
        to = (self.number + 1, 1)
        self.link.mav.mission_count_send(*to, len(items), M.MAV_MISSION_TYPE_MISSION)
        end = time.time() + 15
        while time.time() < end:
            m = self.link.recv_match(type=["MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"], blocking=True, timeout=1)
            if m is None:
                self.link.mav.mission_count_send(*to, len(items), M.MAV_MISSION_TYPE_MISSION)
            elif m.get_type() == "MISSION_ACK":
                if m.type != 0:
                    raise RuntimeError(f"PX4 does not take the mission: {m.type}")
                break
            else:
                number, place = items[m.seq]
                frame = M.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT if place else M.MAV_FRAME_MISSION
                self.link.mav.mission_item_int_send(*to, m.seq, frame, number, m.seq == 0, 1, 0, 0, 0, 0 if place is None else math.nan, *(place or (0, 0, 0)), M.MAV_MISSION_TYPE_MISSION)
        else:
            raise RuntimeError("PX4 did not ask for the mission")
        for _ in range(8):  # it checks the mission for a moment before it takes the mode
            self.shell("commander", "mode", "auto:mission")
            self.look(1.5)
            if self.last["HEARTBEAT"].custom_mode >> 16 & 0xffff == 4 | 4 << 8:
                return
        raise RuntimeError("PX4 does not fly the mission")

    def convertible(self):
        self.words = ""
        self.leave()
        up = self.look(60, lambda r: r[3] > float(self.parameters.get("MIS_TAKEOFF_ALT", 10)) * .9)
        if up is None:
            self.notes.append(f"did not climb: {self.track[-1][3]:.1f} m")
            return
        rows = self.look(8)
        self.words += f"hovers at {self.sum(rows, 8):.0f} % within {max(math.dist(r[1:4], rows[0][1:4]) for r in rows):.1f} m; "
        low = min(r[3] for r in rows)
        self.shell("commander", "transition")
        fast = self.look(40, lambda r: self.last.get("EXTENDED_SYS_STATE") is not None and self.last["EXTENDED_SYS_STATE"].vtol_state == 4)
        if fast is None:
            self.notes.append("does not become an aeroplane")
            return
        self.words += f"an aeroplane after {fast[-1][0] - rows[-1][0]:.0f} s, {low - min(r[3] for r in fast):.1f} m lower; "
        self.go(0, 150, 50)
        self.look(20)
        self.circle(20)
        self.shell("commander", "land")
        down = self.look(200, lambda r: self.last["EXTENDED_SYS_STATE"].landed_state == 1)
        self.check(down is not None, f"did not land: {self.track[-1][3]:.0f} m up")
        self.check(self.track[-1][9] < 15, f"lies at {self.track[-1][9]:.0f} degrees")

    def report(self):
        words = f"{self.name:18s} {'PASS' if self.ok else 'FAIL'}"
        if hasattr(self, "over"):
            words += f"  hover {self.throttle:3.0f} % {self.watts:6.0f} W within {self.wobble:.2f} m, shakes {self.shake:.2f} deg; {self.fast:4.1f} m/s at {self.tilt:2.0f} deg, {self.over:4.1f} m too far, sank {self.sag:.1f} m"
        if hasattr(self, "words"):
            words += "  " + self.words
        return words + ("  -- " + "; ".join(self.notes) if self.notes else "")


vehicles = [Vehicle(v, a.first + i, -40 * (len(a.vehicles) - 1) / 2 + 40 * i, 0) for i, v in enumerate(a.vehicles)]
simulator = subprocess.Popen([f"{package}/robosim", a.world, "--headless"], env=environment, stdin=subprocess.DEVNULL, stdout=open(work / "simulator.log", "w"), stderr=subprocess.STDOUT)
for i, v in enumerate(vehicles):
    v.lane = i
    if v.frame == "4003":  # side by side at the beginning of the runway, which lies along x
        v.at = (0, -45 * i)
try:
    for _ in range(60):
        if "sim_time" in gz("topic", "-e", "-t", f"/world/{a.world}/stats", "-n", "1", timeout=2):
            break
    if a.speed != 1:
        gz("service", "-s", f"/world/{a.world}/set_physics", "--reqtype", "gz.msgs.Physics", "--reptype", "gz.msgs.Boolean", "--timeout", "2000", "--req", f"real_time_factor: {a.speed}, max_step_size: 0.004")
    for v in vehicles:
        v.start()
        time.sleep(0.3)
    crew = [threading.Thread(target=v.fly) for v in vehicles]
    [t.start() for t in crew]
    [t.join() for t in crew]
finally:
    for v in vehicles:
        if hasattr(v, "process"):
            v.process.terminate()
    simulator.terminate()
    simulator.wait(20)
for v in vehicles:
    print(v.report(), flush=True)
    (v.home / "track.json").write_text(json.dumps(getattr(v, "track", [])))
print("PASS" if all(v.ok for v in vehicles) else "FAIL")
sys.exit(not all(v.ok for v in vehicles))

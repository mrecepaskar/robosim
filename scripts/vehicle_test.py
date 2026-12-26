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
            self.aeroplane() if self.frame == "4003" else self.copter()
            self.ok = not self.notes
        except Exception as error:  # noqa: BLE001: one that fails must not stop the others
            self.notes.append(f"{type(error).__name__}: {error}")

    def check(self, true, words):
        if not true:
            self.notes.append(words)

    def copter(self):
        self.shell("param", "set", "MIS_TAKEOFF_ALT", str(a.height))
        self.shell("commander", "takeoff")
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

    def report(self):
        words = f"{self.name:18s} {'PASS' if self.ok else 'FAIL'}"
        if hasattr(self, "over"):
            words += f"  hover {self.throttle:3.0f} % {self.watts:6.0f} W within {self.wobble:.2f} m, shakes {self.shake:.2f} deg; {self.fast:4.1f} m/s at {self.tilt:2.0f} deg, {self.over:4.1f} m too far, sank {self.sag:.1f} m"
        if hasattr(self, "words"):
            words += "  " + self.words
        return words + ("  -- " + "; ".join(self.notes) if self.notes else "")


simulator = subprocess.Popen([f"{package}/robosim", a.world, "--headless"], env=environment, stdin=subprocess.DEVNULL, stdout=open(work / "simulator.log", "w"), stderr=subprocess.STDOUT)
vehicles = [Vehicle(v, a.first + i, -40 * (len(a.vehicles) - 1) / 2 + 40 * i, 0) for i, v in enumerate(a.vehicles)]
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

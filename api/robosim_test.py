#!/usr/bin/env python3
"""Flies a scenario with PX4 in each of its winds and weathers, without a window, and judges every flight.

    robosim test survey                   one that came along, cases, several at once; ends with 0 when all pass
    robosim test survey.toml --case gusts --record

The scenario is a TOML file, docs/scenarios.md. A folder gets report.html, report.json, junit.xml, and for each case the track, PX4's logs and
what everything said. What counts is where the vehicle really was, not where PX4 believed it to be. Needs Python 3.12 and nothing else."""
import argparse
import csv
import html
import json
import math
import os
import re
import shlex
import shutil
import signal
import subprocess
import sys
import threading
import time
import tomllib

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)
import robosim_mcp as agent  # noqa: E402

LIMITS = {  # name: (unless given, what it means)
    "time": (300, "s until all have landed"),
    "off_route": (None, "m beside the way between the points, at most"),
    "landing": (None, "m from where it should land"),
    "touchdown": (2.5, "m/s downwards when it touches the ground"),
    "tilt": (None, "degrees in the air, at most"),
    "battery": (None, "% left at the end, at least; for vehicles with a battery of their own"),
    "apart": (None, "m between two vehicles in the air, at least"),
    "hits": (0, "times that it may touch something else than the ground")}
VEHICLE = {"type", "name", "at", "points", "speed", "land", "reach", "after", "parameters"}
CASE = {"name", "sky", "weather", "temperature", "wind", "events", "limits", "repeat", "parameters", "physics"}


class Wrong(Exception):
    """In the scenario."""


def read(path, own=False):
    """own: a program flies, so points are not needed. The scenario with everything filled in and checked, so that a mistake is told before minutes of flight."""
    try:
        with open(path, "rb") as f:
            s = tomllib.load(f)
    except OSError as e:
        raise Wrong(e.strerror)
    except tomllib.TOMLDecodeError as e:
        raise Wrong(f"not TOML: {e}")

    def only(what, table, names):
        if not isinstance(table, dict):
            raise Wrong(f"{what} must be a table")
        if set(table) - set(names):
            raise Wrong(f"{what} has no {', '.join(sorted(set(table) - set(names)))}; there are: {', '.join(sorted(names))}")

    only("a scenario", s, {"name", "about", "world", "speed", "vehicle", "case", "limits", "events", "parameters", "physics", "program"})
    s.setdefault("name", os.path.splitext(os.path.basename(path))[0])
    s.setdefault("world", "airfield")
    if not isinstance(s.setdefault("program", ""), str):
        raise Wrong('program is a command, such as "python3 my_mission.py"')
    s.setdefault("speed", 1 if s["program"] else 3)  # a program of one's own mostly goes by the clock on the wall
    if not isinstance(s["speed"], (int, float)) or not 0 < s["speed"] <= 20:
        raise Wrong("speed is the pace in times real time, above 0 and at most 20")
    if not s.get("vehicle"):
        raise Wrong("there is no [[vehicle]]")
    count, own = {}, own or s["program"]
    for v in s["vehicle"]:
        only("a vehicle", v, VEHICLE)
        if "type" not in v:
            raise Wrong("a vehicle needs a type, one of robosim --list")
        n = count[v["type"]] = count.get(v["type"], -1) + 1
        v.setdefault("name", f"{v['type']}_{n}")
        at = v.setdefault("at", [0, 0, 0.05])
        if not 2 <= len(at) <= 6:
            raise Wrong(f"{v['name']}: at is x, y, z in metres and roll, pitch, yaw in degrees")
        v["at"] = [float(x) for x in at] + [0.0] * (6 - len(at))
        points = v.get("points") or []
        if not points and not own or any(len(p) != 3 for p in points):
            raise Wrong(f"{v['name']} needs points = [[x, y, z], ...] to fly to")
        v["points"] = points
    if len({v["name"] for v in s["vehicle"]}) < len(s["vehicle"]):
        raise Wrong("two vehicles have the same name")
    for c in s.setdefault("case", [{"name": "calm"}]):
        only("a case", c, CASE)
        if not c.get("name") or not re.fullmatch(r"[\w .+-]+", c["name"]):
            raise Wrong("each case needs a name of letters and digits")
        only(f"the limits of {c['name']}", c.setdefault("limits", {}), LIMITS)
    only("limits", s.setdefault("limits", {}), LIMITS)
    cases = []
    for c in s["case"]:
        for k in range(int(c.get("repeat", 1))):
            cases.append({**c, "name": c["name"] + (f" {k + 1}" if c.get("repeat", 1) > 1 else ""), "later": 97 * k, "physics": c.get("physics", s.get("physics")),
                          "limits": {**{n: v[0] for n, v in LIMITS.items()}, **s["limits"], **c["limits"]}, "events": s.get("events", []) + c.get("events", []),
                          "parameters": {**s.get("parameters", {}), **c.get("parameters", {})}})
    if len({c["name"] for c in cases}) < len(cases):
        raise Wrong("two cases have the same name")
    for c in cases:
        for e in c["events"]:
            only("an event", e, {"at", "set", "to", "tell"})
            if "at" not in e or "set" not in e:
                raise Wrong('an event needs `at` (seconds after the start) and `set`, such as {at = 40, set = "motor", to = "model=x500_0 motor=1 speed=0"}')
    s["case"] = cases
    return s


def find(scenario):
    """A file, or the name of one that came along."""
    along = f"{agent.ROOT}/scenarios/{scenario}.toml"
    return along if not os.path.exists(scenario) and os.path.isfile(along) else scenario


def check(path, own=False):
    """As read(), and there are such vehicles and such a world."""
    scenario = read(path, own)
    known = subprocess.run([agent.ROOT + "/robosim", "--list"], capture_output=True, text=True).stdout.split("vehicles:")
    for v in scenario["vehicle"]:
        if v["type"] not in known[1].split():
            raise Wrong(f"no vehicle {v['type']}; there are: {', '.join(known[1].split())}")
    if scenario["world"] not in known[0].split() and not os.path.isfile(scenario["world"]):
        raise Wrong(f"no world {scenario['world']}; there are: {', '.join(known[0].split()[1:])}")
    return scenario


class Pace:
    """How fast simulated time may run: as asked, and slower while programs wait for the processor. PX4 does not hold the
    simulator up when it comes late, so on a busy computer a good mission would fail."""

    def __init__(self, asked, waited="/proc/pressure/cpu"):
        self.asked = self.now = asked
        self.file, self.seen = waited, None

    def look(self, clock):
        """Once a second or more often; returns the pace."""
        if self.seen and clock < self.seen[0] + 1:
            return self.now
        try:
            with open(self.file) as f:  # microseconds in which somebody had to wait
                total = int(f.readline().rsplit("total=", 1)[1])
        except (OSError, IndexError, ValueError):
            return self.now
        if self.seen:
            share = (total - self.seen[1]) / 1e6 / (clock - self.seen[0])
            if share > 0.5:
                self.now = max(self.now * 0.7, min(self.asked, 0.5))
            elif share < 0.35:
                self.now = min(self.now * 1.1, self.asked)
        self.seen = clock, total
        return self.now


# One case, in a process of its own

class Program:
    """The user's program, which flies the vehicles instead of our missions. It learns from the file in ROBOSIM_VEHICLES where they listen."""
    PORT, PX4 = 14700, 14900  # and the number of the PX4; its own ports are 14280 to 14679, all beyond the tenth share one

    def __init__(self, command, folder, speed):
        self.command, self.folder, self.speed, self.process = command, folder, speed, None

    @classmethod
    def door(cls, pilot):
        """Opens a MAVLink connection of its own for this vehicle; what a program has to know of it."""
        port = cls.PORT + pilot.number
        pilot.px4("mavlink", "start", "-x", "-u", str(cls.PX4 + pilot.number), "-o", str(port), "-t", "127.0.0.1", "-m", "onboard", "-r", "4000000")
        return {"name": pilot.name, "type": pilot.vehicle, "mavlink": f"udpin:127.0.0.1:{port}", "port": port, "system": pilot.number + 1, "ros": f"/px4_{pilot.number}",
                "at": pilot.asked["at"][:3], "points": pilot.asked["points"]}

    @staticmethod
    def tell(pilots, path):
        """The file for programs, whole or not at all."""
        with open(path + ".new", "w") as f:
            json.dump([p.door for p in pilots if p.door], f, indent=1)
        os.replace(path + ".new", path)

    def start(self, pilots, out):
        self.tell(pilots, out + "/vehicles.json")
        with open(out + "/program.txt", "w") as f:
            self.process = subprocess.Popen(shlex.split(self.command), cwd=self.folder, stdin=subprocess.DEVNULL, stdout=f, stderr=f, start_new_session=True,
                                            env=dict(os.environ, ROBOSIM_VEHICLES=out + "/vehicles.json", ROBOSIM_SPEED=str(self.speed), PYTHONUNBUFFERED="1"))

    def ended(self):
        """What it ended with, or None while it runs."""
        return self.process.poll() if self.process else None

    def end(self):
        if self.process and self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGTERM)
            try:
                self.process.wait(3)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)


class Pilot(agent.Session):
    """What the flying part of the MCP server wants to know of a simulator; here it is this process."""

    def __init__(self, folder, vehicle, number, px4):
        self.folder, self.name, self.vehicle, self.number, self.headless, self.info = folder, vehicle["name"], vehicle["type"], number, True, {"px4_bin": px4}
        self.pid, self.asked, self.pose, self.state, self.problem = os.getpid(), vehicle, None, "starting", None
        self.said, self.battery, self.reached, self.plane, self.again = [], None, 0, False, False
        self.led, self.door = False, None  # by a program of the user; what that has to know

    def model(self, name):
        return self.pose

    def run(self, over, start):
        """In a thread of its own: starts PX4, gives it the mission and looks on."""
        try:
            try:
                self.fly(over, start, 25)
            except agent.NotReady:
                if over.is_set():
                    raise
                # About one start in a hundred its filter begins with a wrong attitude and never finds back; a real pilot would plug it in again, too.
                self.again = True
                self.fly(over, start, 40)
        except agent.Failed as e:
            self.problem = str(e).replace("\n", " ")[:400]
            self.state = "failed"
        except Exception as e:  # noqa: BLE001: it belongs into the report
            self.problem, self.state = f"{type(e).__name__}: {e}", "failed"

    def reach(self, over):
        """On a busy computer PX4 may take longer to answer than an agent would wait."""
        for _ in range(4):
            try:
                return agent.Link(self)
            except agent.Failed as e:
                problem = e
                if over.is_set():
                    break
        raise problem

    def fly(self, over, start, patience):
        self.state = "starting"
        start(self)
        limit = time.monotonic() + 90
        log = f"{self.folder}/{self.name}.log"
        while True:
            with open(log, errors="replace") as f:
                if "Ready for takeoff" in f.read():
                    break
            if time.monotonic() > limit or over.is_set():
                raise agent.NotReady("PX4 did not get ready, see " + os.path.basename(log))
            time.sleep(0.3)
        with self.reach(over) as link:
            self.said, self.plane = link.said, link.plane
            for name, value in self.asked["parameters"].items():
                self.px4("param", "set", name, str(value))
            self.state = "waiting"
            if self.asked.get("after") and not self.led:
                while not over.is_set() and (self.first() is None or self.now < self.first() + self.asked["after"]):
                    link.refresh(0.1)
            if self.led:
                self.door = Program.door(self)
                self.state = "ready"
                while self.state == "ready" and not over.is_set():
                    link.refresh(0.3)
            else:
                agent.send_mission(self, link, self.asked["points"], self.asked.get("speed"), self.asked.get("land", True), patience)
            self.state, told, stood = "flying", self.now, self.pose[0]
            while not over.is_set():
                link.refresh(0.3)
                if self.state == "flying" and not self.again and not self.led and (self.now > told + 30 and math.dist(self.pose[0], stood) < 1 or self.now > told + 90):
                    # Seen once in eighty starts, on a computer with too much to do: what PX4 tells the motors never came here.
                    raise agent.NotReady("it was told to fly and did not take off")
                self.battery = link.last.get("SYS_STATUS", {}).get("battery", -1)
                if self.state in ("crashed", "there"):
                    return
                if self.state == "flying" and not link.landed:
                    self.state = "in the air"
                elif self.state == "in the air" and link.landed and not link.armed:
                    self.state = "landed"
                    return


def beside(p, a, b):
    """Metres from p to the way from a to b."""
    ab = [y - x for x, y in zip(a, b)]
    size = sum(x * x for x in ab)
    k = 0 if size == 0 else min(1, max(0, sum((q - x) * d for q, x, d in zip(p, a, ab)) / size))
    return math.dist(p, [x + k * d for x, d in zip(a, ab)])


def fly(scenario, case, out, first, record):
    """Returns the row of the report."""
    import robosim
    began = time.monotonic()
    world = robosim.World(next(w for w in (scenario["world"], f"{agent.ROOT}/worlds/{scenario['world']}.sdf", f"{agent.ROOT}/px4/worlds/{scenario['world']}.sdf",
                                    *(f"{folder}/{scenario['world']}.sdf" for folder in agent.packs.folders()[1])) if os.path.isfile(w)),
                          record=f"{out}/recording" if record else None)
    if case["later"]:  # the same wind, but another part of it
        world.step(round(case["later"] / world.dt))
    if "sky" in case:
        world.set_sky(case["sky"])
    if "weather" in case:
        world.tell("weather", **case["weather"])
    if "temperature" in case:
        world.tell("temperature", ground=case["temperature"]) if not isinstance(case["temperature"], dict) else world.tell("temperature", **case["temperature"])
    if "wind" in case:
        world.set_wind(**case["wind"])
    folder = f"{out}/sessions/{os.getpid()}"  # the launcher takes this process for a simulator that runs
    os.makedirs(folder)
    px4 = agent.ROOT + "/px4/bin"
    with open(folder + "/info", "w") as f:
        f.write(f"world_name={world.name}\nheadless=1\npartition={os.environ['GZ_PARTITION']}\ngz_ip={os.environ['GZ_IP']}\npx4_bin={px4}\nvehicle=-\n")
    pilots, starters, over = [], {}, threading.Event()
    environment = {k: v for k, v in os.environ.items() if k not in ("PROJ_DATA",)}
    for i, v in enumerate(scenario["vehicle"]):
        home = next((d for d in (f"{agent.ROOT}/vehicles/{v['type']}", f"{agent.ROOT}/px4/models/{v['type']}") if os.path.isdir(d)), None)
        with open(home + "/model.sdf") as f:
            own = "<robosim:battery" in f.read()  # PX4 makes one up for the others
        model = world.spawn(home + "/model.sdf", v["name"], v["at"][:3], robosim.turn(*map(math.radians, v["at"][3:])))
        pilot = Pilot(folder, {**v, "parameters": {**case["parameters"], **v.get("parameters", {})}}, first + i, px4)
        pilot.body, pilot.track, pilot.off, pilot.steepest, pilot.touch, pilot.own, pilot.up, pilot.grounds = model, [], 0.0, 0.0, None, own, False, set()
        pilot.first, pilot.led = lambda: flights, bool(scenario["program"])
        pilots.append(pilot)
    names = {m.id: m.name for m in world.models.values()}
    ours = {p.name for p in pilots}
    dt, least, nearest, hits, events, said, flights = world.dt, math.inf, None, {}, sorted(case["events"], key=lambda e: e["at"]), [], None
    world.watch_contacts()
    lifted = lift(world, pilots)
    stride = max(1, round(0.02 / dt))
    start, clock = world.time, time.monotonic()
    note = lambda words: said.append(f"{world.time - start:7.2f}  {words}")
    for name, up in lifted.items():
        note(f"{name} would have started inside the ground and is put {up:.2f} m higher")

    def end(process):
        process.send_signal(signal.SIGTERM)
        try:
            process.wait(8)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)

    def start_px4(p):
        """Again, when it runs already."""
        if p.name in starters:
            note(f"{p.name}: PX4 did not get ready, or its motors do not hear it; it is started again")
            end(starters[p.name])
        with open(f"{folder}/{p.name}.log", "w") as f:
            starters[p.name] = subprocess.Popen([agent.ROOT + "/robosim", "--join", p.vehicle, "--model", p.name, "--no-gcs"], stdin=subprocess.DEVNULL, stdout=f, stderr=f, start_new_session=True,
                                                env=dict(environment, ROBOSIM_SESSION=folder, ROBOSIM_NUMBER=str(p.number), XDG_STATE_HOME=f"{out}/state"))

    program = Program(scenario["program"], os.environ.get("ROBOSIM_SCENARIO_FOLDER", os.getcwd()), scenario["speed"]) if scenario["program"] else None
    try:
        ticks, begun, code = 0, 0, None
        pace, due, before, busy = Pace(scenario["speed"]), clock, 0, False
        while True:
            if begun < len(pilots) and time.monotonic() > clock + 0.15 * begun:  # not all PX4s in the same moment
                threading.Thread(target=pilots[begun].run, args=(over, start_px4), daemon=True).start()
                begun += 1
            world.step(stride)
            ticks += 1
            now = world.time - start
            flying = []
            for p in pilots:
                (x, y, z), (w, i, j, k) = p.body.position, p.body.rotation
                p.pose = (x, y, z), agent.angles(w, i, j, k)
                (vx, vy, vz), _ = p.body.velocity
                tilt = math.degrees(math.acos(max(-1, min(1, 1 - 2 * (i * i + j * j)))))
                p.now = now
                p.last = (now, x, y, z, vx, vy, vz, tilt)
                if p.touch and z > p.touch[4] + 2 and now > p.ground + 1:
                    # It came down and flies again: the way counts on, and so does the hardest touch.
                    p.hardest, p.touch = max(getattr(p, "hardest", 0), p.touch[1]), None
                    note(f"{p.name} flies on")
                # After a fall: on its side or back, where its propellers may still push it about, or lying still whichever way.
                still = p.touch and (tilt > 60 and abs(vz) < 0.3 or p.touch[1] > 2 * case["limits"]["touchdown"] and math.hypot(vx, vy, vz) < 0.3)
                p.lies = getattr(p, "lies", None) or now if still else None
                if p.lies and now > p.lies + 5 and p.state == "in the air":
                    p.state = "crashed"
                    note(f"{p.name} has fallen")
                p.sinks = min(vz, getattr(p, "sinks", 0) * .7)
                high = z - p.asked["at"][2]
                p.high = max(getattr(p, "high", 0), high)
                p.up = p.up or p.state == "in the air" and high > 0.5
                if p.up and p.touch is None and p.state in ("in the air", "there"):
                    flying.append((x, y, z, p.name))
                    p.steepest = max(p.steepest, tilt)
                    points = p.asked["points"]
                    if p.reached < len(points):
                        # PX4 turns before it is there, an aeroplane much earlier.
                        if math.dist((x, y, z), points[p.reached]) < p.asked.get("reach", 90 if p.plane else 10):
                            p.reached += 1
                            note(f"{p.name} reaches point {p.reached}")
                        elif p.reached:
                            # A multicopter comes from above its start. An aeroplane flies wide turns: only between them it has to be on the line.
                            legs = ([] if p.plane else [[*points[0][:2], p.asked["at"][2]]]) + points
                            n = p.reached + (0 if p.plane else 1)
                            way = legs[max(n - 2, 0):n + 1]
                            if not p.plane or all(math.dist((x, y, z), q) > p.asked.get("reach", 90) for q in way):
                                p.off = max(p.off, min(beside((x, y, z), a, b) for a, b in zip(way, way[1:])))
                if ticks % 5 == 0 and p.state != "starting":
                    p.track.append(p.last)
                if p.state == "in the air" and p.reached == len(p.asked["points"]) and not p.asked.get("land", True):
                    p.state = "there"
            for n, a in enumerate(flying):
                for b in flying[n + 1:]:
                    if math.dist(a[:3], b[:3]) < least:
                        least, nearest = math.dist(a[:3], b[:3]), f"{a[3]} and {b[3]}"
            for a, b, _, force, normal in contacts(world, names):
                for mine, other in ((a, b), (b, a)):
                    p = next((q for q in pilots if q.name == mine), None) if mine in ours else None
                    if not p or not p.up:
                        continue
                    if other not in ours and abs(normal[2]) > 0.7:
                        p.grounds.add(other)
                        p.ground = now
                        if p.touch is None:
                            p.touch = (now, max(-p.sinks, getattr(p, "hardest", 0)), *p.last[1:4])
                            note(f"{p.name} touches {other} at {-p.sinks:.1f} m/s downwards")
                    elif (mine, other) not in hits:
                        hits[mine, other] = now
                        note(f"{p.name} hits {other}")
            while events and flights is not None and now >= flights + events[0]["at"]:
                e = events.pop(0)
                try:
                    if e["set"] == "px4":
                        words = e["to"].split()
                        threading.Thread(target=lambda: [note(q.px4(*words)[:200]) for q in pilots], daemon=True).start()
                    else:
                        world.tell(e["set"], str(e.get("to", "")))
                    note(f"event: {e['set']} {e.get('to', '')}")
                except Exception as problem:  # noqa: BLE001
                    note(f"event {e['set']} failed: {problem}")
                    pilots[0].problem = pilots[0].problem or f"event {e['set']}: {problem}"
            if program and not program.process and all(p.state in ("ready", "failed") for p in pilots):
                program.start(pilots, out)
                for p in pilots:
                    p.state = "flying" if p.state == "ready" else p.state
                note(f"the program starts: {program.command}")
            if flights is None and any(p.state in ("flying", "in the air") for p in pilots):
                flights = now
                note("the first mission begins") if not program else None
            if program and code is None and (code := program.ended()) is not None:
                note(f"the program ends with {code}")
                if code or not any(p.state == "in the air" for p in pilots):
                    break  # it gave up, or all is done
            if all(p.state in ("landed", "there", "failed", "crashed") for p in pilots):
                break
            if flights is not None and now > flights + case["limits"]["time"] or flights is None and time.monotonic() > clock + 240:
                break
            # PX4 has to follow: no faster than the pace asked for, and slower on a busy computer.
            due += (now - before) / pace.look(time.monotonic())
            before = now
            if not busy and pace.now < 0.6 * pace.asked:
                busy = True
                note("the processor is busy: simulated time runs slower than asked for, so that PX4 can follow")
            wait = due - time.monotonic()
            if wait > 0:
                time.sleep(wait)
            elif wait < -0.5:
                due -= wait  # it does not run after lost time
    finally:
        over.set()
        if program:
            program.end()
        for process in list(starters.values()):
            process.send_signal(signal.SIGTERM)
        for process in list(starters.values()):
            end(process)
    limits, rows, spent = case["limits"], [], world.time - start
    for p in pilots:
        v, wrong = p.asked, []
        last = (v["points"] or [v["at"]])[-1]
        target = v["at"][:2] if p.plane else last[:2]
        lands = v.get("land", True)
        row = {"vehicle": p.name, "reached": p.reached, "points": len(v["points"]), "seconds": round((p.touch or p.last)[0] - (flights or 0), 1), "off_route": round(p.off, 2), "tilt": round(p.steepest, 1),
               "metres": round(sum(math.dist(a[1:4], b[1:4]) for a, b in zip(p.track, p.track[1:]))), "started_again": p.again, "battery": p.battery if p.own and p.battery is not None and p.battery >= 0 else None}
        if p.touch:
            row["touchdown"] = round(p.touch[1], 2)
            row["landing"] = round(math.dist(p.last[1:3], target), 2)
        if p.problem:
            wrong.append(p.problem)
        if p.reached < len(v["points"]):
            wrong.append(f"reached {p.reached} of {len(v['points'])} points")
        if p.state == "crashed":
            wrong.append(f"crashed after {p.lies - (flights or 0):.0f} s")
        elif p.touch is None and not p.up and not p.problem:
            wrong.append("never took off")
        elif lands and p.state != "landed" and not p.problem:
            wrong.append(f"did not land in {limits['time']} s" if p.touch is None else "did not switch its motors off after it touched the ground")
        for name in ("off_route", "tilt", "touchdown", "landing"):
            if limits[name] is not None and row.get(name) is not None and row[name] > limits[name]:
                wrong.append(f"{name} {row[name]:g}, limit {limits[name]:g}")
        if limits["battery"] is not None and row["battery"] is not None and row["battery"] < limits["battery"]:
            wrong.append(f"battery {row['battery']} %, limit {limits['battery']} %")
        touched = [o for m, o in hits if m == p.name and o not in p.grounds]  # a wheel may meet the edge of what it lands on
        if len(touched) > limits["hits"]:
            wrong.append("hit " + ", ".join(touched))
        if p.touch and lands and p.state != "crashed" and p.last[7] > 50:
            wrong.append(f"lies at {p.last[7]:.0f} degrees")
        row["wrong"], row["px4"] = wrong, list(dict.fromkeys(p.said))[-20:]
        rows.append(row)
        with open(f"{out}/{p.name}.csv", "w", newline="") as f:
            table = csv.writer(f)
            table.writerow("time x y z vx vy vz tilt".split())
            table.writerows([round(x, 3) for x in r] for r in p.track)
    wrong = [f"{r['vehicle']}: {w}" for r in rows for w in r["wrong"]]
    if code:
        with open(out + "/program.txt", errors="replace") as f:
            wrong.insert(0, f"the program ended with {code}: " + " ".join(f.read().strip().splitlines()[-1:])[:300])
    if least < math.inf and limits["apart"] is not None and least < limits["apart"]:
        wrong.append(f"{nearest} were {least:.1f} m apart, limit {limits['apart']:g}")
    with open(f"{out}/events.txt", "w") as f:
        f.write("\n".join(said) + "\n")
    took = time.monotonic() - began
    return {"case": case["name"], "pass": not wrong, "wrong": wrong, "vehicles": rows, "apart": None if least == math.inf else round(least, 2), "simulated": round(spent, 1), "took": round(took, 1),
            "wind": case.get("wind"), "sky": case.get("sky"), "temperature": case.get("temperature")}


def lift(world, pilots):
    """Whoever starts inside something, as on ground that rises, would never get out: puts them onto it. Returns {name: metres}."""
    import robosim
    lifted = {}
    for _ in range(10):
        world.step(1)
        found = (robosim._Contact * world._core.rs_contacts(world._handle, None, 0))()
        count = min(len(found), world._core.rs_contacts(world._handle, found, len(found))) if len(found) else 0
        deep = {}
        for c in found[:count]:
            for m in c.models:
                deep[m] = max(deep.get(m, 0), c.depth)
        sunk = [(p, deep[p.body.id]) for p in pilots if deep.get(p.body.id, 0) > 0.03]
        if not sunk:
            break
        for p, depth in sunk:
            (x, y, z), turn = p.body.position, p.body.rotation
            p.body.place((x, y, z + depth + 0.02), turn)
            p.asked["at"][2] += depth + 0.02
            lifted[p.name] = lifted.get(p.name, 0) + depth + 0.02
    return lifted


def contacts(world, names):
    """As World.contacts(), with the normal, and quick enough for every look."""
    import ctypes
    import robosim
    count = world._core.rs_contacts(world._handle, None, 0)
    if not count:
        return
    found = (robosim._Contact * count)()
    for c in found[:min(count, world._core.rs_contacts(world._handle, found, count))]:
        yield names.get(c.models[0]), names.get(c.models[1]), c.point, c.force, c.normal


def one(path, number, out, first, record):
    """The process of one case."""
    scenario = read(path)
    case = scenario["case"][number]
    os.environ["GZ_PARTITION"], os.environ["GZ_IP"] = f"robosim_test_{os.getpid()}", "127.0.0.1"
    # The core opens a port for the video of the cameras, which nobody needs here.
    os.environ["ROBOSIM_VIDEO_PORT"] = "0"
    if case["physics"]:
        os.environ["ROBOSIM_PHYSICS"] = str(case["physics"])
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))  # so that its PX4s end too
    row = fly(scenario, case, out, first, record)
    with open(out + "/result.json", "w") as f:
        json.dump(row, f, indent=1)
    os._exit(0)  # threads may still wait for PX4


# The whole scenario

def number_free(first, count):
    """PX4 locks its number for the whole computer."""
    import fcntl
    for n in range(first, first + count):
        try:
            with open(f"/tmp/px4_lock-{n}", "a") as f:
                fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            return False
    return True


def slug(name):
    return re.sub(r"[^\w.+-]+", "_", name)


def main():
    a = argparse.ArgumentParser(prog="robosim test", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("scenario")
    a.add_argument("--case", action="append", help="only this one; may be given several times")
    a.add_argument("--out", help="a new folder for the report (default: ~/robosim/tests/NAME-TIME)")
    a.add_argument("--jobs", type=int, help="cases at once (default: what processor and memory bear)")
    a.add_argument("--record", action="store_true", help="also record each flight, to look at it in the window: robosim FOLDER/CASE/recording")
    a.add_argument("--one", nargs=3, help=argparse.SUPPRESS)
    a = a.parse_args()
    try:
        a.scenario = find(a.scenario)
        scenario = check(a.scenario)
        for c in a.case or []:
            if c not in [x["name"] for x in scenario["case"]]:
                raise Wrong(f"no case {c}; there are: {', '.join(x['name'] for x in scenario['case'])}")
    except Wrong as e:
        print(f"robosim test: {a.scenario}: {e}", file=sys.stderr)
        return 2
    if a.one:
        one(a.scenario, int(a.one[0]), a.one[1], int(a.one[2]), a.record)
    out = os.path.abspath(a.out or os.path.expanduser(f"~/robosim/tests/{slug(scenario['name'])}-{time.strftime('%Y%m%d-%H%M%S')}"))
    if os.path.exists(out) and os.listdir(out):
        print(f"robosim test: {out} is not empty", file=sys.stderr)
        return 2
    os.makedirs(out, exist_ok=True)
    shutil.copy(a.scenario, out + "/scenario.toml")
    os.environ["ROBOSIM_SCENARIO_FOLDER"] = os.path.dirname(os.path.abspath(a.scenario))  # a program is found from there
    many = len(scenario["vehicle"])
    with open("/proc/meminfo") as f:
        free = int(re.search(r"MemAvailable:\s+(\d+)", f.read())[1]) / 1e6
    jobs = a.jobs or max(1, min(int(os.cpu_count() / (2 + many * scenario["speed"] / 4)), int((free - 1.5) / (0.5 + 0.1 * many))))
    waiting = [(i, c) for i, c in enumerate(scenario["case"]) if not a.case or c["name"] in a.case]
    order, running, results, taken = [c["name"] for _, c in waiting], {}, {}, set()
    print(f"{scenario['name']}: {len(waiting)} cases, {min(jobs, len(waiting))} at once, {out}", flush=True)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))
    try:
        while waiting or running:
            while waiting and len(running) < jobs:
                block = next(b for b in range(20, 900, many) if b not in taken and number_free(b, many))
                if block + many > 180:
                    raise SystemExit("robosim test: too many PX4 run on this computer")
                i, c = waiting.pop(0)
                folder = f"{out}/{slug(c['name'])}"
                os.makedirs(folder)
                log = open(folder + "/log.txt", "w")
                p = subprocess.Popen([sys.executable, "-B", os.path.abspath(__file__), out + "/scenario.toml", "--one", str(i), folder, str(block)] + (["--record"] if a.record else []), stdin=subprocess.DEVNULL,
                                     stdout=log, stderr=log, start_new_session=True)
                running[p] = (c, folder, block)
                taken.add(block)
            time.sleep(0.2)
            for p in [p for p in running if p.poll() is not None]:
                c, folder, block = running.pop(p)
                taken.discard(block)
                try:
                    with open(folder + "/result.json") as f:
                        r = json.load(f)
                except (OSError, ValueError):
                    with open(folder + "/log.txt", errors="replace") as f:
                        r = {"case": c["name"], "pass": False, "wrong": ["it broke off: " + " ".join(f.read().strip().splitlines()[-1:])[:300]], "vehicles": [], "simulated": 0, "took": 0}
                r["folder"] = os.path.basename(folder)
                results[c["name"]] = r
                shutil.rmtree(folder + "/sessions", ignore_errors=True) if r["pass"] else None
                print(line(r), flush=True)
    finally:
        for p in running:
            os.killpg(p.pid, signal.SIGTERM)
    rows = [results[n] for n in order]
    with open(out + "/report.json", "w") as f:
        json.dump({"scenario": scenario["name"], "world": scenario["world"], "pass": all(r["pass"] for r in rows), "cases": rows}, f, indent=1)
    with open(out + "/junit.xml", "w") as f:
        f.write(junit(scenario, rows))
    with open(out + "/report.html", "w") as f:
        f.write(page(scenario, rows, out))
    good = sum(r["pass"] for r in rows)
    print(f"{good} of {len(rows)} passed. {out}/report.html")
    return 0 if good == len(rows) else 1


def line(r):
    words = []
    for v in r["vehicles"][:3]:
        words.append((v["vehicle"] + ": " if len(r["vehicles"]) > 1 else "") + (f"{v['reached']}/{v['points']} points, {v['off_route']:.1f} m beside the way" if v["points"] else f"{v['metres']} m flown")
                     + (f", lands {v['landing']:.1f} m off at {v['touchdown']:.1f} m/s" if "landing" in v else ""))
    return f"  {'PASS' if r['pass'] else 'FAIL'}  {r['case']:18} {'; '.join(words)}{' ...' if len(r['vehicles']) > 3 else ''}  ({r['simulated']:.0f} s in {r['took']:.0f} s)" + "".join(f"\n        {w}" for w in r["wrong"])


def junit(scenario, rows):
    q = lambda x: html.escape(str(x), quote=True)
    out = [f'<testsuite name="{q(scenario["name"])}" tests="{len(rows)}" failures="{sum(not r["pass"] for r in rows)}">']
    for r in rows:
        out.append(f'<testcase classname="{q(scenario["name"])}" name="{q(r["case"])}" time="{r["took"]}">' + ("" if r["pass"] else f'<failure message="{q("; ".join(r["wrong"]))}"/>') + "</testcase>")
    return '<?xml version="1.0" encoding="UTF-8"?>\n' + "\n".join(out) + "\n</testsuite>\n"


def page(scenario, rows, out):
    from robosim_report import page as draw
    return draw(scenario, rows, out)


if __name__ == "__main__":
    sys.exit(main())

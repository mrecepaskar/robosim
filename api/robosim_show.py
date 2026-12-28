#!/usr/bin/env python3
"""Flies a scenario live in the window: opens its world, puts its vehicles there and flies each with a PX4 of its own.

    robosim show twenty                    one that came along: twenty aeroplanes at once
    robosim show survey.toml --case gusts  with the wind and weather of this case
    robosim show twenty --ready            the vehicles stand there, each with its PX4, and wait for a program of yours

The same file as for `robosim test` (docs/scenarios.md), to look on instead of judging. The window stays open afterwards, Ctrl+C ends all.
Needs Python 3.12 and nothing else."""
import argparse
import math
import os
import shutil
import signal
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)
import robosim_mcp as agent  # noqa: E402
import robosim_test as test  # noqa: E402


def view(vehicles, ready=False):
    """Eye and aim, so that the starts and, unless they only stand there, all points are in the picture."""
    places = [p[:3] for v in vehicles for p in [v["at"], *([] if ready else v["points"])]]
    low, high = ([f(p[i] for p in places) for i in range(3)] for f in (min, max))
    middle = [(a + b) / 2 for a, b in zip(low, high)]
    size = max(math.dist(low, high), 12) * (1.6 if ready else 1)  # the starts lie at the edge, and there are the panels
    return [middle[0] - 0.55 * size, middle[1] - 0.6 * size, low[2] + 0.4 * size], middle


def free_memory():
    with open("/proc/meminfo") as f:
        return next(int(line.split()[1]) for line in f if line.startswith("MemAvailable")) / 1e6


class Show:
    def __init__(self, scenario, case, headless, more, ready=False, folder="."):
        self.scenario, self.case, self.headless, self.more, self.ready = scenario, case, headless, more, ready
        self.program = test.Program(scenario["program"], folder, 1) if scenario["program"] and not ready else None
        self.over, self.px4s, self.pilots, self.time, self.first = threading.Event(), {}, [], 0.0, None
        self.simulator = self.sim = None

    def say(self, words):
        print(f"{self.time:7.1f}  {words}", flush=True)

    def open(self):
        """The simulator, as a program of its own."""
        os.makedirs(agent.STATE, exist_ok=True)
        log = agent.STATE + "/show.log"
        with open(log, "w") as f:
            self.simulator = subprocess.Popen([agent.ROOT + "/robosim", self.scenario["world"]] + (["--physics", self.case["physics"]] if self.case["physics"] else [])
                                              + (["--headless"] if self.headless else []) + ["--", *self.more],
                                              stdin=subprocess.DEVNULL, stdout=f, stderr=f, start_new_session=True, env=dict(os.environ, ROBOSIM_LOG_FILE=log))
        folder, limit = f"{agent.SESSIONS}/{self.simulator.pid}", time.monotonic() + 300  # the first start compiles shaders
        while time.monotonic() < limit:
            if self.simulator.poll() is not None:
                with open(log, errors="replace") as f:
                    raise agent.Failed("the simulator ended:\n" + "".join(f.readlines()[-10:]))
            try:
                self.sim = self.sim or agent.Session(folder)
                if (self.sim.world() if self.headless else int(self.sim.window_state()["models"][0]) > 0):
                    self.world = self.sim.world()
                    return
            except (agent.Failed, OSError, ValueError, KeyError):
                pass
            time.sleep(0.5)
        raise agent.Failed("the simulator does not get ready, see " + log)

    def prepare(self):
        """The air of the case, the vehicles, and where one looks from."""
        c = self.case
        for what, wanted in (("weather", {"sky": c["sky"]} if "sky" in c else {}), ("weather", c.get("weather", {})), ("wind", c.get("wind", {})),
                             ("temperature", c.get("temperature", {}) if isinstance(c.get("temperature", {}), dict) else {"ground": c["temperature"]})):
            if wanted:
                agent.told(self.sim, what, agent.words(wanted))
        block = next((b for b in range(1, 50 - len(self.scenario["vehicle"])) if test.number_free(b, len(self.scenario["vehicle"]))), None)
        if block is None:
            raise agent.Failed("too many PX4 run on this computer")
        for i, v in enumerate(self.scenario["vehicle"]):
            home = next(d for d in (f"{agent.ROOT}/vehicles/{v['type']}", f"{agent.ROOT}/px4/models/{v['type']}") if os.path.isdir(d))
            self.sim.service("create", "EntityFactory", f"sdf_filename: {agent.text(home + '/model.sdf')} name: {agent.text(v['name'])} "
                                                        f"pose {{{agent.pose_text(v['at'][:3], v['at'][3:])}}}")
            pilot = test.Pilot(self.sim.folder, {**v, "parameters": {**c["parameters"], **v.get("parameters", {})}}, block + i, agent.ROOT + "/px4/bin")
            pilot.first, pilot.now, pilot.led = (lambda: self.first), 0.0, bool(self.ready or self.program)
            self.pilots.append(pilot)
        limit = time.monotonic() + 60
        while not all(p.pose for p in self.pilots):
            self.look()
            if time.monotonic() > limit:
                raise agent.Failed("these did not come into the world: " + ", ".join(p.name for p in self.pilots if not p.pose))
        if not self.headless:
            eye, aim = view(self.scenario["vehicle"], self.ready)
            self.sim.window("look", *eye, *aim)
            for what in ("trails", "names"):
                self.sim.window("show", what, 1)

    def look(self):
        """Where all are now, and the time of the simulation."""
        said = self.sim.message(f"/world/{self.world}/dynamic_pose/info") or {}
        stamp = said.get("header", {}).get("stamp", {})
        self.time = int(stamp.get("sec", 0)) + stamp.get("nsec", 0) / 1e9 or self.time
        places = {}
        for p in said.get("pose", []):
            places.setdefault(p.get("name"), p)  # a model comes before its links
        for pilot in self.pilots:
            if p := places.get(pilot.name):
                at, q = p.get("position", {}), p.get("orientation", {})
                pilot.pose = tuple(at.get(k, 0.0) for k in "xyz"), agent.angles(*(q.get(k, 0.0) for k in "wxyz"))
            pilot.now = self.time

    def start_px4(self, pilot):
        if old := self.px4s.get(pilot.name):
            self.say(f"{pilot.name}: PX4 is started again")
            self.end([old])
        with open(f"{self.sim.folder}/{pilot.name}.log", "w") as f:
            self.px4s[pilot.name] = subprocess.Popen([agent.ROOT + "/robosim", "--join", pilot.vehicle, "--model", pilot.name, "--no-gcs"], stdin=subprocess.DEVNULL, stdout=f, stderr=f,
                                                     start_new_session=True, env=dict(os.environ, ROBOSIM_SESSION=self.sim.folder, ROBOSIM_NUMBER=str(pilot.number)))

    def fly(self):
        """True when all did what they should."""
        told, events, begun = {}, sorted(self.case["events"], key=lambda e: e["at"]), 0
        while self.simulator.poll() is None:
            if begun < len(self.pilots):  # not all PX4s in the same moment
                threading.Thread(target=self.pilots[begun].run, args=(self.over, self.start_px4), daemon=True).start()
                begun += 1
            self.look()
            for p in self.pilots:
                if p.state != told.get(p.name):
                    told[p.name] = p.state
                    if p.state in ("in the air", "landed", "failed"):
                        up = sum(q.state == "in the air" for q in self.pilots)
                        self.say(f"{p.name}: {p.problem or p.state}   ({up} in the air)")
            if self.pilots and all(p.state in ("ready", "failed") for p in self.pilots):
                if self.ready:
                    return self.stand()
                self.program.start(self.pilots, self.sim.folder)
                self.say(f"the program starts: {self.program.command}")
                for p in self.pilots:
                    p.state = "flying" if p.state == "ready" else p.state
            if self.program and (code := self.program.ended()) and not any(p.state == "in the air" for p in self.pilots):
                with open(self.sim.folder + "/program.txt", errors="replace") as f:
                    raise agent.Failed(f"the program ended with {code}:\n" + "".join(f.readlines()[-10:]))
            if self.first is None and any(p.state in ("flying", "in the air") for p in self.pilots):
                self.first = self.time
            while events and self.first is not None and self.time >= self.first + events[0]["at"]:
                e = events.pop(0)
                self.say(f"{e['set']} {e.get('to', '')}")
                if e["set"] == "px4":
                    for p in self.pilots:
                        threading.Thread(target=p.px4, args=str(e["to"]).split(), daemon=True).start()
                else:
                    agent.told(self.sim, e["set"], str(e.get("to", "")))
            if all(p.state in ("landed", "failed") or p.state == "in the air" and not p.asked.get("land", True) for p in self.pilots):
                return not any(p.state == "failed" for p in self.pilots)
            if self.first is not None and self.time > self.first + self.case["limits"]["time"]:
                self.say(f"after {self.case['limits']['time']} s not down: " + ", ".join(p.name for p in self.pilots if p.state not in ("landed", "failed")))
                return False
            time.sleep(0.2)
        raise agent.Failed("the simulator was closed")

    def stand(self):
        """Says where the vehicles listen, for people and for programs."""
        path = agent.STATE + "/vehicles.json"
        test.Program.tell(self.pilots, path)
        wide = max(len(p.name) for p in self.pilots)
        print(f"\n{'vehicle':{wide}}  MAVLink system  connection               topics in ROS 2")
        for p in self.pilots:
            print(f"{p.name:{wide}}  {p.door['system']:14}  {p.door['mavlink']:23}  {p.door['ros']}/fmu/..." if p.door else f"{p.name:{wide}}  {p.problem or p.state}")
        print(f"\nThe same for programs: {path}", flush=True)
        return all(p.door for p in self.pilots)

    @staticmethod
    def end(processes):
        for p in processes:
            if p.poll() is None:
                p.send_signal(signal.SIGTERM)
        for p in processes:
            try:
                p.wait(10)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)

    def close(self):
        for impatient in (signal.SIGINT, signal.SIGTERM):  # a second Ctrl+C would leave the simulator running
            signal.signal(impatient, signal.SIG_IGN)
        self.over.set()
        if self.program:
            self.program.end()
        if self.ready and os.path.exists(agent.STATE + "/vehicles.json"):
            os.remove(agent.STATE + "/vehicles.json")
        self.end(list(self.px4s.values()))
        if self.simulator:
            self.end([self.simulator])
        if self.sim:
            shutil.rmtree(self.sim.folder, ignore_errors=True)


def main():
    a = argparse.ArgumentParser(prog="robosim show", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("scenario")
    a.add_argument("--case", help="its wind and weather (default: the first)")
    a.add_argument("--headless", action="store_true", help="without a window")
    a.add_argument("--ready", action="store_true", help="fly no mission: wait for a program of yours, and say where each vehicle listens")
    a.add_argument("--close", action="store_true", help="close all when the last one has landed; ends with 0 when all have flown")
    mine, more = sys.argv[1:], []
    if "--" in mine:  # after it: arguments for Unreal
        mine, more = mine[:mine.index("--")], mine[mine.index("--") + 1:]
    a = a.parse_args(mine)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))
    show = None
    try:
        file = test.find(a.scenario)
        scenario = test.check(file, a.ready)
        case = next((c for c in scenario["case"] if c["name"] == (a.case or c["name"])), None)
        if not case:
            raise test.Wrong(f"no case {a.case}; there are: {', '.join(c['name'] for c in scenario['case'])}")
        many = len(scenario["vehicle"])
        if (need := (0.5 if a.headless else 4) + 0.1 * many) > free_memory():
            print(f"robosim show: {many} vehicles take about {need:.0f} GB of memory, {free_memory():.1f} GB are free; close other programs when it gets slow", file=sys.stderr)
        show = Show(scenario, case, a.headless, more, a.ready, os.path.dirname(os.path.abspath(file)))
        print(f"{scenario['name']}, {case['name']}: {many} vehicles in {scenario['world']}. Ctrl+C ends it.", flush=True)
        show.open()
        show.prepare()
        good = show.fly()
        if not a.ready:
            show.say("all have flown" if good else "not all have flown")
        if a.ready or not a.close:
            print("Ctrl+C ends all." if a.headless or a.ready else "The window stays open. Ctrl+C ends all.", flush=True)
            while show.simulator.poll() is None:
                time.sleep(0.5)
        return 0 if good else 1
    except (agent.Failed, test.Wrong) as e:
        print(f"robosim show: {a.scenario}: {e}" if isinstance(e, test.Wrong) else f"robosim show: {e}", file=sys.stderr)
        return 2 if isinstance(e, test.Wrong) else 1
    except KeyboardInterrupt:
        return 130
    finally:
        if show:
            show.close()


if __name__ == "__main__":
    code = main()
    sys.stdout.flush()
    os._exit(code)  # threads may still wait for PX4

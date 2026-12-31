#!/usr/bin/env python3
"""Lets an AI agent use robosim: a server of the Model Context Protocol (MCP) on its standard input and output.

    claude mcp add robosim -- robosim mcp        any other MCP client: the command "robosim" with the argument "mcp"

It starts the simulator or takes the one that already runs, flies the vehicle, builds the world, changes the weather, and
hands back pictures and sensor readings. Needs Python 3.10 or newer and no other packages. docs/ai_agents.md has the whole."""
import base64
import fcntl
import json
import math
import os
import re
import shutil
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
import zlib

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if not os.path.exists(ROOT + "/robosim") and os.path.exists(ROOT + "/dist/robosim/robosim"):
    ROOT += "/dist/robosim"  # run from the source tree: use the package built there
STATE = os.path.join(os.environ.get("XDG_STATE_HOME") or os.path.expanduser("~/.local/state"), "robosim")
SESSIONS = STATE + "/sessions"
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import robosim_packs as packs  # noqa: E402


def library():
    return [ROOT + "/assets/models", ROOT + "/vehicles", ROOT + "/px4/models", *packs.folders()[0]]


NAN = float("nan")


class Failed(Exception):
    """Something the agent should read and can act on."""


class NotReady(Failed):
    """PX4 has not found its attitude and place."""


# The running simulator

class Session:
    """A robosim that runs, started here or by the user. The launcher describes it in a folder named after its process."""
    chosen = os.environ.get("ROBOSIM_VEHICLE")  # its model, when several fly; default: the first

    def __init__(self, folder):
        self.folder = folder
        with open(folder + "/info") as f:
            self.info = dict(line.rstrip("\n").split("=", 1) for line in f if "=" in line)
        self.pid = int(os.path.basename(folder))
        # Every vehicle has a PX4 of its own. The first is number 0; the others came with `robosim --join`.
        self.fleet = {self.info.get("model" + k[7:]) or f"{v}_{k[8:] or 0}": (int(k[8:] or 0), v) for k, v in self.info.items() if re.fullmatch(r"vehicle(\.\d+)?", k) and v}
        chosen = Session.chosen if Session.chosen in self.fleet else next(iter(self.fleet), None)
        if Session.chosen and chosen != Session.chosen:
            raise Failed(f"no PX4 flies {Session.chosen}; there are: {', '.join(self.fleet) or 'none'}")
        self.name = chosen
        self.number, self.vehicle = self.fleet.get(chosen, (0, None))
        self.headless = self.info.get("headless") == "1"
        self.env = dict(os.environ, GZ_IP=self.info.get("gz_ip", "127.0.0.1"))
        self.env.pop("GZ_PARTITION", None)
        if self.info.get("partition"):
            self.env["GZ_PARTITION"] = self.info["partition"]

    @staticmethod
    def find():
        for name in sorted(os.listdir(SESSIONS) if os.path.isdir(SESSIONS) else [], key=lambda n: -os.path.getmtime(f"{SESSIONS}/{n}")):
            if name.isdigit() and os.path.exists(f"{SESSIONS}/{name}/info") and alive(int(name)):
                return Session(f"{SESSIONS}/{name}")
        return None

    def gz(self, *arguments, timeout=5.0):
        try:
            done = subprocess.run([ROOT + "/bin/gz", *arguments], env=self.env, capture_output=True, text=True, timeout=timeout,
                                  stdin=subprocess.DEVNULL)
            return done.stdout
        except subprocess.TimeoutExpired:
            return ""

    def world(self):
        """The name inside the world file, which its topics carry. Another world may have been opened since the start."""
        for _ in range(3):  # a computer with much to do may miss the first question
            m = re.search(r'data: "(.*?)"', self.gz("service", "-s", "/gazebo/worlds", "--reqtype", "gz.msgs.Empty", "--reptype",
                                                    "gz.msgs.StringMsg_V", "--timeout", "3000", "--req", ""))
            if m:
                break
        else:
            raise Failed("the simulator does not answer (yet); see simulator_log")
        return m.group(1)

    def service(self, name, kind, request, reply="gz.msgs.Boolean", timeout=5000):
        out = self.gz("service", "-s", f"/world/{self.world()}/{name}", "--reqtype", "gz.msgs." + kind, "--reptype", reply,
                      "--timeout", str(timeout), "--req", request, timeout=timeout / 1000 + 5)
        if reply != "gz.msgs.Boolean" and not out.strip():  # a question may be asked again
            out = self.gz("service", "-s", f"/world/{self.world()}/{name}", "--reqtype", "gz.msgs." + kind, "--reptype", reply,
                          "--timeout", str(timeout), "--req", request, timeout=timeout / 1000 + 5)
            if not out.strip():
                raise Failed("the simulator does not answer (yet); see simulator_log")
        if reply == "gz.msgs.Boolean" and "true" not in out:
            raise Failed(f"the simulator refused {name}: {out.strip() or 'no answer'}")
        return out

    def message(self, topic, timeout=5.0, count=1):
        """The last of so many."""
        out = self.gz("topic", "-e", "-t", topic, "-n", str(count), "--json-output", timeout=timeout)
        return json.loads(out.strip().splitlines()[-1]) if out.strip() else None

    def models(self):
        """Name: (position, (roll, pitch, yaw) in degrees)."""
        scene = self.service("scene/info", "Empty", "", "gz.msgs.Scene")
        names = set(re.findall(r'^model \{\n(?:  (?!name:).*\n)*  name: "(.*)"', scene, re.M))
        poses = {}
        for p in (self.message(f"/world/{self.world()}/pose/info") or {}).get("pose", []):
            if p.get("name") in names and p["name"] not in poses:  # a model comes before its links
                at, q = p.get("position", {}), p.get("orientation", {})
                poses[p["name"]] = (tuple(at.get(k, 0.0) for k in "xyz"), angles(*(q.get(k, 0.0) for k in "wxyz")))
        return {n: poses.get(n) for n in sorted(names)}

    def model(self, name):
        found = self.models()
        if name not in found:
            raise Failed(f"no model called {name}; there are: {', '.join(found)}")
        if not found[name]:
            raise Failed(f"the simulator gave no position for {name}; try again")
        return found[name]

    def window(self, *words, timeout=15.0):
        """Asks the window, see unreal/Source/Robosim/RobosimRemote.h."""
        if self.headless:
            raise Failed("this simulator runs without pictures (headless); stop it and start one with view='offscreen' or 'window'")
        folder = self.folder + "/remote"
        with open(folder + "/lock", "w") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            done = [int(f[:-7]) for f in os.listdir(folder) if f.endswith(".answer")]
            left = [int(f[:-4]) for f in os.listdir(folder) if f.endswith(".ask")]
            number = left[0] if left else max(done, default=0) + 1
            path = f"{folder}/{number}"
            with open(path + ".new", "w") as f:
                f.write("\t".join(str(w).replace("\t", " ").replace("\n", " ") for w in words) + "\n")
            os.rename(path + ".new", path + ".ask")
            stop = time.monotonic() + timeout
            while not os.path.exists(path + ".answer"):
                if time.monotonic() > stop or not alive(self.pid):
                    raise Failed("the window does not answer; it may still be opening the world. See simulator_log")
                time.sleep(0.02)
            with open(path + ".answer") as f:
                verdict, _, answer = f.read().partition("\n")
            for n in done:
                os.remove(f"{folder}/{n}.answer")
        if verdict != "ok":
            raise Failed(answer.strip())
        return answer

    def window_state(self):
        return {k: v for k, *v in (line.split("\t") for line in self.window("state").splitlines())}

    def log(self, lines=40):
        try:
            with open(self.info["log"], errors="replace") as f:
                return "".join(f.readlines()[-lines:])
        except (KeyError, OSError):
            return "(this simulator was started in a terminal; its messages are there)"

    def px4(self, program, *arguments, timeout=10):
        if not self.vehicle:
            raise Failed("no PX4 runs here; stop and start with a vehicle")
        path = f"{self.info['px4_bin']}/px4-{program}"
        if not re.fullmatch(r"[a-z0-9_]+", program) or not os.path.exists(path):
            raise Failed(f"PX4 has no command {program}")
        try:
            done = subprocess.run([path, "--instance", str(self.number), *arguments], capture_output=True, text=True, timeout=timeout, stdin=subprocess.DEVNULL)
        except subprocess.TimeoutExpired:
            raise Failed(f"PX4's {program} did not come back in {timeout} s")
        return re.sub(r"\x1b\[[0-9;]*m", "", done.stdout + done.stderr).strip()

    def vehicle_model(self):
        if not self.vehicle:
            raise Failed("no vehicle flies here; stop and start with one (list_library shows them)")
        return self.name


def alive(pid):
    try:
        os.kill(pid, 0)
        with open(f"/proc/{pid}/stat") as f:
            return f.read().rpartition(")")[2].split()[0] != "Z"
    except (OSError, IndexError):
        return False


def session():
    found = Session.find()
    if not found:
        raise Failed("no robosim is running; use start")
    return found


def angles(w, x, y, z):
    return (math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))),
            math.degrees(math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))),
            math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))))


def quaternion(roll, pitch, yaw):
    (cr, sr), (cp, sp), (cy, sy) = ((math.cos(math.radians(a) / 2), math.sin(math.radians(a) / 2)) for a in (roll, pitch, yaw))
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


def pose_text(position, rotation):
    return "position {{x: {} y: {} z: {}}} orientation {{w: {} x: {} y: {} z: {}}}".format(*position, *quaternion(*rotation))


def text(value):
    return json.dumps(value, ensure_ascii=False)


# MAVLink: only what is needed to fly PX4, so that nobody has to install anything

class Link:
    """A MAVLink 2 link of our own to PX4, beside those of ground stations and other programs."""
    LOCAL, REMOTE = 15201, 15200  # and two more for each further vehicle; PX4 itself uses 14280 to 14679
    KINDS = {  # name: (number, checksum seed, layout, fields)
        "HEARTBEAT": (0, 50, "<IBBBBB", "custom_mode type autopilot base_mode system_status version"),
        "SYS_STATUS": (1, 124, "<IIIHHhHHHHHHb", "a b c load voltage current drop e1 e2 e3 e4 e5 battery"),
        "GLOBAL_POSITION_INT": (33, 104, "<IiiiihhhH", "time lat lon alt relative_alt vx vy vz hdg"),
        "MISSION_REQUEST": (40, 230, "<HBBB", "seq target component kind"),
        "MISSION_SET_CURRENT": (41, 28, "<HBB", "seq target component"),
        "MISSION_CURRENT": (42, 28, "<H", "seq"),
        "MISSION_COUNT": (44, 221, "<HBBB", "count target component kind"),
        "MISSION_ACK": (47, 153, "<BBBB", "target component type kind"),
        "MISSION_REQUEST_INT": (51, 196, "<HBBB", "seq target component kind"),
        "MISSION_ITEM_INT": (73, 38, "<ffffiifHHBBBBBB", "p1 p2 p3 p4 x y z seq command target component frame current go_on kind"),
        "COMMAND_INT": (75, 158, "<ffffiifHBBBBB", "p1 p2 p3 p4 x y z command target component frame current go_on"),
        "COMMAND_LONG": (76, 152, "<fffffffHBBB", "p1 p2 p3 p4 p5 p6 p7 command target component confirmation"),
        "COMMAND_ACK": (77, 143, "<HBBiBB", "command result progress param2 target component"),
        "EXTENDED_SYS_STATE": (245, 130, "<BB", "vtol landed"),
        "STATUSTEXT": (253, 83, "<B50s", "severity text")}
    BY_NUMBER = {v[0]: (k, *v[1:]) for k, v in KINDS.items()}
    MODES = {(4, 1): "ready", (4, 2): "takeoff", (4, 3): "hold", (4, 4): "mission", (4, 5): "return", (4, 6): "land", (1, 0): "manual",
             (2, 0): "altitude", (3, 0): "position", (6, 0): "offboard", (7, 0): "stabilized"}
    ERRORS = {1: "refused for now", 2: "denied", 3: "unsupported", 4: "failed", 6: "cancelled"}

    def __init__(self, sim):
        self.last, self.said, self.sequence, self.waiting = {}, [], 0, []
        self.LOCAL, self.REMOTE, self.system = self.LOCAL + 2 * sim.number, self.REMOTE + 2 * sim.number, sim.number + 1
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.socket.bind(("127.0.0.1", self.LOCAL))
        except OSError:
            raise Failed(f"another program holds UDP port {self.LOCAL}; is a second agent flying?")
        self.socket.settimeout(0.2)
        stop, asked = time.monotonic() + 8, False
        while not ("HEARTBEAT" in self.last and "GLOBAL_POSITION_INT" in self.last and "EXTENDED_SYS_STATE" in self.last):
            if time.monotonic() > stop:
                self.close()
                raise Failed("PX4 does not answer over MAVLink, or has no position yet; try again in some seconds")
            if not self.receive() and not asked and time.monotonic() > stop - 7:
                sim.px4("mavlink", "start", "-x", "-u", str(self.REMOTE), "-o", str(self.LOCAL), "-t", "127.0.0.1", "-m", "onboard", "-r", "100000")
                asked = True

    def close(self):
        self.socket.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    @staticmethod
    def checksum(data):
        crc = 0xFFFF
        for b in data:
            t = b ^ (crc & 0xFF)
            t ^= (t << 4) & 0xFF
            crc = (crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)
        return crc

    @classmethod
    def pack(cls, name, sequence=0, **fields):
        number, seed, layout, names = cls.KINDS[name]
        body = struct.pack(layout, *(fields.get(n, 0) for n in names.split())).rstrip(b"\0") or b"\0"
        head = struct.pack("<BBBBBB", len(body), 0, 0, sequence & 255, 246, 190) + number.to_bytes(3, "little")
        return b"\xfd" + head + body + struct.pack("<H", cls.checksum(head + body + bytes([seed])))

    @classmethod
    def unpack(cls, data):
        """The messages of one datagram as (name, sender, fields)."""
        out, i = [], 0
        while i + 12 <= len(data) and data[i] == 0xFD:
            size, signed, number = data[i + 1], data[i + 2] & 1, int.from_bytes(data[i + 7:i + 10], "little")
            end = i + 10 + size
            if number in cls.BY_NUMBER and end + 2 <= len(data):
                name, seed, layout, names = cls.BY_NUMBER[number]
                if struct.unpack_from("<H", data, end)[0] == cls.checksum(data[i + 1:end] + bytes([seed])):
                    want = struct.calcsize(layout)
                    out.append((name, data[i + 6], dict(zip(names.split(), struct.unpack(layout, data[i + 10:end][:want].ljust(want, b"\0"))))))
            i = end + 2 + (13 if signed else 0)
        return out

    def send(self, name, **fields):
        self.sequence += 1
        self.socket.sendto(self.pack(name, self.sequence, target=self.system, component=1, **fields), ("127.0.0.1", self.REMOTE))

    def receive(self):
        """Takes in one datagram; False when none came."""
        try:
            data = self.socket.recv(2048)
        except socket.timeout:
            return False
        for name, component, fields in self.unpack(data):
            if name == "HEARTBEAT" and (component != 1 or fields["autopilot"] != 12):
                continue
            self.last[name] = fields
            self.waiting.append((name, fields))
            if name == "STATUSTEXT":
                self.said.append(fields["text"].split(b"\0")[0].decode(errors="replace"))
        return True

    def wait(self, names, true=lambda f: True, timeout=3.0):
        stop = time.monotonic() + timeout
        while True:
            while self.waiting:
                name, fields = self.waiting.pop(0)
                if name in names and true(fields):
                    return name, fields
            if time.monotonic() > stop:
                return None, None
            self.receive()

    def command(self, number, *values, place=None, must=True):
        """values: p1 to p7, or p1 to p4 with a place (lat, lon, height above sea)."""
        values = list(values) + [0.0] * (7 - len(values))
        self.waiting.clear()
        for _ in range(3):
            if place:
                self.send("COMMAND_INT", command=number, frame=0, x=place[0], y=place[1], z=place[2], **{f"p{i + 1}": values[i] for i in range(4)})
            else:
                self.send("COMMAND_LONG", command=number, **{f"p{i + 1}": v for i, v in enumerate(values)})
            _, ack = self.wait(["COMMAND_ACK"], lambda f: f["command"] == number and f["result"] != 5, 2.0)
            if ack:
                break
        result = ack["result"] if ack else -1
        if result and must:
            stop = time.monotonic() + 0.5  # PX4 says why right after
            while time.monotonic() < stop:
                self.receive()
            raise Failed(f"PX4: command {number} {self.ERRORS.get(result, 'got no answer')}. " + "; ".join(self.said[-4:]))
        return result

    def mode(self, main, sub):
        self.command(176, 1, main, sub)

    def arm(self):
        """Right after the start PX4 refuses for some seconds, until its sensors have settled."""
        for _ in range(20):
            if self.command(400, 1, must=False) == 0:
                return
            self.wait(["COMMAND_LONG"], lambda f: False, 1.0)
        self.command(400, 1)

    @property
    def armed(self):
        return bool(self.last["HEARTBEAT"]["base_mode"] & 128)

    @property
    def landed(self):
        return self.last["EXTENDED_SYS_STATE"]["landed"] == 1

    @property
    def plane(self):
        return self.last["HEARTBEAT"]["type"] == 1

    @property
    def flight_mode(self):
        m = self.last["HEARTBEAT"]["custom_mode"]
        return self.MODES.get(((m >> 16) & 255, m >> 24), str(m))

    def refresh(self, seconds=0.0):
        """Reads what has come, and at least one new position."""
        self.last.pop("GLOBAL_POSITION_INT", None)
        stop = time.monotonic() + max(seconds, 0.0)
        limit = stop + 3
        while time.monotonic() < stop or "GLOBAL_POSITION_INT" not in self.last:
            if time.monotonic() > limit:
                raise Failed("PX4 stopped sending its position; is the simulation paused?")
            self.receive()
        self.waiting.clear()

    def upload(self, items):
        """Gives PX4 a mission. It remembers the step of the last one, also over a restart, so it is told to begin at the first."""
        if self.flight_mode == "mission" and not self.landed:
            self.mode(4, 3)  # so that the new one starts at its beginning
        self.waiting.clear()
        for _ in range(3):
            self.send("MISSION_COUNT", count=len(items))
            name, ask = self.wait(["MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"], timeout=2.0)
            if name:
                break
        while name and name != "MISSION_ACK":
            if ask["seq"] < len(items):
                self.send("MISSION_ITEM_INT", seq=ask["seq"], go_on=1, **items[ask["seq"]])
            name, ask = self.wait(["MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"], timeout=5.0)
        if not name or ask["type"] != 0:
            raise Failed(f"PX4 did not take the mission ({ask['type'] if name else 'no answer'}). " + "; ".join(self.said[-4:]))
        self.send("MISSION_SET_CURRENT", seq=0)
        self.wait(["MISSION_CURRENT"], lambda f: f["seq"] == 0, 3.0)


class Map:
    """Turns metres of the world into what PX4 wants, from where the vehicle is and where PX4 believes it to be."""

    def __init__(self, sim, link):
        link.refresh()
        (self.x, self.y, self.z), self.turned = sim.model(sim.vehicle_model())
        here = link.last["GLOBAL_POSITION_INT"]
        self.lat, self.lon, self.alt, self.above = here["lat"], here["lon"], here["alt"] / 1000, here["relative_alt"] / 1000
        s = 1 - 0.00669438 * math.sin(math.radians(self.lat * 1e-7)) ** 2
        self.north, self.east = 6378137 * (1 - 0.00669438) / s ** 1.5, 6378137 * math.cos(math.radians(self.lat * 1e-7)) / math.sqrt(s)

    def flat(self, x, y):
        return (int(self.lat + math.degrees((y - self.y) / self.north) * 1e7), int(self.lon + math.degrees((x - self.x) / self.east) * 1e7))

    def sea(self, x, y, z):
        return (*self.flat(x, y), self.alt + z - self.z)

    def home(self, x, y, z):
        """For missions: the height counts from the place of take-off."""
        return (*self.flat(x, y), self.above + z - self.z)


# The tools

TOOLS = {}


def tool(about, **parameters):
    """parameters: name=(JSON schema, required?)"""
    def add(function):
        TOOLS[function.__name__] = (function, {
            "name": function.__name__, "description": about, "inputSchema": {
                "type": "object", "properties": {k: v[0] for k, v in parameters.items()},
                "required": [k for k, v in parameters.items() if v[1]], "additionalProperties": False}})
        return function
    return add


def number(about, **more):
    return {"type": "number", "description": about, **more}


def string(about, **more):
    return {"type": "string", "description": about, **more}


def flag(about):
    return {"type": "boolean", "description": about}


def point(about):
    return {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3, "description": about}


def picture_of(path, kind="image/jpeg"):
    with open(path, "rb") as f:
        return {"type": "image", "data": base64.b64encode(f.read()).decode(), "mimeType": kind}


@tool("Worlds that can be opened, vehicles that PX4 can fly, and models that can be put into a world.")
def list_library():
    out = subprocess.run([ROOT + "/robosim", "--list"], capture_output=True, text=True, stdin=subprocess.DEVNULL).stdout
    models = sorted({n for folder in library() if os.path.isdir(folder) for n in os.listdir(folder) if os.path.isfile(f"{folder}/{n}/model.sdf")})
    own = os.path.expanduser("~/robosim/worlds")
    saved = [f"{own}/{n}" for n in sorted(os.listdir(own))] if os.path.isdir(own) else []
    return f"{out}saved worlds: {', '.join(saved) or 'none'}\nmodels: {', '.join(models)}"


@tool("Add-ons: worlds and models that are too large for the package, such as forests of Turkish trees. Without arguments: the list with sizes and what is here. "
      "They come from the internet and take disk space: tell the user the size and ask before fetching.",
      add=(string("name of an add-on to fetch, with those it needs"), False), remove=(string("name of one to delete from the disk"), False))
def addons(add=None, remove=None):
    try:
        if remove:
            packs.remove([remove])
        got = packs.add([add]) if add else []
        rows = [f"{p['name']} ({p['title']}: {p['about']}), {p['size'] / 1e6:.0f} MB, {p['state']}" + (f", needs {' '.join(p['needs'])}" if p["needs"] else "") for p in packs.listing()]
    except packs.Failed as error:
        raise Failed(str(error)) from None
    return (f"fetched: {' '.join(got) or 'nothing, it was here already'}\n" if add else "") + "\n".join(rows)


@tool("Opens the simulator with a world and, if wanted, PX4 with a vehicle. Returns when it is ready, or after 100 s with what it is doing. "
      "Only one simulator runs at a time; one that the user has opened is used as it is.",
      world=(string("a name from list_library or the path of an .sdf file; default industrial_yard. airfield has the runway for aeroplanes"), False),
      vehicle=(string("a PX4 vehicle, such as x500 (multicopter), x500_depth (with cameras), robosim_scout (multicopter with a day and a thermal camera and a battery), robosim_trainer (aeroplane), robosim_talon (X-UAV Talon, V-tail aeroplane with a camera), or one of 32 more from list_library: from nano_27g to hexa_sprayer, from wing_820 to male_12m, vtol_2500; none: no PX4"), False),
      view=({"type": "string", "enum": ["window", "offscreen", "headless"],
             "description": "window: the user sees it, too (default when there is a screen); offscreen: pictures without a window; headless: no pictures at all, "
                            "needs no graphics card"}, False),
      at=({"type": "array", "items": {"type": "number"}, "minItems": 6, "maxItems": 6,
           "description": "where the vehicle starts: x, y, z in metres, roll, pitch, yaw in degrees"}, False),
      ground_station=(flag("true when QGroundControl or a radio is used; otherwise PX4 may fly without (default)"), False),
      px4_dir=(string("a PX4 source tree of the user, built, in the place of the bundled PX4"), False))
def start(world="industrial_yard", vehicle=None, view=None, at=None, ground_station=False, px4_dir=None):
    running = Session.find()
    if running:
        raise Failed(f"robosim already runs (process {running.pid}, {running.info.get('world')}, vehicle {running.vehicle or 'none'}); use it, or stop it first")
    if view is None:
        view = "window" if os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY") else "offscreen"
    command = [ROOT + "/robosim", world]
    if px4_dir:
        command += ["--px4-dir", px4_dir]
    if vehicle:
        command += ["--px4", vehicle]
        command += [] if ground_station else ["--no-gcs"]
        if at:
            command += ["--at", ",".join(str(v) for v in [*at[:3], *map(math.radians, at[3:])])]
    if view == "headless":
        command.append("--headless")
    command += ["--"] + (["-RenderOffscreen", "-ResX=1920", "-ResY=1080", "-nosound"] if view == "offscreen" else [])
    os.makedirs(STATE, exist_ok=True)
    log = STATE + "/agent.log"
    with open(log, "w") as f:
        process = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=f, stderr=f, start_new_session=True,
                                   env=dict(os.environ, ROBOSIM_LOG_FILE=log))
    stop, ready = time.monotonic() + 100, False
    while time.monotonic() < stop and not ready:
        time.sleep(0.5)
        if process.poll() is not None:
            with open(log, errors="replace") as f:
                raise Failed("robosim ended:\n" + "".join(f.readlines()[-15:]))
        sim = Session.find()
        if not sim:
            continue
        try:
            if vehicle:
                with open(log, errors="replace") as f:
                    ready = "Ready for takeoff" in f.read()
            elif sim.headless:
                ready = bool(sim.world())
            else:
                ready = int(sim.window_state()["models"][0]) > 0
        except Failed:
            pass
    return ("ready. " if ready else "still starting (the first start compiles shaders); ask status again. ") + status()


@tool("Closes the simulator and PX4.", even_if_users=(flag("true to close one that the user opened, after asking the user"), False))
def stop(even_if_users=False):
    sim = session()
    if "log" not in sim.info and not even_if_users:
        raise Failed("the user opened this robosim, not you; ask before closing it, then use even_if_users=true")
    os.kill(sim.pid, signal.SIGTERM)
    limit = time.monotonic() + 20
    while alive(sim.pid) and time.monotonic() < limit:
        try:
            os.waitpid(sim.pid, os.WNOHANG)
        except ChildProcessError:
            pass
        time.sleep(0.1)
    if alive(sim.pid):
        raise Failed("robosim does not close; its process is " + str(sim.pid))
    shutil.rmtree(sim.folder, ignore_errors=True)
    return "closed"


def flight(sim, link):
    at, turned = sim.model(sim.vehicle_model())
    p = link.last["GLOBAL_POSITION_INT"]
    battery = link.last.get("SYS_STATUS", {}).get("battery", -1)
    return (f"{sim.vehicle_model()}: {'aeroplane' if link.plane else 'multicopter'}, {'armed' if link.armed else 'disarmed'}, "
            f"{'on the ground' if link.landed else 'in the air'}, mode {link.flight_mode}, at x={at[0]:.2f} y={at[1]:.2f} z={at[2]:.2f} m, "
            f"yaw {turned[2]:.0f} deg, speed {math.hypot(p['vx'], p['vy']) / 100:.1f} m/s, climbing {-p['vz'] / 100:.1f} m/s"
            + (f", battery {battery}%" if battery >= 0 else "") + (f"\nPX4 says: {'; '.join(link.said[-5:])}" if link.said else ""))


@tool("What runs, the time, the weather, and the state of the vehicle.")
def status():
    sim = Session.find()
    if not sim:
        return "no robosim is running"
    lines = [f"robosim, process {sim.pid}, vehicle {sim.vehicle or 'none'}{' (of ' + ', '.join(sim.fleet) + ')' if len(sim.fleet) > 1 else ''}, {'headless' if sim.headless else 'with pictures'}"]
    try:
        def clocks():
            m = sim.message(f"/world/{sim.world()}/stats") or {}
            return [int(m.get(k, {}).get("sec", 0)) + m.get(k, {}).get("nsec", 0) * 1e-9 for k in ("simTime", "realTime")], bool(m.get("paused"))
        begin, _ = clocks()
        time.sleep(0.5)  # over a while, because single steps come in bursts
        end, paused = clocks()
        lines.append(f"world {sim.world()}, time {end[0]:.2f} s, "
                     + ("paused" if paused else f"running, {(end[0] - begin[0]) / max(end[1] - begin[1], 1e-3):.2f} x real time"))
        if not sim.headless:
            now = sim.window_state()
            lines.append("sun: height {} deg, direction {} deg".format(*now["sun"]))
        lines.append(told(sim, "weather").split(" skies=")[0])
        lines.append(told(sim, "temperature"))
        lines.append(told(sim, "wind"))
        if sim.vehicle and sim.vehicle_model() in told(sim, "battery"):
            lines.append(told(sim, "battery", f"model={sim.vehicle_model()}"))
        if sim.vehicle:
            with Link(sim) as link:
                link.refresh(1.2)
                lines.append(flight(sim, link))
    except Failed as e:
        lines.append(str(e))
    return "\n".join(lines)


@tool("The last lines that the simulator and PX4 wrote. For finding out why something does not work.", lines=(number("how many, default 40"), False))
def simulator_log(lines=40):
    sim = Session.find()
    if not sim:
        path = STATE + "/agent.log"
        if not os.path.exists(path):
            return "nothing was started from here yet"
        with open(path, errors="replace") as f:
            return "robosim does not run. The last run wrote:\n" + "".join(f.readlines()[-int(lines):])
    out = sim.log(int(lines))
    simulator = STATE + "/simulator.log"
    if sim.vehicle and os.path.exists(simulator):
        with open(simulator, errors="replace") as f:
            out = "PX4:\n" + out + "\nsimulator:\n" + "".join(f.readlines()[-int(lines):])
    return out[-12000:]


# Flying

def settle(sim, link, timeout=40):
    """PX4 sets its height anew some seconds after its start, and may refuse or fly wrong before."""
    limit, good = time.monotonic() + timeout, 0
    while time.monotonic() < limit:
        local = dict(re.findall(r"^\s*(z|vz): (\S+)", sim.px4("listener", "vehicle_local_position"), re.M))
        ready = "pre_flight_checks_pass: True" in sim.px4("listener", "vehicle_status")
        good = good + 1 if ready and abs(float(local.get("z", 9))) < 0.4 and abs(float(local.get("vz", 9))) < 0.15 else 0
        if good >= 4:
            return
        link.refresh(0.5)
    raise NotReady("PX4 is not ready to fly: " + ("; ".join(link.said[-4:]) or sim.px4("commander", "check")[-600:]))


def remember_start(sim, spot):
    """Where the vehicle stood before it took off: an aeroplane lands there, in the same direction."""
    with open(f"{sim.folder}/start{sim.number}.json", "w") as f:
        json.dump([spot.x, spot.y, spot.z, spot.turned[2]], f)


def runway(sim):
    try:
        with open(f"{sim.folder}/start{sim.number}.json") as f:
            x, y, z, yaw = json.load(f)
    except OSError:
        raise Failed("it is not known where this aeroplane took off, so not where to land; give fly_mission points and land it yourself")
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    return lambda ahead, left, up: (x + c * ahead - s * left, y + s * ahead + c * left, z + up)


def item(command, place=None, **more):
    if place is None:
        return dict(command=command, frame=2, p4=0.0, **more)
    return dict(command=command, frame=6, x=place[0], y=place[1], z=place[2], **{"p4": NAN, **more})


def glide(sim):
    """The angle at which this aeroplane comes down to land, from its px4.params; PX4 refuses a steeper way."""
    try:
        with open(f"{ROOT}/vehicles/{sim.vehicle}/px4.params") as f:
            return next(float(line.split("=")[1].split("#")[0]) for line in f if line.startswith("FW_LND_ANG="))
    except (OSError, StopIteration, ValueError):
        return 6.0


def landing(sim, spot):
    """Beside the runway, in line with it, down."""
    on, height = runway(sim), 28
    out = height / math.tan(math.radians(glide(sim) * 0.97))
    return [item(189), item(16, spot.home(*on(-out - 150, 130, height + 8))), item(16, spot.home(*on(-out, 0, height))), item(21, spot.home(*on(0, 0, 0)))]


def plan(sim, items=None, lands=False):
    """Remembers the mission that PX4 has got, or tells: (number of steps, does it end with a landing?)"""
    path = sim.folder + "/plan.json"
    if items is not None:
        with open(path, "w") as f:
            json.dump([len(items), lands], f)
    try:
        with open(path) as f:
            return json.load(f)
    except OSError:
        return 0, False


def follow(sim, link, done, wait):
    """Looks on until done() or `wait` seconds have passed."""
    limit = time.monotonic() + wait
    while time.monotonic() < limit:
        link.refresh(0.4)
        if done():
            return True
    return False


WAIT = number("how many seconds to wait for it at most, default 45, up to 100; it goes on afterwards, status tells how far it is", maximum=100)


@tool("Arms and takes off. A multicopter rises and hovers; an aeroplane rolls along the direction it stands in, climbs and then circles. Waits until it is up.",
      height=(number("metres above the ground, default 5, aeroplanes 40"), False), wait=(WAIT, False))
def takeoff(height=None, wait=45):
    sim = session()
    with Link(sim) as link:
        if not link.landed:
            raise Failed("it is already in the air: " + flight(sim, link))
        settle(sim, link)
        spot = Map(sim, link)
        remember_start(sim, spot)
        height = height or (40 if link.plane else 5)
        if link.plane:
            up = runway(sim)(260, 0, height)
            # It stays at the second step; PX4 takes no mission of an aeroplane that does not end with a landing.
            items = [item(22, spot.home(*up)), item(17, spot.home(*up), p3=80.0), *landing(sim, spot)]
            link.upload(items)
            plan(sim, items, True)
            link.mode(4, 4)
        else:
            link.command(22, 0, 0, 0, NAN, NAN, NAN, spot.alt + height)
        link.arm()
        up = follow(sim, link, lambda: link.last["GLOBAL_POSITION_INT"]["relative_alt"] / 1000 - spot.above > height * 0.9 - 0.2, min(wait, 100))
        return ("up. " if up else "still climbing. ") + flight(sim, link)


@tool("Flies to a point in the metres of the world (x, y, z up; the same as in list_models) and stays there; an aeroplane circles there. "
      "It flies straight and does not avoid obstacles: look at the way first, or fly above everything.",
      to=(point("x, y, z in metres"), True), speed=(number("m/s; default: PX4's own"), False),
      yaw=(number("direction of the nose in degrees, counter-clockwise from x; default: PX4 decides"), False), wait=(WAIT, False))
def fly_to(to, speed=None, yaw=None, wait=45):
    sim = session()
    with Link(sim) as link:
        if link.landed:
            raise Failed("it stands on the ground; use takeoff first")
        spot = Map(sim, link)
        link.command(192, speed or -1, 1, 80 if link.plane else 0, NAN if yaw is None else math.radians(90 - yaw), place=spot.sea(*to))
        near = 100 if link.plane else 0.7

        def there():
            at, _ = sim.model(sim.vehicle_model())
            return math.dist(at, to) < near and (link.plane or math.hypot(link.last["GLOBAL_POSITION_INT"]["vx"], link.last["GLOBAL_POSITION_INT"]["vy"]) < 40)
        came = follow(sim, link, there, min(wait, 100))
        return ("there. " if came else "still on the way. ") + flight(sim, link)


@tool("Flies a whole mission by itself: takes off if it is on the ground, flies through the points and lands (a multicopter at the last point, an aeroplane on "
      "the runway where it took off). Returns after `wait` seconds, while it goes on.",
      points=({"type": "array", "minItems": 1, "maxItems": 200, "items": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
               "description": "x, y, z in metres of the world, in order. Aeroplanes need at least 100 m between points and 30 m of height"}, True),
      speed=(number("m/s; default: PX4's own"), False), land=(flag("land at the end (default); otherwise it stays at the last point"), False), wait=(WAIT, False))
def fly_mission(points, speed=None, land=True, wait=45):
    sim = session()
    with Link(sim) as link:
        steps = send_mission(sim, link, points, speed, land)
        began = time.monotonic()
        done = follow(sim, link, lambda: time.monotonic() - began > 5 and link.landed and not link.armed, min(wait, 100))
        step = link.last.get("MISSION_CURRENT", {}).get("seq", 0)
        return ("flown and landed. " if done else f"on its way, step {step + 1} of {steps}. ") + flight(sim, link)


def send_mission(sim, link, points, speed=None, land=True, patience=40):
    """Gives PX4 the mission and starts it; how many steps it has."""
    ground = link.landed
    if ground:
        settle(sim, link, patience)
    spot = Map(sim, link)
    if ground:
        remember_start(sim, spot)
    items = []
    if ground:
        first = runway(sim)(260, 0, 30) if link.plane else (spot.x, spot.y, max(points[0][2], spot.z + 2))
        items.append(item(22, spot.home(*first)))
    if speed:
        items.append(item(178, p1=1.0, p2=float(speed), p3=-1.0))
    items += [item(16, spot.home(*p)) for p in points]
    if link.plane:
        items += ([] if land else [item(17, spot.home(*points[-1]), p3=80.0)]) + landing(sim, spot)
    elif land:
        items.append(item(21, (*spot.flat(*points[-1][:2]), 0.0)))
    else:
        items.append(item(17, spot.home(*points[-1])))
    link.upload(items)
    plan(sim, items, land or link.plane)
    link.mode(4, 4)
    if ground:
        link.arm()
    return len(items)


@tool("Lands: a multicopter where it is, an aeroplane on the runway where it took off (a circuit of about a minute).", wait=(WAIT, False))
def land(wait=45):
    sim = session()
    with Link(sim) as link:
        if link.landed:
            return "it is on the ground already. " + flight(sim, link)
        steps, lands = plan(sim)
        link.refresh(1.2)
        if link.plane and lands and link.flight_mode == "mission" and link.last.get("MISSION_CURRENT", {}).get("seq", 0) >= steps - 4:
            pass  # it is landing already
        elif link.plane:
            items = landing(sim, Map(sim, link))
            link.upload(items)
            plan(sim, items, True)
            link.mode(4, 4)
        else:
            link.mode(4, 6)
        down = follow(sim, link, lambda: link.landed and not link.armed, min(wait, 100))
        return ("landed. " if down else "still coming down. ") + flight(sim, link)


@tool("Another way of flying: hold (stay here; an aeroplane circles), return (back to where it took off, and land), mission (go on with it), or position, altitude, "
      "stabilized for a pilot with a joystick.", mode=({"type": "string", "enum": ["hold", "return", "mission", "position", "altitude", "stabilized"]}, True))
def flight_mode(mode):
    sim = session()
    with Link(sim) as link:
        if mode == "hold" and not link.landed:
            # The mode alone would not stop a fly_to, which PX4 flies in "hold", too. Without a place this means: brake and stay.
            link.command(192, -1, 1, 0, NAN, NAN, NAN, NAN)
        else:
            link.mode(*next(k for k, v in Link.MODES.items() if v == mode))
        link.refresh(1.2)
        return flight(sim, link)


@tool("Brings one more vehicle with a PX4 of its own into the running world, up to fifty; or gives a PX4 to a model that stands there already. The flying tools then mean this "
      "one, until choose_vehicle.", vehicle=(string("a name from list_library"), True),
      at=({"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 6, "description": "x, y, z in metres, then roll, pitch, yaw in degrees"}, False),
      model=(string("the model in the world that it shall fly"), False))
def add_vehicle(vehicle, at=None, model=None):
    sim = session()
    command = [ROOT + "/robosim", "--join", vehicle, "--no-gcs"] + (["--model", model] if model else [])
    if at:
        command += ["--at", ",".join(str(v) for v in [*at[:3], *map(math.radians, at[3:])])]
    os.makedirs(STATE, exist_ok=True)
    log = f"{STATE}/join-{time.time_ns()}.log"
    with open(log, "w") as f:
        process = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=f, stderr=f, start_new_session=True, env=dict(os.environ, ROBOSIM_SESSION=sim.folder))
    limit = time.monotonic() + 60
    while time.monotonic() < limit:
        time.sleep(0.5)
        with open(log, errors="replace") as f:
            said = f.read()
        if process.poll() is not None:
            raise Failed("it did not start:\n" + said[-1500:])
        if "Ready for takeoff" in said:
            break
    name = re.search(r"robosim: (\S+) flies with PX4", said)
    Session.chosen = name[1] if name else None
    return ("ready. " if "Ready for takeoff" in said else "still getting ready; ask status. ") + f"It is called {Session.chosen}"


@tool("Which vehicle the flying tools mean, when several fly.", name=(string("its model, such as x500_1"), True))
def choose_vehicle(name):
    before, Session.chosen = Session.chosen, name
    try:
        sim = session()
    except Failed:
        Session.chosen = before
        raise
    return f"{sim.name}, PX4 number {sim.number}; there are: {', '.join(sim.fleet)}"


@tool("Pushes a model, as with a hand: force and torque in the frame of the world, or of the model with body=true. Without force and torque: what pushes now. What stands fixed does not move.",
      model=(string("its name"), False), force=(point("newtons"), False), torque=(point("newton metres"), False), seconds=(number("how long, default 0.1; 0: until stop"), False),
      link=(string("one of its links; default: the first"), False), body=(flag("in the frame of the model"), False), stop=(flag("ends the pushes of this model"), False))
def push(stop=False, **wanted):
    given = {k: ",".join(f"{v:g}" for v in w) if isinstance(w, list) else "yes" if w is True else "no" if w is False else w for k, w in wanted.items()}
    return told(session(), "push", words(given) + (" stop" if stop else ""))


@tool("Runs a command of PX4's console, for example `param set MPC_XY_VEL_MAX 5`, `param show MPC_*`, `commander status`, `commander mode auto:rtl`, "
      "`listener vehicle_attitude`, `failure motor off -i 1`.", command=(string("the command with its arguments"), True))
def px4_console(command):
    words = command.split()
    if not words:
        raise Failed("no command")
    return session().px4(*words)[-8000:] or "(done, it wrote nothing)"


# Looking

@tool("A picture of the world from outside. Without arguments: what the window shows now. With a model or a point: from `distance` metres away.",
      model=(string("the model to look at, for example the vehicle x500_0"), False), at=(point("or the point to look at: x, y, z"), False),
      eye=(point("where to look from: x, y, z. In the place of distance, height and bearing"), False),
      distance=(number("metres, default 6"), False), height=(number("of the eye above what is looked at, default 0.4 of the distance"), False),
      bearing=(number("from where, in degrees counter-clockwise from x; default 225"), False),
      width=(number("of the picture in pixels, default 1280"), False), panels=(flag("with the panels of the editor over it, default false"), False))
def picture(model=None, at=None, eye=None, distance=6, height=None, bearing=225, width=1280, panels=False):
    sim = session()
    if model:
        at = list(sim.model(model)[0])
    if eye and not at:
        raise Failed("say with model or at what to look at")
    if at:
        height = 0.4 * distance if height is None else height
        a = math.radians(bearing)
        eye = eye or [at[0] + distance * math.cos(a), at[1] + distance * math.sin(a), at[2] + height]
        sim.window("look", *eye, *at, *([model] if model else []))  # with a model that moves the eye goes along
        time.sleep(1.0)  # light and shadows come in
    path = f"{sim.folder}/picture_{time.time_ns()}.jpg"
    sim.window("shot", path, int(width), *([] if panels else ["plain"]))
    out = picture_of(path)
    os.remove(path)
    return [out]


def png(width, height, channels, rows):
    raw = b"".join(b"\0" + r for r in rows)
    chunk = lambda kind, data: struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2 if channels == 3 else 0, 0, 0, 0)) \
        + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b"")


def image_message(m, width):
    """A gz.msgs.Image as PNG, made smaller by leaving out points, and a line about it."""
    w, h, step = m.get("width", 0), m.get("height", 0), m.get("step", 0)
    data, kind = base64.b64decode(m.get("data", "")), m.get("pixelFormatType", "")
    every = max(1, math.ceil(w / width))
    lines, columns = range(0, h, every), range(0, w, every)
    if kind in ("RGB_INT8", "BGR_INT8"):
        rows = []
        for y in lines:
            row = data[y * step:y * step + 3 * w]
            r, g, b = (row[c::3][::every] for c in ((0, 1, 2) if kind == "RGB_INT8" else (2, 1, 0)))
            out = bytearray(3 * len(r))
            out[0::3], out[1::3], out[2::3] = r, g, b
            rows.append(bytes(out))
        return png(len(columns), len(rows), 3, rows), f"{w}x{h}"
    if kind == "L_INT8":
        return png(len(columns), len(lines), 1, [data[y * step:y * step + w][::every] for y in lines]), f"{w}x{h}, grey"
    if kind in ("R_FLOAT32", "L_INT16"):
        letter, size = ("f", 4) if kind == "R_FLOAT32" else ("H", 2)
        values = [struct.unpack_from(f"<{w}{letter}", data, y * step)[::every] for y in lines]
        good = [v for row in values for v in row if math.isfinite(v)]
        low, high = (min(good), max(good)) if good else (0, 1)
        scale = 255 / ((high - low) or 1)
        rows = [bytes(int(255 - (v - low) * scale) if math.isfinite(v) else 0 for v in row) for row in values]
        middle = values[len(values) // 2][len(columns) // 2]
        return png(len(columns), len(rows), 1, rows), f"{w}x{h}, white is {low:.2f}, dark grey {high:.2f}, black nothing measured; in the middle {middle:.2f}"
    raise Failed(f"pictures of the kind {kind} cannot be shown")


@tool("What a camera of a robot sees now (also depth, thermal and segmentation cameras). Without a topic: the first camera found.",
      topic=(string("the topic of the camera, see list_topics"), False), width=(number("at most this wide in pixels, default 960"), False))
def camera(topic=None, width=960):
    sim = session()
    names = sim.gz("topic", "-l").split()
    if topic and topic not in names:  # MODEL/SENSOR, as set_camera calls them
        parts = topic.strip("/").split("/")
        found = [t for t in names if t.endswith("/image") and f"/sensor/{parts[-1]}/" in t and (len(parts) == 1 or f"/model/{parts[0]}/" in t)]
        topic = found[0] if len(found) == 1 else topic
    if topic and topic + "/colored" in names:
        topic += "/colored"
    if not topic:
        folders = {t.rsplit("/", 1)[0] for t in names if t.endswith("/camera_info")}
        cameras = [t for t in names if t + "/camera_info" in names or t.endswith("/image") and t.rsplit("/", 1)[0] in folders
                   or re.fullmatch(r"/\w*camera\w*", t) and not t.endswith("camera_info")]
        cameras.sort(key=lambda t: bool(re.search("depth|thermal|segment", t.split("/sensor/")[-1])))  # colour first; a model may be called x500_depth
        if not cameras:
            raise Failed("no camera found; start a vehicle with one, such as x500_depth or x500_mono_cam, or name the topic")
        topic = cameras[0]
    message = sim.message(topic, 10, 4) or sim.message(topic, 10)  # the first pictures after a pause are still finding their light
    if not message or "pixelFormatType" not in message:
        raise Failed(f"no picture came on {topic}; is the simulation paused or headless? The topic may also not be a camera")
    data, about = image_message(message, max(16, width))
    if topic.endswith("/colored"):  # a thermal camera: which temperatures its colours stand for
        about += "; " + told(sim, "camera", "camera=" + "/".join(topic.split("/")[i] for i in (4, 8)))[:300] if topic.count("/") >= 9 else ""
    return [{"type": "text", "text": f"{topic}: {about}"}, {"type": "image", "data": base64.b64encode(data).decode(), "mimeType": "image/png"}]


@tool("The topics that sensors and programs publish (Gazebo Transport; ros_gz_bridge brings them into ROS 2).", filter=(string("only names with this in them"), False))
def list_topics(filter=""):
    return "\n".join(t for t in session().gz("topic", "-l").split() if filter in t) or "none"


@tool("The next message on a topic, as JSON: LiDAR, IMU, GNSS, contacts, anything. For cameras use camera.", topic=(string("its name"), True),
      limit=(number("cut after so many characters, default 4000"), False))
def read_topic(topic, limit=4000):
    message = session().message(topic, 8)
    if message is None:
        raise Failed(f"nothing came on {topic} in 8 s; does it exist, and is the simulation running?")
    out = json.dumps(message, ensure_ascii=False)
    return out if len(out) <= limit else out[:int(limit)] + f" ... ({len(out)} characters)"


@tool("Sends a message on a topic, for example a velocity to a rover: /model/NAME/cmd_vel, gz.msgs.Twist, `linear {x: 1} angular {z: 0.3}`.",
      topic=(string("its name"), True), type=(string("such as gz.msgs.Twist"), True), message=(string("the message in protobuf's text form"), True))
def publish(topic, type, message):
    session().gz("topic", "-t", topic, "-m", type, "-p", message)
    return "sent"


# The world

@tool("All models in the world with their positions (metres) and roll, pitch, yaw (degrees).", filter=(string("only names with this in them"), False))
def list_models(filter=""):
    rows = [f"{n}: " + ("x={:.2f} y={:.2f} z={:.2f}, {:.0f} {:.0f} {:.0f}".format(*p[0], *p[1]) if p else "?") for n, p in session().models().items() if filter in n]
    return "\n".join(rows) or "none"


@tool("Puts something into the world: a model of the library, an SDF or URDF file, a text in SDF, or a simple box, sphere or cylinder.",
      position=(point("x, y, z in metres. Of models the origin is usually at the bottom, of simple shapes in the middle"), True),
      model=(string("a name from list_library, or the path of a model.sdf or .urdf file"), False), sdf=(string("or a whole model as SDF text"), False),
      shape=({"type": "string", "enum": ["box", "sphere", "cylinder"], "description": "or a simple shape"}, False),
      size=(point("of the shape: x, y, z in metres; sphere and cylinder take x as diameter. Default 1, 1, 1"), False),
      colour=(point("of the shape: red, green, blue from 0 to 1"), False), mass=(number("of the shape in kg; 0, the default: it stands fixed"), False),
      rotation=(point("roll, pitch, yaw in degrees"), False), name=(string("how to call it; numbered when that is taken"), False))
def add_model(position, model=None, sdf=None, shape=None, size=(1, 1, 1), colour=(0.8, 0.8, 0.8), mass=0, rotation=(0, 0, 0), name=None):
    sim = session()
    if sum(bool(v) for v in (model, sdf, shape)) != 1:
        raise Failed("give exactly one of model, sdf and shape")
    before = set(sim.models())
    if model:
        found = [f"{folder}/{model}/model.sdf" for folder in library() if os.path.isfile(f"{folder}/{model}/model.sdf")]
        path = found[0] if found else os.path.abspath(os.path.expanduser(model))
        if not os.path.isfile(path):
            raise Failed(f"no model called {model}; list_library shows them")
        source, name = f"sdf_filename: {text(path)}", name or (model if found else os.path.basename(path).split(".")[0])
    else:
        if shape:
            x, y, z = size
            form = {"box": f"<box><size>{x} {y} {z}</size></box>", "sphere": f"<sphere><radius>{x / 2}</radius></sphere>",
                    "cylinder": f"<cylinder><radius>{x / 2}</radius><length>{z}</length></cylinder>"}[shape]
            i = {"box": (y * y + z * z, x * x + z * z, x * x + y * y), "sphere": (1.2 * x * x,) * 3,
                 "cylinder": (0.75 * x * x + z * z, 0.75 * x * x + z * z, 1.5 * x * x)}[shape]
            i = [max(mass, 1e-3) * v / 12 for v in i]
            paint = " ".join(str(c) for c in colour) + " 1"
            sdf = (f'<sdf version="1.9"><model name="{shape}"><static>{"false" if mass else "true"}</static><link name="link"><inertial><mass>{mass or 1}</mass>'
                   f"<inertia><ixx>{i[0]}</ixx><iyy>{i[1]}</iyy><izz>{i[2]}</izz></inertia></inertial><collision name=\"collision\"><geometry>{form}</geometry>"
                   f'</collision><visual name="visual"><geometry>{form}</geometry><material><ambient>{paint}</ambient><diffuse>{paint}</diffuse></material>'
                   "</visual></link></model></sdf>")
            name = name or shape
        source = f"sdf: {text(sdf)}"
    asked = f"name: {text(name)} " if name else ""
    sim.service("create", "EntityFactory", f"{source} {asked}allow_renaming: true pose {{{pose_text(position, rotation)}}}")
    limit = time.monotonic() + 15
    while time.monotonic() < limit:
        new = set(sim.models()) - before
        if new:
            return "added " + ", ".join(sorted(new))
        time.sleep(0.3)
    raise Failed("the simulator took it, but no new model has come; see simulator_log")


@tool("Builds walls along corners, with doors and windows in them: a room, a flat, a corridor. They stand on z of the ground.",
      points=({"type": "array", "items": {"type": "array", "items": {"type": "number"}, "minItems": 2, "maxItems": 2}, "minItems": 2, "description": "corners [x, y] in metres, one after the other"}, True),
      openings=({"type": "array", "items": {"type": "array", "items": {"type": "number"}, "minItems": 5, "maxItems": 5},
                 "description": "each [wall, at, width, sill, top]: in which wall (0 goes from the first corner to the second), metres from its start to the middle of the opening, its width, "
                                "and the heights where it begins and ends; sill 0 is a door ([0, 1.5, 0.9, 0, 2.05]), above it is a window with glass ([2, 2, 1.2, 0.9, 2.1])"}, False),
      closed=(flag("true (default): the last corner is joined to the first"), False), name=(string("of the new model, default room"), False),
      height=(number("metres, default 2.6"), False), thickness=(number("metres, default 0.15"), False), z=(number("of the ground, default 0"), False),
      color=({"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3, "description": "red, green, blue from 0 to 1"}, False))
def build_walls(points, openings=(), closed=True, name="room", height=2.6, thickness=0.15, z=0.0, color=(0.86, 0.84, 0.8)):
    import robosim
    try:
        sdf = robosim.walls(points, openings, name, closed, height, thickness, color, z)
    except robosim.Error as e:
        raise Failed(str(e))
    return add_model([points[0][0], points[0][1], z], sdf=sdf, name=name)


@tool("Puts a model somewhere else, at once.", name=(string("of the model"), True), position=(point("x, y, z in metres"), True),
      rotation=(point("roll, pitch, yaw in degrees; default: as it is"), False))
def move_model(name, position, rotation=None):
    sim = session()
    _, now = sim.model(name)
    sim.service("set_pose", "Pose", f"name: {text(name)} {pose_text(position, now if rotation is None else rotation)}")
    return f"moved {name}"


@tool("Takes a model out of the world.", name=(string("of the model"), True))
def remove_model(name):
    sim = session()
    sim.model(name)
    sim.service("remove", "Entity", f"name: {text(name)} type: MODEL")
    return f"removed {name}"


SKIES = ["clear", "few_clouds", "partly_cloudy", "mostly_cloudy", "overcast", "haze", "mist", "fog", "dense_fog", "drizzle", "rain", "heavy_rain",
         "storm", "light_snow", "snow", "blizzard", "after_snow"]


@tool("Changes the weather: a state of the sky by its name, or single values, or both; what is not given stays. It reaches cameras and LiDARs, "
      "too. A season and a sky are enough: the clouds that belong to them come by themselves, and rain brings its rain cloud. Rain out of a clear sky "
      "needs clouds=0 with it. When a temperature is set, it decides whether rain or snow falls. The answer names what is unusual. Without any value it only tells the weather.",
      sky=({"type": "string", "enum": SKIES}, False),
      visibility=(number("how far one sees in fog, in metres; 0: clear"), False), rain=(number("mm/h, heavy: 20"), False),
      clouds=(number("0 to 1", minimum=0, maximum=1), False), wet=(number("wet ground, 0 to 1", minimum=0, maximum=1), False),
      snow=(number("falling snow in mm of water an hour, heavy: 4"), False), snow_cover=(number("lying snow, 0 to 1", minimum=0, maximum=1), False),
      season=(string("spring, summer, autumn, winter, or a month with its share, 10.5 is the middle of October. Trees, temperature, humidity, sun and clouds "
                      "follow it, as is usual at the latitude of the world; a temperature that was set stays"), False))
def set_weather(sky=None, **wanted):
    asked = f"sky={sky} " if sky else ""
    return told(session(), "weather", asked + " ".join(f"{k}={v}" for k, v in wanted.items())).split(" skies=")[0]


CLOUDS = [
    "cumulus_humilis", "cumulus_mediocris", "cumulus_congestus", "cumulus_fractus", "cumulus_radiatus", "stratocumulus",
    "stratocumulus_undulatus", "stratocumulus_cells", "stratus", "nimbostratus", "cumulonimbus_calvus", "cumulonimbus",
    "altocumulus", "altocumulus_floccus", "altocumulus_castellanus", "altocumulus_undulatus", "altocumulus_lenticularis", "altostratus",
    "cirrus_fibratus", "cirrus_uncinus", "cirrus_spissatus", "cirrocumulus", "cirrostratus", "contrails",
]


@tool("Sets the clouds by their kinds, each with the share of the sky it covers: up to three low and middle ones and one high one (cirr..., contrails) at a "
      "time. Usually the weather, the month and the hour choose them; auto=true goes back to that. They go with the wind at their height. "
      "Without any value it only tells them. What belongs to a real place and time tells sky_of_place.",
      kinds=({"type": "object", "description": "kind: share from 0 to 1; KIND.base and KIND.thick: metres. Example: {\"cumulus_mediocris\": 0.4, "
              "\"cumulus_mediocris.base\": 1500, \"cirrus_uncinus\": 0.3}. Kinds: " + " ".join(CLOUDS), "additionalProperties": {"type": "number"}}, False),
      pattern=(number("another number, another arrangement of the same clouds"), False), auto=(flag("the weather chooses"), False))
def set_clouds(kinds=None, pattern=None, auto=None):
    asked = " ".join(f"{k}={v}" for k, v in (kinds or {}).items()) + (f" pattern={int(pattern)}" if pattern is not None else "") + (" auto=yes" if auto else "")
    return told(session(), "clouds", asked).split(" kinds=")[0]


@tool("Gives the world the sky of a real place: weather, clouds, temperature, wind and sun. With a date that of this very day (fetched from the open "
      "record ERA5 at archive-api.open-meteo.com; only the coordinates and the date are sent). Without a date what is usual there in the month at this "
      "hour, offline; with draw one of the real skies of such months by chance, for varied data sets.",
      place=(string("LATITUDE,LONGITUDE such as 39.9,32.9, or a city of the table such as Ankara, Rize, Antalya, London, Delhi"), True),
      date=(string("YYYY-MM-DD, a day that is over"), False), month=(number("1 to 12, without a date; else the present one", minimum=1, maximum=12), False),
      hour=(number("local time, 0 to 23.99; usual: 12", minimum=0, maximum=23.99), False), draw=(string("any number or word"), False))
def sky_of_place(place, date=None, month=None, hour=12, draw=None):
    import robosim_sky as skies
    sim = session()
    try:
        got, about = skies.sky(place, date, hour, draw, month=int(month) if month else None)
    except (skies.Failed, ValueError) as error:
        raise Failed(str(error)) from None
    for what, wanted in got.items():
        told(sim, what, skies.words(wanted))
    return about + "\n" + "\n".join(f"{what}: {skies.words(wanted)}" for what, wanted in got.items())


@tool("Sets the temperature of the air. It falls with the height; below 0 degrees Celsius what falls is snow, and thin or dense air changes "
      "the lift of propellers and wings. Fixed (ground), with day and night (swing, day), or on its way (to, within). "
      "Without any value it only tells the temperature.",
      ground=(number("degrees Celsius at z = 0", minimum=-80, maximum=60), False),
      lapse=(number("colder for each kilometre up; usual: 6.5"), False),
      humidity=(number("0 to 1", minimum=0, maximum=1), False),
      swing=(number("warmer by day and colder by night, by so many degrees", minimum=0), False),
      hour=(number("of the day, now", minimum=0, maximum=24), False),
      day=(number("seconds that a day lasts; usual: 86400", minimum=1), False),
      sun=(flag("the sun moves with the hour"), False),
      to=(number("goes to so many degrees ...", minimum=-80, maximum=60), False), within=(number("... in so many seconds", minimum=0), False),
      standard=(flag("true: back to the standard atmosphere, where rain stays rain"), False))
def set_temperature(standard=None, **wanted):
    if "within" in wanted:
        wanted["in"] = wanted.pop("within")
    asked = " ".join(f"{k}={('no', 'yes')[v] if isinstance(v, bool) else v}" for k, v in wanted.items())
    return told(session(), "temperature", asked + (" given=no" if standard else ""))


@tool("Sets the wind; what is not given stays. Vehicles, rain and snow feel it, headless, too. Speed 0, gust 0 and record '' make it calm. "
      "Without any value it only tells the wind.",
      speed=(number("m/s, the mean 10 m above the ground; 5 a breeze, 10 fresh, 15 too much for most small drones", minimum=0, maximum=60), False),
      direction=(number("degrees it blows from: 90 from +x (east), 0 from +y (north), 270 from -x"), False),
      turbulence=(number("0 smooth, 1 as usual over open ground, 2 very rough", minimum=0, maximum=5), False),
      gust=(number("m/s of the gusts that come on top now and then; 0: none", minimum=0, maximum=40), False),
      gust_every=(number("seconds between these gusts, on average; default 20"), False),
      gust_duration=(number("how long each lasts, default 4 s"), False),
      record=(string("a measured wind that plays again and again instead of speed and direction: mountain_gusts (7 m/s, gusts to 16), "
                     "mountain_strong (9 m/s, even), field_calm (2 m/s), or a CSV file with time, speed, direction; '' ends it"), False),
      gust_now=(number("one gust of so many m/s right now"), False))
def set_wind(gust_now=None, **wanted):
    sim = session()
    asked = " ".join(f"{k}={text(v) if k == 'record' else v}" for k, v in wanted.items())
    if gust_now:
        asked += f" blow={gust_now} for={wanted.get('gust_duration', 4)}"
    return told(sim, "wind", asked.strip())


def told(sim, what, asked=""):
    """Settings as words, docs/services.md. The answer is what counts then."""
    out = sim.service(what + "/set", "StringMsg", "data: " + text(asked), "gz.msgs.StringMsg")
    m = re.search(r'data: "(.*)"', out)
    if not m:
        raise Failed(f"no answer about the {what}")
    answer = m.group(1).replace('\\"', '"')
    if answer.startswith("error:"):
        raise Failed(answer[7:])
    return f"{what}: {answer}"


def words(wanted):
    """key=value for told()."""
    return " ".join(f"{k}={('no', 'yes')[v] if isinstance(v, bool) else text(v) if isinstance(v, str) else v}" for k, v in wanted.items())


@tool("The settings of a camera while it runs, like those of a real one: lens, distortion, exposure, damage. For infrared cameras: fov, zoom, "
      "band, netd, blur, gain, low, high, palette, lamp. Without `camera`: the names of all cameras. Without a value: how it is set.",
      camera=(string("MODEL/SENSOR, or a part of it that is clear"), False),
      fov=(number("degrees from left to right"), False), zoom=(number("times the usual focal length", minimum=0.05), False), focal=(number("mm, with the width of the sensor"), False),
      k1=(number("radial distortion as in OpenCV; -0.3 is a strong barrel"), False), k2=(number("radial distortion"), False), k3=(number("radial distortion"), False),
      p1=(number("tangential distortion"), False), p2=(number("tangential distortion"), False),
      exposure=(string("auto or manual"), False), shutter=(number("seconds; manual exposure, and the blur of motion"), False), iso=(number("sensitivity; more is noisier"), False),
      f_number=(number("aperture; with it things out of focus are blurred, 0 is all sharp"), False), focus=(number("metres to what is sharp, 0 far away"), False),
      ev=(number("brighter by so many stops"), False), sensor=(number("width of the sensor in mm"), False),
      vignetting=(number("0 to 1"), False), aberration=(number("coloured edges, pixels"), False), blur=(number("pixels"), False), rolling=(number("seconds a rolling shutter takes"), False),
      bloom=(number("1 is usual"), False), flare=(number("1 is usual"), False),
      dirt=(number("0 to 1"), False), scratches=(number("0 to 1"), False), crack=(number("0 to 1"), False), mist=(number("fogged up, 0 to 1"), False), dead=(number("share of dead pixels"), False),
      reset=(flag("first back to what the model says"), False), band=(string("infrared: nir, swir (light), mwir, lwir (heat)"), False), gain=(string("auto or manual, infrared"), False), low=(number("degrees Celsius that are darkest, manual gain"), False), high=(number("degrees Celsius that are brightest"), False),
      palette=(string("white_hot, black_hot, ironbow, green"), False), netd=(number("noise of an infrared camera, kelvin"), False), lamp=(number("metres that its own infrared lamp reaches"), False))
def set_camera(camera=None, **wanted):
    return told(session(), "camera", words({**({"camera": camera} if camera else {}), **wanted}))


@tool("Sends the picture of a camera somewhere or records it. `to`: a file (.mp4, .mkv, .avi, .mov, .ts), rtp://HOST:PORT (QGroundControl takes H.264 on 5600), "
      "or udp://HOST:PORT (MPEG-TS). In names {time} and {camera} are filled in. Besides, each camera is always at rtsp://127.0.0.1:8554/MODEL/SENSOR "
      "(add /h265, /mjpeg, /raw) and http://127.0.0.1:8554/. Without a value: what runs.",
      camera=(string("MODEL/SENSOR, or a part of it that is clear"), False), to=(string("file or address"), False),
      codec=(string("h264 (usual), h265, mjpeg, raw (YUV without compression), ffv1 (without loss, files only)"), False), size=(string("such as 640x360; usual: as the camera"), False),
      rate=(number("pictures a second, at most those of the camera"), False), bitrate=(number("kbit/s"), False), pixels=(string("for raw: uyvy422, yuv420p, rgb24 ..."), False),
      sound=(string("of .mp4, .mkv, .avi files: `yes` for what is heard at the camera, or MODEL/SENSOR of a microphone"), False),
      stop=(string("ends what goes to this file or address, all of this camera, or `all`"), False))
def stream_camera(**wanted):
    if "to" in wanted and "://" not in wanted["to"]:
        wanted["to"] = os.path.abspath(os.path.expanduser(wanted["to"]))
        os.makedirs(os.path.dirname(wanted["to"]), exist_ok=True)
    return told(session(), "video", words(wanted))


@tool("Makes a sensor fail or err like a real one, or tells how it is set. Without `sensor`: the names of all. `errors`, by the kind of sensor (vectors as \"x,y,z\"): "
      "imu: accel_bias (m/s2), gyro_bias (deg/s), accel_scale, gyro_scale (%), misalignment (deg), accel_range (g), gyro_range (deg/s), accel_drift, gyro_drift (each K), warms (K); "
      "navsat: satellites (buildings hide them), accuracy (m), jamming (dB, 25 kills), spoof (m east,north,up), delay (s); air_pressure: bias (Pa), drift (Pa/K), wander (Pa), airspeed; "
      "air_speed: blocked (0 to 1), ice, heater, bias, scale; magnetometer: iron (uT), soft (%), motors (uT); all: dead, stuck.",
      sensor=(string("MODEL/SENSOR"), False), errors=({"type": "object", "description": "such as {\"gyro_bias\": \"0,0,2\", \"dead\": true}; 0 or false takes one away"}, False),
      reset=(flag("first back to what the model says"), False), clear=(flag("first without any error"), False))
def set_sensor(sensor=None, errors=None, reset=False, clear=False):
    first = (["reset"] if reset else []) + (["clear"] if clear else [])
    return told(session(), "sensor", " ".join(([f"sensor={text(sensor)}"] if sensor else []) + first + [words(errors or {})]).strip())


@tool("The battery of a model: how full it is, voltage, current, minutes left; and sets it. A model without one gets one with cells and capacity. Its motors get weaker "
      "with the voltage and stop when it is empty. Without `model`: which models have one. (PX4 keeps a battery of its own.)",
      model=(string("its name"), False), charge=(number("0 to 1", minimum=0, maximum=1), False), cells=(number("lithium cells in series"), False), capacity=(number("Ah"), False),
      temperature=(number("of the cells, degrees Celsius"), False), resistance=(number("of a cell, milliohm"), False), idle=(number("W for the electronics"), False))
def set_battery(model=None, **wanted):
    sim, which = session(), {"model": model} if model else {}
    if wanted:
        told(sim, "battery", words({**which, **wanted}))
        time.sleep(0.1)  # what it says next is measured with the new values
    return told(sim, "battery", words(which))


@tool("Radio links (datalinks) between vehicles and the ground, with distance, walls, hills, antennas, collisions and jammers. Without a value it lists the radios and the kinds of modules. "
      "`model` with `profile` gives a model a radio; `sender` and `receiver` tell the budget of a link (dBm, margin, share of packets lost). All settings: docs/radio.md.",
      model=(string("its name"), False), radio=(string("name of one radio, such as x500_0/radio, or of one on the ground"), False), place=(string("x,y,z of a radio on the ground"), False),
      profile=(string("the module, such as esp32c5_6m, sik_433, rfd900x, sx1262_lora_sf7"), False), settings=({"type": "object", "description": "such as {\"power\": 10, \"antenna\": \"all\"}"}, False),
      sender=(string("a radio or model"), False), receiver=(string("a radio or model"), False), air=({"type": "object", "description": "for all links, such as {\"noise\": 10, \"wall_loss\": 12}"}, False),
      jammer=(string("name of a jammer, with settings such as {\"at\": \"50,0,2\", \"power\": 30}"), False), links=(flag("all links, short"), False))
def set_radio(model=None, radio=None, place=None, profile=None, settings=None, sender=None, receiver=None, air=None, jammer=None, links=False):
    sim = session()
    if links:
        return told(sim, "radio", "links")
    if sender or receiver:
        return told(sim, "radio", words({"from": sender or "", "to": receiver or ""}))
    if air is not None:
        return told(sim, "radio", ("air " + words(air)).strip())
    if jammer:
        return told(sim, "radio", words({"jammer": jammer, **(settings or {})}))
    which = {k: v for k, v in (("model", model), ("radio", radio), ("place", place), ("profile", profile)) if v}
    return told(sim, "radio", words({**which, **(settings or {})}) if which else "")


@tool("Motors and propellers of a flying vehicle that fail or lose a piece, while it flies. Without a value: how each turns now. PX4 is not told; see how it copes.",
      model=(string("its name; may be left out when only one flies"), False), motor=(number("0, 1, 2 ... as in the model; without it: all"), False),
      speed=(number("share of the speed it is told to turn with; 0 stands still", minimum=0, maximum=1.5), False),
      thrust=(number("share of the thrust that a damaged propeller still gives", minimum=0, maximum=1.5), False),
      vibration=(number("times as rough as a good one; a chipped blade 5 to 20", minimum=0, maximum=100), False), good=(flag("makes it good again"), False))
def set_motor(model=None, motor=None, good=False, **wanted):
    sim, which = session(), {}
    models = re.findall(r'"(.*?)"', told(sim, "motor"))[0].split()
    if model or sim.vehicle_model() in models or len(models) == 1:
        which["model"] = model or (sim.vehicle_model() if sim.vehicle_model() in models else models[0])
    if motor is not None:
        which["motor"] = int(motor)
    if good or wanted:
        told(sim, "motor", words(which) + (" good" if good else "") + " " + words(wanted))
        time.sleep(0.3)
    return told(sim, "motor", words(which))


@tool("Lets a vehicle with wheels drive by itself along points, round and round or once. It slows down for corners and stops before what stands in its way. "
      "`place` a robosim_car first for a car that is seen, heard and warm: a target to look for or to follow. Without points: how far it is.",
      model=(string("its name"), False), points=({"type": "array", "minItems": 2, "maxItems": 500, "items": {"type": "array", "items": {"type": "number"}, "minItems": 2, "maxItems": 3}, "description": "[[x, y], ...] in metres of the world"}, False), speed=(number("m/s; usual 5", minimum=0.05, maximum=60), False),
      loop=(flag("false: once to the last point"), False), heeds=(flag("false: drives on whatever is in the way"), False), stop=(flag("ends it"), False))
def set_route(model=None, points=None, stop=False, **wanted):
    sim = session()
    if stop:
        return told(sim, "route", words({"stop": model or "all"}))
    if points:
        wanted["points"] = " ".join(f"{p[0]:g},{p[1]:g}" for p in points)
    answer = told(sim, "route", words({**({"model": model} if model else {}), **{k: ("yes" if v else "no") if isinstance(v, bool) else v for k, v in wanted.items()}}))
    if wanted:
        time.sleep(0.5)
        answer = told(sim, "route", words({"model": model}))
        if "error=" in answer:
            raise Failed(answer.split("error=")[1].strip('"'))
    return answer


@tool("Writes the plan of the world for a driving robot: FILE.yaml and FILE.pgm, as the map server of ROS 2 and Nav2 read them. Walls and things that never move, "
      "between two heights above z=0; what a robot cannot get to stays unknown.",
      to=(string("a new file, such as ~/maps/hall.yaml"), True), size=(string("WIDTHxDEPTH in metres; without it: all that stands there"), False), centre=(string("x,y"), False),
      resolution=(number("metres a cell, 0.05 usual"), False), low=(number("m, 0.1 usual"), False), high=(number("m, the height of the robot; 0.6 usual"), False),
      start=(string("x,y of a free place where the robot begins"), False), all=(flag("with the things that can move"), False))
def write_map(to, start=None, **wanted):
    to = os.path.abspath(os.path.expanduser(to))
    return told(session(), "map", words({"to": to, **({"from": start} if start else {}), **wanted}))


@tool("The sounds of the world: which models sound, how loud all is, and the sound of one model. Propellers and vehicles sound by themselves. Records what a microphone "
      "of a robot hears into a .wav file. Without a value: what sounds now.",
      volume=(number("of the loudspeakers, 1 is usual", minimum=0, maximum=10), False), on=(flag("loudspeakers on or off"), False),
      model=(string("the model that gets a sound"), False), kind=(string("auto, none, rotor, engine, motor, fan, hum, siren, beep, file"), False), level=(number("dB 1 m away; a siren has 110"), False),
      pitch=(number("times as high"), False), file=(string("a .wav file for the kind `file`"), False), loop=(flag("again and again"), False),
      record=(string("a new .wav file"), False), microphone=(string("MODEL/SENSOR, when there are several"), False), stop=(string("ends the recording into this file, or `all`"), False))
def set_sound(**wanted):
    sim = session()
    answer = told(sim, "sound", words(wanted))
    if "model" in wanted:
        time.sleep(0.1)  # the new sound begins with the next step
        answer = told(sim, "sound")
    return answer


@tool("Moves the sun: 60 is noon, 5 evening, below 0 night.", height=(number("degrees above the horizon, -90 to 90"), True),
      direction=(number("degrees counter-clockwise from x; default: as it is"), False))
def set_sun(height, direction=None):
    sim = session()
    sim.window("sun", height, sim.window_state()["sun"][1] if direction is None else direction)
    return "the sun moved"


@tool("Pauses, runs, steps or resets the simulation. A reset puts everything back to the start; PX4 does not like it: rather stop and start.",
      action=({"type": "string", "enum": ["pause", "run", "step", "reset"]}, True), steps=(number("for step: how many, default 1"), False))
def time_control(action, steps=1):
    session().service("control", "WorldControl", {"pause": "pause: true", "run": "pause: false", "step": f"pause: true multi_step: {int(steps)}",
                                                  "reset": "reset: {all: true}"}[action])
    return "done"


@tool("Keeps the world as an .sdf file that robosim and Gazebo open.", file=(string("path; a plain name goes to ~/robosim/worlds"), True))
def save_world(file):
    path = os.path.expanduser(file)
    path = path if "/" in path else os.path.expanduser("~/robosim/worlds/") + path
    path = os.path.abspath(path if path.endswith(".sdf") else path + ".sdf")
    before = os.path.getmtime(path) if os.path.exists(path) else None
    sim = session()
    sim.window("save", path)
    limit = time.monotonic() + 10
    while time.monotonic() < limit:
        if os.path.exists(path) and os.path.getmtime(path) != before:
            return "saved " + path
        time.sleep(0.1)
    raise Failed("not saved: " + sim.window_state()["message"][0])


@tool("Flies a scenario (vehicles, points, limits) with PX4 in several winds and weathers, without a window and beside a simulator that may be open, and judges each flight by where "
      "the vehicle really was. The format: read_guide scenarios. Returns the verdict, or after `wait` seconds how far it is; ask again without a scenario.",
      scenario=(string("a .toml file, or the text of one"), False), wait=(WAIT, False), stop=(flag("ends the one that runs"), False))
def test_scenario(scenario=None, wait=45, stop=False):
    log, mark = STATE + "/test.log", STATE + "/test.pid"
    try:
        with open(mark) as f:
            running = int(f.read())
        running = running if alive(running) else None
    except (OSError, ValueError):
        running = None
    if stop:
        if running:
            os.kill(running, signal.SIGINT)
        return "stopped" if running else "none runs"
    if scenario:
        if running:
            raise Failed("one runs already; ask without a scenario, or stop it")
        os.makedirs(STATE, exist_ok=True)
        if "\n" in scenario or "=" in scenario:
            with open(STATE + "/scenario.toml", "w") as f:
                f.write(scenario)
            scenario = STATE + "/scenario.toml"
        with open(log, "w") as f:
            running = subprocess.Popen([ROOT + "/robosim", "test", os.path.expanduser(scenario)], stdin=subprocess.DEVNULL, stdout=f, stderr=f, start_new_session=True).pid
        with open(mark, "w") as f:
            f.write(str(running))
    elif not os.path.exists(log):
        raise Failed("none was started yet; give a scenario")
    limit = time.monotonic() + min(wait, 100)
    while running and alive(running) and time.monotonic() < limit:
        try:
            os.waitpid(running, os.WNOHANG)
        except ChildProcessError:
            pass
        time.sleep(0.2)
    with open(log) as f:
        return ("still flying; ask again\n" if running and alive(running) else "") + f.read()


@tool("robosim's own documentation. Without a name: what there is.", name=(string("such as sensors, first_steps, python, dataset, aircraft, ai_agents"), False))
def read_guide(name=None):
    folder = next((f for f in (ROOT + "/docs", os.path.dirname(os.path.dirname(os.path.abspath(__file__))) + "/docs") if os.path.isdir(f)), None)
    names = sorted(f[:-3] for f in os.listdir(folder) if f.endswith(".md")) if folder else []
    if not name:
        return "\n".join(names)
    if name not in names:
        raise Failed(f"no guide {name}; there are: {', '.join(names)}")
    with open(f"{folder}/{name}.md") as f:
        return f.read()


INSTRUCTIONS = """robosim is a robot simulator with realistic pictures, PX4 inside, and Gazebo's topics.
Usual course: status (does the user already have one open?), list_library, start(world, vehicle), takeoff, picture(model="x500_0"), fly_to or fly_mission, land, stop.
Metres and degrees; x east, y north, z up. A vehicle NAME from the library is called NAME_0 in the world.
Settings while it runs: set_weather (sky="fog", "snow", "storm" ...), set_temperature, set_wind, set_sun, set_camera (lens, exposure, damage, infrared), stream_camera (video to a file
or an address), set_sensor (errors and failures), set_battery, set_radio (datalinks and jammers), set_sound, set_route (a vehicle drives by itself). Called without a value they tell how it is.
Nothing avoids obstacles by itself: check with picture and list_models, or fly higher than everything around.
Aeroplanes (robosim_trainer, robosim_talon) need the world airfield and room: points at least 100 m apart.
Look at a picture before you tell the user that something looks right. Do not close a simulator that the user opened without asking."""


class Watched:
    """What the agent does, for the box in the window: the file agent.PID in the folder of the session, a line for each call (time, state, tool, arguments,
    answer, parted by tabs). The window's button "Stop" makes a file agent.stop there: what is under way ends, vehicles that the agent has flown hold, and
    nothing more is done until the user takes it away again."""
    FLYING = {"takeoff", "fly_to", "fly_mission", "land", "flight_mode"}

    def __init__(self):
        self.lines, self.flown, self.busy, self.held = [], set(), False, False
        self.holding = threading.Lock()  # while the vehicles are told to hold: that must not come after the next order
        signal.signal(signal.SIGUSR1, self.interrupt)
        threading.Thread(target=self.watch, daemon=True).start()

    @staticmethod
    def interrupt(*_):
        raise Failed(STOPPED)

    @staticmethod
    def folder():
        try:
            return Session.find().folder
        except (AttributeError, Failed, OSError, ValueError):
            return None

    def stopped(self):
        folder = self.folder()
        return bool(folder) and os.path.exists(folder + "/agent.stop")

    def watch(self):
        while True:
            time.sleep(0.25)
            if not self.stopped():
                self.held = False
            elif not self.held:
                self.held = True
                if self.busy:
                    signal.pthread_kill(threading.main_thread().ident, signal.SIGUSR1)
                with self.holding:
                    for name in sorted(self.flown):
                        try:
                            subprocess.run([sys.executable, os.path.abspath(__file__), "--do", "flight_mode", "mode=hold"], env=dict(os.environ, ROBOSIM_VEHICLE=name),
                                           stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=30, check=False)
                        except (OSError, subprocess.SubprocessError):
                            pass  # the next one still has to hold

    def write(self):
        folder = self.folder()
        if not folder:
            return
        path = f"{folder}/agent.{os.getpid()}"
        try:
            with open(path + ".part", "w") as f:
                f.write("".join("\t".join(" ".join(str(w).split())[:200] for w in line) + "\n" for line in self.lines[-40:]))
            os.rename(path + ".part", path)
        except OSError:
            pass

    def call(self, request):
        given = (request.get("params") or {}).get("arguments") or {}
        name = (request.get("params") or {}).get("name", "")
        line = [time.strftime("%H:%M:%S"), "runs", name, ", ".join(f"{k}={v if isinstance(v, str) else json.dumps(v)}" for k, v in given.items()), ""]
        self.lines.append(line)
        self.write()
        try:
            if self.stopped():
                raise Failed(STOPPED)
            with self.holding:
                pass
            self.busy = True
            try:
                out = answer(request)
            finally:
                self.busy = False
        except Failed as e:
            out = {"content": [{"type": "text", "text": str(e)}], "isError": True}
        if name in self.FLYING:
            try:
                self.flown.add(session().name)
            except (Failed, OSError, ValueError):
                pass
        words = next((c["text"] for c in out["content"] if c["type"] == "text"), "a picture")
        line[1], line[4] = "stopped" if words == STOPPED else "failed" if out.get("isError") else "done", words
        self.write()
        return out


STOPPED = "The user has pressed Stop in the window. Do nothing more in the simulator until they ask you to go on (they press Continue there); tell them what you had been doing."


def answer(request):
    method, params = request.get("method"), request.get("params") or {}
    if method == "initialize":
        asked = params.get("protocolVersion")
        return {"protocolVersion": asked if asked in ("2024-11-05", "2025-03-26", "2025-06-18") else "2025-06-18", "capabilities": {"tools": {}},
                "serverInfo": {"name": "robosim", "version": "0.2"}, "instructions": INSTRUCTIONS}
    if method == "ping":
        return {}
    if method == "tools/list":
        return {"tools": [t[1] for t in TOOLS.values()]}
    if method == "tools/call":
        name, given = params.get("name"), params.get("arguments") or {}
        if name not in TOOLS:
            raise KeyError(name)
        try:
            schema = TOOLS[name][1]["inputSchema"]
            wrong = sorted(set(given) - set(schema["properties"])) + sorted(set(schema["required"]) - set(given))
            if wrong:
                raise Failed(f"unknown or missing: {', '.join(wrong)}; {name} takes {', '.join(schema['properties']) or 'nothing'}")
            out = TOOLS[name][0](**given)
        except Failed as e:
            return {"content": [{"type": "text", "text": str(e)}], "isError": True}
        except Exception as e:  # the agent should hear of it, and the server go on
            return {"content": [{"type": "text", "text": f"{type(e).__name__}: {e}"}], "isError": True}
        return {"content": out if isinstance(out, list) else [{"type": "text", "text": out}]}
    raise KeyError(method)


def do(arguments):
    """robosim do TOOL key=value ...: one tool from a shell or a script. Values are JSON, or plain words."""
    if not arguments or arguments[0] in ("-h", "--help"):
        print("robosim do TOOL key=value ...   such as: robosim do takeoff height=10     robosim do fly_to 'to=[20,0,10]'\n")
        for name, (_, about) in sorted(TOOLS.items()):
            print(f"  {name:18}{' '.join(about['inputSchema']['properties'])}")
        return 0
    if arguments[0] not in TOOLS:
        print(f"robosim: there is no tool {arguments[0]}; robosim do shows all", file=sys.stderr)
        return 2
    given, known = {}, TOOLS[arguments[0]][1]["inputSchema"]["properties"]
    for a in arguments[1:]:
        key, _, value = a.partition("=")
        try:
            given[key] = value if known.get(key, {}).get("type") == "string" else json.loads(value)
        except ValueError:
            given[key] = value
    said = answer({"method": "tools/call", "params": {"name": arguments[0], "arguments": given}})
    for part in said["content"]:
        if part["type"] == "text":
            print(part["text"], file=sys.stderr if said.get("isError") else sys.stdout)
        else:
            file = f"{arguments[0]}.{'png' if 'png' in part['mimeType'] else 'jpg'}"
            with open(file, "wb") as f:
                f.write(base64.b64decode(part["data"]))
            print(os.path.abspath(file))
    return 1 if said.get("isError") else 0


def main():
    if sys.argv[1:2] == ["--do"]:
        sys.exit(do(sys.argv[2:]))
    if sys.stdin.isatty():
        print(__doc__, file=sys.stderr)
    watched = Watched()
    for line in sys.stdin:
        if not line.strip():
            continue
        ident = None
        try:
            request = json.loads(line)
            ident = request.get("id")
            if ident is None:
                continue  # a notification
            reply = {"result": watched.call(request) if request.get("method") == "tools/call" else answer(request)}
        except KeyError as e:
            reply = {"error": {"code": -32601, "message": f"unknown: {e}"}}
        except (ValueError, AttributeError) as e:
            reply = {"error": {"code": -32700, "message": str(e)}}
        print(json.dumps({"jsonrpc": "2.0", "id": ident, **reply}), flush=True)


if __name__ == "__main__":
    main()

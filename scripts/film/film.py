"""Films flights in robosim: a vehicle under PX4, a camera that moves along takes, the weather, and what is heard there.

    with Film("city", "robosim_scout", "out/city.mp4") as f:
        f.sim.takeoff(height=6)
        f.take([(0, (5, -4, 1), (0, 0, 0), 50), (6, (3, -6, 2), (0, 0, 0), 40)], on="robosim_scout_0")

A take is a list of (second, eye, target, field of view). With on="MODEL" eye and target count from that model; with on="@MODEL" the eye
stands in the world and looks at the model. docs/video.md tells about the file that it writes for the simulator."""
import json
import os
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
PACKAGE = os.environ.get("ROBOSIM_PACKAGE", ROOT + "/dist/robosim")
sys.path.insert(0, PACKAGE + "/api")
import robosim_mcp as sim  # noqa: E402


def follow(session, link, done, wait):
    """The one of robosim_mcp counts seconds on the wall; a flight that is filmed goes by those of the simulation."""
    now = lambda: float(session.window_state()["time"][0])
    stop = now() + wait
    while now() < stop:
        link.refresh(0.4)
        if done():
            return True
    return False


sim.follow = follow


class Film:
    def __init__(self, world, vehicle, out, at=None, lines=1080, extra=()):
        self.out, self.sim, self.takes = os.path.abspath(out), sim, []
        os.makedirs(os.path.dirname(self.out), exist_ok=True)
        self.path = os.path.splitext(self.out)[0] + ".path"
        open(self.path, "w").close()
        command = [PACKAGE + "/robosim", world] + (["--px4", vehicle, "--no-gcs"] if vehicle else [])
        command += ["--at", ",".join(map(str, at))] if at else []
        command += ["--", "-RenderOffscreen", "-ResX=640", "-ResY=360", "-nosound", "-RobosimEditor", "-RobosimFilm", "-RobosimPath=" + self.path, "-RobosimVideo=" + self.out,
                    f"-RobosimVideoLines={lines}", *extra]
        self.log = os.path.splitext(self.out)[0] + ".log"
        self.process = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=open(self.log, "w"), stderr=subprocess.STDOUT, start_new_session=True,
                                        env=dict(os.environ, ROBOSIM_LOG_FILE=self.log))
        stop = time.monotonic() + 150
        while time.monotonic() < stop:
            time.sleep(0.5)
            if self.process.poll() is not None:
                break
            try:
                if (not vehicle or "Ready for takeoff" in open(self.log, errors="replace").read()) and self.now() > 1:
                    return
            except Exception as e:
                self.why = e

        self.close()
        raise RuntimeError("it did not start, see " + self.log + f" ({getattr(self, 'why', None)!r})")

    def now(self):
        """Seconds of the simulation."""
        return float(sim.session().window_state()["time"][0])

    def take(self, keys, on="", start=None, name=""):
        """Begins now, or at `start`. Returns its second in the simulation."""
        start = self.now() + 0.4 if start is None else start
        self.takes.append({"name": name, "start": start, "end": start + keys[-1][0]})
        with open(self.path, "a") as f:
            f.write(f"\n# {name}\n" + "".join(" ".join(f"{v:.4f}" for v in (start + t, *eye, *at, fov)) + f" {on}\n" for t, eye, at, fov in keys))
        return start

    def rest(self, more=0.0):
        """Waits until the last take is over."""
        while self.now() < self.takes[-1]["end"] + more:
            time.sleep(0.1)

    def where(self, model):
        """x, y, z of a model now."""
        for again in range(5):  # one question without an answer must not end the film
            try:
                return sim.session().model(model)[0]
            except Exception:
                if again == 4:
                    raise
                time.sleep(0.5)

    def wait(self, seconds):
        """So many seconds of the simulation: while it films, it is slower than the clock on the wall."""
        self.until(lambda: False, seconds)

    def until(self, true, seconds=60):
        """Waits until true() or so many seconds of the simulation."""
        stop = self.now() + seconds
        while self.now() < stop and not true():
            time.sleep(0.05)

    def close(self):
        """Writes, beside the film, what is where in it: {"takes": [{name, start, end}]} in seconds of the file."""
        end = 0.0
        if self.process.poll() is None:
            try:
                end = self.now()
            except Exception:
                pass
            self.process.terminate()
            self.process.wait(60)
        probe = subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", self.out], capture_output=True, text=True).stdout
        begin = end - float(probe) if end and probe.strip() else 0.0
        for t in self.takes:
            t["start"], t["end"] = round(t["start"] - begin, 3), round(t["end"] - begin, 3)
        with open(os.path.splitext(self.out)[0] + ".json", "w") as f:
            json.dump({"begins": round(begin, 3), "takes": self.takes}, f, indent=1)

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

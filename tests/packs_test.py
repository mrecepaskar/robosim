#!/usr/bin/env python3
"""Add-ons: made, listed, fetched from a server that breaks off once, checked, updated, removed. Nothing leaves this computer."""
import functools
import http.server
import json
import os
import shutil
import subprocess
import sys
import tarfile
import tempfile
import threading
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if not shutil.which("zstd"):
    sys.exit("packs_test: zstd is missing")
work = Path(tempfile.mkdtemp(prefix="robosim_packs_"))
served = work / "served"
served.mkdir()
asked = []


class Server(http.server.SimpleHTTPRequestHandler):
    """Knows ranges, as that of a release does; the first answer for the forest ends in the middle."""

    def do_GET(self):
        asked.append((self.path, self.headers.get("Range"), self.headers.get("User-Agent")))
        file = served / self.path.lstrip("/")
        if not file.is_file():
            return self.send_error(404)
        data = file.read_bytes()
        start = int(self.headers["Range"][6:-1]) if self.headers.get("Range") else 0
        self.send_response(206 if start else 200)
        self.send_header("Content-Length", str(len(data) - start))
        self.end_headers()
        first = sum(a[0] == self.path for a in asked) == 1 and "wood" in self.path
        self.wfile.write(data[start:len(data) // 2 if first else None])

    def log_message(self, *_):
        pass


server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), functools.partial(Server))
threading.Thread(target=server.serve_forever, daemon=True).start()
home = work / "home"
env = dict(os.environ, ROBOSIM_PACKS=str(home), ROBOSIM_PACKS_LIST=str(work / "packs.json"), ROBOSIM_PACKS_URL=f"http://127.0.0.1:{server.server_port}")


def run(*words, good=True):
    done = subprocess.run([sys.executable, "-B", ROOT / "api/robosim_packs.py", *words], env=env, capture_output=True, text=True, timeout=60)
    assert (done.returncode == 0) == good, (words, done.stdout, done.stderr)
    return done.stdout + done.stderr


def state():
    return {p["name"]: p["state"] for p in json.loads(run("json"))}


# A small tree of sources, with the script that makes the real add-ons.
source = work / "source"
for name, size in (("tree_of_test", 30000), ("tree_plain", 10), ("wood_ground", 90000)):
    (source / "assets/models" / name / "meshes").mkdir(parents=True)
    (source / "assets/models" / name / "model.config").write_text("<model/>")
    (source / "assets/models" / name / "meshes/a.bin").write_bytes(os.urandom(size))
(source / "worlds").mkdir()
(source / "assets/skies").mkdir()
for name in ("mackerel", "plain"):
    (source / f"assets/skies/{name}.png").write_bytes(name.encode())
(source / "worlds/wood.sdf").write_text("<sdf/>")
(source / "worlds/clearing.sdf").write_text("<sdf/>")
(source / "scripts").mkdir()
(source / "config").mkdir()
shutil.copy(ROOT / "scripts/packs.py", source / "scripts/packs.py")
(source / "config/addons.json").write_text(json.dumps({"url": "http://nowhere.invalid", "package": ["tree_plain", "plain"], "packs": {
    "trees": {"title": "Trees", "about": "all", "models": ["tree_*"]}, "wood": {"title": "Wood", "about": "one", "needs": ["trees"], "models": ["wood_*"], "worlds": ["wood", "clearing"], "skies": ["*"]}}}))


def make():
    subprocess.run([sys.executable, "-B", source / "scripts/packs.py", "--out", served, "--list", work / "packs.json"], check=True, capture_output=True, timeout=60)


try:
    outside = subprocess.run([sys.executable, "-B", source / "scripts/packs.py", "--outside"], check=True, capture_output=True, text=True).stdout.split()
    assert outside == ["assets/models/tree_of_test", "assets/models/wood_ground", "worlds/clearing.sdf", "worlds/wood.sdf", "assets/skies/mackerel.png"], outside
    make()
    once = (served / "wood.tar.zst").read_bytes()
    make()
    assert once == (served / "wood.tar.zst").read_bytes(), "the same files gave another archive"
    names = subprocess.run(["sed", "-n", r's/^ "\([a-z0-9_]*\)": {.*/\1/p', work / "packs.json"], capture_output=True, text=True).stdout.split()
    assert names == ["trees", "wood"], names  # so the launcher reads them

    # What it needs comes along, and a broken connection goes on where it stopped.
    assert state() == {"trees": "away", "wood": "away"}
    run("add", "wood")
    assert state() == {"trees": "here", "wood": "here"}
    ranges = [a[1] for a in asked if "wood" in a[0]]
    assert ranges == [None, f"bytes={len(once) // 2}-"], ranges
    assert all(a[2] == "robosim" for a in asked)
    assert (home / "wood/worlds/wood.sdf").read_text() == "<sdf/>" and (home / "trees/models/tree_of_test/meshes/a.bin").stat().st_size == 30000
    assert [p.name for p in (home / "wood/skies").iterdir()] == ["mackerel.png"]
    assert not (home / "trees/models/tree_plain").exists() and [p.name for p in home.glob(".*") if p.suffix != ".lock"] == []
    before = len(asked)
    assert not list(home.glob(".*.json"))
    assert "here already" in run("add", "wood") and len(asked) == before
    assert "here already" in run("add", "clearing") and len(asked) == before      # a world of it will do as well
    assert "is needed by wood" in run("remove", "trees", good=False)

    # A new version is told as such, and takes the place of the old one.
    (source / "worlds/wood.sdf").write_text("<sdf version='2'/>")
    make()
    assert state() == {"trees": "here", "wood": "old"}
    run("add", "wood", "--from", str(served))
    assert (home / "wood/worlds/wood.sdf").read_text() == "<sdf version='2'/>" and state()["wood"] == "here"

    # Two at once: the second waits for the first.
    run("remove", "wood", "trees")
    assert state() == {"trees": "away", "wood": "away"} and not (home / "wood").exists()
    both = [subprocess.Popen([sys.executable, "-B", ROOT / "api/robosim_packs.py", "add", n], env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE) for n in ("wood", "trees")]
    assert [p.wait(60) for p in both] == [0, 0] and set(state().values()) == {"here"}

    # Nothing wrong comes in: another content, a path that leads out, a link; what was there stays.
    run("remove", "wood")
    kept = (served / "wood.tar.zst").read_bytes()
    (served / "wood.tar.zst").write_bytes(kept[:-9] + b"different")
    assert "checksum" in run("add", "wood", good=False) and state()["wood"] == "away"
    assert "checksum" in next(p["error"] for p in json.loads(run("json")) if p["name"] == "wood")
    for bad in ("../out", "/tmp/out", "link"):
        with tarfile.open(work / "bad.tar", "w") as tar:
            one = tarfile.TarInfo(bad)
            if bad == "link":
                one.type, one.linkname = tarfile.SYMTYPE, "/etc"
            tar.addfile(one)
        subprocess.run(["zstd", "-qf", work / "bad.tar", "-o", served / "wood.tar.zst"], check=True)
        about = json.loads((work / "packs.json").read_text())
        import hashlib
        about["packs"]["wood"].update(size=(served / "wood.tar.zst").stat().st_size, sha256=hashlib.sha256((served / "wood.tar.zst").read_bytes()).hexdigest())
        (work / "packs.json").write_text(json.dumps(about))
        assert "does not belong" in run("add", "wood", good=False), bad
    assert not (home / "out").exists() and not (home / "wood").exists()
    (served / "wood.tar.zst").unlink()
    assert "not to be found" in run("add", "wood", good=False) and "no add-on called" in run("add", "nothing", good=False)
    assert "no add-on" in run("remove", "../source", good=False) and source.exists()

    # The launcher names the worlds of every add-on that is here, not only of the last one.
    (work / "two.json").write_text('{\n"packs": {\n "one": {},\n "two": {}\n}\n}\n')
    for n in ("one", "two"):
        (work / f"here/{n}/worlds").mkdir(parents=True)
        (work / f"here/{n}/worlds/world_{n}.sdf").write_text("<sdf/>")
    told = subprocess.run(["bash", ROOT / "packaging/robosim", "--list"], env={**os.environ, "ROBOSIM_PACKS": str(work / "here"), "ROBOSIM_PACKS_LIST": str(work / "two.json")},
                          capture_output=True, text=True, timeout=30).stdout.split()
    assert "world_one" in told and "world_two" in told, told

    # The real list fits the real files.
    plan = json.loads((ROOT / "config/addons.json").read_text())
    for name, pack in plan["packs"].items():
        assert all(n in plan["packs"] for n in pack.get("needs", [])), name
    print("packs_test: ok")
finally:
    server.shutdown()
    shutil.rmtree(work)

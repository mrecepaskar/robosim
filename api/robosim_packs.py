#!/usr/bin/env python3
"""Add-ons of robosim: worlds and models that are too large for the package, fetched when somebody wants them.

usage: robosim packs                     what there is, how large it is, and what is here
       robosim packs add NAME...         fetches add-ons, with those they need; an older one is replaced
                 --from FOLDER           takes the archives from a folder instead of the internet
       robosim packs remove NAME...
       robosim packs json                the same list for programs

They lie in ~/.local/share/robosim-packs, so a new version of robosim keeps them. Which archives are right is written
in config/packs.json by their checksums. No program inside them is ever run."""
import argparse
import fcntl
import hashlib
import json
import os
import shutil
import subprocess
import sys
import tarfile
import tempfile
import time
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CATALOGUE = Path(os.environ.get("ROBOSIM_PACKS_LIST") or ROOT / "config/packs.json")
HOME = Path(os.environ.get("ROBOSIM_PACKS") or Path(os.environ.get("XDG_DATA_HOME") or Path.home() / ".local/share") / "robosim-packs")
KEEP = 300 << 20  # bytes of the disk that stay free


class Failed(Exception):
    pass


def catalogue():
    try:
        return json.loads(CATALOGUE.read_text())
    except (OSError, ValueError) as error:
        raise Failed(f"cannot read {CATALOGUE}: {error}") from None


def sources():
    """In the source tree everything is where it was made."""
    return ROOT / "assets" if (ROOT / "unreal").is_dir() else None


def version_here(name):
    try:
        return (HOME / name / ".pack").read_text().strip()
    except OSError:
        return None


def listing():
    """Every add-on with its state: here, old, away, or fetching with the share that has come."""
    out = []
    for name, p in catalogue()["packs"].items():
        have = version_here(name)
        one = {"name": name, **{k: p.get(k) for k in ("title", "about", "size", "unpacked", "needs", "worlds", "picture")},
               "state": "here" if have and have == p["sha256"] else "old" if have else "away", "share": 0.0, "error": ""}
        parts = [f"models/{m}" for m in p.get("models", [])] + [f"skies/{s}.png" for s in p.get("skies", [])]
        if one["state"] == "away" and sources() and parts and all((sources() / m).exists() for m in parts):
            one["state"] = "source"
        try:
            now = json.loads((HOME / f".{name}.json").read_text())
            if now.get("error"):
                one["error"] = now["error"]
            elif Path(f"/proc/{now['pid']}").exists():
                one["state"], one["share"] = "fetching", now["share"]
        except (OSError, ValueError, KeyError):
            pass
        out.append(one)
    return out


def tell(name, **what):
    """Where others, such as the window of robosim, see how far it is."""
    file = HOME / f".{name}.json"
    part = file.with_suffix(".part")
    part.write_text(json.dumps({"pid": os.getpid(), "share": 0, **what}))
    part.replace(file)


def with_needs(names):
    packs, out = catalogue()["packs"], []

    def add(name):
        name = next((n for n, p in packs.items() if name not in packs and name in p.get("worlds", [])), name)      # a world brings the add-on that it is in
        if name not in packs:
            raise Failed(f"there is no add-on called {name}; there are: {' '.join(packs)}")
        for other in packs[name].get("needs", []):
            add(other)
        if name not in out:
            out.append(name)
    for name in names:
        add(name)
    return out


def checksum(file):
    digest = hashlib.sha256()
    with open(file, "rb") as f:
        while block := f.read(1 << 20):
            digest.update(block)
    return digest.hexdigest()


def fetch(name, pack, target, show):
    """Goes on where an earlier try stopped."""
    base = os.environ.get("ROBOSIM_PACKS_URL") or pack.get("url") or catalogue()["url"]
    url = f"{base.rstrip('/')}/{pack['file']}"
    for attempt in range(4):
        have = target.stat().st_size if target.exists() else 0
        if have > pack["size"]:
            target.unlink()
            have = 0
        if have == pack["size"]:
            return
        ask = urllib.request.Request(url, headers={"User-Agent": "robosim", **({"Range": f"bytes={have}-"} if have else {})})
        try:
            with urllib.request.urlopen(ask, timeout=30) as answer:
                if have and answer.status != 206:
                    have = 0
                with open(target, "ab" if have else "wb") as out:
                    last = 0
                    while block := answer.read(1 << 18):
                        out.write(block)
                        have += len(block)
                        if have > pack["size"]:
                            raise Failed(f"{name}: the file at {url} is larger than it should be")
                        if time.monotonic() - last > .2:
                            last = time.monotonic()
                            show(have / pack["size"])
            if have == pack["size"]:
                return
            problem = "the connection ended early"
        except OSError as error:
            problem = str(error)
            if getattr(error, "code", 0) == 404:
                raise Failed(f"{name}: not to be found at {url}") from None
        time.sleep(1 + attempt)
    raise Failed(f"{name}: cannot fetch {url}: {problem}. Try again: it goes on from where it stopped")


def unpack(archive, folder):
    """zstd's archive into a folder; nothing in it may lie outside or be a link, and no file may be run."""
    if not shutil.which("zstd"):
        raise Failed("zstd is missing: sudo apt install zstd")
    run = subprocess.Popen(["zstd", "-dcq", str(archive)], stdout=subprocess.PIPE)
    try:
        with tarfile.open(fileobj=run.stdout, mode="r|") as tar:
            for member in tar:
                path = Path(member.name)
                if path.is_absolute() or ".." in path.parts or not (member.isfile() or member.isdir()):
                    raise Failed(f"{archive.name} holds something that does not belong there: {member.name}")
                member.mode = 0o755 if member.isdir() else 0o644
                tar.extract(member, folder, filter="data")
    except tarfile.TarError as error:
        raise Failed(f"cannot unpack {archive.name}: {error}") from None
    finally:
        run.stdout.close()
        run.wait()
    if run.returncode:
        raise Failed(f"cannot unpack {archive.name}")


def folders():
    """Where the models and the worlds of the add-ons lie that are here."""
    try:
        names = [n for n in catalogue()["packs"] if version_here(n)]
    except Failed:
        return [], []
    return [str(HOME / n / "models") for n in names], [str(HOME / n / "worlds") for n in names]


def add(names, source=None, show=lambda name, step, share: None):
    HOME.mkdir(parents=True, exist_ok=True)
    packs = catalogue()["packs"]
    want = [n for n in with_needs(names) if version_here(n) != packs[n]["sha256"]]
    for name in want:
        with open(HOME / f".{name}.lock", "w") as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except OSError:  # another one fetches it, maybe for another add-on that needs it, too
                show(name, "wait", 0)
                fcntl.flock(lock, fcntl.LOCK_EX)
            pack = packs[name]
            if version_here(name) == pack["sha256"]:
                (HOME / f".{name}.json").unlink(missing_ok=True)
                continue

            def step(what, share):
                """In the file of an add-on that needs others stands how much of all of them is here."""
                for other in want[want.index(name):]:
                    parts = [n for n in want[:want.index(other) + 1] if n == other or n in with_needs([other])]
                    all_ = sum(packs[n]["size"] for n in parts)
                    here = sum(packs[n]["size"] * (share if n == name else want.index(n) < want.index(name)) for n in parts)
                    tell(other, share=round(here / all_, 4), size=all_, step=what if other == name else "wait")
                show(name, what, share)
            try:
                step("fetch", 0)
                free = shutil.disk_usage(HOME).free
                kept = HOME / f".{name}.{pack['sha256'][:12]}"  # half a file of another version is of no use
                for left in HOME.glob(f".{name}.*"):
                    if left.name not in (kept.name, f".{name}.json", f".{name}.lock"):
                        left.unlink()
                need = pack["unpacked"] + (0 if source else pack["size"] - (kept.stat().st_size if kept.exists() else 0)) + KEEP
                if free < need:
                    raise Failed(f"{name} needs {need / 1e9:.1f} GB of free disk space, there are {free / 1e9:.1f}")
                archive = Path(source) / pack["file"] if source else kept
                if source and not archive.is_file():
                    raise Failed(f"{archive} is not there")
                if not source:
                    fetch(name, pack, archive, lambda share: step("fetch", .9 * share))
                step("check", .91)
                if checksum(archive) != pack["sha256"]:
                    if not source:
                        archive.unlink()
                    raise Failed(f"{name}: the archive is damaged or of another version, its checksum differs")
                step("unpack", .93)
                with tempfile.TemporaryDirectory(dir=HOME, prefix=".new-") as work:
                    fresh = Path(work) / "pack"
                    fresh.mkdir()
                    try:
                        unpack(archive, fresh)
                    except Failed:
                        if not source:
                            archive.unlink()
                        raise
                    (fresh / ".pack").write_text(pack["sha256"] + "\n")
                    if (HOME / name).exists():
                        (HOME / name).rename(Path(work) / "old")
                    fresh.rename(HOME / name)
                if not source:
                    archive.unlink()
                step("done", 1)
                (HOME / f".{name}.json").unlink(missing_ok=True)
            except (Failed, OSError) as error:
                for other in want[want.index(name):]:
                    tell(other, error=str(error))
                raise Failed(str(error)) from None
    return want


def remove(names):
    packs = catalogue()["packs"]
    for name in names:
        if name not in packs and version_here(name) is None or "/" in name or name.startswith("."):
            raise Failed(f"there is no add-on called {name}")
        users = [n for n, p in packs.items() if name in p.get("needs", []) and n not in names and version_here(n)]
        if users:
            raise Failed(f"{name} is needed by {' '.join(users)}")
    for name in names:
        for left in HOME.glob(f".{name}.*"):
            left.unlink()
        if version_here(name) is not None:
            shutil.rmtree(HOME / name)


def main():
    ask = argparse.ArgumentParser(prog="robosim packs", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter, add_help=True, usage=argparse.SUPPRESS)
    ask.add_argument("what", nargs="?", default="list", choices=("list", "add", "remove", "json"))
    ask.add_argument("names", nargs="*")
    ask.add_argument("--from", dest="source")
    want = ask.parse_args()
    if want.what == "json":
        print(json.dumps(listing()))
    elif want.what == "list":
        words = {"here": "here", "old": "a newer one is there", "away": "", "source": "in the source tree", "fetching": "is being fetched"}
        for p in listing():
            print(f"{p['name']:22s} {p['size'] / 1e6:6.0f} MB  {p['title']}: {p['about']}{'  [' + words[p['state']] + ']' if words[p['state']] else ''}")
        print("\nTo fetch one: robosim packs add NAME")
    elif not want.names:
        ask.error("which one? See: robosim packs")
    elif want.what == "add":
        window, before = sys.stderr.isatty(), [None]

        def show(name, step, share):
            if window:
                print(f"\r{name}: {step} {share:4.0%} ", end="\n" if step == "done" else "", file=sys.stderr, flush=True)
            elif step != before[0]:
                print(f"{name}: {step}", file=sys.stderr, flush=True)
            before[0] = step
        print("packs: ok, " + (" ".join(add(want.names, want.source, show)) or "all of it was here already"))
    else:
        remove(want.names)
        print("packs: removed")


if __name__ == "__main__":
    try:
        main()
    except Failed as error:
        sys.exit(f"packs: {error}")
    except KeyboardInterrupt:
        sys.exit(1)

#!/usr/bin/env python3
"""Makes the add-ons of robosim: archives of worlds and models that are too large for the package, and config/packs.json, which describes them.

usage: packs.py [NAME...]          makes the archives (default: all) in dist/packs, and writes their sizes and checksums to config/packs.json
       packs.py --out FOLDER ...   puts them somewhere else
       packs.py --list FILE        writes the list there and not to config/packs.json
       packs.py --outside          the models and worlds that the package leaves out, one path a line

What belongs to an add-on stands in config/addons.json: patterns for models and worlds. The archives of the same files are the same
bytes every time. They go to the release that "url" names (scripts/release.sh): one that is out never changes, a new set gets a new number."""
import argparse
import concurrent.futures as cf
import fnmatch
import hashlib
import json
import subprocess
import sys
import tarfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
MOST = 2 << 30  # bytes that GitHub takes for one file


def members(pack, models, worlds, inside):
    """The models and worlds of an add-on; `inside`: models that the package has already."""
    pick = lambda patterns, names: sorted({n for p in patterns for n in fnmatch.filter(names, p)} - inside)
    return pick(pack.get("models", []), models), pick(pack.get("worlds", []), worlds)


def every(folder):
    plan = json.loads((ROOT / "config/addons.json").read_text())
    models = [p.name for p in (folder / "assets/models").iterdir() if p.is_dir()]
    worlds = [p.stem for p in (folder / "worlds").glob("*.sdf")]
    out, seen = {}, {}
    for name, pack in plan["packs"].items():
        out[name] = members(pack, models, worlds, set(plan["package"]))
        for one in out[name][0]:
            if one in seen:
                raise SystemExit(f"packs: {one} belongs to {seen[one]} and to {name}")
            seen[one] = name
        for kind, there in zip(("models", "worlds"), out[name]):
            if pack.get(kind) and not there:
                raise SystemExit(f"packs: {name} finds none of its {kind}: {' '.join(pack[kind])}")
    return plan, out


def make(name, models, worlds, out):
    """A .tar.zst whose bytes depend on nothing but the files."""
    file = out / f"{name}.tar.zst"
    unpacked = 0
    with open(file, "wb") as to:
        run = subprocess.Popen(["zstd", "-q", "-12", "-T2", "-c"], stdin=subprocess.PIPE, stdout=to)
        with tarfile.open(fileobj=run.stdin, mode="w|", format=tarfile.GNU_FORMAT) as tar:
            todo = [(ROOT / "assets/models" / m, f"models/{m}") for m in models] + [(ROOT / "worlds" / f"{w}.sdf", f"worlds/{w}.sdf") for w in worlds]
            for path, inside in todo:
                for f in sorted([path] if path.is_file() else path.rglob("*")):
                    if not f.is_file():
                        continue
                    info = tarfile.TarInfo(inside if path.is_file() else f"{inside}/{f.relative_to(path)}")
                    info.size, info.mode = f.stat().st_size, 0o644
                    unpacked += info.size
                    with open(f, "rb") as data:
                        tar.addfile(info, data)
        run.stdin.close()
        if run.wait():
            raise SystemExit(f"packs: zstd failed for {name}")
    size = file.stat().st_size
    if size >= MOST:
        raise SystemExit(f"packs: {name} has {size / 1e9:.2f} GB, more than one file of a release may have: split it")
    with open(file, "rb") as f:
        return dict(file=file.name, size=size, unpacked=unpacked, sha256=hashlib.file_digest(f, "sha256").hexdigest())


def main():
    ask = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter, usage=argparse.SUPPRESS)
    ask.add_argument("names", nargs="*")
    ask.add_argument("--out", type=Path, default=ROOT / "dist/packs")
    ask.add_argument("--list", type=Path, default=ROOT / "config/packs.json")
    ask.add_argument("--outside", action="store_true")
    want = ask.parse_args()
    plan, parts = every(ROOT)
    if want.outside:
        for models, worlds in parts.values():
            print("\n".join([f"assets/models/{m}" for m in models] + [f"worlds/{w}.sdf" for w in worlds]))
        return
    for name in want.names:
        if name not in parts:
            sys.exit(f"packs: no add-on called {name}; there are: {' '.join(parts)}")
    old = json.loads(want.list.read_text())["packs"] if want.list.exists() else {}
    want.out.mkdir(parents=True, exist_ok=True)
    names = want.names or list(parts)
    with cf.ThreadPoolExecutor(3) as pool:
        made = dict(zip(names, pool.map(lambda n: make(n, *parts[n], want.out), names)))
    packs = {}
    for name, pack in plan["packs"].items():
        if name not in made and name not in old:
            continue
        models, worlds = parts[name]
        about = {k: pack[k] for k in ("title", "about") if k in pack}
        packs[name] = {**about, "needs": pack.get("needs", []), "worlds": worlds, "models": models,
                       **(made.get(name) or {k: old[name][k] for k in ("file", "size", "unpacked", "sha256")})}
        if name in made:
            print(f"{name:22s} {len(models):4d} models {len(worlds)} worlds  {packs[name]['size'] / 1e6:6.0f} MB, unpacked {packs[name]['unpacked'] / 1e6:6.0f} MB")
    # One name a line that starts with one blank: the launcher, a shell script, reads them so.
    want.list.write_text("{\n" + f'"url": {json.dumps(plan["url"])},\n"packs": {{\n' + ",\n".join(f" {json.dumps(n)}: {json.dumps(p)}" for n, p in packs.items()) + "\n}\n}\n")
    print(f"packs: ok, {want.list}")


if __name__ == "__main__":
    main()

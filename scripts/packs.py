#!/usr/bin/env python3
"""Makes the add-ons of robosim: archives of worlds, models and skies that are too large for the package, and config/packs.json, which describes them.

usage: packs.py [NAME...]          makes the archives (default: all) in dist/packs, and writes their sizes and checksums to config/packs.json
       packs.py --out FOLDER ...   puts them somewhere else
       packs.py --list FILE        writes the list there and not to config/packs.json
       packs.py --outside          the models, worlds and skies that the package leaves out, one path a line

What belongs to an add-on stands in config/addons.json: patterns for models, worlds and skies (the maps of
clouds, see scripts/assets/clouds.py). The archives of the same files are the same
bytes every time. They go to the release that "url" names, its own or that of all (scripts/release.sh): one that is out never changes, a new set gets a new number."""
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


KINDS = ("models", "worlds", "skies")
PLACE = {"models": "assets/models/{}", "worlds": "worlds/{}.sdf", "skies": "assets/skies/{}.png"}


def members(pack, there, inside):
    """The models, worlds and skies of an add-on; `inside`: those that the package has already."""
    pick = lambda patterns, names: sorted({n for p in patterns for n in fnmatch.filter(names, p)} - inside)
    return tuple(pick(pack.get(kind, []), there[kind]) for kind in KINDS)


def every(folder):
    plan = json.loads((ROOT / "config/addons.json").read_text())
    there = {"models": [p.name for p in (folder / "assets/models").iterdir() if p.is_dir()], "worlds": [p.stem for p in (folder / "worlds").glob("*.sdf")],
             "skies": [p.stem for p in (folder / "assets/skies").glob("*.png")]}
    out, seen = {}, {}
    for name, pack in plan["packs"].items():
        out[name] = members(pack, there, set(plan["package"]))
        for one in out[name][0] + out[name][2]:
            if one in seen:
                raise SystemExit(f"packs: {one} belongs to {seen[one]} and to {name}")
            seen[one] = name
        for kind, found in zip(KINDS, out[name]):
            if pack.get(kind) and not found:
                raise SystemExit(f"packs: {name} finds none of its {kind}: {' '.join(pack[kind])}")
    return plan, out


def make(name, parts, out):
    """A .tar.zst whose bytes depend on nothing but the files."""
    file = out / f"{name}.tar.zst"
    unpacked = 0
    with open(file, "wb") as to:
        run = subprocess.Popen(["zstd", "-q", "-12", "-T2", "-c"], stdin=subprocess.PIPE, stdout=to)
        with tarfile.open(fileobj=run.stdin, mode="w|", format=tarfile.GNU_FORMAT) as tar:
            todo = [(ROOT / PLACE[kind].format(one), PLACE[kind].format(one).removeprefix("assets/")) for kind, all_ in zip(KINDS, parts) for one in all_]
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
        for one in parts.values():
            print("\n".join(PLACE[kind].format(n) for kind, names in zip(KINDS, one) for n in names))
        return
    for name in want.names:
        if name not in parts:
            sys.exit(f"packs: no add-on called {name}; there are: {' '.join(parts)}")
    old = json.loads(want.list.read_text())["packs"] if want.list.exists() else {}
    want.out.mkdir(parents=True, exist_ok=True)
    names = want.names or list(parts)
    with cf.ThreadPoolExecutor(3) as pool:
        made = dict(zip(names, pool.map(lambda n: make(n, parts[n], want.out), names)))
    packs = {}
    for name, pack in plan["packs"].items():
        if name not in made and name not in old:
            continue
        models, worlds, skies = parts[name]
        about = {k: pack[k] for k in ("title", "about", "url") if k in pack}
        packs[name] = {**about, "needs": pack.get("needs", []), "worlds": worlds, "models": models, **({"skies": skies} if skies else {}),
                       **(made.get(name) or {k: old[name][k] for k in ("file", "size", "unpacked", "sha256")})}
        if name in made:
            print(f"{name:22s} {len(models):4d} models {len(worlds)} worlds {len(skies):2d} skies  {packs[name]['size'] / 1e6:6.0f} MB, unpacked {packs[name]['unpacked'] / 1e6:6.0f} MB")
    # One name a line that starts with one blank: the launcher, a shell script, reads them so.
    want.list.write_text("{\n" + f'"url": {json.dumps(plan["url"])},\n"packs": {{\n' + ",\n".join(f" {json.dumps(n)}: {json.dumps(p)}" for n, p in packs.items()) + "\n}\n}\n")
    print(f"packs: ok, {want.list}")


if __name__ == "__main__":
    main()

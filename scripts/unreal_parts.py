#!/usr/bin/env python3
"""Looks through what the linker put into the Unreal program.

usage: unreal_parts.py LINKER_FILE.rsp [NOTICES_FOLDER]
Fails when a module comes from a Developer or Editor folder of Unreal: with one of them the program would be an
"Engine Product" (docs/licensing.md). Writes the licence texts of the third-party parts inside to NOTICES_FOLDER."""
import os
import re
import shutil
import sys

ENGINE = os.path.join(os.environ.get("UE_ROOT", os.path.expanduser("~/UnrealEngine-5.9")), "Engine")
LICENCES = os.path.join(ENGINE, "Source/ThirdParty/Licenses")
OURS = {"Robosim", "BuildSettings"}
# Parts whose .tps file does not lead to the text that lies among the others.
KNOWN = {"LibOpus": "Opus_License.txt", "Mimalloc v2.0.0": "mimalloc_License.txt", "Mimalloc v3": "mimalloc_License.txt"}


def read(path):
    with open(path, encoding="utf-8-sig", errors="replace") as f:
        return f.read()


def walk():
    """All modules (by name and by short name) and all third-party notes of the engine."""
    modules, notes = {}, []
    for top in ("Source", "Plugins"):
        for root, folders, files in os.walk(os.path.join(ENGINE, top)):
            for name in files:
                path = os.path.join(root, name)
                if name.lower().endswith(".build.cs"):
                    modules.setdefault(name[:-9].lower(), []).append(root)
                    short = re.search(r'\bShortName\s*=\s*"(\w+)"', read(path))
                    if short:
                        modules.setdefault(short.group(1).lower(), []).append(root)
                elif name.endswith(".tps"):
                    notes.append(path)
    return modules, notes


def main():
    text = read(sys.argv[1])
    names = set(re.findall(r"/(?:Development|Shipping|Test|DebugGame)/(\w+)/[^/\s\"]+\.o\b", text)) - OURS
    modules, notes = walk()
    unknown = sorted(n for n in names if n.lower() not in modules)
    folders = {n: modules[n.lower()] for n in names if n.lower() in modules}
    bad = sorted(f"{n} ({os.path.relpath(p, ENGINE)})" for n, ps in folders.items() for p in ps
                 if re.search(r"/(Developer|Editor)(/|$)", os.path.relpath(p, ENGINE)))
    if len(names) < 50 or unknown or bad:
        print(f"unreal parts: FAIL, {len(names)} modules; of unknown origin: {unknown}; from Developer or Editor: {bad}")
        return 1
    print(f"unreal parts: {len(names)} modules, none from a Developer or Editor folder")
    if len(sys.argv) < 3:
        return 0

    # Third-party code: libraries linked, those the modules name in their build files, and what lies in their folders.
    third = os.path.join(ENGINE, "Source/ThirdParty")
    used = set(re.findall(r"ThirdParty/([\w.+-]+)/", text))
    inside = [p for ps in folders.values() for p in ps]
    for folder in inside:
        for name in os.listdir(folder):
            if name.lower().endswith(".build.cs"):
                for word in re.findall(r'"([\w.+-]+)"', read(os.path.join(folder, name))):
                    for place in modules.get(word.lower(), []):
                        if place.startswith(third + os.sep):
                            used.add(os.path.relpath(place, third).split(os.sep)[0])
    places = inside + [os.path.join(third, u) for u in used]
    out = sys.argv[2]
    shutil.rmtree(out, ignore_errors=True)
    os.makedirs(out)
    texts = os.listdir(LICENCES)
    plain = lambda s: re.sub(r"[^a-z0-9]", "", s.lower())
    rows = []
    for note in sorted(notes):
        if not any(note.startswith(p + os.sep) for p in places):
            continue
        content = read(note)
        field = lambda k: (re.search(rf"<{k}>\s*(.*?)\s*</{k}>", content, re.S) or [None, ""])[1]
        title = field("Name") or os.path.basename(note)[:-4]
        given = field("LicenseFolder").replace("\\", "/")
        file = os.path.join(LICENCES, KNOWN[title]) if title in KNOWN else None
        for candidate in (os.path.join(LICENCES, os.path.basename(given)),
                          os.path.join(ENGINE, given.split("Engine/", 1)[-1])):
            if given and os.path.isfile(candidate):
                file = candidate
        if not file:
            stem = plain(os.path.basename(note)[:-4])
            near = sorted((t for t in texts for k in {stem, plain(title)} if len(k) > 2 and plain(t).startswith(k)), key=len)
            file = os.path.join(LICENCES, near[0]) if near else None
        rows.append((title, os.path.relpath(note, ENGINE), os.path.basename(file) if file else None, field("Eula")))
        if file:
            shutil.copy(file, out)
    named = {t: f for t, _, f, _ in rows if f}
    named.update({t: "see " + link.split("?")[0] for t, _, f, link in rows if t not in named and link.startswith("http")})
    with open(os.path.join(out, "README.txt"), "w", encoding="utf-8") as f:
        f.write("Third-party parts of the Unreal Engine modules inside robosim, as Epic lists them, and the file here with\n"
                "the licence of each. Some are only used on other systems than Linux; the list rather names one too many.\n"
                "Epic keeps some more notes about single lines of code without a licence of their own.\n\n")
        f.writelines(f"{title}: {place}\n" for title, place in sorted(named.items(), key=lambda i: i[0].lower()))
    print(f"unreal parts: licences of {len(named)} third-party parts, {sum(v.startswith('see ') for v in named.values())} of them as links")
    bare = sorted(u for u in used if not any(n.startswith(os.path.join(third, u) + os.sep) for n in notes))
    if bare:
        print("unreal parts: FAIL, no note about", bare)
        return 1
    return 0


sys.exit(main())

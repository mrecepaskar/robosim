#!/usr/bin/env python3
"""A model of many parts keeps little memory, and is still whole: it can be written back, put up again and stood on."""
import os
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "api"))
import robosim

PARTS, HOUSES = 20, 60
bad = 0


def check(what, right, seen=""):
    global bad
    bad += not right
    print("ok  " if right else "BAD ", what, "" if right else seen, flush=True)


def resident():
    return int(Path("/proc/self/status").read_text().split("VmRSS:")[1].split()[0]) / 1024


def box(size, where, tag, i):
    return f"<{tag} name='{tag}{i}'><pose>{where} 0 0 0</pose><geometry><box><size>{size}</size></box></geometry></{tag}>"


def house(name, x):
    parts = "".join(box("1 1 1", f"{i % 5} {i // 5} .5", "visual", i) for i in range(PARTS))
    return (f"<model name='{name}'><static>true</static><pose>{x} 0 0 0 0 0</pose><link name='body'>{parts}{box('5 5 1', '2 2 .5', 'collision', 0)}"
            f"<visual name='warm'><robosim:warms by='always' to='40'/><geometry><sphere><radius>1</radius></sphere></geometry></visual></link></model>")


def world(houses):
    return ("<sdf version='1.9' xmlns:robosim='https://robosim.dev'><world name='lean'>" + "".join(house(f"h{i}", 10 * i) for i in range(houses)) +
            "<model name='ball'><pose>2 2 1.6 0 0 0</pose><link name='b'><collision name='c'><geometry><sphere><radius>.2</radius></sphere></geometry></collision></link></model></world></sdf>")


with tempfile.TemporaryDirectory() as folder:
    use = []
    for houses in (1, HOUSES):
        file = Path(folder) / f"{houses}.sdf"
        file.write_text(world(houses))
        before = resident()
        w = robosim.World(str(file))
        w.step(1000)
        use.append(resident() - before)
        if houses == 1:
            w.close()
    each = (use[1] - max(use[0], 0)) / HOUSES
    check("a house of twenty parts takes less than 3 MB", each < 3, f"{each:.1f} MB")
    check("a ball rests on the first", abs(w.model("ball").position[2] - 1.2) < .01, w.model("ball").position)
    text = w.model("h1").sdf()
    check("a house is written back with all its parts and what is ours in them", text.count("<visual ") == PARTS + 1 and "robosim:warms" in text and "<size>5 5 1</size>" in text, text[:300])
    again = w.spawn(text, name="second", position=(0, 30, 0))
    w.spawn("<sdf version='1.9'><model name='drop'><link name='b'><collision name='c'><geometry><sphere><radius>.2</radius></sphere></geometry></collision></link></model></sdf>", position=(2, 32, 1.6))
    w.step(1000)
    check("a copy of it bears things, too", abs(w.model("drop").position[2] - 1.2) < .01, w.model("drop").position)
    w.save(str(Path(folder) / "saved.sdf"))
    check("the world can be saved", (Path(folder) / "saved.sdf").read_text().count("<visual ") == (HOUSES + 1) * (PARTS + 1))
    w.reset()
    w.step(1000)
    check("after a reset the ball rests there again", abs(w.model("ball").position[2] - 1.2) < .01, w.model("ball").position)

print("lean_test:", "BAD" if bad else "ok")
sys.exit(bool(bad))

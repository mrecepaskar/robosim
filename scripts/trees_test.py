#!/usr/bin/env python3
"""Films one tree without wind, in a wind and at night: it stands still, it sways, and the night is dark from its first second on.

    scripts/trees_test.py [FOLDER]      needs the built Unreal project; about a minute and a half, one picture card"""
import os
import re
import signal
import subprocess
import sys
import time

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
OUT = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else ROOT + "/logs/trees_test")
failures = 0


def check(what, ok, seen):
    global failures
    failures += not ok
    print(f"{'ok  ' if ok else 'FAIL'} {what}: {seen}", flush=True)


def film(name, wind="", sun="-0.45 0.55 -0.75"):
    """The pictures of 1.5 s, grey."""
    os.makedirs(OUT, exist_ok=True)
    world, path, video = (f"{OUT}/{name}{end}" for end in (".sdf", ".txt", ".mp4"))
    with open(world, "w") as f:
        f.write(f"""<sdf version="1.9" xmlns:robosim="https://robosim.dev"><world name="{name}">
<robosim:weather sky="clear" season="summer"/>{wind}
<physics type="ode"><max_step_size>0.004</max_step_size><real_time_factor>1</real_time_factor></physics>
<light name="sun" type="directional"><pose>0 0 100 0 0 0</pose><direction>{sun}</direction><diffuse>0.9 0.9 0.9 1</diffuse></light>
<model name="floor"><static>true</static><link name="l"><visual name="v"><geometry><plane><size>200 200</size></plane></geometry></visual></link></model>
<include><uri>model://tree_oriental_plane</uri><pose>0 0 0 0 0 0</pose></include></world></sdf>""")
    with open(path, "w") as f:
        f.write("6 -34 -10 6 0 0 16 60\n7.5 -34 -10 6 0 0 16 60\n")
    if os.path.exists(video):
        os.remove(video)
    log = f"{OUT}/{name}.log"
    with open(log, "w") as f:
        run = subprocess.Popen(["bash", "-c", f'. "{ROOT}/scripts/env.sh"; exec "{ROOT}/scripts/run_unreal.sh" "$@"', "film", world, "-RenderOffscreen", "-ResX=960", "-ResY=540", "-nosound",
                                f"-RobosimPath={path}", f"-RobosimVideo={video}", "-RobosimVideoLines=540", "-RobosimTakes"], stdin=subprocess.DEVNULL, stdout=f, stderr=f,
                               start_new_session=True, env=dict(os.environ, GZ_PARTITION=f"trees_test_{os.getpid()}", XDG_STATE_HOME=OUT + "/state"))
    limit = time.monotonic() + 150
    while run.poll() is None and time.monotonic() < limit and "Video skipped" not in open(log, errors="replace").read():
        time.sleep(0.3)
    if run.poll() is None:
        os.killpg(run.pid, signal.SIGTERM)
        try:
            run.wait(20)
        except subprocess.TimeoutExpired:
            os.killpg(run.pid, signal.SIGKILL)
    said = open(log, errors="replace").read()
    broken = re.findall(r"[^\n]*(?:Failed to compile Material|error: reference)[^\n]*", said)
    check(f"{name}: the materials compile", not broken, broken[:1] or "yes")
    pictures, source = [], cv2.VideoCapture(video)
    while (got := source.read())[0]:
        pictures.append(cv2.cvtColor(got[1], cv2.COLOR_BGR2GRAY).astype(np.float32))
    if len(pictures) < 60:
        sys.exit(f"FAIL {name}: only {len(pictures)} pictures, see {log}")
    return pictures


def moved(pictures):
    """How much the crown differs after half a second, grey levels."""
    a, b = (cv2.GaussianBlur(pictures[k][60:330, 250:710], (0, 0), 1.5) for k in (45, 75))
    return float(np.abs(a - b).mean())


def filled(picture):
    """How much of its outline a bough of a far tree fills when it is 28 pixels large. One without gaps looks like a single huge leaf."""
    cover = cv2.imread(picture, cv2.IMREAD_UNCHANGED)[1536:, 512:1024, 3].astype(np.float32) / 255
    small = cv2.resize(cover, (28, 28), interpolation=cv2.INTER_AREA)
    drawn = np.clip((1.3 * small - 0.2) / 0.6, 0, 1)
    outline = np.zeros(small.shape, np.uint8)
    cv2.fillConvexPoly(outline, cv2.convexHull(cv2.findNonZero((drawn > 0.3).astype(np.uint8))), 1)
    return drawn[outline > 0].mean()


sheets = [f"{ROOT}/assets/models/tree_{name}/textures/{name}_sheet.png" for name in ("black_pine", "turkish_pine", "sessile_oak", "oriental_beech", "hazel", "alder", "ash")]
full = float(np.mean([filled(one) for one in sheets]))
check("boughs of far trees have gaps", 0.25 < full < 0.65, f"{full:.0%} filled")
calm = film("calm")
windy = film("windy", '<robosim:wind speed="9" direction="250"/>')
night = film("night", sun="0.4 0.5 0.35")
still, sways = moved(calm), moved(windy)
check("without wind the tree stands still", still < 2.5, f"{still:.2f}")
check("in a wind of 9 m/s it sways", sways > 3 * max(still, 0.3), f"{sways:.2f}")
day, first, last = (float(p.mean()) for p in (calm[60], night[60], night[-1]))
check("a second after it opened at night it is dark", first < 0.5 * day and first < 1.5 * last + 8, f"{first:.0f}, at last {last:.0f}, by day {day:.0f}")
sys.exit(failures > 0)

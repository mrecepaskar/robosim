#!/usr/bin/env python3
"""Films two propellers from above, a slow and a fast one: one sees the blades of the first turn, and of the second an even haze, as from a real one.

    scripts/spin_test.py [FOLDER]      needs the built Unreal project; about half a minute, one picture card"""
import os
import signal
import subprocess
import sys
import time

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
OUT = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else ROOT + "/logs/spin_test")
SPEED = {"slow": (-.2, 4), "fast": (.2, 90)}       # y in metres, rad/s

os.makedirs(OUT, exist_ok=True)
world, path, video, log = (f"{OUT}/spin{end}" for end in (".sdf", ".txt", ".mp4", ".log"))
turning = "".join(f"""<model name="{name}"><pose>0 {y} 1 0 0 0</pose><joint name="hold" type="fixed"><parent>world</parent><child>base</child></joint>
<link name="base"/><link name="rotor"><inertial><mass>0.05</mass><inertia><ixx>0.0001</ixx><iyy>0.0001</iyy><izz>0.0002</izz></inertia></inertial>
<visual name="blades"><geometry><mesh><uri>model://quad_phantom/meshes/ccw_white.obj</uri></mesh></geometry><material><diffuse>0.05 0.05 0.05 1</diffuse></material></visual></link>
<joint name="turn" type="revolute"><parent>base</parent><child>rotor</child><axis><xyz>0 0 1</xyz></axis></joint>
<plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController"><joint_name>turn</joint_name><initial_velocity>{speed}</initial_velocity></plugin></model>
""" for name, (y, speed) in SPEED.items())
with open(world, "w") as f:
    f.write(f"""<sdf version="1.9" xmlns:robosim="https://robosim.dev"><world name="spin"><robosim:weather sky="clear"/>
<physics type="ode"><max_step_size>0.002</max_step_size><real_time_factor>1</real_time_factor></physics>
<light name="sun" type="directional"><pose>0 0 100 0 0 0</pose><direction>-0.2 0.2 -0.9</direction><diffuse>0.9 0.9 0.9 1</diffuse></light>
<model name="floor"><static>true</static><link name="l"><visual name="v"><geometry><box><size>8 8 0.1</size></box></geometry><material><diffuse>0.8 0.8 0.8 1</diffuse></material></visual></link></model>
{turning}</world></sdf>""")
with open(path, "w") as f:
    f.write("6 -0.02 0 1.6 0 0 1 60\n18 -0.02 0 1.6 0 0 1 60\n")
if os.path.exists(video):
    os.remove(video)
with open(log, "w") as f:
    run = subprocess.Popen(["bash", "-c", f'. "{ROOT}/scripts/env.sh"; exec "{ROOT}/scripts/run_unreal.sh" "$@"', "film", world, "-RenderOffscreen", "-ResX=960", "-ResY=540", "-nosound",
                            f"-RobosimPath={path}", f"-RobosimVideo={video}", "-RobosimVideoLines=540", "-RobosimTakes"], stdin=subprocess.DEVNULL, stdout=f, stderr=f,
                           start_new_session=True, env=dict(os.environ, GZ_PARTITION=f"spin_test_{os.getpid()}", XDG_STATE_HOME=OUT + "/state"))
limit = time.monotonic() + 100
while run.poll() is None and time.monotonic() < limit and "Video skipped" not in open(log, errors="replace").read():
    time.sleep(.3)
if run.poll() is None:
    os.killpg(run.pid, signal.SIGTERM)
    try:
        run.wait(20)
    except subprocess.TimeoutExpired:
        os.killpg(run.pid, signal.SIGKILL)

pictures, source = [], cv2.VideoCapture(video)
while (got := source.read())[0]:
    pictures.append(cv2.cvtColor(got[1], cv2.COLOR_BGR2GRAY).astype(np.float32))
if len(pictures) < 600:
    sys.exit(f"FAIL only {len(pictures)} pictures, see {log}")
cv2.imwrite(OUT + "/spin.jpg", pictures[-20])
film = (np.stack(pictures[-100:]) / 255) ** 2.2 * 100     # where the shaders are compiled on first use, that has happened by then
y, x = np.mgrid[0:540, 0:960]
failures = 0
seen = {}
for name, middle in (("slow", 1), ("fast", -1)):
    # 0.6 m below the eye, 60 degrees wide: 960 pixels are 0.69 m. To the left is +y.
    far = np.hypot(x - (480 + middle * .2 / .693 * 960), y - 270)
    ring, around = (far > 60) & (far < 120), (far > 172) & (far < 185)
    seen[name] = float(film[:, ring].std(0).mean()), float(np.median(film[:, around]) - film[:, ring].mean())
for what, ok in (("a slow propeller is seen to turn", seen["slow"][0] > 4), ("a fast one is still, like a haze", seen["fast"][0] < 1),
                 ("the haze is as dark as the blades are on the whole", .4 < seen["fast"][1] / seen["slow"][1] < 2.2)):
    failures += not ok
    print("ok  " if ok else "FAIL", what, " ".join(f"{k}: changes {a:.1f}, darker by {b:.1f}" for k, (a, b) in seen.items()), flush=True)
sys.exit(failures > 0)

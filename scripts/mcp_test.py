#!/usr/bin/env python3
"""Works `robosim mcp` as an AI agent would: opens a world, looks, builds, flies and closes.
usage: mcp_test.py PACKAGE_FOLDER OUTPUT_FOLDER [copter|headless|plane|plane_headless|thrown_headless|fleet_headless]"""
import base64
import json
import os
import re
import subprocess
import sys
import threading
import time

package, out, what = sys.argv[1], sys.argv[2], (sys.argv + ["copter"])[3]
os.makedirs(out, exist_ok=True)
for old in ("film.mp4", "thermal.mp4"):
    if os.path.exists(f"{out}/{old}"):
        os.remove(f"{out}/{old}")
# Its own record of what runs: the tools take the simulator that runs already, which may be somebody's work.
os.environ["XDG_STATE_HOME"] = os.path.abspath(f"{out}/state")
server = subprocess.Popen([package + "/robosim", "mcp"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
count, failures = 0, 0


def ask(method, **params):
    global count
    count += 1
    server.stdin.write(json.dumps({"jsonrpc": "2.0", "id": count, "method": method, "params": params}) + "\n")
    server.stdin.flush()
    reply = json.loads(server.stdout.readline())
    assert reply["id"] == count
    return reply


def call(tool, expect="", wrong=False, **arguments):
    """Calls a tool and checks that the answer matches `expect`; wrong: that it is refused."""
    global failures
    began = time.monotonic()
    result = ask("tools/call", name=tool, arguments=arguments)["result"]
    text = ""
    for part in result["content"]:
        if part["type"] == "image":
            data = base64.b64decode(part["data"])
            with open(f"{out}/{count:02d}_{tool}.{part['mimeType'].split('/')[1]}", "wb") as f:
                f.write(data)
            text += f"[picture, {len(data)} bytes]"
        else:
            text += part["text"]
    good = result.get("isError", False) == wrong and re.search(expect, text, re.S) is not None
    failures += not good
    print(f"{'ok  ' if good else 'FAIL'} {time.monotonic() - began:5.1f} s  {tool} {json.dumps(arguments)[:90]}: {text[:300 if good else 1500].strip()}", flush=True)
    return text


info = ask("initialize", protocolVersion="2025-06-18", capabilities={}, clientInfo={"name": "test", "version": "0"})["result"]
assert info["serverInfo"]["name"] == "robosim" and len(ask("tools/list")["result"]["tools"]) > 20 and "error" in ask("nonsense")
call("status", "no robosim")
call("fly_to", "no robosim", wrong=True, to=[0, 0, 5])
call("list_library", "city.*x500.*wooden_crate")
view = "headless" if "headless" in what else "offscreen"
if "thrown" in what:  # one without wheels, which the simulator throws
    call("start", "^ready", world="airfield", vehicle="glider_1500", view=view)
    call("takeoff", "^up", height=40, wait=60)
    call("fly_to", "", to=[200, 120, 45], wait=20)
    for _ in range(3):
        if "landed" in call("land", "landed|coming down|ground", wait=100):
            break
    call("status", r"on the ground.*x=-?\d+\.\d+ y=-?[0-9]{1,2}\.")
elif "fleet" in what:  # several, each with its own PX4
    call("start", "^ready", world="industrial_yard", vehicle="mini_249g", view=view)
    call("add_vehicle", r"^ready\. It is called quad_phantom_1", vehicle="quad_phantom", at=[4, 3, 0.1])
    call("takeoff", "^up", height=5, wait=30)
    call("list_models", r"quad_phantom_1: x=-?\d+\.\d+ y=-?\d+\.\d+ z=[4-6]\.", filter="quad_phantom_1")
    call("choose_vehicle", "PX4 number 0; there are: mini_249g_0, quad_phantom_1", name="mini_249g_0")
    call("choose_vehicle", "", wrong=True, name="nobody")
    call("list_models", r"mini_249g_0: x=-?\d+\.\d+ y=-?\d+\.\d+ z=-?0\.", filter="mini_249g_0")
    call("takeoff", "^up", height=3, wait=30)
    call("fly_to", "^there", to=[-3, 0, 4], wait=30)
    call("add_model", "added", shape="box", size=[1, 1, 1], position=[8, 0, 0.5], name="crate", mass=100)
    call("push", "", model="crate", force=[3000, 0, 0], seconds=0.5)
    time.sleep(2)
    call("list_models", r"crate: x=(8\.[1-9]|9|1\d)", filter="crate")
    call("flight_mode", "hold", mode="hold")
    # The same tools by the program, as the window uses them.
    done = subprocess.run([package + "/robosim", "do", "flight_mode", "mode=return"], capture_output=True, text=True, timeout=60, env=dict(os.environ, ROBOSIM_VEHICLE="quad_phantom_1"))
    failures += done.returncode != 0
    print("ok  " if done.returncode == 0 else "FAIL", "robosim do flight_mode:", (done.stdout + done.stderr)[-300:].strip(), flush=True)
    call("land", "^landed", wait=60)
    call("choose_vehicle", "PX4 number 1", name="quad_phantom_1")
    time.sleep(8)
    call("status", "quad_phantom_1.*on the ground|on the ground")
elif "plane" in what:
    call("start", "^ready", world="airfield", vehicle="robosim_trainer", view=view)
    call("fly_mission", "on its way", points=[[260, 120, 45], [260, 260, 50], [0, 260, 50]], wait=60)
    if view != "headless":
        call("picture", "picture", model="robosim_trainer_0", distance=8)
    for _ in range(4):
        if "landed" in call("land", "landed|coming down|ground", wait=100):
            break
    call("status", r"on the ground.*x=-?\d+\.\d+ y=-?[0-9]\.")  # on the runway, which is 24 m wide
    # From the air, without a mission that ends with a landing.
    call("takeoff", "^up", height=40, wait=60)
    call("fly_to", "", to=[300, 200, 45], wait=25)
    call("land", "landed|coming down", wait=100)
    call("land", "landed|on the ground", wait=60)
    # It took off as it stood after the first landing, up to 13 degrees askew: PX4 holds no heading while it rolls out.
    call("status", r"on the ground.*x=-?\d+\.\d+ y=-?[0-9]{1,2}\.")
else:
    call("start", "^ready", world="industrial_yard", vehicle="x500_depth" if view != "headless" else "robosim_scout", view=view)
    drone = "x500_depth_0" if view != "headless" else "robosim_scout_0"
    call("start", "already runs", wrong=True)
    call("list_models", drone + ": x=")
    call("add_model", "added target", shape="box", size=[1, 1, 2], position=[6, 0, 1], colour=[1, 0.2, 0.1], name="target")
    call("add_model", "added wooden_crate", model="wooden_crate", position=[4, 2, 0])
    call("move_model", "moved", name="target", position=[7, 1, 1], rotation=[0, 0, 45])
    call("list_models", r"target: x=7.00 y=1.00 z=1.00, -?0 -?0 45", filter="target")
    call("add_model", "exactly one", wrong=True, position=[0, 0, 0])
    call("remove_model", "no model", wrong=True, name="nothing")
    call("build_walls", "added room", points=[[30, 0], [34, 0], [34, 3], [30, 3]], openings=[[0, 1, 0.9, 0, 2.05], [2, 2, 1.2, 0.9, 2.1]])
    call("build_walls", "does not fit", wrong=True, points=[[30, 0], [31, 0]], closed=False, openings=[[0, 0.2, 0.9, 0, 2.05]])
    call("takeoff", "^up", height=4)
    call("fly_to", "^there", to=[3, 3, 4], yaw=0)
    call("list_models", rf"{drone}: x=(2\.[2-9]|3\.[0-7])\d* y=(2\.[2-9]|3\.[0-7])", filter=drone)
    call("px4_console", "MPC_XY_VEL_MAX", command="param show MPC_XY_VEL_MAX")
    # The button "Stop" of the box in the window: what is under way ends, and the drone holds.
    states = os.path.join(os.environ.get("XDG_STATE_HOME") or os.path.expanduser("~/.local/state"), "robosim/sessions")
    folder = max((f"{states}/{n}" for n in os.listdir(states)), key=os.path.getmtime)
    threading.Timer(3, lambda: open(folder + "/agent.stop", "w").close()).start()
    call("fly_to", "pressed Stop", wrong=True, to=[60, 3, 12], wait=40)
    call("takeoff", "pressed Stop", wrong=True)
    time.sleep(3)
    with open(f"{folder}/agent.{next(n[6:] for n in os.listdir(folder) if n[6:].isdigit() and n.startswith('agent.'))}") as f:
        done = [line.split("\t") for line in f]
    good = done[-1][1:3] == ["stopped", "takeoff"] and ["done", "build_walls"] in [d[1:3] for d in done]
    failures += not good
    print("ok  " if good else "FAIL", "the box in the window reads", done[-1], flush=True)
    os.remove(folder + "/agent.stop")
    call("status", "mode hold")
    time.sleep(2)
    stands = [[float(v) for v in re.search(r"x=(\S+) y=(\S+) z=([^\s,]+)", call("list_models", drone, filter=drone)).groups()] for _ in range(2)]
    good = max(abs(a - b) for a, b in zip(*stands)) < 0.4 and stands[0][0] < 30
    failures += not good
    print("ok  " if good else "FAIL", "it stays where it was stopped:", *stands, flush=True)
    call("fly_to", "^there", to=[3, 3, 4], yaw=0)
    call("set_wind", "speed=6 direction=90 .*gust=3", speed=6, direction=90, gust=3, gust_now=4)
    call("set_wind", "no recording", wrong=True, record="nowhere")
    call("set_wind", "speed=0 .*record=mountain_gusts", speed=0, gust=0, record="mountain_gusts")
    call("status", "record=mountain_gusts")
    call("set_wind", "record=$", record="")
    call("set_weather", "sky=partly_cloudy .*clouds=0.45", sky="partly_cloudy")
    call("set_clouds", "auto=no .*altocumulus=0.4 .*altocumulus.base=3500", kinds={"altocumulus": 0.4, "altocumulus.base": 3500})
    call("set_clouds", "no such|cotton", wrong=True, kinds={"cotton": 1})
    call("sky_of_place", "usual in month 1 .*Ankara(.|\n)*latitude=39", place="Ankara", month=1)
    call("sky_of_place", "no climate for Atlantis", wrong=True, place="Atlantis")
    call("set_temperature", "ground=-5 lapse=8", ground=-5, lapse=8)
    call("set_weather", "rain=8 .*falls=snow", rain=8, clouds=1, wet=1)
    call("set_temperature", "to=10 in=", to=10, within=5)
    call("set_temperature", "ground=10 .*given=no", ground=10, standard=True)
    sensors = call("set_sensor", "imu_sensor")
    call("set_sensor", "gyro_bias=0,0,1", sensor=f"{drone}/imu_sensor", errors={"gyro_bias": "0,0,1"})
    call("set_sensor", "type=imu can", sensor=f"{drone}/imu_sensor", clear=True)
    call("set_sensor", "has no", wrong=True, sensor=f"{drone}/imu_sensor", errors={"smell": 1})
    call("set_battery", "voltage=1[4-7]", model=drone, cells=4, capacity=5)
    time.sleep(1)
    call("set_motor", "motors=4 .*motor1=.speed=0.9 thrust=0.8 vibration=5", model=drone, motor=1, speed=0.9, thrust=0.8, vibration=5)
    call("set_motor", "motor3=.speed=1 thrust=1", model=drone, good=True)
    call("set_battery", r"charge=0\.(6|59)\d* .*power=[1-9]\d\d", model=drone, charge=0.6)
    call("set_radio", "", model=drone, profile="rfd900x")
    call("set_radio", drone)
    call("set_sound", f"{drone}:rotor")
    call("add_model", "van", model="robosim_van", position=[-10, -9, 0.02], name="van")
    call("set_route", "length=.*state=drives", model="van", points=[[7, -9], [7, 5], [-12, 5], [-12, -9]], speed=5)
    call("set_route", "there is no", wrong=True, model="nobody", points=[[0, 0], [5, 5]])
    call("set_sound", "target:siren", model="target", kind="siren", level=95)
    call("list_topics", "/imu", filter="imu")
    call("read_topic", "orientation|linearAcceleration", topic=[t for t in call("list_topics", "", filter="imu").split() if t.endswith("imu")][0])
    if view != "headless":
        call("picture", "picture", model=drone, distance=5)
        call("camera", "IMX214.*picture")
        call("camera", "picture", topic="/depth_camera")
        call("set_camera", "IMX214", )
        call("set_camera", "fov=40 .*k1=-0.2 ", camera=f"{drone}/IMX214", fov=40, k1=-0.2, dirt=0.4)
        call("camera", "IMX214.*picture")
        film = os.path.abspath(out) + "/film.mp4"
        call("stream_camera", "outputs=1 .*sound1=yes", camera="IMX214", to=film, sound="yes")
        call("stream_camera", "outputs=2", camera="IMX214", to="rtp://127.0.0.1:5600", codec="h265")
        time.sleep(4)
        call("stream_camera", "frames1=[1-9]")
        call("stream_camera", "outputs=0", stop="all")
        assert os.path.getsize(film) > 20000
        call("set_sun", "moved", height=12)
        time.sleep(2)
        call("status", r"(?s)height 1[12].*sky=\w+ .*rain=8")
        call("picture", "picture", model=drone, distance=9, bearing=200, panels=True)
        call("save_world", "saved", file=os.path.abspath(out) + "/saved.sdf")
        assert "target" in open(out + "/saved.sdf").read()
    else:
        call("picture", "without pictures", wrong=True)
        # The thermal camera needs no graphics card.
        call("set_camera", "palette=ironbow", camera="thermal", palette="ironbow")
        call("camera", "colored.*low=.*picture", topic="robosim_scout_0/thermal")
        call("set_camera", "band=mwir", camera="thermal", band="mwir")
        call("set_camera", "band=lwir", camera="thermal", reset=True)
        film = os.path.abspath(out) + "/thermal.mp4"
        call("stream_camera", "outputs=1", camera="thermal", to=film)
        time.sleep(3)
        call("stream_camera", "outputs=0", stop="all")
        assert os.path.getsize(film) > 5000
    call("fly_mission", "landed", points=[[0, 6, 4], [0, 0, 4]], wait=80)
    call("remove_model", "removed", name="target")
    call("read_guide", "sensors")
call("stop", "closed")
call("status", "no robosim")
server.stdin.close()
server.wait(5)
print(f"mcp {what}: {'FAIL' if failures else 'PASS'}, {failures} failures")
sys.exit(failures > 0)

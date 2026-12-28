"""The scenario file: what is filled in, which mistakes are found, and the geometry. usage: scenario_test.py FOLDER_OF_ROBOSIM_TEST_PY"""
import os
import sys
import tempfile
import xml.etree.ElementTree

sys.path.insert(0, sys.argv[1])
import robosim_test as t

failures = 0


def check(what, ok):
    global failures
    failures += not ok
    print(("ok   " if ok else "FAIL ") + what)


def read(text):
    with tempfile.NamedTemporaryFile("w", suffix=".toml") as f:
        f.write(text)
        f.flush()
        return t.read(f.name)


def refused(what, text, word):
    try:
        read(text)
        check(what, False)
    except t.Wrong as e:
        check(f"{what}: {e}", word in str(e))


V = '[[vehicle]]\ntype="x500"\npoints=[[1,2,3]]\n'
s = read('events=[{at=1, set="wind"}]\n' + V + V + '[limits]\ntilt=30\n[[case]]\nname="a"\nrepeat=3\n[case.limits]\nlanding=1\n[[case]]\nname="b"\n')
check("names of two of a kind", [v["name"] for v in s["vehicle"]] == ["x500_0", "x500_1"])
check("repeats are cases of their own", [c["name"] for c in s["case"]] == ["a 1", "a 2", "a 3", "b"] and len({c["later"] for c in s["case"][:3]}) == 3)
check("limits add up", s["case"][0]["limits"]["landing"] == 1 and s["case"][3]["limits"]["landing"] is None and s["case"][3]["limits"]["tilt"] == 30 and s["case"][3]["limits"]["hits"] == 0)
check("events for all", all(len(c["events"]) == 1 for c in s["case"]))
check("one calm case unless told", [c["name"] for c in read(V)["case"]] == ["calm"])
refused("a word that means nothing", V + "colour=3\n", "colour")
refused("a limit that does not exist", V + "[limits]\nheight=3\n", "height")
refused("nobody flies", 'name="x"\n', "[[vehicle]]")
refused("nowhere to go", '[[vehicle]]\ntype="x500"\n', "points")
refused("the same case twice", V + '[[case]]\nname="a"\n[[case]]\nname="a"\n', "same name")
refused("an event without a time", V + '[[case]]\nname="a"\nevents=[{set="motor"}]\n', "at")
refused("no TOML", "a b\n", "TOML")
check("beside a way", abs(t.beside((5, 3, 0), (0, 0, 0), (10, 0, 0)) - 3) < 1e-9 and abs(t.beside((13, 4, 0), (0, 0, 0), (10, 0, 0)) - 5) < 1e-9 and abs(t.beside((3, 4, 0), (0, 0, 0), (0, 0, 0)) - 5) < 1e-9)

import robosim_show as show
eye, aim = show.view([{"at": [0, 0, 0, 0, 0, 0], "points": [[100, 40, 20]]}])
check("one looks at the middle of all, from above and outside", aim == [50, 20, 10] and eye[2] > 20 and (eye[0] < 0 or eye[1] < 0))
check("or at the starts, where they only stand", show.view([{"at": [0, 0, 0, 0, 0, 0], "points": [[100, 40, 20]]}], True)[1] == [0, 0, 0])

import robosim_mcp as agent
heard = {}
agent.answer = lambda request: heard.update(request["params"]["arguments"]) or {"content": []}
agent.do(["list_models", "filter=1500"]), agent.do(["takeoff", "height=10"])
check("robosim do: words stay words, numbers are numbers", heard == {"filter": "1500", "height": 10})

own = read('program="python3 a.py"\n[[vehicle]]\ntype="x500"\n')
check("a program of one's own needs no points and goes at the pace of a clock", own["vehicle"][0]["points"] == [] and own["speed"] == 1 and s["speed"] == 3)
row = {"case": 'wind & "rain" <1>', "pass": False, "wrong": ["tilt 50 > 40"], "took": 3.0, "folder": "x", "vehicles": []}
suite = xml.etree.ElementTree.fromstring(t.junit(s, [row]).split("\n", 1)[1])
check("junit.xml can be read", suite.get("failures") == "1" and suite[0].get("name") == row["case"])
with tempfile.TemporaryDirectory() as d:
    os.mkdir(d + "/x")
    with open(d + "/x/x500_0.csv", "w") as f:
        f.write("time,x,y,z,vx,vy,vz,tilt\n0,0,0,0,0,0,0,0\n1,1,2,3,0,0,0,0\n")
    check("the page is written, names cannot break it", "&lt;1&gt;" in t.page(s, [row], d) and "<svg" in t.page(s, [row], d))
with tempfile.TemporaryDirectory() as d:
    waited, now, pace = 0, 0, t.Pace(3, d + "/cpu")

    def run(share, seconds):
        global waited, now
        for _ in range(seconds):
            now, waited = now + 1, waited + share * 1e6
            with open(d + "/cpu", "w") as f:
                f.write(f"some avg10=0.00 avg60=0.00 avg300=0.00 total={waited:.0f}\nfull avg10=0.00 avg60=0.00 avg300=0.00 total=0\n")
            pace.look(now)
        return pace.now

    check("the pace asked for on a computer with room", run(0.2, 10) == 3)
    check("slower on a busy one, but on", run(0.95, 20) == 0.5)
    check("and back again", run(0.1, 40) == 3)
    check("a slow pace asked for is kept", t.Pace(0.2, d + "/none").look(5) == 0.2)
sys.exit(failures > 0)

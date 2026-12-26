#!/usr/bin/env python3
"""Flies the Talon in JSBSim (LGPL, a program of its own here) and in the motion that robosim's test computes, with the same air and the same sticks,
to see that nothing is lost between the forces and the flight. Needs: pip install jsbsim. usage: compare_jsbsim.py [BUILD FOLDER]"""
import os
import subprocess
import sys
import tempfile
from pathlib import Path

import jsbsim
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
BUILD = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "build"
MODEL = ROOT / "vehicles/robosim_talon/model.sdf"
FT, LB, SLUG = .3048, 4.4482216, 14.593903
V = 16.0


def states(rows):
    out = subprocess.run([BUILD / "airframe_table", MODEL], input="\n".join(" ".join(map(str, q)) for q in rows), capture_output=True, text=True).stdout.split("\n")
    out = [np.array(r.split(), float) for r in out if r]
    return out[0], np.array(out[1:])


alphas, betas, stick = np.radians(np.arange(-10, 13, 1.)), np.radians([-15, -10, -5, 0, 5, 10, 15]), np.array([-.35, -.2, 0, .2, .35])
axes = ("DRAG", "SIDE", "LIFT", "ROLL", "PITCH", "YAW")
rows, keys = [], []
def ask(key, a, b=0, p=0, q=0, r=0, ail=0, ele=0, rud=0):
    keys.append(key), rows.append((V, a, b, p, q, r, ail, ele, rud, 0))
for a in alphas:
    for b in betas:
        ask(("base", a, b), a, b)
    for n, v in (("p", dict(p=.4)), ("q", dict(q=.4)), ("r", dict(r=.4))):
        ask((n, a, 0), a, **v)
    for d in stick:
        ask(("ail", a, d), a, ail=d), ask(("ele", a, d), a, ele=d), ask(("rud", a, d), a, rud=d)
facts, w = states(rows)
mass, cx, cz, ixx, iyy, izz, S, c, b = facts
qS = .5 * 1.225 * V * V * S
C = {}
for key, f in zip(keys, w):
    a, be = key[1], key[2] if key[0] == "base" else 0
    # JSBSim's wind axes: drag against the way, side to the right, lift.
    way = np.array([np.cos(a) * np.cos(be), np.sin(be), np.sin(a) * np.cos(be)])
    up = np.array([np.sin(a), 0, -np.cos(a)])
    C[key] = np.array([-f[:3] @ way / qS, f[:3] @ np.cross(way, up) * -1 / qS, f[:3] @ up / qS, f[3] / qS / b, f[4] / qS / c, f[5] / qS / b])


def table(name, data, second=None, head=None):
    if second is None:
        return f"<table><independentVar>aero/alpha-rad</independentVar><tableData>{chr(10).join(f'{a:.5f} {v:.6f}' for a, v in zip(alphas, data))}</tableData></table>"
    return (f'<table><independentVar lookup="row">aero/alpha-rad</independentVar><independentVar lookup="column">{second}</independentVar><tableData>\n' + "       " + " ".join(f"{h:.5f}" for h in head) + "\n"
            + "\n".join(f"{a:.5f} " + " ".join(f"{v:.6f}" for v in row) for a, row in zip(alphas, data)) + "</tableData></table>")


def function(name, scale, body):
    return f'<function name="aero/{name}"><product><property>aero/qbar-psf</property><property>metrics/Sw-sqft</property>{scale}{body}</product></function>'


text = ""
for k, axis in enumerate(axes):
    arm = "" if k < 3 else f"<property>metrics/{'cbarw' if k == 4 else 'bw'}-ft</property>"
    f = function(f"{axis}_base", arm, table("", [[C["base", a, x][k] for x in betas] for a in alphas], "aero/beta-rad", betas))
    for n, rate, length in (("p", "velocities/p-aero-rad_sec", b), ("q", "velocities/q-aero-rad_sec", c), ("r", "velocities/r-aero-rad_sec", b)):
        hat = .4 * length / 2 / V
        f += function(f"{axis}_{n}", arm + f"<property>{rate}</property><property>aero/{'ci' if n == 'q' else 'bi'}2vel</property>", table("", [(C[n, a, 0][k] - C["base", a, 0][k]) / hat for a in alphas]))
    for n in ("ail", "ele", "rud"):
        f += function(f"{axis}_{n}", arm, table("", [[C[n, a, d][k] - C["base", a, 0][k] for d in stick] for a in alphas], f"fcs/{n}-pos-rad", stick))
    text += f'<axis name="{axis}">{f}</axis>\n'
folder = Path(tempfile.mkdtemp())
(folder / "aircraft/talon").mkdir(parents=True), (folder / "engine").mkdir(), (folder / "systems").mkdir()
point = lambda n: f'<location name="{n}" unit="M"><x>0</x><y>0</y><z>0</z></location>'
(folder / "aircraft/talon/talon.xml").write_text(f"""<?xml version="1.0"?>
<fdm_config name="talon" version="2.0" release="ALPHA">
<fileheader><author>robosim</author><description>made by scripts/aero/compare_jsbsim.py</description></fileheader>
<metrics><wingarea unit="M2">{S}</wingarea><wingspan unit="M">{b}</wingspan><chord unit="M">{c}</chord><htailarea unit="M2">0</htailarea><htailarm unit="M">0</htailarm><vtailarea unit="M2">0</vtailarea><vtailarm unit="M">0</vtailarm>
{point('AERORP')}{point('EYEPOINT')}{point('VRP')}</metrics>
<mass_balance><ixx unit="KG*M2">{ixx}</ixx><iyy unit="KG*M2">{iyy}</iyy><izz unit="KG*M2">{izz}</izz><emptywt unit="KG">{mass}</emptywt>{point('CG')}</mass_balance>
<ground_reactions/><propulsion/>
<external_reactions><force name="pull" frame="BODY"><location unit="M"><x>0</x><y>0</y><z>0</z></location><direction><x>1</x><y>0</y><z>0</z></direction></force></external_reactions>
<flight_control name="fcs"><property value="0">fcs/ail-pos-rad</property><property value="0">fcs/ele-pos-rad</property><property value="0">fcs/rud-pos-rad</property></flight_control>
<aerodynamics>{text}</aerodynamics>
</fdm_config>""")


def pushes(t, trim, ail=0., rud=0., pull=0.):
    return (ail, trim + pull, rud)


# The trim in level flight, from the tables.
from scipy.interpolate import RegularGridInterpolator as Grid
from scipy.optimize import fsolve
base = Grid((alphas, stick), np.array([[C["base", a, 0] + C["ele", a, d] - C["base", a, 0] * 0 - C["base", a, 0] for d in stick] for a in alphas]), bounds_error=False, fill_value=None)
def rest(x):
    k = base((x[0], x[1]))
    return [(k[2] * qS + k[0] * qS * np.tan(x[0])) / (mass * 9.80665) - 1, k[4] * 10]
alpha0, trim = fsolve(rest, [0, .1])
pull = base((alpha0, trim))[0] * qS / np.cos(alpha0)

DT, T = .002, 12.0
CASES = {"nose up for half a second, then hands off": lambda t: (0, trim + (.08 if .5 < t < 1 else 0), 0), "aileron to and fro": lambda t: (.12 if .5 < t < 1 else -.12 if 1 <= t < 1.5 else 0, trim, 0),
         "rudder for half a second": lambda t: (0, trim, .15 if .5 < t < 1 else 0)}


def in_jsbsim(sticks):
    fdm = jsbsim.FGFDMExec(str(folder))
    fdm.set_debug_level(int(os.environ.get("DEBUG", 0)))
    if not fdm.load_model("talon"):
        raise SystemExit("JSBSim does not read the model")
    fdm.set_dt(DT)
    for k, v in {"ic/h-sl-ft": 10, "ic/vt-fps": V / FT, "ic/alpha-rad": alpha0, "ic/theta-rad": alpha0, "ic/lat-geod-deg": 0, "ic/long-gc-deg": 0, "ic/psi-true-rad": 0}.items():
        fdm[k] = v
    fdm.run_ic()
    out = []
    for i in range(int(T / DT)):
        t = i * DT
        fdm["fcs/ail-pos-rad"], fdm["fcs/ele-pos-rad"], fdm["fcs/rud-pos-rad"] = sticks(t)
        fdm["external_reactions/pull/magnitude"] = pull / LB
        if i % 50 == 0:
            out.append([t, fdm["velocities/vt-fps"] * FT, np.degrees(fdm["aero/alpha-rad"]), np.degrees(fdm["attitude/phi-rad"]), np.degrees(fdm["attitude/theta-rad"]), np.degrees((fdm["attitude/psi-rad"] + np.pi) % (2 * np.pi) - np.pi), fdm["position/h-sl-ft"] * FT - 10 * FT])
        fdm.run()
    return np.array(out)


def in_robosim(sticks):
    text = "\n".join(" ".join(f"{v:.6f}" for v in sticks(i * DT * 2)) for i in range(int(T / DT / 2)))
    out = subprocess.run([BUILD / "airframe_test", MODEL, "sticks", str(V), str(alpha0), str(pull), str(DT * 2)], input=text, capture_output=True, text=True).stdout.split("\n")
    return np.array([r.split() for r in out if r and r[0] in "0123456789"], float)[::25]


print(f"{mass:.2f} kg at {V:g} m/s: alpha {np.degrees(alpha0):.2f}, tail {np.degrees(trim):.1f} degrees, pulled with {pull:.2f} N")
worst = 0
null = os.open(os.devnull, os.O_WRONLY)
for name, sticks in CASES.items():
    keep = os.dup(1)
    os.dup2(null, 1)
    a = in_jsbsim(sticks)
    os.dup2(keep, 1)
    r = in_robosim(sticks)
    n = min(len(a), len(r))
    print(f"\n{name}\n{'t':>5} {'speed':>15} {'alpha':>15} {'bank':>15} {'nose':>15} {'heading':>17} {'height':>15}   (JSBSim, robosim)")
    for i in range(0, n, 10):
        print(f"{a[i, 0]:5.1f} " + " ".join(f"{a[i, k]:7.2f} {r[i, k]:7.2f}" for k in range(1, 7)))
    print("largest differences: " + ", ".join(f"{what} {np.abs(a[:n, k] - r[:n, k]).max():.2f}" for k, what in enumerate(("m/s", "deg alpha", "deg bank", "deg nose", "deg heading", "m"), 1)))

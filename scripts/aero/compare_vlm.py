#!/usr/bin/env python3
"""The Talon's derivatives after robosim beside those that AeroSandbox (MIT licence) finds for the same shape: a vortex lattice (P. Sharpe).
Needs: pip install aerosandbox. usage: compare_vlm.py [BUILD FOLDER]"""
import subprocess
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve()
sys.path.insert(0, str(HERE.parents[1] / "assets"))
import aerosandbox as asb  # noqa: E402
import talon_shape as s  # noqa: E402

ROOT = HERE.parents[2]
BUILD = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "build"
V, A = 14.0, .03


def robosim(states):
    out = subprocess.run([BUILD / "airframe_table", ROOT / "vehicles/robosim_talon/model.sdf"], input="\n".join(" ".join(map(str, q)) for q in states), capture_output=True, text=True).stdout.split("\n")
    rows = [np.array(r.split(), float) for r in out if r]
    return rows[0], np.array(rows[1:])


e = 1e-2
base = [V, A, 0, 0, 0, 0, 0, 0, 0, 0]
def with_(i, d):
    q = list(base)
    q[i] += d
    return q
facts, w = robosim([with_(i, d) for i in range(1, 6) for d in (-e, e)])
mass, cx, cz, *_, S, c, b = facts
q = .5 * 1.225 * V * V * S
def coefficients(r, alpha):
    return {"CL": (-r[2] * np.cos(alpha) + r[0] * np.sin(alpha)) / q, "CY": r[1] / q, "Cl": r[3] / q / b, "Cm": r[4] / q / c, "Cn": r[5] / q / b}
ours = {}
for i, (name, scale) in enumerate((("a", 1), ("b", 1), ("p", 2 * V / b), ("q", 2 * V / c), ("r", 2 * V / b))):
    lo, hi = (coefficients(w[2 * i + k], A + (0 if i else (-e, e)[k])) for k in (0, 1))
    for k in lo:
        ours[k + name] = (hi[k] - lo[k]) / (2 * e) * scale

foil = lambda t, m: asb.Airfoil(coordinates=s.airfoil((0, 1), t, m, n=40))
# AeroSandbox: x backwards, y right, z up
wing = asb.Wing(symmetric=True, xsecs=[asb.WingXSec([-r[1] / 1e3, r[0] / 1e3, r[2] / 1e3], chord=(r[1] - r[3]) / 1e3, twist=np.degrees(np.arctan2(r[2] - r[4], r[1] - r[3])), airfoil=foil(r[5], s.CAMBER)) for r in s.WING[[0, 2, 4, 6, 8, 10, 12, 14, 16]]])
tail = asb.Wing(symmetric=True, xsecs=[asb.WingXSec([-r[2] / 1e3, r[0] / 1e3, r[1] / 1e3], chord=(r[2] - r[3]) / 1e3, twist=np.degrees(s.TAIL_INCIDENCE), airfoil=foil(r[4], 0)) for r in s.TAIL[[0, 2, 4, 5]]])
centre = [-(s.WING[0, 1] - 75) / 1e3, 0, s.WING[0, 2] / 1e3 - .055]
plane = asb.Airplane(xyz_ref=centre, wings=[wing, tail], s_ref=S, c_ref=c, b_ref=b)
def vlm(alpha=A, beta=0., p=0., q=0., r=0.):
    o = asb.OperatingPoint(velocity=V, alpha=np.degrees(alpha), beta=np.degrees(beta), p=p, q=q, r=r)
    return asb.VortexLatticeMethod(plane, o, spanwise_resolution=8, chordwise_resolution=8).run()
theirs = {}
for name, scale, key in (("a", 1, "alpha"), ("b", 1, "beta"), ("p", 2 * V / b, "p"), ("q", 2 * V / c, "q"), ("r", 2 * V / b, "r")):
    lo, hi = (vlm(**{key: (A if key == "alpha" else 0) + d}) for d in (-e, e))
    for k in ("CL", "CY", "Cl", "Cm", "Cn"):
        theirs[k + name] = (float(np.squeeze(hi[k])) - float(np.squeeze(lo[k]))) / (2 * e) * scale
print(f"at {V:g} m/s and {np.degrees(A):.1f} degrees; per radian, rates by b/2V and c/2V. AeroSandbox has the wing and the tail only; robosim also the body, the keel and its measured profile")
print(f"{'':6}{'robosim':>10}{'lattice':>10}")
for k in ("CLa", "Cma", "CLq", "Cmq", "CYb", "Clb", "Cnb", "Clp", "Cnp", "Clr", "Cnr"):
    print(f"{k:6}{ours[k]:10.3f}{theirs[k]:10.3f}")
print(f"neutral point behind the centre: robosim {-ours['Cma'] / ours['CLa'] * 100:.1f} % of the chord, lattice {-theirs['Cma'] / theirs['CLa'] * 100:.1f} %")

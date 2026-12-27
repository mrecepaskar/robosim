#!/usr/bin/env python3
"""Compares real flights of an aeroplane with simulated ones by PX4's logs: power, glide, lift, roll, vibration.

usage: compare_planes.py [--no-power] REAL.ulg[,REAL.ulg...] [SIMULATED.ulg[,...]] [--json FILE]
  --no-power  the current of these real flights is not measured well
Every number comes from both in the same way. Speeds are calibrated airspeeds, so a real log needs a pitot tube.
Real logs: https://logs.px4.io (public ones are CC BY). What came of it: docs/talon.md, docs/realism.md."""
import argparse
import json
import sys
import warnings
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from plane_log import G, RATE, Flight, slope, smooth

SPEEDS = (13, 15, 17, 19, 21, 25)
warnings.filterwarnings("ignore", "All-NaN|Mean of empty|Degrees of freedom")


def windows(f, want, seconds):
    """Pieces of steady flight: speed, true speed, sinking of the energy (m/s), load factor, and where they are."""
    v = np.abs(f.airspeed)  # some have the two tubes of the pitot crossed
    true = v * np.sqrt(1.225 / f.density)
    energy = f.height + smooth(true, .6) ** 2 / (2 * G)
    n = 1 / np.cos(np.clip(np.abs(f.roll), 0, 1.2))
    middle = smooth(v, seconds)
    spread = np.sqrt(np.maximum(smooth(v ** 2, seconds) - middle ** 2, 0))
    ok = (smooth((want & f.flying).astype(float), seconds) > .999) & (spread < 1.5) & (np.sqrt(smooth(n ** 2, seconds)) < 1.5)
    i = np.flatnonzero(ok)[::int(RATE)]
    return middle[i], smooth(true, seconds)[i], -slope(energy, seconds)[i], np.sqrt(smooth(n ** 2, seconds))[i], i


def follow(x, w):
    """Behind a low pass of w rad/s."""
    k, out, y = 1 - np.exp(-w / RATE), np.empty(len(x)), x[0]
    for i, value in enumerate(x):
        y += k * (value - y)
        out[i] = y
    return out


def roll(f):
    """The roll rate as p' = a u V^2 - b V p + c V^2: how quickly it settles (b, per metre) and what the ailerons reach (a / b), with the delay that fits best.
    The autopilot moves the ailerons because the air rolled the plane, too, so that only what follows the pilot's wish counts: the roll angle asked for, or the
    stick itself where nothing stabilises (instrumental variables)."""
    v, w = np.clip(np.abs(smooth(f.airspeed, .4)), 6, 60), 8.0
    # Old logs have the ailerons ten times a second; all are read like that, or the newer ones would look quicker.
    seldom = lambda x: x if x is None else np.interp(f.t, f.t[::5], x[::5])
    wish, aileron = seldom(f.wish), seldom(f.aileron)
    if wish is None:
        return -1, 0, np.zeros(3)
    use = f.flying & (np.abs(f.roll) < 1.1) & f.wished
    if use.sum() < 30 * RATE:
        return -1, 0, np.zeros(3)
    late = lambda x, k: np.concatenate([np.full(k, x[0]), x[:len(x) - k]])
    p, damp, bias = follow(f.p, w), follow(v * f.p, w), follow(v ** 2, w)
    y = (w * (f.p - p))[use]
    z = np.stack([late(follow(wish * v ** 2, w), k) for k in range(0, 60, 5)] + [bias], 1)[use]
    q, _ = np.linalg.qr(z)
    seen = lambda x: q @ (q.T @ x)
    best, y = (-1, 0, np.zeros(3)), seen(y)
    for delay in range(0, 13):
        x = seen(np.stack([follow(late(aileron, delay) * v ** 2, w), -damp, bias], 1)[use])
        c, *_ = np.linalg.lstsq(x, y, rcond=None)
        fit = 1 - (y - x @ c).var() / y.var()
        if c[1] > 0 and fit > best[0]:
            best = (fit, delay / RATE, c)
    return best


def measure(path):
    f, out = Flight(path), {}
    out["minutes in the air"] = f.flying.sum() / RATE / 60
    if f.airspeed is None or f.flying.sum() < 20 * RATE:
        return out
    power = f.volts * f.amperes
    v, true, sink, n, i = windows(f, f.throttle > .05, 3.0)
    level = (np.abs(sink) < .6) & (n < 1.2)
    for s in SPEEDS:
        k = level & (np.abs(v - s) < 1)
        if k.sum() >= 5:
            out[f"power in level flight at {s} m/s (W)"] = np.median(smooth(power, 3)[i][k])
            if f.rpm is not None:
                out[f"motor at {s} m/s (1/min)"] = np.median(smooth(f.rpm, 3)[i][k])
    # The nose comes down as the speed rises: lift by the angle. What the autopilot is mounted at falls out.
    k = np.abs(sink) < 1.5
    if k.sum() > 30 and np.ptp(np.percentile(v[k], [5, 95])) > 3:
        angle = smooth(f.pitch, 3)[i][k] - np.arcsin(np.clip(smooth(f.climb, 3)[i][k] / true[k], -.5, .5))
        x = np.stack([n[k] / v[k] ** 2, np.ones(k.sum())], 1)
        out["angle of attack at 13 m/s above that at 20 m/s (deg)"] = np.degrees(robust(x, angle)[0]) * (1 / 13 ** 2 - 1 / 20 ** 2)
    v, true, sink, n, i = windows(f, f.throttle < .02, 4.0)
    for s in SPEEDS:
        k = (np.abs(v - s) < 1) & (n < 1.3)
        if k.sum() >= 5:
            out[f"sinks with the motor off at {s} m/s (m/s)"] = np.median(sink[k])
    fit, delay, c = roll(f)
    if fit > .25:
        out["roll settles at 17 m/s within (ms)"] = 1000 / (c[1] * 17)
        out["the servos and the autopilot take (ms)"] = 1000 * delay
        out["full aileron at 17 m/s (deg/s)"] = np.degrees(abs(c[0]) / c[1] * 17)
    imu = f.topic("sensor_combined")
    t = imu["timestamp"] * 1e-6
    use = np.interp(t[1:], f.t, (f.flying & (f.throttle > .2)).astype(float)) > .99
    rate = 1 / np.median(np.diff(t))
    if use.sum() > 1000 and rate > 90:
        a = np.stack([imu[f"accelerometer_m_s2[{k}]"] for k in range(3)], 1)
        fast = np.diff(a, axis=0) / np.sqrt(2)
        out["accelerometer noise, along and across (m/s²)"], out["accelerometer noise, up (m/s²)"] = fast[use][:, :2].std(), fast[use][:, 2].std()
    return out


def robust(x, y):
    w = np.ones(len(y))
    for _ in range(15):
        c, *_ = np.linalg.lstsq(x * w[:, None], y * w, rcond=None)
        r = np.abs(y - x @ c)
        w = 1 / np.sqrt(1 + (r / (1.5 * np.median(r) + 1e-9)) ** 2)
    return c


def table(paths, pool):
    rows = {}
    for path, m in zip(paths, pool.map(measure, paths)):
        for key, value in m.items():
            if np.isfinite(value):
                rows.setdefault(key, []).append(float(value))
    return rows


if __name__ == "__main__":
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--no-power", action="store_true")
    a.add_argument("--json")
    a.add_argument("logs", nargs="+")
    a = a.parse_args()
    with ProcessPoolExecutor(3) as pool:
        sides = [table(x.split(","), pool) for x in a.logs]
    if a.no_power:
        sides[0] = {k: v for k, v in sides[0].items() if not k.startswith("power")}
    if a.json:
        json.dump(sides, open(a.json, "w"), indent=1)
    print("| | Real: middle | from, to | flights |" + (" robosim | |" if len(sides) > 1 else ""))
    print("|---|---|---|---|" + ("---|---|" if len(sides) > 1 else ""))
    for key in sorted(set().union(*sides), key=lambda k: (k.split(" at ")[0], [int(w) for w in k.split() if w.isdigit()])):
        real = sides[0].get(key, [])
        line = f"| {key} | {np.median(real):.3g} | {min(real):.3g} to {max(real):.3g} | {len(real)} |" if real else f"| {key} | | | |"
        if len(sides) > 1:
            own = sides[1].get(key, [])
            line += f" {np.median(own):.3g} |" if own else " |"
            line += " outside |" if own and real and not min(real) <= np.median(own) <= max(real) else " |"
        print(line)

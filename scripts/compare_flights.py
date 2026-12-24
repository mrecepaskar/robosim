#!/usr/bin/env python3
"""Compares real flights with simulated ones by PX4's logs: noise of the sensors, and how the vehicle follows.
usage: compare_flights.py REAL.ulg[,REAL.ulg...] SIMULATED.ulg[,...]
Real logs: https://logs.px4.io (public ones are CC BY). See docs/realism.md."""
import sys

import numpy as np
from pyulog import ULog


def topic(log, name):
    found = [d.data for d in log.data_list if d.name == name]
    return max(found, key=lambda d: len(d["timestamp"])) if found else None


def at(t, d, *names):
    """Columns of a topic at the times t."""
    return np.stack([np.interp(t, d["timestamp"] * 1e-6, d[n]) for n in names], 1)


def tilt(q):
    """Roll and pitch in degrees."""
    w, x, y, z = q.T
    return np.degrees(np.stack([np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)), np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))], 1))


def lag(wanted, got, dt, limit=1.0):
    """The delay with which `got` follows, in ms, and how much of its size is reached."""
    wanted, got = wanted - wanted.mean(), got - got.mean()
    if wanted.std() < 1e-6:
        return np.nan, np.nan
    n = int(limit / dt)
    fits = [np.corrcoef(wanted[:len(wanted) - k], got[k:])[0, 1] for k in range(n)]
    k = int(np.argmax(fits))
    return k * dt * 1000, np.polyfit(wanted[:len(wanted) - k], got[k:], 1)[0]


def measure(path):
    log = ULog(path)
    out, local = {}, topic(log, "vehicle_local_position")
    t = local["timestamp"] * 1e-6
    speed, height = np.hypot(local["vx"], local["vy"]), -(local["z"] - np.median(local["z"][:20]))
    grid = np.arange(t[0], t[-1], 0.02)
    flying, v = np.interp(grid, t, height) > 1.8, np.interp(grid, t, speed)
    climb = np.abs(np.interp(grid, t, local["vz"]))
    if flying.sum() < 1000:
        raise ValueError("hardly any flight")
    first, last = grid[flying][0], grid[flying][-1]
    calm = lambda s: np.interp(s, grid, (flying & (v < 0.6) & (climb < 0.3)).astype(float)) > 0.99

    imu = topic(log, "sensor_combined")
    s = imu["timestamp"] * 1e-6
    for key, names, unit in (("accelerometer", "accelerometer_m_s2", 1), ("gyroscope", "gyro_rad", 57.2958)):
        x = np.stack([imu[f"{names}[{i}]"] for i in range(3)], 1) * unit
        fast = np.diff(x, axis=0) / np.sqrt(2)  # the part that changes from sample to sample
        use = calm(s[1:])
        if use.sum() > 300:
            out[f"{key} noise in hover, x y"], out[f"{key} noise in hover, z"] = fast[use][:, :2].std(), fast[use][:, 2].std()
    air = topic(log, "vehicle_air_data")
    if air is not None:
        use = calm(air["timestamp"][1:] * 1e-6)
        if use.sum() > 50:
            out["barometer noise in hover (m)"] = np.diff(air["baro_alt_meter"])[use].std() / np.sqrt(2)
    gnss = topic(log, "vehicle_gps_position")
    if gnss is not None:
        g = gnss["timestamp"] * 1e-6
        use = (g > first) & (g < last)
        out["GNSS speed against the estimate (m/s)"] = (np.stack([gnss["vel_n_m_s"], gnss["vel_e_m_s"]], 1) - at(g, local, "vx", "vy"))[use].std()

    attitude, wanted = topic(log, "vehicle_attitude"), topic(log, "vehicle_attitude_setpoint")
    got = tilt(at(grid, attitude, *(f"q[{i}]" for i in range(4))))[flying]
    asked = tilt(at(grid, wanted, *(f"q_d[{i}]" for i in range(4))))[flying]
    results = [lag(asked[:, k], got[:, k], 0.02) for k in (0, 1) if asked[:, k].std() > 0.5]
    if results:
        out["tilt follows after (ms)"], out["and reaches of it"] = np.mean(results, 0)
        out["tilt error (deg)"] = (got - asked).std()
    rates, ask = topic(log, "vehicle_angular_velocity"), topic(log, "vehicle_rates_setpoint")
    r = np.degrees(at(grid, rates, "xyz[0]", "xyz[1]"))[flying]
    out["rate error (deg/s)"] = (r - np.degrees(at(grid, ask, "roll", "pitch"))[flying]).std()
    thrust = topic(log, "vehicle_thrust_setpoint")
    level = flying & (v < 0.6) & (climb < 0.2)
    if level.sum() > 200:
        out["thrust in hover"] = -at(grid[level], thrust, "xyz[2]").mean()
        out["tilt in hover (deg)"] = np.hypot(*tilt(at(grid[level], attitude, *(f"q[{i}]" for i in range(4)))).T).mean()
        out["torque in hover, roll pitch"] = at(grid[level], topic(log, "vehicle_torque_setpoint"), "xyz[0]", "xyz[1]").std()
    path = topic(log, "trajectory_setpoint")
    p = at(grid, path, "position[0]", "position[1]") - at(grid, local, "x", "y")
    fast = flying & (v > 1.5) & np.isfinite(p).all(1)
    if fast.sum() > 300:
        out["behind the planned place in flight (m)"] = np.hypot(*p[fast].T).mean()
    forward = flying & (v > 2.5) & (v < 5.5)
    if forward.sum() > 300:
        out["tilt at 2.5 to 5.5 m/s (deg)"] = np.hypot(*tilt(at(grid[forward], attitude, *(f"q[{i}]" for i in range(4)))).T).mean()
    return out


sets = []
for group in sys.argv[1:3]:
    rows = []
    for file in group.split(","):
        try:
            rows.append(measure(file))
            print(file.rsplit("/",1)[-1], len(rows[-1]), file=sys.stderr)
        except Exception as e:
            print(f"left out {file.rsplit('/', 1)[-1]}: {type(e).__name__} {e}", file=sys.stderr)
    sets.append(rows)
names = list(dict.fromkeys(n for rows in sets for r in rows for n in r))
print(f"{'':42}{'real: middle':>13}{'lowest':>9}{'highest':>9}{'n':>4}{'simulated':>12}{'n':>4}")
for n in names:
    real, sim = (np.array([r[n] for r in rows if n in r and np.isfinite(r[n])]) for rows in sets)
    if len(real) and len(sim):
        inside = real.min() <= np.median(sim) <= real.max()
        print(f"{n:42}{np.median(real):13.4f}{real.min():9.4f}{real.max():9.4f}{len(real):4d}{np.median(sim):12.4f}{len(sim):4d}  {'' if inside else 'outside'}")

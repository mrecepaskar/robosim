#!/usr/bin/env python3
"""Flies a PX4 x500 on a round through worlds/industrial_yard.sdf, over MAVLink in
offboard mode, and lands it. Then compares the true path with the planned one.
usage: fly_tour.py PX4_INSTANCE MODEL POSES.jsonl"""
import json
import math
import sys
import time

import numpy as np
from pymavlink import mavutil
from scipy.interpolate import CubicSpline

SPEED = 3.0  # m/s
POINTS = np.array([  # east, north, up
    (0, 0, 2.5), (3, 6, 2.0), (0.5, 12.5, 2.2), (0.5, 17.5, 3.4), (6, 19, 5.2), (12, 18, 7.4), (18, 14, 8.2),
    (21.5, 7.5, 6.8), (18, 1, 4.4), (9, -4, 2.6), (0, -7, 2.0), (-8, -4, 2.4), (-9, 4, 2.6), (-4, 5, 2.5), (0, 0, 2.5)], float)

length = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(POINTS, axis=0), axis=1))])
path = CubicSpline(length, POINTS)
total = length[-1]

instance, model, poses = int(sys.argv[1]), sys.argv[2], sys.argv[3]
link = mavutil.mavlink_connection(f"udpin:127.0.0.1:{14540 + instance}", source_system=245)
if not link.wait_heartbeat(timeout=20):
    sys.exit("tour: FAIL, no heartbeat")
mav = mavutil.mavlink


def command(what, *values):
    link.mav.command_long_send(link.target_system, 1, what, 0, *(list(values) + [0] * (7 - len(values))))


def steer(p, v, a, yaw):
    """Position with its velocity and acceleration, east-north-up; yaw counter-clockwise from east.
    Without the acceleration PX4 cuts every bend, by 1.2 m at 3 m/s here."""
    link.mav.set_position_target_local_ned_send(0, link.target_system, 1, mav.MAV_FRAME_LOCAL_NED, 0b100000000000,
                                                p[1], p[0], -p[2], v[1], v[0], -v[2], a[1], a[0], -a[2], math.pi / 2 - yaw, 0)


STILL = (0, 0, 0)


def ease(x):
    return x * x * (3 - 2 * x)


def hold(seconds, target):
    """target(time) gives position, velocity, acceleration and yaw. Sent at 50 Hz."""
    start = time.monotonic()
    while (t := time.monotonic() - start) < seconds:
        steer(*target(t))
        while link.recv_match(blocking=False):
            pass
        time.sleep(0.02)


first = path(0, 1)
yaw0 = math.atan2(first[1], first[0])
hold(1.5, lambda t: ((0, 0, 0), STILL, STILL, yaw0))
command(mav.MAV_CMD_DO_SET_MODE, 1, 6)  # custom mode, offboard
command(mav.MAV_CMD_COMPONENT_ARM_DISARM, 1)
hold(1.5, lambda t: ((0, 0, 0), STILL, STILL, yaw0))
hold(5, lambda t: ((0, 0, 2.5 * ease(min(t / 3.5, 1))), STILL, STILL, yaw0))

RAMP = 2.0  # seconds to reach the speed and to lose it
flight = total / SPEED + RAMP


def along(t):
    if t < RAMP:
        s, v, a = SPEED * t * t / (2 * RAMP), SPEED * t / RAMP, SPEED / RAMP
    elif t < flight - RAMP:
        s, v, a = SPEED * (t - RAMP / 2), SPEED, 0
    else:
        left = max(flight - t, 0)
        s, v, a = total - SPEED * left * left / (2 * RAMP), SPEED * left / RAMP, -SPEED / RAMP
    d = path(s, 1)
    ahead = path(min(s + 1.0, total), 1)
    return path(s), d * v, path(s, 2) * v * v + d * a, math.atan2(ahead[1], ahead[0])


hold(flight, along)
end = along(flight)
hold(2, lambda t: (end[0], STILL, STILL, end[3]))
command(mav.MAV_CMD_NAV_LAND)
landed, stop = False, time.monotonic() + 20
while not landed and time.monotonic() < stop:
    beat = link.recv_match(type="HEARTBEAT", blocking=True, timeout=2)
    landed = bool(beat and beat.get_srcSystem() == link.target_system and beat.autopilot == mav.MAV_AUTOPILOT_PX4
                  and not beat.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
time.sleep(0.5)

true = []
for line in open(poses):
    try:
        message = json.loads(line)
    except ValueError:
        continue  # the last line may be cut
    for pose in message.get("pose", []):
        if pose.get("name") == model:
            q = pose.get("position", {})
            true.append([q.get(k, 0.0) for k in "xyz"])
true = np.array(true)
true = true - [*true[0][:2], 0]
plan = path(np.linspace(0, total, 3000))
moving = true[true[:, 2] > 1.8]
off = np.array([np.linalg.norm(plan - p, axis=1).min() for p in moving])
# How much of the plan was really visited.
seen = np.mean([np.linalg.norm(moving - p, axis=1).min() < 1.5 for p in plan[::50]]) if len(moving) else 0
home = np.linalg.norm(true[-1][:2])
ok = landed and seen > 0.98 and off.max() < 1.2 and home < 1.5
print(f"tour: {'PASS' if ok else 'FAIL'} length={total:.0f}m visited={100 * seen:.0f}% off_path_max={off.max() if len(off) else -1:.2f}m "
      f"end={home:.2f}m from the start, landed={landed}")
sys.exit(0 if ok else 1)

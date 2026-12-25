#!/usr/bin/env python3
"""Flies a PX4 aeroplane: a mission with a runway take-off, a circuit and a runway landing.
Then checks the true path. The runway lies along the nose of the plane at the start.
usage: fly_plane.py PX4_INSTANCE MODEL POSES.jsonl
CIRCUIT="ahead,left,height ..." (metres) replaces the points of the circuit, LANDING="ahead,left,height ..."
the approach points and, last, the place to touch down (height above the start)."""
import json
import math
import os
import sys
import time

import numpy as np
os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil


def points(name, default):
    return np.array([[float(v) for v in p.split(",")] for p in os.environ.get(name, default).split()])


CIRCUIT = points("CIRCUIT", "260,0,30 420,120,45 260,260,50 0,260,50 -260,260,45 -430,130,38")
LANDING = points("LANDING", "-300,0,30 0,0,0")
instance, model, poses = int(sys.argv[1]), sys.argv[2], sys.argv[3]
mav = mavutil.mavlink


def read_track():
    """Rows of time, x, y, z, qw, qx, qy, qz."""
    rows = []
    for line in open(poses):
        try:
            message = json.loads(line)
        except ValueError:
            continue  # the last line may be cut
        stamp = message["header"]["stamp"]
        for pose in message.get("pose", []):
            if pose.get("name") == model:
                p, q = pose.get("position", {}), pose.get("orientation", {})
                rows.append([int(stamp.get("sec", 0)) + int(stamp.get("nsec", 0)) * 1e-9, *(p.get(k, 0.0) for k in "xyz"),
                             *(q.get(k, 0.0) for k in "wxyz")])
    return np.array(rows)


def heading(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


start = read_track()[-1]
yaw = heading(start[4:])
ahead, left = np.array([math.cos(yaw), math.sin(yaw)]), np.array([-math.sin(yaw), math.cos(yaw)])

link = mavutil.mavlink_connection(f"udpin:127.0.0.1:{14540 + instance}", source_system=245)
if not link.wait_heartbeat(timeout=20):
    sys.exit("plane: FAIL, no heartbeat")


def command(what, *values):
    """Sends a command and waits for the answer."""
    for _ in range(5):
        link.mav.command_long_send(link.target_system, 1, what, 0, *(list(values) + [0] * (7 - len(values))))
        answer = link.recv_match(type="COMMAND_ACK", condition=f"COMMAND_ACK.command=={what}", blocking=True, timeout=2)
        if answer:
            return answer.result
    return -1


command(mav.MAV_CMD_REQUEST_MESSAGE, mav.MAVLINK_MSG_ID_HOME_POSITION)
home = link.recv_match(type="HOME_POSITION", blocking=True, timeout=10)
if not home:
    sys.exit("plane: FAIL, no home position")
lat0, lon0 = home.latitude * 1e-7, home.longitude * 1e-7
east_radius = 6378137 * math.cos(math.radians(lat0)) / math.sqrt(1 - 0.00669438 * math.sin(math.radians(lat0)) ** 2)
north_radius = 6378137 * (1 - 0.00669438) / (1 - 0.00669438 * math.sin(math.radians(lat0)) ** 2) ** 1.5


def item(seq, what, point=None, p1=0.0, p2=0.0, p3=0.0, p4=float("nan")):
    x = y = z = 0
    if point is not None:
        east, north = point[0] * ahead + point[1] * left
        x = int(1e7 * (lat0 + math.degrees(north / north_radius)))
        y = int(1e7 * (lon0 + math.degrees(east / east_radius)))
        z = float(point[2])
    return mav.MAVLink_mission_item_int_message(link.target_system, 1, seq,
                                                mav.MAV_FRAME_MISSION if point is None else mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, what,
                                                0, 1, p1, p2, p3, p4, x, y, z, mav.MAV_MISSION_TYPE_MISSION)


items = [item(0, mav.MAV_CMD_NAV_TAKEOFF, CIRCUIT[0])]
for p in CIRCUIT[1:]:
    items.append(item(len(items), mav.MAV_CMD_NAV_WAYPOINT, p))
items.append(item(len(items), mav.MAV_CMD_DO_LAND_START, p4=0.0))
for p in LANDING[:-1]:
    items.append(item(len(items), mav.MAV_CMD_NAV_WAYPOINT, p))
items.append(item(len(items), mav.MAV_CMD_NAV_LAND, LANDING[-1]))

link.mav.mission_count_send(link.target_system, 1, len(items), mav.MAV_MISSION_TYPE_MISSION)
while True:
    ask = link.recv_match(type=["MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"], blocking=True, timeout=10)
    if not ask:
        sys.exit("plane: FAIL, PX4 did not take the mission")
    if ask.get_type() == "MISSION_ACK":
        if ask.type != mav.MAV_MISSION_ACCEPTED:
            sys.exit(f"plane: FAIL, mission refused ({ask.type})")
        break
    link.mav.send(items[ask.seq])
time.sleep(1)
if command(mav.MAV_CMD_DO_SET_MODE, 1, 4, 4) != 0:  # auto, mission
    sys.exit("plane: FAIL, PX4 refused the mission mode")
if command(mav.MAV_CMD_COMPONENT_ARM_DISARM, 1) != 0:
    sys.exit("plane: FAIL, PX4 refused to arm")

stop, landed, flown, speeds, seen, was_armed = time.monotonic() + 240, False, -1, [], set(), False
while not landed and time.monotonic() < stop:
    m = link.recv_match(blocking=True, timeout=2)
    if not m or m.get_srcSystem() != link.target_system:
        continue
    kind = m.get_type()
    if kind == "HEARTBEAT" and m.autopilot == mav.MAV_AUTOPILOT_PX4:
        armed = bool(m.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
        was_armed |= armed
        landed = was_armed and not armed
    elif kind == "MISSION_CURRENT" and m.seq != flown:
        flown = m.seq
        seen.add(flown)
    elif kind == "VFR_HUD":
        speeds.append((m.airspeed, m.throttle))
    elif kind == "STATUSTEXT":
        print("  px4:", m.text)
time.sleep(1)

t = read_track()
rel = np.stack([(t[:, 1:3] - start[1:3]) @ ahead, (t[:, 1:3] - start[1:3]) @ left, t[:, 3] - start[3]], 1)
step = np.maximum(np.gradient(t[:, 0]), 1e-3)
speed = np.gradient(rel, axis=0) / step[:, None]
w, x, y, z = t[:, 4:].T
bank = np.degrees(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
flying = rel[:, 2] > 5
miss = [np.linalg.norm(rel[:, :2] - p[:2], axis=1).min() for p in CIRCUIT[1:]]
last = np.nonzero(rel[:, 2] > LANDING[-1][2] + 0.4)[0]
touch = min(last[-1] + 1, len(rel) - 1) if len(last) else 0
sink = -speed[max(touch - 8, 0):touch + 1, 2].min() if touch else 0
end = rel[-1] - LANDING[-1]
upright = abs(bank[-1]) < 20
# It touches down on the middle line. PX4 then only stops it from turning, without holding a direction, so that it may roll a few metres
# aside; the runway is 24 m wide.
ok = landed and abs(rel[touch][1] - LANDING[-1][1]) < 2 and flying.any() and max(miss) < 40 and abs(end[1]) < 11 and abs(end[2]) < 0.5 and upright and rel[flying, 2].max() < CIRCUIT[:, 2].max() + 12
print(f"plane: {'PASS' if ok else 'FAIL'} landed={landed} highest={rel[:, 2].max():.1f}m points_missed_by_at_most={max(miss):.1f}m "
      f"ground_speed={np.linalg.norm(speed[flying, :2], axis=1).mean() if flying.any() else 0:.1f}m/s "
      f"bank_max={np.abs(bank[flying]).max() if flying.any() else 0:.0f}deg touch_down={rel[touch][0]:.0f}m,{rel[touch][1]:+.1f}m sink={sink:.1f}m/s "
      f"stopped_at={rel[-1][0]:.0f}m,{rel[-1][1]:+.1f}m bank_at_end={bank[-1]:.0f}deg items={sorted(seen)}")
np.savetxt(os.path.join(os.path.dirname(poses), "track.csv"), np.column_stack([t[:, 0], rel, bank]), "%.3f", ",", header="t,ahead,left,up,bank")
sys.exit(0 if ok else 1)

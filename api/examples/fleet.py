"""Flies every multicopter of a scenario through its points, all at once: how a program of your own meets several vehicles.

    robosim test fleet.toml                      starts this program itself, in each wind, and judges the flights
    robosim show fleet.toml --ready              or: the vehicles wait in the window, and you start it by hand:
    python3 fleet.py

Where the vehicles listen stands in a file that robosim writes: its name is in ROBOSIM_VEHICLES, after `show --ready` it is
~/.local/state/robosim/vehicles.json. Needs pymavlink (pip install pymavlink); MAVSDK and ROS 2 find the same vehicles there."""
import json
import math
import os
import sys
import threading
import time

from pymavlink import mavutil

M = mavutil.mavlink


def fly(vehicle):
    link = mavutil.mavlink_connection(vehicle["mavlink"], source_system=250)
    link.wait_heartbeat(timeout=20)

    def beat():  # PX4 wants to hear that somebody is there
        while True:
            link.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            time.sleep(1)

    def order(command, *p, whole=None):
        for _ in range(20):  # until it is done, or PX4 is not ready yet
            if whole:
                link.mav.command_int_send(vehicle["system"], 1, M.MAV_FRAME_GLOBAL, command, 0, 0, *p, *whole)
            else:
                link.mav.command_long_send(vehicle["system"], 1, command, 0, *p, *[0] * (7 - len(p)))
            answer = link.recv_match(type="COMMAND_ACK", condition=f"COMMAND_ACK.command=={command}", blocking=True, timeout=2)
            if answer and answer.result == M.MAV_RESULT_ACCEPTED:
                return
            time.sleep(0.5)
        raise SystemExit(f"{vehicle['name']} does not accept command {command}")

    def place():
        """Metres east, north and up from where it started, as the points are."""
        g = link.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=5)
        return (g.lon - home.lon) / 1e7 * 111319.5 * math.cos(math.radians(home.lat / 1e7)), (g.lat - home.lat) / 1e7 * 111319.5, (g.alt - home.alt) / 1e3

    threading.Thread(target=beat, daemon=True).start()
    home = link.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=20)
    start = vehicle["at"]
    points = [[p[i] - start[i] for i in range(3)] for p in vehicle["points"]]
    order(M.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, math.nan, math.nan, math.nan, home.alt / 1e3 + points[0][2])
    order(M.MAV_CMD_COMPONENT_ARM_DISARM, 1)
    while place()[2] < points[0][2] - 1:
        pass
    for x, y, z in points:
        order(M.MAV_CMD_DO_REPOSITION, -1, 1, 0, math.nan, whole=(int(home.lat + y / 111319.5 * 1e7), int(home.lon + x / 111319.5 / math.cos(math.radians(home.lat / 1e7)) * 1e7), home.alt / 1e3 + z))
        while math.dist(place(), (x, y, z)) > 1:
            pass
        print(f"{vehicle['name']} is at {x:.0f}, {y:.0f}, {z:.0f}")
    order(M.MAV_CMD_NAV_LAND, 0, 0, 0, math.nan, math.nan, math.nan, 0)
    while link.recv_match(type="EXTENDED_SYS_STATE", blocking=True, timeout=5).landed_state != M.MAV_LANDED_STATE_ON_GROUND:
        pass
    print(f"{vehicle['name']} has landed")


with open(os.environ.get("ROBOSIM_VEHICLES", os.path.expanduser("~/.local/state/robosim/vehicles.json"))) as f:
    vehicles = json.load(f)
fine = set()
threads = [threading.Thread(target=lambda v=v: (fly(v), fine.add(v["name"]))) for v in vehicles]
for t in threads:
    t.start()
for t in threads:
    t.join()
sys.exit(len(fine) < len(vehicles))

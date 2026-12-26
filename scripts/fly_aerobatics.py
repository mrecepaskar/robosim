#!/usr/bin/env python3
"""Flies the Talon by its servos and its motor alone, without PX4: take-off, full speed, a loop, rolls, a stall and the
recovery, a tight turn, landing. What it does along the way is what the air makes of it. Prints when each part begins.
usage: fly_aerobatics.py [--record FOLDER] [--log FILE.csv] [--world FILE]"""
import argparse
import math
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT + "/api")
os.environ.setdefault("GZ_IP", "127.0.0.1")
os.environ.setdefault("GZ_PARTITION", f"robosim_aerobatics_{os.getpid()}")

from gz.msgs10.actuators_pb2 import Actuators  # noqa: E402
from gz.msgs10.double_pb2 import Double  # noqa: E402
from gz.msgs10.param_pb2 import Param  # noqa: E402
from gz.transport13 import Node  # noqa: E402

import robosim  # noqa: E402

DEG = math.pi / 180


def matrix(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def wrapped(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Pilot:
    def __init__(self, world, log):
        self.world, self.log = world, log
        self.node, self.air, self.sum, self.throttle, self.shown = Node(), {}, 0.0, 0.0, -1
        self.plane = world.spawn(ROOT + "/vehicles/robosim_talon/model.sdf", "robosim_talon", (0, 0, 0.35))
        self.motor = self.node.advertise("/robosim_talon/command/motor_speed", Actuators)
        self.servos = [self.node.advertise(f"/model/robosim_talon/servo_{i}", Double) for i in range(4)]
        self.node.subscribe(Param, "/model/robosim_talon/aircraft", lambda m: self.air.update({k: v.double_value for k, v in m.params.items()}))
        self.look()

    def look(self):
        self.at = np.array(self.plane.position)
        self.way = matrix(self.plane.rotation)
        v, w = self.plane.velocity
        self.v, self.rate = np.array(v), self.way.T @ np.array(w)  # the rates in the frame of the plane
        self.speed = float(np.linalg.norm(self.v))
        ahead = self.way[:, 0]
        self.nose = math.asin(max(-1, min(1, ahead[2])))
        self.bank = math.atan2(self.way[2, 1], self.way[2, 2])
        self.course = math.atan2(self.v[1], self.v[0]) if self.speed > 3 else math.atan2(ahead[1], ahead[0])

    def step(self, roll, pitch, yaw):
        """Sticks in rad of the edges: roll right, pitch up, yaw right."""
        def keep(a):
            return max(-0.49, min(0.49, a))
        for servo, a in zip(self.servos, (keep(-roll), keep(roll), keep(pitch + yaw), keep(pitch - yaw))):
            servo.publish(Double(data=a))
        self.motor.publish(Actuators(velocity=[1000 * max(0.0, min(1.0, self.throttle))]))
        self.world.step()
        self.look()
        t = self.world.time
        if self.log and t >= self.shown + 1 / 60:
            self.shown = t
            a = self.air
            self.log.write(",".join(f"{x:.4g}" if i else f"{x:.3f}" for i, x in enumerate((
                t, *self.at, self.speed, self.nose / DEG, self.bank / DEG, a.get("angle_of_attack", 0) / DEG, a.get("load_factor", 0), a.get("thrust", 0),
                a.get("rpm", 0), a.get("current", 0), a.get("stalled", 0), self.throttle, a.get("airspeed", 0)))) + "\n")

    def gain(self):
        return (14 / max(8.0, min(45.0, self.speed))) ** 2

    def hold(self, bank, nose):
        """A bank and a pitch angle, as an autopilot does."""
        off, slip = wrapped(bank - self.bank), math.asin(max(-1, min(1, float(self.way[:, 1] @ self.v) / max(self.speed, 1))))
        self.sum = max(-0.6, min(0.6, self.sum + (nose - self.nose) * self.world.dt))
        g = self.gain()
        self.step(g * (0.5 * off - 0.12 * self.rate[0]), g * (nose - self.nose + 0.8 * self.sum + 0.2 * self.rate[1]) + 0.1 * abs(math.sin(self.bank)) * g,
                  g * (-0.2 * slip + 0.08 * self.rate[2]))

    def along(self, y, way, nose, steepest=45 * DEG):
        """Along the runway at this y, towards +x (way 1) or -x (way -1)."""
        wanted = math.atan2(max(-1, min(1, (y - self.at[1]) / 45)), way)
        self.hold(max(-steepest, min(steepest, -1.6 * wrapped(wanted - self.course))), nose)

    def climb(self, height, speed=None):
        """The pitch angle that brings it to a height, and the throttle for a speed."""
        if speed is not None:
            self.throttle = max(0.0, min(1.0, 0.45 + 0.12 * (speed - self.speed) + 0.02 * (height - self.at[2])))
        sink = max(-3.0, min(4.0, 0.4 * (height - self.at[2])))
        return max(-20 * DEG, min(22 * DEG, (sink - self.v[2]) * 0.06 + sink / max(self.speed, 8) + 2 * DEG))

    def pull(self, turning, plane):
        """Turns the nose up at this rate, with the wings square to `plane`, the direction to the left of a loop."""
        off = np.cross(self.way[:, 1], plane)
        g = self.gain()
        self.sum = max(-0.3, min(0.3, self.sum + (turning + self.rate[1]) * self.world.dt))
        self.step(g * (0.8 * float(off @ self.way[:, 0]) - 0.12 * self.rate[0]), g * (0.16 * turning + 0.25 * (turning + self.rate[1]) + 0.8 * self.sum),
                  g * (-0.4 * float(off @ self.way[:, 2]) + 0.08 * self.rate[2]))


def fly(world, log, stands=3):
    p = Pilot(world, log)
    dt, parts = world.dt, []

    def part(name):
        parts.append((world.time, name))
        print(f"{world.time:7.2f} s  {name:22s} x {p.at[0]:6.0f} y {p.at[1]:5.0f} height {p.at[2]:5.1f}  {p.speed:4.1f} m/s", flush=True)

    def until(done, act, longest):
        end = world.time + longest
        while not done():
            act()
            if world.time > end:
                raise SystemExit(f"FAIL: '{parts[-1][1]}' took too long; x {p.at[0]:.0f} y {p.at[1]:.0f} height {p.at[2]:.1f}, {p.speed:.1f} m/s, bank {p.bank / DEG:.0f}, nose {p.nose / DEG:.0f}")

    def wait(seconds, act):
        end = world.time + seconds
        until(lambda: world.time >= end, act, seconds + 1)

    part("stands")
    p.throttle = 0
    wait(stands, lambda: p.step(0, 0, 0))
    part("take-off")

    def run():
        p.throttle = min(1.0, p.throttle + dt / 1.5)
        off = wrapped(math.atan2(p.way[1, 0], p.way[0, 0]) + 0.03 * p.at[1])
        p.step(-0.3 * p.bank, max(-0.1, min(0.3, 1.6 * (8 * DEG - p.nose) + 0.25 * p.rate[1])) if p.speed > 11 else 0, max(-0.3, min(0.3, 1.2 * off + 0.2 * p.rate[2])))
    until(lambda: p.at[2] > 0.8 or p.speed > 16, run, 20)
    until(lambda: p.at[2] > 25, lambda: p.along(0, 1, min(14, 8 + 3 * p.at[2]) * DEG, 20 * DEG), 20)

    def cruise(y, way, height, speed):
        return lambda: p.along(y, way, p.climb(height, speed))
    # Round to the west, then low and fast past the camera.
    until(lambda: p.at[0] > 260, cruise(0, 1, 45, 18), 30)
    part("turns")
    until(lambda: p.at[0] < -330, cruise(110, -1, 45, 20), 60)
    until(lambda: p.at[0] > -260 and abs(p.at[1]) < 25 and p.v[0] > 0, cruise(0, 1, 40, 20), 40)
    part("full speed")

    def fast():
        nose = p.climb(7)
        p.throttle = 1
        p.along(0, 1, nose)
    until(lambda: p.at[0] > 640, fast, 60)
    fastest = p.speed
    part("pulls up")
    until(lambda: p.at[2] > 52, lambda: p.along(0, 1, 40 * DEG), 15)
    until(lambda: p.at[0] < -230, cruise(110, -1, 60, 20), 70)
    until(lambda: p.at[0] > -150 and abs(p.at[1]) < 10 and p.v[0] > 0, cruise(0, 1, 45, 20), 40)
    p.throttle = 1
    until(lambda: p.at[0] > 0, lambda: p.along(0, 1, p.climb(22)), 20)

    part("loop")
    left, turned, low, high = np.array([0.0, 1.0, 0.0]), 0.0, p.at[2], 0.0
    p.sum = 0
    while turned < 355 * DEG:
        p.throttle = 1.0 if turned < 200 * DEG else 0.25
        # As a pilot does: hard at the bottom, softer over the top.
        p.pull((2.1 + 0.5 * math.cos(turned)) * min(1.0, max(p.speed, 9) / 20), left)
        turned -= p.rate[1] * dt
        high = max(high, p.at[2] - low)
        if p.at[2] < 3:
            raise SystemExit("FAIL: the loop ends in the ground")
    part("loop closed")
    p.sum = 0
    wait(1.5, cruise(0, 1, max(p.at[2], 25), 24))
    until(lambda: p.at[0] < -230, cruise(110, -1, 45, 20), 70)
    until(lambda: p.at[0] > -150 and abs(p.at[1]) < 10 and p.v[0] > 0, cruise(0, 1, 30, 24), 40)
    p.throttle = 1
    until(lambda: p.at[0] > -40, lambda: p.along(0, 1, p.climb(30)), 20)
    wait(0.7, lambda: p.along(0, 1, 14 * DEG))

    part("rolls")
    for _ in range(2):
        turned = 0.0
        while turned < 330 * DEG:
            # Holds the nose up all the way round: with the elevator the right way up, with the rudder on its side.
            up = 5 * DEG - p.nose
            p.step(0.32, 0.9 * p.gain() * up * math.cos(p.bank) + 0.01, -0.5 * p.gain() * up * math.sin(p.bank))
            turned += p.rate[0] * dt
        p.sum = 0
        wait(0.5, lambda: p.hold(0, 6 * DEG))
    part("rolls done")
    until(lambda: p.at[0] < -200, cruise(110, -1, 90, 18), 80)
    until(lambda: p.at[0] > -120 and abs(p.at[1]) < 10 and p.v[0] > 0, cruise(0, 1, 95, 16), 40)

    part("stall")
    height, wanted, top, p.sum = p.at[2], [p.nose], [0.0], p.sum

    def slower():
        # Holds the height with the nose alone while the speed goes, more and more, until the wing gives up.
        p.throttle = max(0.0, p.throttle - dt)
        wanted[0] = min(24 * DEG, wanted[0] + max(-0.05, min(0.12, -0.12 * p.v[2] + 0.02 * (height - p.at[2]))) * dt * 2)
        top[0] = max(top[0], p.nose)
        p.hold(0, wanted[0])
    until(lambda: p.v[2] < -4 or p.nose < top[0] - 15 * DEG, slower, 25)
    lowest = p.speed
    part("lets go")
    wait(0.8, lambda: p.step(-0.3 * p.bank, -0.03, 0))
    part("recovers")
    p.sum = 0
    side = np.cross([0, 0, 1], [math.cos(p.course), math.sin(p.course), 0])

    def out():
        # Speed first, then up with no more than about three times the weight.
        p.throttle = 1.0 if p.nose > -25 * DEG else 0.0
        p.pull(min(2.0 * 9.81 / max(p.speed, 9), 1.6) if p.speed > 13 else 0.1, side)
    until(lambda: p.v[2] > -0.5, out, 15)
    p.sum = 0
    lost = height - p.at[2]

    part("tight turn")
    turned, last = 0.0, p.course
    while turned < 2 * math.pi:
        p.throttle = 1
        p.hold(62 * DEG, max(-0.1, min(0.3, 0.12 + 0.02 * (60 - p.at[2]) - 0.05 * p.v[2])))
        turned += abs(wrapped(p.course - last))
        last = p.course
    part("comes home")
    until(lambda: p.at[0] < -330, cruise(110, -1, 40, 17), 90)
    until(lambda: p.at[0] > -330 and abs(p.at[1]) < 12 and p.v[0] > 0, cruise(0, 1, 30, 15), 60)
    part("lands")

    def glide():
        path = max(0.0, (-20 - p.at[0]) * math.tan(5 * DEG)) + 0.3
        if p.at[2] > 2.2:
            p.throttle = max(0, min(0.8, 0.25 + 0.15 * (12.5 - p.speed)))
            sink = max(-2.2, min(0.5, 0.5 * (path - p.at[2]) - 12.5 * math.tan(5 * DEG)))
            p.along(0, 1, max(-10, min(10, 2.5 + (sink - p.v[2]) * 4 + sink / 12.5 / DEG)) * DEG, 20 * DEG)
        else:
            p.throttle = 0
            sink = -0.25 - 0.45 * max(p.at[2] - 0.35, 0)
            p.along(0, 1, max(0, min(11, 5 + (sink - p.v[2]) * 9)) * DEG, 6 * DEG)
    until(lambda: p.at[2] < 0.36 and p.v[2] > -0.1 and p.speed < 12.5, glide, 70)
    part("touched down")
    p.throttle = 0
    until(lambda: p.speed < 0.3, lambda: p.step(-0.2 * p.bank, 0, max(-0.3, min(0.3, 1.0 * wrapped(math.atan2(p.way[1, 0], p.way[0, 0]) + 0.02 * p.at[1]) + 0.2 * p.rate[2]))), 40)
    part("stopped")
    wait(1.5, lambda: p.step(0, 0, 0))
    print(f"fastest {fastest:.1f} m/s, loop {high:.0f} m high, stalled at {lowest:.1f} m/s and lost {lost:.0f} m, stands {p.at[1]:+.1f} m beside the middle of the runway")
    # What this plane can do and what it cannot: tests/airframe_test.cpp and docs/talon.md tell where the numbers come from.
    return 28 < fastest < 33 and 25 < high < 60 and 7.5 < lowest < 9.5 and 5 < lost < 45 and abs(p.at[1]) < 8 and p.way[2, 2] > 0.95


if __name__ == "__main__":
    ask = argparse.ArgumentParser()
    ask.add_argument("--record")
    ask.add_argument("--log")
    ask.add_argument("--stands", type=float, default=3, help="seconds before the take-off")
    ask.add_argument("--world", default=ROOT + "/worlds/airfield.sdf")
    want = ask.parse_args()
    log = open(want.log, "w") if want.log else None
    if log:
        log.write("t,x,y,z,speed,nose,bank,alpha,load,thrust,rpm,current,stalled,throttle,airspeed\n")
    with robosim.World(want.world, want.record) as world:
        good = fly(world, log, want.stands)
    print("aerobatics: " + ("PASS" if good else "FAIL"))
    sys.exit(not good)

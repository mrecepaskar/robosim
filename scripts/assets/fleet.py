#!/usr/bin/env python3
"""The aeroplanes of the library. usage: fleet.py [NAME...]

Sizes and weights are what the makers of the well-known ones publish, as far as they do; docs/vehicles.md tells which, and what is estimated.
None of them is made or approved by those makers."""
import sys

import numpy as np

from craft import Craft, arm, body, lens, mirrored, motor, pill, smooth_stations, tube, turned
from planes import FORWARDS, Lift, Panel, Plane, Prop, build
from shapes import loft

PLANES = {}


def plane(make):
    PLANES[make.__name__] = make
    return make


def hull(craft, look, stations, count=40, rings=40, y=0, both=False):
    q = body(smooth_stations(stations, rings), count).moved((0, y, 0))
    (craft.both if both else craft.add)(look, q)
    return stations


def antenna(craft, at, height, radius=2.0, tip="dark"):
    a = np.array(at, float)
    craft.add("black", tube(a, a + [-height * .12, 0, height], radius, 10))
    craft.add(tip, turned([(0, 0), (radius * 2.2, 0), (radius * 2.2, height * .28), (0, height * .3)], a + [-height * .12, 0, height * .75], sides=14))


def puck(craft, at, radius, look="white"):
    craft.add(look, turned([(0, 0), (radius, 0), (radius, radius * .35), (radius * .8, radius * .55), (0, radius * .6)], at, sides=28))


def pitot(craft, at, length, radius=2):
    a = np.array(at, float)
    craft.add("metal", tube(a, a + [length, 0, 0], radius, 12))


def hatch(craft, look, x0, x1, half, z, lift=1.2):
    """A lid on top: a thin plate with soft corners, and the gap around it."""
    middle = ((x0 + x1) / 2, 0, z)
    craft.add("black", pill(middle, (abs(x0 - x1) + 3, 2 * half + 3, lift * 1.2), 8, .4))
    craft.add(look, pill(np.add(middle, (0, 0, lift * .5)), (abs(x0 - x1), 2 * half, lift * 1.6), 8, .6))


def cover(craft, look, stations, x0, x1, share=.6, lift=1.2):
    """A lid that lies on the body, over `share` of the way from the middle of its top to its sides, with a dark gap around it."""
    rows = np.array([(list(r) + [r[4]])[:6] for r in smooth_stations(stations, 60)])[::-1]
    for name, grow, up in (("black", 1.6, lift * .35), (look, 0, lift)):
        rings = []
        a, b = min(x0, x1) - grow, max(x0, x1) + grow
        soft = min(.12 * (b - a), 14)
        for x in np.unique(np.concatenate([np.linspace(a, b, 12), [a + soft * .15, a + soft * .5, a + soft, b - soft, b - soft * .5, b - soft * .15]])):
            half, low, high, power = (np.interp(x, rows[:, 0], rows[:, k]) for k in range(1, 5))
            t = min(x - a, b - x, soft) / soft
            wide = share * (1 - .22 * (1 - np.sqrt(max(1 - (1 - t) ** 2, 0)))) + grow / half
            y = np.linspace(wide, -wide, 15)
            z = (low + high) / 2 + (high - low) / 2 * (1 - np.abs(y) ** power) ** (1 / power)
            top = np.column_stack([np.full(15, x), y * half, z])
            slope = np.gradient(z, y * half)
            n = np.column_stack([np.zeros(15), -slope, np.ones(15)]) / np.sqrt(1 + slope ** 2)[:, None]
            rings.append(np.concatenate([top + n * up, (top - n * lift)[::-1]]))
        craft.add(name, loft(rings))


def mount(craft, p, look="dark"):
    """The motor of a propeller: its bell turns towards the propeller."""
    back = (1 if p.pusher else -1) * p.motor[1] * 1.02
    motor(craft, np.array(p.at) + [back, 0, 0], p.motor[0], p.motor[1], axis=-FORWARDS if p.pusher else FORWARDS, bell=look)


def lights(craft, wing, u=.985, size=5, both_glow=True):
    for side, look in ((1, "red_light"), (-1, "green_light")):
        at = wing.place(u, .12, .06) * [1, side, 1]
        craft.add(look, pill(at, (size * 2.4, size, size), 3))


@plane
def wing_2120():
    c = Craft()
    wing = Panel("wing", [(0, 0, 0, 650, 0, .13), (-55, 110, 0, 590, 0, .128), (-165, 200, 2, 460, 0, .12), (-630, 1032, 18, 225, -2.5, .10)], "reflex", .028, main=True, look="white",
                 controls=[("elevon", .42, .93, .25)], control_look="white", strips=11, grams=1050, tip=.015, bands=[("red", .84, .93), ("dark", .81, .825)])
    fin = Panel("fin", [(-637, 1036, 14, 214, 0, .07), (-685, 1046, 110, 165, 0, .07), (-750, 1052, 205, 95, 0, .07)], look="red", strips=3, grams=40, tip=.06)
    st = hull(c, "white", [(70, 4, -16, -4, 2), (62, 26, -30, 14, 2.2), (30, 56, -48, 38, 2.6), (-60, 84, -62, 62, 3), (-220, 92, -64, 72, 3), (-420, 78, -50, 58, 2.8), (-600, 48, -34, 38, 2.4), (-690, 32, -30, 32, 2)])
    cover(c, "graphite", st, -60, -390, .72)
    p = Prop((-742, 0, 2), 13, 8, 700, 14.8, .045, 1.4, 60, pusher=True, motor=(20, 34), ramp=.2)
    mount(c, p)
    lens(c, (66, 0, -10), 13)
    c.add("dark", pill((20, 0, -46), (50, 44, 10), 5)), lens(c, (-150, 0, -66), 20, (0, 0, -1))
    puck(c, (-430, 0, 58), 18, "dark"), antenna(c, (-500, 30, 45), 90), pitot(c, wing.place(.55, 0) - [6, 0, 0], 70)
    for y in (-1, 1):
        for k in (.25, .35):  # servos in the wing and their covers
            c.add("graphite", pill(wing.place(.62, .60, .062) * [1, y, 1] + [(k - .3) * 120, 0, 0], (30, 24, 3), 6))
    lights(c, wing)
    return Plane("Flying wing of 2.12 m, after the Skywalker X8", 3300, 2122, 20, [wing, fin], [p], c, [("body", (-300, 0, -20), (640, 150, 90)), ("left", (-580, 700, 8), (200, 500, 14)), ("right", (-580, -700, 8), (200, 500, 14))], st,
                 (880, 0, (150, 60, 45), 4, 10), [("camera", 260, (-150, 0, -30), (90, 70, 60)), ("autopilot", 120, (-420, 0, 10), (80, 45, 20))], 520, margin=.10, launch="catapult", camera=((80, 0, -10), (1280, 720), 90, 5), range=(-240, 0, -68), limit=25)


@plane
def wing_820():
    c = Craft()
    wing = Panel("wing", [(0, 0, 0, 262, 0, .105), (-28, 58, 0, 236, 0, .10), (-205, 398, 6, 128, -2, .085)], "reflex", .025, main=True, look="black", controls=[("elevon", .26, .92, .26)], control_look="orange", strips=9, grams=190, tip=.02,
                 bands=[("orange", .45, .5), ("orange", .53, .55)])
    fin = Panel("fin", [(-215, 401, 4, 118, 0, .05), (-262, 405, 78, 62, 0, .05)], look="orange", strips=2, grams=10, tip=.06)
    st = hull(c, "dark", [(58, 10, -12, 6, 3), (52, 17, -18, 14, 4), (10, 23, -22, 26, 5), (-110, 23, -21, 27, 5), (-200, 17, -16, 20, 4)])
    hatch(c, "orange", -5, -140, 18, 27)
    p = Prop((-232, 0, 4), 6, 4.5, 2300, 11.1, .06, .8, 32, pusher=True, motor=(12, 20), look="orange", blades=3, shape="racing", chord=.1)
    mount(c, p, "orange")
    c.add("graphite", pill((44, 0, 22), (24, 24, 24), 5)), lens(c, (57, 0, 23), 8)
    c.add("graphite", pill((12, 0, 40), (46, 28, 28), 6)), lens(c, (36, 5, 43), 9)
    antenna(c, (-150, 0, 24), 62, 1.4, "orange"), lights(c, wing, size=3)
    return Plane("Small delta wing of 0.82 m with a camera for flying by video", 640, 820, 17, [wing, fin], [p], c, [("body", (-80, 0, -4), (250, 60, 32)), ("left", (-190, 250, 3), (110, 220, 8)), ("right", (-190, -250, 3), (110, 220, 8))], st,
                 (190, 0, (75, 34, 28), 3, 2.2), [("camera", 55, (20, 0, 38), (45, 28, 28))], 70, margin=.09, launch="hand", camera=((62, 0, 23), (1280, 720), 110, -10), limit=26, servo_speed=9)


@plane
def glider_1500():
    c = Craft()
    wing = Panel("wing", [(0, 0, 52, 205, 2.5, .10), (0, 420, 54, 200, 2.5, .10), (-30, 752, 108, 135, .5, .09)], "clark", .03, main=True, look="foam", controls=[("aileron", .5, .93, .24)], control_look="blue", strips=9, grams=260, tip=.03, bands=[("blue", .935, .965)])
    tail = Panel("tail", [(-560, 0, 22, 130, 0, .07), (-592, 235, 22, 88, 0, .07)], look="foam", controls=[("elevator", .1, .96, .4)], control_look="blue", strips=5, grams=38, tip=.05)
    fin = Panel("fin", [(-505, 0, 18, 205, 0, .07), (-560, 0, 90, 150, 0, .07), (-606, 0, 188, 92, 0, .07)], both=False, look="foam", controls=[("rudder", .16, .95, .42)], control_look="blue", strips=5, grams=22, tip=.05)
    st = hull(c, "foam", [(235, 6, -10, 4, 2), (222, 24, -24, 22, 2.3), (170, 38, -38, 42, 2.6), (60, 42, -42, 52, 2.8), (-120, 38, -34, 54, 2.8), (-260, 24, -16, 38, 2.5), (-480, 14, -4, 24, 2.3), (-690, 8, 8, 24, 2.2)])
    c.add("glass", body(smooth_stations([(188, 8, 30, 36, 2), (165, 27, 26, 46, 2.3), (90, 33, 30, 60, 2.4), (30, 26, 40, 62, 2.4)]), 32))
    c.add("foam", arm([(-95, 0, 50), (-120, 0, 90), (-150, 0, 118)], [(18, 90), (18, 78), (24, 56)], 3))
    c.add("foam", body(smooth_stations([(-90, 5, 112, 122, 2), (-110, 17, 100, 134, 2), (-178, 18, 99, 135, 2)]), 24))
    p = Prop((-222, 0, 117), 7, 5, 1900, 11.1, .06, .9, 30, pusher=True, motor=(14, 26), look="prop")
    mount(c, p, "red")
    lens(c, (232, 0, -3), 7), antenna(c, (-300, 0, 34), 60, 1.3), lights(c, wing, size=3)
    return Plane("Foam glider of 1.5 m with a pusher motor, a first aeroplane as the Bixler and the Sky Surfer are", 1050, 1504, 13, [wing, tail, fin], [p], c, [("body", (0, 0, -8), (440, 70, 70)), ("boom", (-480, 0, 10), (420, 24, 24)), ("wing", (-70, 0, 60), (150, 1000, 12))], st,
                 (200, -8, (105, 34, 26), 3, 2.6), [("autopilot", 60, (-40, 0, 5), (60, 36, 18))], 190, margin=.12, launch="hand", camera=((240, 0, -3), (1280, 720), 100, 0), limit=25)


@plane
def talon_1300():
    """X-UAV Mini Talon: span, length, area with the tail (about 30 dm2) and centre of gravity (55 mm behind the leading edge) from its sellers, weight, battery and speeds of one that
    flew with PX4 and wrote it down (docs/talon.md); the outline is drawn by eye."""
    c = Craft()
    wing = Panel("wing", [(0, 0, 8, 238, 1.5, .115), (0, 70, 8, 236, 1.5, .115), (-8, 330, 11, 212, 1.5, .11), (-32, 540, 14, 168, 1, .105), (-62, 622, 17, 118, .5, .09), (-92, 650, 21, 66, 0, .07)], "clark", .032, main=True, look="foam", controls=[("aileron", .42, .87, .22)],
                 strips=10, grams=230, tip=.02)
    tail = Panel("tail", [(-318, 30, 18, 172, -2.5, .085), (-440, 212, 134, 98, -2.5, .075), (-470, 224, 142, 62, -2.5, .06)], look="foam", controls=[("vtail", .2, .9, .3)], strips=6, grams=62, tip=.03)
    keel = Panel("fin", [(-372, 0, -48, 150, 0, .09), (-432, 0, -112, 84, 0, .08)], both=False, look="foam", strips=2, grams=16, tip=.05)
    st = hull(c, "foam", [(270, 12, -30, -8, 2), (262, 26, -42, 6, 2.1), (235, 40, -56, 20, 2.3), (170, 50, -66, 32, 2.6), (60, 55, -70, 38, 2.8), (-90, 54, -70, 38, 2.8), (-230, 46, -62, 34, 2.5), (-360, 34, -48, 27, 2.2), (-480, 26, -33, 21, 2), (-540, 23, -28, 18, 2)])
    cover(c, "foam", st, 205, 60, .62)
    cover(c, "foam", st, 20, -170, .62)
    p = Prop((-566, 0, -5), 9, 6, 1000, 14.8, .055, 1.0, 40, pusher=True, motor=(17.5, 24), look="prop_grey", down=0)
    mount(c, p)
    lens(c, (268, 0, -19), 9), antenna(c, (-250, 0, 32), 60, 1.4), pitot(c, wing.place(.6, 0) - [6, 0, 0], 60, 1.6), lights(c, wing, size=3)
    puck(c, (-200, 0, 34), 14)
    return Plane("X-UAV Mini Talon of 1.3 m", 1500, 1300, 17, [wing, tail, keel], [p], c, [("body", (20, 0, -16), (440, 96, 96)), ("back", (-380, 0, -6), (300, 48, 50)), ("wing", (-95, 0, 14), (190, 1000, 14)), ("keel", (-440, 0, -88), (60, 8, 48))], st,
                 (400, -20, (130, 44, 34), 4, 4), [("autopilot", 70, (-40, 0, -10), (70, 44, 20))], 210, margin=.12, launch="hand", limit=22, camera=((280, 0, -19), (1280, 720), 90, 5), range=(-20, 0, -73))


@plane
def mapper_1160():
    c = Craft()
    wing = Panel("wing", [(0, 0, 0, 430, 0, .145), (-30, 85, 0, 380, 0, .13), (-95, 150, 1, 275, 0, .11), (-262, 578, 24, 148, -2, .09)], "reflex", .028, main=True, look="foam_grey", controls=[("elevon", .38, .92, .25)], control_look="yellow", strips=9, grams=360, tip=.03,
                 bands=[("yellow", .93, .965)])
    fin = Panel("fin", [(-272, 580, 18, 205, 0, .07), (-385, 594, 185, 135, 0, .07)], look="yellow", strips=4, grams=26, tip=.08)
    st = hull(c, "yellow", [(55, 10, -20, 0, 2), (46, 32, -34, 18, 2.4), (10, 58, -46, 40, 2.8), (-90, 72, -50, 58, 3), (-230, 66, -42, 56, 3), (-360, 40, -26, 38, 2.6), (-412, 26, -20, 26, 2.2)])
    cover(c, "graphite", st, -30, -240, .7)
    p = Prop((-458, 0, 3), 9, 6, 1050, 14.8, .05, .9, 35, pusher=True, motor=(16, 26), look="prop_grey")
    mount(c, p)
    c.add("black", pill((-120, 0, -50), (90, 70, 8), 6)), lens(c, (-120, 0, -54), 22, (0, 0, -1)), pitot(c, (52, 0, -10), 45), puck(c, (-275, 0, 54), 20, "graphite"), lights(c, wing, size=4)
    return Plane("Mapping wing of 1.16 m, after the eBee X", 1500, 1160, 15, [wing, fin], [p], c, [("body", (-180, 0, -8), (420, 120, 72)), ("left", (-260, 380, 12), (120, 300, 10)), ("right", (-260, -380, 12), (120, 300, 10))], st,
                 (380, 0, (80, 62, 40), 4, 4.9), [("camera", 240, (-120, 0, -20), (80, 65, 50))], 260, margin=.09, launch="hand", camera=((-120, 0, -62), (1280, 960), 70, 90), limit=25)


@plane
def ranger_1900():
    c = Craft()
    wing = Panel("wing", [(0, 0, 66, 272, 2, .115), (0, 500, 68, 270, 2, .115), (-38, 952, 96, 188, .5, .10)], "clark", .032, main=True, look="white", controls=[("aileron", .52, .93, .24)], strips=10, grams=520, tip=.03, bands=[("green", .935, .965), ("green", .44, .5)])
    tail = Panel("tail", [(-742, 0, 262, 158, 0, .075), (-774, 305, 262, 112, 0, .075)], look="white", controls=[("elevator", .06, .96, .38)], control_look="green", strips=6, grams=70, tip=.05)
    fin = Panel("fin", [(-655, 0, 10, 248, 0, .075), (-742, 0, 256, 160, 0, .075)], both=False, look="white", controls=[("rudder", .16, .88, .38)], control_look="green", strips=5, grams=48, tip=.02)
    st = hull(c, "white", [(330, 8, -20, 2, 2), (318, 34, -44, 30, 2.4), (250, 60, -66, 62, 2.8), (100, 70, -74, 78, 3), (-90, 66, -64, 78, 3), (-230, 40, -30, 66, 2.6), (-300, 22, -14, 30, 2.3), (-420, 14, -12, 16, 2), (-850, 11, -8, 14, 2)])
    cover(c, "graphite", st, 262, 40, .7)
    p = Prop((-300, 0, 118), 10, 5, 920, 14.8, .045, 1.2, 45, pusher=True, motor=(18, 30))
    c.add("white", arm([(-120, 0, 66), (-190, 0, 98), (-262, 0, 118)], [(60, 40), (48, 44), (40, 40)], 2.6))
    mount(c, p)
    c.add("graphite", turned([(0, 0), (34, 0), (34, 14), (30, 20), (0, 20)], (180, 0, -92), sides=30))
    c.add("dark", turned([(0, -34), (22, -28), (32, -12), (34, 6), (28, 18), (0, 20)], (180, 0, -98), sides=30)), lens(c, (208, 0, -106), 12)
    puck(c, (20, 0, 78), 22), antenna(c, (-60, 35, 72), 90), pitot(c, wing.place(.5, 0) - [6, 0, 0], 80), lights(c, wing)
    return Plane("Long-range aeroplane of 1.9 m with a pod and a boom, after the Skywalker 1900", 2700, 1904, 16, [wing, tail, fin], [p], c, [("body", (90, 0, -14), (460, 120, 118)), ("boom", (-560, 0, 2), (540, 26, 26)), ("wing", (-100, 0, 76), (200, 1300, 14))], st,
                 (880, -20, (160, 60, 45), 4, 10), [("camera", 180, (180, 0, -80), (60, 60, 50)), ("autopilot", 110, (-60, 0, 20), (80, 45, 20))], 420, margin=.12, launch="hand", camera=((224, 0, -106), (1280, 720), 70, 20), range=(30, 0, -76), limit=25)


@plane
def bush_2100():
    c = Craft()
    wing = Panel("wing", [(0, 0, 150, 330, 2, .125), (0, 90, 150, 330, 2, .125), (0, 980, 182, 330, .5, .125), (-28, 1056, 185, 270, 0, .115)], "bush", .04, main=True, look="yellow", controls=[("flap", .1, .5, .24), ("aileron", .52, .93, .24)], strips=10, grams=1000, tip=.03)
    tail = Panel("tail", [(-800, 0, 42, 215, 0, .05), (-838, 350, 42, 140, 0, .05)], look="yellow", controls=[("elevator", .05, .96, .45)], strips=6, grams=110, tip=.08)
    fin = Panel("fin", [(-775, 0, 50, 260, 0, .05), (-860, 0, 235, 170, 0, .05), (-910, 0, 290, 95, 0, .05)], both=False, look="yellow", controls=[("rudder", .02, .95, .5)], strips=5, grams=60, tip=.06)
    st = hull(c, "yellow", [(300, 38, -40, 38, 2.6), (285, 62, -58, 60, 3), (200, 82, -78, 72, 3.6), (120, 88, -84, 84, 4), (40, 90, -86, 142, 5), (-240, 88, -80, 146, 5), (-420, 66, -48, 100, 4), (-700, 36, 0, 66, 3), (-1000, 10, 30, 52, 2.4)], 44)
    glass = [(108, -78, 92), (108, 78, 92), (18, 80, 146), (18, -80, 146)]
    c.add("glass", loft([glass, np.array(glass) - [8, 0, 8]]))
    for x0, x1 in ((22, -100), (-112, -235)):
        c.both("glass", loft([[(x0, 90.5, 42), (x1, 89.5, 42), (x1 + 6, 87.5, 128), (x0 - 4, 88, 128)], [(x0, 84, 42), (x1, 83, 42), (x1 + 6, 82, 128), (x0 - 4, 82, 128)]]))
    for a, b in ((-60, (-70, 88, -72)), (-215, (-90, 88, -72))):
        c.both("yellow", arm([b, np.array([a, 560, 163])], [(20, 8), (20, 8)], 2.2))
    c.both("black", arm([(-20, 82, -74), (5, 170, -165), (20, 225, -232)], [(34, 10), (28, 9), (20, 9)], 3)), c.both("metal", tube((-120, 80, -74), (16, 222, -228), 4, 10))
    c.both("black", loft([[(265, 63.5 + 0, -8), (-560, 52, 34), (-560, 52, 42), (265, 65, 8)], [(265, 60, -8), (-560, 40, 34), (-560, 40, 42), (265, 60, 8)]]))
    p = Prop((345, 0, 0), 17, 8, 420, 22.2, .04, 1.5, 70, motor=(26, 40), spinner=30, spinner_look="metal", look="prop")
    mount(c, p)
    c.add("black", turned([(0, 0), (4, 0), (4, 40), (0, 40)], (-985, 0, -8), sides=12)), lights(c, wing), pitot(c, wing.place(.7, 0) - [6, 0, 0], 70)
    return Plane("Bush plane of 2.1 m with big tyres and flaps, for short rough strips", 4800, 2112, 17, [wing, tail, fin], [p], c, [("body", (20, 0, 20), (560, 150, 190)), ("back", (-620, 0, 40), (700, 50, 50)), ("wing", (-140, 0, 172), (280, 2000, 26))], st,
                 (900, -20, (150, 60, 50), 6, 6), [("servos", 200, (-300, 0, 60), (300, 80, 60))], 1000, wheels=[("left_wheel", (22, 246, -236), 72, 54, 95), ("right_wheel", (22, -246, -236), 72, 54, 95), ("tail_wheel", (-985, 0, -22), 24, 14, 14)], margin=.12, limit=26,
                 range=(-160, 0, -88), camera=((-90, 0, -92), (1280, 720), 80, 30), params={"FW_FLAPS_LND_SCL": 1, "FW_FLAPS_TO_SCL": .4, "RWTO_PSP": 1})


@plane
def aero_1500():
    c = Craft()
    wing = Panel("wing", [(0, 0, 0, 405, 0, .15), (-128, 745, 4, 212, 0, .14)], "aerobatic", 0, main=True, look="gloss_white", controls=[("aileron", .13, .95, .29)], control_look="red", strips=10, grams=480, tip=.02, bands=[("red", .72, .8), ("red", .83, .87)])
    tail = Panel("tail", [(-640, 0, 28, 205, 0, .07), (-690, 285, 28, 120, 0, .07)], look="gloss_white", controls=[("elevator", .06, .97, .5)], control_look="red", strips=6, grams=70, tip=.04)
    fin = Panel("fin", [(-610, 0, 40, 265, 0, .07), (-705, 0, 245, 150, 0, .07)], both=False, look="gloss_white", controls=[("rudder", .03, .97, .6)], control_look="red", strips=5, grams=45, tip=.05)
    st = hull(c, "gloss_white", [(330, 40, -42, 42, 2.4), (318, 66, -62, 62, 2.6), (230, 80, -78, 68, 3), (80, 80, -82, 74, 3), (-120, 72, -70, 74, 3), (-360, 50, -36, 68, 2.8), (-620, 28, 0, 58, 2.6), (-830, 12, 18, 48, 2.4)], 44)
    c.add("glass", body(smooth_stations([(90, 10, 66, 74, 2), (50, 38, 60, 104, 2.2), (-40, 48, 55, 142, 2.2), (-160, 45, 55, 138, 2.2), (-300, 24, 58, 92, 2.2), (-370, 8, 62, 72, 2)]), 36))
    c.both("red", loft([[(225, 81.5, -20), (-380, 49, 0), (-500, 39, 26), (-380, 50, 24), (225, 80.5, 22)], [(225, 70, -20), (-380, 40, 0), (-500, 30, 26), (-380, 40, 24), (225, 70, 22)]]))
    c.both("carbon", arm([(-20, 62, -76), (-16, 130, -140), (-10, 172, -186)], [(44, 7), (34, 7), (24, 6)], 4))
    c.both("red", body(smooth_stations([(54, 4, -196, -180, 2), (32, 17, -220, -160, 2.2), (-20, 18, -224, -154, 2.2), (-86, 4, -200, -180, 2)]), 24).moved((0, 176, 0)))
    p = Prop((372, 0, 0), 15, 8, 620, 22.2, .035, 1.8, 85, motor=(25, 36), spinner=32, spinner_look="red", look="carbon", chord=.09)
    mount(c, p)
    c.add("carbon", arm([(-800, 0, 20), (-850, 0, -8)], [(10, 4), (8, 4)])), lights(c, wing, size=4)
    return Plane("Aerobatic aeroplane of 1.5 m, after the Extra 300", 2450, 1492, 20, [wing, tail, fin], [p], c, [("body", (60, 0, 0), (520, 130, 130)), ("back", (-520, 0, 24), (560, 40, 50)), ("wing", (-200, 0, 2), (230, 1400, 22)), ("fin", (-740, 0, 130), (100, 8, 200))], st,
                 (560, -20, (145, 50, 45), 6, 4), [("servos", 150, (-150, 0, 0), (300, 80, 40))], 480, wheels=[("left_wheel", (-10, 192, -192), 38, 16, 28), ("right_wheel", (-10, -192, -192), 38, 16, 28), ("tail_wheel", (-852, 0, -16), 13, 7, 6)], margin=.14, limit=30, servo_speed=10,
                 strength=260, range=(-60, 0, -84), camera=((-120, 0, 160), (1280, 720), 90, 0), params={"RWTO_PSP": 1})


@plane
def soarer_3000():
    c = Craft()
    wing = Panel("wing", [(0, 0, 38, 235, 1.5, .09), (-4, 700, 40, 226, 1.5, .088), (-30, 1200, 84, 186, .8, .085), (-92, 1500, 126, 92, 0, .08)], "glider", .025, main=True, look="gloss_white", controls=[("aileron", .5, .95, .22)], strips=13, grams=760, tip=.02,
                 bands=[("red", .8, .93)])
    tail = Panel("tail", [(-905, 0, 92, 112, 0, .07), (-930, 285, 92, 70, 0, .07)], look="gloss_white", controls=[("elevator", .05, .97, .38)], strips=6, grams=42, tip=.05)
    fin = Panel("fin", [(-845, 0, 0, 205, 0, .07), (-905, 0, 150, 142, 0, .07), (-948, 0, 262, 82, 0, .07)], both=False, look="gloss_white", controls=[("rudder", .05, .96, .42)], control_look="red", strips=5, grams=32, tip=.05)
    st = hull(c, "gloss_white", [(410, 19, -19, 19, 2), (380, 24, -26, 26, 2), (270, 33, -36, 36, 2.2), (90, 36, -36, 44, 2.3), (-110, 30, -22, 42, 2.3), (-260, 16, -10, 22, 2), (-600, 11, -8, 14, 2), (-1045, 8, -6, 10, 2)])
    c.add("glass", body(smooth_stations([(290, 6, 26, 31, 2), (250, 21, 22, 40, 2.2), (120, 26, 26, 54, 2.2), (60, 14, 36, 50, 2.2)]), 30))
    p = Prop((424, 0, 0), 14, 8, 560, 14.8, .035, 1.0, 55, motor=(17, 34), spinner=19.5, spinner_look="metal", look="carbon", chord=.075)
    lights(c, wing, size=3), pitot(c, (-945, 0, 215), 50, 1.5)
    return Plane("Thermal glider of 3 m with a folding propeller", 2100, 3000, 11, [wing, tail, fin], [p], c, [("body", (120, 0, 0), (540, 60, 68)), ("boom", (-640, 0, 2), (780, 18, 18)), ("wing", (-90, 0, 46), (180, 2000, 14))], st,
                 (330, 0, (110, 36, 28), 4, 3.3), [("servos", 90, (180, 0, 0), (120, 40, 30))], 300, margin=.13, launch="hand", limit=22, range=(0, 0, -38), camera=((400, 0, -28), (1280, 720), 80, 10), strength=120)


@plane
def twin_1960():
    c = Craft()
    wing = Panel("wing", [(0, 0, 58, 300, 2, .12), (-6, 300, 60, 296, 2, .12), (-68, 980, 92, 214, .5, .10)], "clark", .032, main=True, look="white", controls=[("aileron", .5, .93, .24)], control_look="white", strips=10, grams=820, tip=.03, bands=[("blue", .935, .965), ("blue", .7, .72)])
    tail = Panel("tail", [(-505, 0, 38, 205, 0, .08), (-590, 300, 238, 125, 0, .08)], look="white", controls=[("vtail", .14, .95, .36)], control_look="blue", strips=6, grams=110, tip=.04)
    st = hull(c, "white", [(430, 8, -40, -14, 2), (415, 40, -66, 20, 2.4), (330, 74, -86, 62, 3), (140, 84, -92, 86, 3.4), (-100, 80, -84, 88, 3.4), (-300, 54, -46, 70, 3), (-500, 30, -8, 52, 2.6), (-640, 12, 14, 38, 2.2)], 44)
    cover(c, "graphite", st, 330, 60, .72)
    props = [Prop((78, side * 290, 52), 11, 7, 900, 14.8, .06, 1.1, 38, turn=side, motor=(17.5, 28), spinner=15, look="prop", down=0) for side in (1, -1)]
    for p in props:
        mount(c, p)
    c.both("white", body(smooth_stations([(46, 20, 32, 72, 2.2), (30, 24, 28, 78, 2.2), (-80, 26, 30, 80, 2.2), (-190, 8, 46, 64, 2)]), 28).moved((0, 290, 0)))
    c.add("black", pill((60, 0, -92), (150, 110, 8), 6)), lens(c, (85, 0, -96), 24, (0, 0, -1)), puck(c, (-40, 0, 88), 24), antenna(c, (-200, 0, 78), 80), pitot(c, wing.place(.55, 0) - [6, 0, 0], 85), lights(c, wing)
    c.add("dark", pill((140, 0, -98), (420, 26, 10), 4))
    return Plane("Survey aeroplane of 1.96 m with two motors, after the MakeFlyEasy Believer", 4300, 1960, 20, [wing, tail], props, c, [("body", (120, 0, -10), (560, 140, 160)), ("back", (-400, 0, 20), (440, 50, 50)), ("wing", (-120, 0, 72), (230, 1500, 16))], st,
                 (1500, -20, (190, 90, 60), 4, 20), [("camera", 450, (60, 0, -50), (120, 100, 70)), ("autopilot", 120, (-60, 0, 30), (80, 45, 20))], 620, margin=.11, launch="catapult", limit=25, range=(-140, 0, -84), camera=((85, 0, -106), (1280, 960), 65, 90))


@plane
def scan_3100():
    c = Craft()
    wing = Panel("wing", [(0, 0, 0, 262, 0, .125), (-38, 92, 0, 256, 0, .125), (-610, 1540, 32, 192, -3, .11)], "reflex", .03, main=True, look="light_grey", controls=[("elevon", .5, .94, .22)], strips=13, grams=4200, tip=.008, bands=[("grey", .2, .21)])
    fin = Panel("fin", [(-612, 1543, 24, 262, 0, .09), (-655, 1553, 130, 232, 0, .09), (-775, 1560, 400, 150, 0, .09)], look="light_grey", controls=[("rudder", .2, .92, .3)], control_look="grey", strips=5, grams=330, tip=.05)
    st = hull(c, "light_grey", [(685, 34, -46, 26, 2), (660, 62, -72, 54, 2), (580, 86, -92, 82, 2), (420, 92, -94, 92, 2), (-100, 92, -92, 92, 2), (-520, 90, -88, 92, 2), (-760, 72, -66, 76, 2), (-880, 46, -42, 50, 2)], 44)
    for x in (420, 60, -480):  # joints between the sections
        c.add("dark", turned([(92.4, 0), (93.2, .5), (93.2, 3.5), (92.4, 4)], (x, 0, -.5), FORWARDS, 48))
    c.add("dark", turned([(0, -72), (40, -60), (64, -30), (70, 0), (66, 26), (52, 44), (0, 50)], (630, 0, -52), sides=36)), lens(c, (698, 0, -62), 26)
    p = Prop((-940, 0, 4), 17, 12, 210, 44.4, .06, 1.5, 45, pusher=True, motor=(44, 60), look="carbon", grams=1300, spinner=34, ramp=.4)
    c.add("dark_metal", turned([(0, 0), (40, 0), (46, 12), (40, 48), (0, 50)], (-875, 0, 4), -FORWARDS, 30))
    for a in range(6):
        z = -28 + a * 9
        c.both("dark_metal", pill((-810, 60, z), (70, 34, 4), 4))
    c.both("dark_metal", tube((-780, 78, -30), (-870, 84, -46), 12, 16)), antenna(c, (200, 0, 90), 130, 4), antenna(c, (-300, 0, -88), -120, 4), puck(c, (-60, 0, 90), 38), pitot(c, (680, 0, 10), 120, 4), lights(c, wing, size=9)
    return Plane("Long-endurance observer of 3.1 m that a catapult throws, after the ScanEagle", 18500, 3110, 27, [wing, fin], [p], c, [("body", (-100, 0, 0), (1500, 150, 170)), ("left", (-330, 780, 16), (300, 1400, 30)), ("right", (-330, -780, 16), (300, 1400, 30))], st,
                 (5200, 0, (420, 110, 110), 12, 90), [("turret", 1900, (630, 0, -30), (120, 120, 120)), ("avionics", 1600, (100, 0, 0), (300, 120, 90))], 3000, margin=.10, launch="catapult", limit=25, servo_speed=6, range=(60, 0, -94), idle=60, camera=((728, 0, -62), (1280, 720), 40, 8))


@plane
def male_12m():
    """12 m long, 6.5 m, 2.2 m high and 700 kg at most, as Baykar gives for the Bayraktar TB2; everything else is measured by eye. It carries nothing."""
    c = Craft()
    wing = Panel("wing", [(0, 0, 0, 1010, 3, .16), (0, 1000, 5, 1010, 3, .16), (-60, 3400, 70, 830, 1.5, .15), (-175, 5920, 150, 560, 0, .13)], "large", .035, main=True, look="light_grey", controls=[("flap", .2, .5, .24), ("aileron", .56, .93, .24)], strips=13, grams=112000, tip=.012, bands=[("red", .965, .985)])
    # The two halves of the tail come down from the middle to the booms.
    tail = Panel("tail", [(-3390, 0, 1090, 560, 0, .10), (-3160, 1000, 160, 800, 0, .10)], look="light_grey", controls=[("vtail", .06, .84, .33)], strips=7, grams=15000, tip=.004)
    st = hull(c, "light_grey", [(2330, 30, -90, -20, 2), (2290, 130, -190, 70, 2), (2100, 260, -330, 200, 2.1), (1700, 360, -430, 330, 2.3), (1000, 410, -450, 420, 2.5), (200, 410, -430, 430, 2.6), (-600, 390, -380, 420, 2.5), (-1100, 300, -270, 350, 2.3), (-1350, 200, -170, 250, 2)], 56, 60)
    boom = [(260, 30, -40, 20, 2), (200, 80, -90, 70, 2), (-300, 95, -105, 85, 2.2), (-1800, 85, -60, 105, 2.2), (-3900, 62, 60, 178, 2.2), (-4080, 20, 100, 140, 2)]
    c.both("light_grey", body(smooth_stations(boom), 32).moved((0, 1000, 0)))
    for x, y, half, z in ((700, 0, 260, 428), (-100, 0, 250, 430)):
        cover(c, "light_grey", st, x + 330, x - 330, half / 410, 5)
    c.add("dark", body(smooth_stations([(-560, 60, 400, 440, 2.4), (-600, 120, 380, 520, 2.6), (-900, 130, 330, 510, 2.6), (-1120, 60, 330, 400, 2.2)]), 30)), c.add("black", pill((-566, 0, 452), (30, 190, 84), 4))
    c.both("dark", pill((-700, 388, 60), (420, 26, 150), 4))
    for z in (0, 40, 80, 120):
        c.both("black", pill((-700, 399, z), (380, 18, 12), 4))
    # The ball with the cameras.
    c.add("dark", turned([(0, 0), (190, 0), (196, 40), (180, 90), (0, 92)], (1520, 0, -500), sides=40)), c.add("grey", turned([(0, -205), (90, -185), (160, -130), (198, -50), (200, 0), (190, 40), (0, 45)], (1520, 0, -510), sides=44))
    lens(c, (1712, 0, -555), 62), lens(c, (1690, 95, -520), 34), lens(c, (1690, -95, -520), 34)
    p = Prop((-1500, 0, 60), 66, 58, 6.6, 400, .16, 6, 200, pusher=True, motor=(150, 120), look="prop_grey", spinner=130, spinner_look="light_grey", grams=95000, ramp=1.2, chord=.075)
    legs = [("nose_wheel", (1560, 0, -920), 165, 95, 6000), ("left_wheel", (-560, 1000, -890), 195, 120, 9000), ("right_wheel", (-560, -1000, -890), 195, 120, 9000)]
    c.add("white", tube((1500, 0, -380), (1545, 0, -760), 32, 20)), c.add("metal", tube((1535, 0, -700), (1555, 0, -850), 22, 18)), c.both("white", loft([[(1540, 62, -770), (1580, 62, -930), (1555, 62, -935), (1510, 62, -770)], [(1540, 76, -770), (1580, 76, -930), (1555, 76, -935), (1510, 76, -770)]]))
    c.add("white", pill((1530, 0, -765), (70, 160, 40), 4)), c.add("metal", tube((1560, -78, -920), (1560, 78, -920), 16, 14))
    for y in (1, -1):
        c.add("white", tube((-420, y * 1000, -70), (-520, y * 1000, -640), 36, 20)), c.add("metal", tube((-505, y * 1000, -560), (-560, y * 1000, -830), 25, 18)), c.add("metal", tube((-560, y * 915, -890), (-560, y * 1085, -890), 18, 14))
        c.add("white", arm([(-560, y * 1078, -885), (-550, y * 1078, -790), (-540, y * 1010, -770)], [(16, 40), (16, 40), (40, 30)], 3)), c.add("white", tube((-120, y * 1000, -80), (-500, y * 1000, -500), 20, 14))
    antenna(c, (900, 0, 420), 260, 9), antenna(c, (300, 0, 420), 200, 9, "white"), puck(c, (1250, 0, 395), 90), puck(c, (-250, 0, 425), 80), antenna(c, (300, 160, -420), -220, 9), pitot(c, (2300, 0, -55), 420, 12), lights(c, wing, size=28)
    c.add("white_light", pill((-3700, 0, 1100), (70, 40, 40), 3)), c.add("red_light", turned([(0, 0), (40, 0), (34, 45), (0, 60)], (-420, 0, 428), sides=20))
    return Plane("Observer of 12 m span, after the Bayraktar TB2; it carries nothing", 650000, 11840, 38, [wing, tail], [p], c, [("body", (500, 0, 0), (3400, 700, 760)), ("wing", (-430, 0, 60), (700, 11000, 120)), ("left_boom", (-2000, 1000, 20), (3800, 150, 150)), ("right_boom", (-2000, -1000, 20), (3800, 150, 150))], st,
                 (190000, 0, (1000, 600, 500), 95, 900), [("cameras", 45000, (1520, 0, -400), (400, 400, 400)), ("avionics", 55000, (1700, 0, 0), (700, 500, 400))], 95000, wheels=legs, margin=.14, limit=22, servo_speed=3, bodies=[boom], idle=900, camera=((1790, 0, -555), (1280, 720), 35, 20),
                 range=(600, 0, -470), drag=.16, strength=60000, params={"FW_FLAPS_LND_SCL": 1, "FW_FLAPS_TO_SCL": .5, "RWTO_RAMP_TIME": 5, "RWTO_ROT_TIME": 3, "FW_LND_ANG": 4, "FW_LND_FL_TIME": 2.5, "FW_LND_FL_SINK": .6, "NAV_ACC_RAD": 60, "servo_effort": 900})


@plane
def skyhunter_1800():
    """Span, length, 36 dm2 and up to 3.5 kg, motor and propeller: the sellers of the Skyhunter 1800; the rest by eye."""
    c = Craft()
    wing = Panel("wing", [(0, 0, 40, 224, 2, .12), (0, 175, 41, 222, 2, .12), (-10, 520, 48, 204, 1.5, .115), (-46, 860, 62, 140, .5, .10), (-70, 900, 66, 92, 0, .09)], "clark", .032, main=True, look="foam", controls=[("aileron", .5, .93, .25)], control_look="orange", strips=10, grams=560, tip=.02, bands=[("orange", .82, .94)])
    tail = Panel("tail", [(-775, 0, 178, 150, 0, .075), (-775, 172, 178, 150, 0, .075), (-792, 235, 178, 112, 0, .07)], look="foam", controls=[("elevator", .05, .7, .36)], control_look="orange", strips=5, grams=70, tip=.05)
    fin = Panel("fin", [(-705, 172, 22, 215, 0, .07), (-770, 172, 176, 156, 0, .07)], look="foam", strips=3, grams=60, tip=.03, bands=[("orange", .7, .9)])
    st = hull(c, "foam", [(478, 6, -26, -2, 2), (462, 34, -52, 22, 2.3), (390, 62, -74, 48, 2.8), (240, 72, -82, 66, 3.2), (20, 72, -80, 78, 3.2), (-130, 62, -62, 76, 3), (-250, 38, -28, 58, 2.5), (-300, 25, -10, 44, 2.1)], 44)
    cover(c, "graphite", st, 400, 130, .72)
    boom = [(-20, 5, 18, 28, 2), (-34, 10, 13, 33, 2), (-900, 9, 14, 32, 2), (-918, 4, 18, 27, 2)]
    c.both("carbon", body(smooth_stations(boom), 20).moved((0, 172, 0)))
    p = Prop((-352, 0, 17), 11, 7, 920, 14.8, .045, 1.2, 55, pusher=True, motor=(17.5, 30), look="prop")
    mount(c, p)
    c.add("graphite", pill((448, 0, 6), (40, 40, 34), 5)), lens(c, (470, 0, 8), 11), puck(c, (-40, 0, 80), 22), antenna(c, (-180, 0, 70), 90), pitot(c, wing.place(.55, 0) - [6, 0, 0], 70), lights(c, wing, size=4)
    return Plane("Twin-boom aeroplane of 1.8 m with a pushing motor, after the Skyhunter 1800", 3000, 1800, 15, [wing, tail, fin], [p], c, [("body", (90, 0, -4), (740, 130, 140)), ("booms", (-560, 0, 23), (700, 360, 20)), ("wing", (-110, 0, 50), (190, 1600, 14))], st,
                 (830, -20, (155, 60, 45), 4, 10), [("autopilot", 120, (0, 0, 20), (80, 45, 20)), ("camera", 90, (430, 0, 4), (50, 45, 40))], 480, margin=.12, launch="hand", limit=25, bodies=[boom], camera=((484, 0, 8), (1280, 720), 90, 5), range=(0, 0, -84))


@plane
def anaconda_2060():
    """Span, length, 49 dm2, motor and propeller: ReadyMadeRC, who sold the Anaconda; the rest by eye."""
    c = Craft()
    wing = Panel("wing", [(0, 0, 62, 262, 2, .125), (0, 215, 64, 260, 2, .125), (-8, 640, 76, 236, 1.5, .12), (-34, 990, 90, 176, 0, .11), (-60, 1030, 93, 110, 0, .09)], "clark", .034, main=True, look="foam_grey", controls=[("flap", .24, .5, .24), ("aileron", .54, .93, .24)], control_look="yellow", strips=11, grams=780, tip=.02, bands=[("yellow", .86, .95)])
    tail = Panel("tail", [(-792, 0, 262, 150, 0, .08), (-752, 215, 58, 176, 0, .08)], look="foam_grey", controls=[("vtail", .1, .88, .36)], control_look="yellow", strips=6, grams=110, tip=.02)
    st = hull(c, "foam_grey", [(470, 8, -34, -6, 2), (452, 42, -66, 24, 2.3), (360, 72, -90, 58, 2.8), (180, 80, -96, 82, 3.2), (-60, 80, -92, 98, 3.2), (-200, 64, -62, 88, 2.8), (-300, 36, -22, 58, 2.3), (-326, 26, -10, 46, 2.1)], 44)
    cover(c, "black", st, 390, 90, .72)
    boom = [(120, 6, 30, 42, 2), (100, 13, 23, 50, 2.2), (-920, 11, 25, 48, 2.2), (-938, 5, 31, 42, 2)]
    c.both("carbon", body(smooth_stations(boom), 20).moved((0, 215, 0)))
    p = Prop((-382, 0, 18), 13, 6.5, 860, 14.8, .035, 1.4, 65, pusher=True, motor=(17.5, 34), look="prop")
    mount(c, p, "yellow")
    c.add("graphite", turned([(0, 0), (38, 0), (38, 14), (32, 20), (0, 20)], (270, 0, -112), sides=30)), c.add("dark", turned([(0, -38), (24, -32), (36, -14), (38, 6), (30, 20), (0, 22)], (270, 0, -120), sides=30)), lens(c, (302, 0, -128), 13)
    puck(c, (0, 0, 98), 24, "dark"), antenna(c, (-150, 0, 90), 100), pitot(c, wing.place(.6, 0) - [6, 0, 0], 80), lights(c, wing)
    return Plane("Twin-boom aeroplane of 2.06 m with a tail like a roof, after the Anaconda", 4200, 2060, 16, [wing, tail], [p], c, [("body", (70, 0, -8), (780, 150, 160)), ("booms", (-420, 0, 36), (1000, 450, 26)), ("wing", (-130, 0, 76), (220, 1850, 16))], st,
                 (1250, -20, (170, 70, 60), 4, 15), [("camera", 220, (270, 0, -110), (70, 70, 60)), ("autopilot", 120, (-20, 0, 20), (80, 45, 20))], 620, margin=.12, launch="catapult", limit=25, bodies=[boom], camera=((318, 0, -128), (1280, 720), 60, 20), range=(60, 0, -100))


@plane
def twin_1800():
    """Span, length, weight at most 4.5 to 5.3 kg, motors and propellers: what sellers wrote of the MyTwinDream; the rest by eye."""
    c = Craft()
    wing = Panel("wing", [(0, 0, 78, 252, 2, .125), (0, 250, 80, 250, 2, .125), (-24, 840, 102, 196, .5, .11), (-52, 900, 106, 124, 0, .09)], "clark", .034, main=True, look="foam", controls=[("aileron", .52, .93, .25)], control_look="red", strips=10, grams=620, tip=.02, bands=[("red", .84, .95), ("dark", .82, .835)])
    tail = Panel("tail", [(-690, 0, 52, 150, 0, .08), (-725, 290, 52, 100, 0, .08)], look="foam", controls=[("elevator", .1, .95, .38)], control_look="red", strips=6, grams=85, tip=.03)
    fin = Panel("fin", [(-630, 0, 50, 252, 0, .08), (-745, 0, 270, 138, 0, .08)], both=False, look="foam", controls=[("rudder", .2, .94, .42)], control_look="red", strips=5, grams=55, tip=.03)
    st = hull(c, "foam", [(325, 10, -44, -14, 2), (308, 48, -74, 20, 2.5), (230, 72, -94, 62, 3.2), (80, 76, -98, 88, 3.6), (-220, 74, -88, 94, 3.6), (-420, 54, -44, 82, 3), (-620, 30, 8, 66, 2.6), (-880, 14, 30, 58, 2.2)], 44)
    cover(c, "graphite", st, 240, 30, .74)
    props = [Prop((62, side * 262, 72), 9, 6, 1000, 14.8, .055, 1.0, 35, turn=side, motor=(17.5, 28), look="prop_grey", spinner=14) for side in (1, -1)]
    for p in props:
        mount(c, p)
    c.both("foam", body(smooth_stations([(30, 19, 52, 92, 2.2), (14, 24, 46, 98, 2.3), (-100, 27, 46, 100, 2.2), (-210, 8, 64, 82, 2)]), 28).moved((0, 262, 0)))
    c.add("graphite", pill((306, 0, -8), (44, 60, 44), 5)), lens(c, (330, 0, -8), 14), puck(c, (-60, 0, 96), 22), antenna(c, (-250, 0, 84), 90), pitot(c, wing.place(.62, 0) - [6, 0, 0], 75), lights(c, wing)
    return Plane("Long-range aeroplane of 1.8 m with two motors, after the MyTwinDream", 3900, 1800, 17, [wing, tail, fin], props, c, [("body", (30, 0, -4), (580, 140, 170)), ("back", (-500, 0, 36), (560, 40, 50)), ("wing", (-120, 0, 90), (200, 1600, 16))], st,
                 (1300, -30, (175, 75, 60), 4, 16), [("camera", 90, (290, 0, -8), (50, 50, 45)), ("autopilot", 120, (-60, 0, 20), (80, 45, 20))], 560, margin=.2, launch="catapult", limit=25, camera=((344, 0, -8), (1280, 720), 90, 5), range=(0, 0, -102))


@plane
def ranger_2400():
    """Span, length, motor and propeller: the sellers of the Volantex Ranger 2400; the weight with a camera and a large battery, the wing area and the rest by eye."""
    c = Craft()
    wing = Panel("wing", [(0, 0, 70, 232, 2.5, .115), (0, 560, 74, 230, 2.5, .115), (-26, 1120, 118, 158, .5, .10), (-60, 1200, 130, 90, 0, .09)], "clark", .032, main=True, look="gloss_white", controls=[("flap", .1, .45, .24), ("aileron", .52, .92, .24)], strips=12, grams=700, tip=.02, bands=[("blue", .86, .955), ("blue", .47, .5)])
    tail = Panel("tail", [(-690, 0, 60, 158, 0, .075), (-722, 330, 60, 104, 0, .075)], look="gloss_white", controls=[("elevator", .07, .95, .38)], control_look="blue", strips=6, grams=70, tip=.04)
    fin = Panel("fin", [(-640, 0, 20, 220, 0, .075), (-735, 0, 262, 118, 0, .075)], both=False, look="gloss_white", controls=[("rudder", .2, .92, .4)], control_look="blue", strips=5, grams=45, tip=.03)
    st = hull(c, "gloss_white", [(400, 6, -18, 2, 2), (384, 34, -44, 26, 2.3), (290, 56, -62, 54, 2.6), (110, 62, -68, 74, 3), (-110, 56, -56, 74, 2.8), (-240, 34, -26, 54, 2.5), (-420, 20, -6, 36, 2.2), (-830, 12, 4, 30, 2.1)], 44)
    c.add("glass", body(smooth_stations([(330, 10, 44, 52, 2), (285, 34, 40, 66, 2.3), (200, 42, 50, 78, 2.4), (130, 30, 62, 80, 2.4)]), 32))
    p = Prop((-268, 0, 124), 10, 8, 1050, 11.1, .04, 1.4, 40, pusher=True, motor=(20, 26), look="prop")
    c.add("gloss_white", arm([(-90, 0, 66), (-160, 0, 104), (-234, 0, 124)], [(60, 40), (48, 44), (42, 42)], 2.6))
    mount(c, p, "blue")
    lens(c, (396, 0, -8), 9), puck(c, (40, 0, 76), 20), antenna(c, (-330, 0, 44), 70), pitot(c, wing.place(.6, 0) - [6, 0, 0], 70), lights(c, wing, size=4)
    return Plane("Motor glider of 2.4 m that carries cameras, after the Volantex Ranger 2400", 2300, 2400, 13, [wing, tail, fin], [p], c, [("body", (60, 0, -4), (640, 110, 120)), ("back", (-540, 0, 16), (560, 30, 34)), ("wing", (-100, 0, 90), (180, 1900, 14))], st,
                 (640, -10, (150, 50, 42), 3, 10), [("autopilot", 100, (-60, 0, 20), (80, 45, 20))], 430, margin=.12, launch="hand", limit=25, camera=((404, 0, -8), (1280, 720), 90, 5), range=(0, 0, -70))


@plane
def vtol_2500():
    c = Craft()
    wing = Panel("wing", [(0, 0, 88, 302, 2.5, .125), (0, 450, 90, 300, 2.5, .125), (-52, 1245, 118, 192, .5, .11)], "clark", .035, main=True, look="white", controls=[("aileron", .52, .93, .24)], strips=10, grams=1500, tip=.02, bands=[("orange", .94, .97), ("orange", .42, .44)])
    tail = Panel("tail", [(-930, 0, 400, 170, 0, .09), (-880, 450, 78, 215, 0, .09)], look="white", controls=[("vtail", .06, .86, .34)], control_look="orange", strips=6, grams=230, tip=.01)
    st = hull(c, "white", [(520, 8, -30, -6, 2), (505, 40, -62, 26, 2.3), (400, 82, -90, 66, 2.8), (180, 98, -100, 96, 3.2), (-80, 96, -94, 110, 3.2), (-240, 70, -56, 92, 2.8), (-312, 42, -28, 68, 2.3)], 44)
    boom = [(470, 6, 34, 46, 2), (455, 17, 22, 56, 2.4), (300, 18, 21, 57, 2.4), (-1050, 16, 23, 55, 2.4), (-1080, 6, 34, 46, 2)]
    c.both("carbon", body(smooth_stations(boom), 24).moved((0, 450, 0)))
    lifts = []
    for x in (392, -645):
        for side in (1, -1):
            turn = -1 if (x > 0) == (side > 0) else 1  # front left turns clockwise, as the X500's
            lifts.append(Lift((x, side * 450, 110), turn, 17, 5.8, 42))
            motor(c, (x, side * 450, 58), 25, 38), c.add("dark", pill((x, side * 450, 40), (70, 52, 40), 5))
    lifts = [next(q for q in lifts if (q.at[0] > 0) == f and (q.at[1] > 0) == l) for f, l in ((True, False), (False, True), (True, True), (False, False))]  # PX4's order: front right, rear left, front left, rear right
    for q, t in zip(lifts, (1, 1, -1, -1)):
        q.turn = t
    for y in (1, -1):
        for x in (300, -560):
            c.add("carbon", tube((x, y * 450, 24), (x + (20 if x > 0 else -20), y * 470, -190), 8, 14)), c.add("rubber", pill((x + (20 if x > 0 else -20), y * 470, -196), (40, 22, 18), 4))
    p = Prop((-372, 0, 20), 14, 10, 480, 22.2, .04, 1.4, 60, pusher=True, motor=(24, 38))
    mount(c, p)
    cover(c, "graphite", st, 420, 60, .7), c.add("graphite", turned([(0, 0), (44, 0), (44, 16), (0, 18)], (330, 0, -106), sides=30)), c.add("dark", turned([(0, -50), (32, -42), (46, -18), (48, 6), (38, 24), (0, 26)], (330, 0, -118), sides=32)), lens(c, (372, 0, -128), 17)
    puck(c, (20, 0, 104), 30), antenna(c, (-150, 0, 100), 110), pitot(c, wing.place(.65, 0) - [6, 0, 0], 95), lights(c, wing)
    return Plane("Aeroplane of 2.5 m that takes off upright: four rotors to lift, one to push", 8200, 2490, 20, [wing, tail], [p], c, [("body", (110, 0, 0), (760, 160, 180)), ("left_legs", (-130, 470, -100), (900, 24, 210)), ("right_legs", (-130, -470, -100), (900, 24, 210)), ("wing", (-120, 0, 100), (230, 2000, 18))], st,
                 (2300, -10, (170, 120, 80), 6, 22), [("lift motors", 1000, (-126, 0, 76), (1040, 900, 40)), ("camera", 500, (330, 0, -110), (90, 90, 80)), ("autopilot", 400, (-180, 0, 20), (100, 60, 30))], 900, margin=.11, limit=25, lifts=lifts, bodies=[boom], camera=((392, 0, -128), (1280, 720), 60, 20), range=(100, 0, -102))


if __name__ == "__main__":
    for chosen in sys.argv[1:] or PLANES:
        build(chosen, PLANES[chosen]())

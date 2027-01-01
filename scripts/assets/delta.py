#!/usr/bin/env python3
"""Builds the world `delta`: where a river comes to the sea over flat land, arms that wind between reeds, lagoons and mud, wet meadows, willows, and a spit of sand.
Run library.py, surfaces.py and trees.py first."""
import sys

import cv2
import numpy as np
from scipy.ndimage import gaussian_filter

from river import along, near
from water import shore, water
from wild import A, fbm, kept, line, over, smooth
from wilds import CREDIT, Land

LAND, POINTS = 2560.0, 2049
STEP, m = LAND / (POINTS - 1), POINTS // 2
ARMS = ((line([(-240, 1700), (-180, 1250), (-330, 1020), (-120, 830), (-290, 620), (-60, 470), (-190, 290), (-40, 150), (-130, 10), (30, -130), (-70, -290), (60, -430), (20, -590), (90, -760), (70, -1000), (90, -1500)]), 46, 4.2),
        (line([(-290, 620), (-420, 500), (-360, 380), (-540, 250), (-450, 90), (-640, -40), (-560, -210), (-720, -360), (-660, -540), (-760, -760), (-740, -1100)]), 24, 2.8),
        (line([(-60, 470), (120, 420), (190, 300), (370, 260), (350, 120), (520, 10), (480, -150), (660, -270), (620, -450), (760, -620), (800, -1000)]), 19, 2.4),
        (line([(-540, 250), (-700, 300), (-800, 190), (-960, 200), (-1050, 60), (-1400, 20)]), 11, 1.6),
        (line([(350, 120), (480, 190), (620, 130), (760, 210), (900, 130), (1060, 180), (1400, 90)]), 10, 1.5),
        (line([(30, -130), (150, -170), (210, -290), (330, -330), (350, -460), (440, -560), (430, -720)]), 9, 1.4))


def land():
    y, x = np.mgrid[0:POINTS, 0:POINTS] * STEP - LAND / 2
    y = -y
    noise = lambda widest, seed, *more: fbm(POINTS, LAND, widest, seed, *more)
    n1, n2, n3 = noise(420, 1), noise(110, 2), noise(28, 3)
    coast = y + 690 + 46 * np.sin(x / 260) + 26 * noise(300, 4) + 5 * noise(40, 5)            # above 0: land
    h = .42 + .00042 * np.maximum(coast, 0) + .26 * n1 + .20 * n2 + .07 * n3 + .03 * noise(7, 6)
    # Lagoons: wide and shallow, with torn edges; most near the sea.
    pond = n1 * .55 + .75 * noise(230, 7) + .28 * n2 + .10 * n3 + .5 * smooth(700, 60, coast) - .25
    pools = noise(48, 9) + .35 * n3 + .5 * n2 + .55 * smooth(900, 100, coast) * smooth(-.6, .8, n1)      # a mosaic of small ones
    pond = np.maximum(pond, .55 * (pools - .75))
    lagoon = smooth(.30, .62, pond) * smooth(45, 90, coast)
    flow_u, flow_v, arm = np.zeros_like(h), np.zeros_like(h), np.zeros_like(h)
    bed, bank = np.zeros_like(h), np.zeros_like(h)
    for i, (p, wide, deep) in enumerate(ARMS):
        d, s = near(p, x, y, 6 * wide + 60)
        d = d + .09 * wide * noise(70, 8 + i) + 1.3 * noise(16, 18 + i)
        half = wide / 2
        bed = np.maximum(bed, deep * (1 - np.clip(d / half, 0, 1) ** 2.4) * (d < half))
        bank = np.maximum(bank, np.exp(-np.maximum(d - half, 0) / (.9 * wide + 8)) * (.45 + .008 * wide) * (d >= half))         # what floods leave beside an arm is the highest land
        t = np.gradient(p, axis=0)
        t /= np.linalg.norm(t, axis=1, keepdims=True)
        at = np.clip((s / along(p)[-1] * (len(p) - 1)).astype(int), 0, len(p) - 1)
        fast = (.18 + .010 * wide) * np.clip(1 - (d / half) ** 2, 0, 1) * (d < half)
        new = fast > np.hypot(flow_u, flow_v)
        flow_u, flow_v, arm = np.where(new, t[at, 0] * fast, flow_u), np.where(new, t[at, 1] * fast, flow_v), np.maximum(arm, d < half)
    h = np.maximum(h, .10) * (1 - lagoon) + (-.28 - .55 * smooth(.6, 1.4, pond) + .07 * n3) * lagoon
    h = np.where(bank > .03, np.maximum(h, h * .5 + bank), h)
    # The sea throws up a spit of sand; the arms cut through it.
    spit = 1.5 * np.exp(-((coast - 26) / 20) ** 2) * (1 + .3 * n2 + .12 * n3)
    h = np.where(coast < 70, np.maximum(h * smooth(20, 70, coast), spit), h)
    h = np.where(coast < 12, np.minimum(h, .05 * coast + .35), h)
    h = np.where(coast < -7, -.022 * (-coast) + .25 * np.exp(-((coast + 60 + 10 * n3) / 16) ** 2) + .04 * n3, h)
    mouth = bed * smooth(-260, 0, coast)
    h = np.where(mouth > .05, np.minimum(h, -mouth + .12), h)
    h = np.maximum(h, -14)
    near_pad = np.hypot(x, y - 0)
    pad = smooth(60, 26, near_pad)
    h = h * (1 - pad) + pad * 1.25
    return h, coast, flow_u * (coast > -250), flow_v * (coast > -250), arm, lagoon


if __name__ == "__main__":
    h, coast, fu, fv, arm, lagoon = kept("delta", land)        # the water lies at 0
    L = Land("delta", h, LAND)
    noise, x, y = L.noise, L.x, L.y
    dry = h > 0
    bank = cv2.distanceTransform(dry.astype(np.uint8), cv2.DIST_L2, 5) * STEP
    off = shore(-h, LAND)
    sand = smooth(72, 50, coast + 6 * noise(20, 60)) * smooth(-9999, -9998, coast)
    wetness = smooth(.62, .22, h + .10 * noise(25, 61))
    reed = np.clip(smooth(.95, .35, h + .22 * noise(30, 62)) * smooth(-.62, -.35, h) * (.55 + .55 * smooth(-.7, .5, noise(75, 63) + .3 * noise(12, 64))), 0, 1) * smooth(60, 85, coast) * smooth(70, 90, np.hypot(x, y))
    reed = smooth(.35, .6, reed)
    mud = smooth(.26, .08, h + .06 * noise(12, 65)) * dry * (1 - reed) * (1 - sand)
    salt = smooth(.65, .95, noise(140, 66) + .35 * noise(18, 67) + .20 * noise(5, 68) + .4 * smooth(420, 120, coast)) * (1 - reed) * (1 - sand) * smooth(.15, .3, h)
    grass = over(np.broadcast_to(A([.105, .140, .045]), h.shape + (3,)), A([.215, .205, .095]), smooth(.30, 1.0, h + .30 * noise(50, 70) + .18 * noise(12, 71) + .12 * noise(5, 77))) * np.exp(.11 * noise(10, 72) + .06 * noise(4, 78))[..., None]
    reeds = over(np.broadcast_to(A([.120, .150, .055]), h.shape + (3,)), A([.235, .215, .115]), smooth(-.3, 1.5, noise(45, 73) + .5 * noise(8, 74))) * np.exp(.13 * noise(7, 75) + .07 * noise(3, 76))[..., None]
    shells = A([.430, .375, .285]) * np.exp(.04 * noise(30, 81) + .03 * noise(5, 82))[..., None]
    silt = A([.150, .128, .095]) * np.exp(.10 * noise(20, 83) + .05 * noise(5, 84))[..., None]
    L.lay(silt, 1, "mud", .08)
    L.lay(grass, .95 * dry * (1 - mud), "meadow", .12)
    L.lay(A([.190, .120, .075]) * np.exp(.18 * noise(9, 85))[..., None], .75 * salt, "weeds", .14, sharp=True)             # glasswort turns red on salty ground
    L.lay(silt * 1.1, mud, "mud_cracked", .09, sharp=True)
    L.lay(shells, sand, "sand", .03)
    L.lay(A([.215, .215, .110]), .75 * sand * smooth(.2, .8, noise(9, 86, 1.0, .75) + .9 * smooth(22, 55, coast) - .4) * smooth(8, 20, coast), "grass_dry", .10)
    L.lay(L.colour * .55, smooth(.22, .06, h) * dry, "")
    L.lay(reeds, reed, "reeds", .16, sharp=True)
    floor = over(silt * .8, shells * .75, smooth(40, -20, coast))
    L.lay(floor, ~dry * (1 - reed), "sand_ripples", .03)
    L.lay(A([.060, .075, .028]), ~dry * (1 - reed) * lagoon * smooth(.1, .8, noise(38, 87) + .4 * noise(9, 88)) * .8, "", .10)
    print("land", L.h.min().round(1), L.h.max().round(1), *(f"{k} {v.mean():.3f}" for k, v in dict(reed=reed, mud=mud, sand=sand, salt=salt, water=~dry, lagoon=lagoon).items()))
    L.paint()
    side = smooth(26, 5, bank) * cv2.dilate(arm.astype(np.float32), np.ones((31, 31)))
    grove = smooth(.38, .68, noise(85, 89) + .4 * noise(22, 90))
    L.grow((("white_willow", 11, .6), ("alder", 11, .2), ("white_poplar", 15, .15), ("ash", 13, .12), ("oleaster", 4, .35)),
           np.clip(.85 * side * smooth(.45, .9, h) * grove, 0, 1) * (1 - sand) * smooth(120, 200, coast), 110000)
    if "look" in sys.argv:
        L.seen(sys.argv[-1], (np.maximum(-h, 0), (.55, .32, .55)), (0, -100))
    L.write(dust=False)
    water("delta_water", h - L.zero, LAND, -L.zero, CREDIT, colour=(.026, .040, .028), clear=2.0, fetch=4000, swell=(.22, 34, 85), flow=(fu, fv), open_=np.maximum(smooth(30, -40, coast), .12 * lagoon), far=30000, fine=3, reach=800, middle=(0, -350))

    def sea(p):
        x, y = p[..., 0], p[..., 1]
        return smooth(40, -40, y + 690 + .08 * abs(x) * np.sin(x / 2300)), -L.zero - 20

    L.world((41.66, 36.02, 2), season=6.6, hills=(40, 97, 30), rim=np.maximum(L.h, -L.zero + .3), sea=sea, above=-L.zero + .6, seen=L.photo[:int(L.pixels * .6)], more=("delta_water",))

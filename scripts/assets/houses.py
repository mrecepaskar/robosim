"""Buildings of the library: houses, blocks of flats, shops, halls. Each is a function that gives a Kit; the front looks to -y."""
import numpy as np

from kit import Kit, arc, ball, beam, box, cone, face, path, picture_face, poster, prism, tilted, turned

THINGS = {}


def thing(f):
    THINGS[f.__name__] = f
    return f


def socle(k, x0, x1, y0, y1, high=.35, out=.05, look="concrete"):
    k.box(look, (x0 - out, y0 - out, -.5), (x1 + out, y1 + out, high), skip="c")


def corners(x0, x1, y0, y1):
    return ((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))


def awning(k, spot, x, z, w, out, cloth, drop=.55):
    at, turn = spot(x, z)
    k.add(cloth, *(p.moved(at, turn) for p in (face((0, -out, -drop), (w, -out, -drop), (w, 0, 0), (0, 0, 0)), face((0, 0, -.02), (w, 0, -.02), (w, -out, -drop - .02), (0, -out, -drop - .02)), face((0, -out, -drop - .24), (w, -out, -drop - .24), (w, -out, -drop), (0, -out, -drop)),
                                                          face((w, -out + .01, -drop - .24), (0, -out + .01, -drop - .24), (0, -out + .01, -drop), (w, -out + .01, -drop)))))
    n = int(w / .5)
    k.fine("offwhite", *(face((w * (i + .25) / n, -out - .004, -drop + .006), (w * (i + .75) / n, -out - .004, -drop + .006), (w * (i + .75) / n, -.004, .006), (w * (i + .25) / n, -.004, .006)).moved(at, turn) for i in range(n)))


def board(k, spot, x, z, w, h, name, text, back, front="white"):
    """The name of a shop, lit at night."""
    from PIL import Image, ImageDraw, ImageFont
    size = (1024, max(64, int(1024 * h / w)))
    im = Image.new("RGB", size, back)
    d = ImageDraw.Draw(im)
    f = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", int(size[1] * .62))
    while d.textlength(text, f) > size[0] * .92:
        f = f.font_variant(size=f.size - 2)
    d.text((size[0] / 2, size[1] / 2), text, front, f, anchor="mm")
    material = poster("board_" + name, im)
    at, turn = spot(x, z)
    k.add("anthracite", box((0, -.14, 0), (w, 0, h)).moved(at, turn))
    k.light(material, picture_face((.02, -.145, .02), (w - .04, 0, 0), (0, 0, h - .04)).moved(at, turn), (1, .95, .85), 12)


def flue(k, x, y, z):
    k.fine("zinc", cone((x, y, z - .5), (x, y, z + .5), .07), cone((x, y, z + .5), (x, y, z + .62), .13, .02))


def dish(k, x, y, z):
    k.fine("dark_steel", cone((x, y, z), (x, y, z + .9), .02))
    k.fine("offwhite", turned([(0, 0), (.2, .03), (.36, .1), (.35, .11), (.19, .045), (0, .015)], (0, 0, 0), 20).moved((x, y - .05, z + .75)))


def lamp_on_wall(k, spot, x, z):
    at, turn = spot(x, z, -.12)
    k.fine("anthracite", box((-.06, -.02, -.08), (.06, .12, .1)).moved(at, turn))
    c = np.array(at)
    k.light("lamp", ball(tuple(c + [0, 0, -.12]), .065, 10), (1, .72, .42), 60, 120, 9, tuple(c + [0, 0, -.35]))


@thing
def house_cottage():
    k = Kit("house_cottage", "Cottage with one floor and a tiled roof", "Houses")
    x, y, h = 4.8, 3.6, 2.9
    socle(k, -x, x, -y, y, .3)
    a, b, c, d = corners(-x, x, -y, y)
    s = k.windows("plaster_white", *a, .3, h + .3, [1.15], 1.15, 1.25, 4, doors=[(4.25, .3, 1.05, 2.15)], skip={(1, 0), (2, 0)}, shutters="green", bars=1)
    k.window(k_hole := s, 0, 0, .001, .001) if False else None
    k.door(s, 4.25, .3, 1.05, 2.15, look="green")
    lamp_on_wall(k, s, 5.55, 2.2)
    for wall in (b, d):
        k.windows("plaster_white", *wall, .3, h + .3, [1.15], 1.0, 1.25, 2, shutters="green", bars=1)
    k.windows("plaster_white", *c, .3, h + .3, [1.15], 1.15, 1.25, 3, shutters="green", bars=1)
    top = k.gable("tiles_red", -x, x, -y, y, h + .3, 38, wall="plaster_white")
    k.eaves(-x - .3, x + .3, -y - .48, h - .02, -1, down=[(-x + .1, 0), (x - .1, 0)]), k.eaves(-x - .3, x + .3, y + .48, h - .02, 1)
    k.chimney(2.4, .5, h + 1.6, top + .75)
    k.box("concrete", (-.75, -y - 1.2, -.5), (.95, -y, .16), skip="cB"), k.box("concrete", (-.6, -y - .8, .16), (.8, -y, .3), skip="cB")
    for px in (-1.15, 1.35):  # a roof over the door
        k.fine("wood", beam((px, -y - 1.0, .1), (px, -y - 1.0, 2.55), .1, .1), beam((px, -y - 1.0, 2.05), (px, -y - .1, 2.75), .07, .07))
    k.add("tiles_red", face((-1.4, -y - 1.25, 2.5), (1.6, -y - 1.25, 2.5), (1.6, -y, 3.05), (-1.4, -y, 3.05))), k.add("wood_light", face((-1.4, -y, 2.98), (1.6, -y, 2.98), (1.6, -y - 1.25, 2.43), (-1.4, -y - 1.25, 2.43)), box((-1.4, -y - 1.27, 2.38), (1.6, -y - 1.22, 2.52)))
    return k


@thing
def house_family():
    k = Kit("house_family", "Family house with two floors and a garage", "Houses", 3)
    x, y, f, z0 = 5.2, 4.4, 2.8, .35
    h = z0 + 2 * f
    socle(k, -x, x, -y, y, z0)
    a, b, c, d = corners(-x, x, -y, y)
    look = dict(frame="anthracite", sill="anthracite")
    s = k.windows("plaster_cream", *a, z0, h, [1.25, 1.25 + f], 1.5, 1.35, 3, doors=[(4.6, z0, 1.2, 2.2)], **look)
    k.door(s, 4.6, z0, 1.2, 2.2, look="anthracite", glass=True)
    lamp_on_wall(k, s, 6.1, 2.5)
    k.windows("plaster_cream", *b, z0, h, [1.25, 1.25 + f], 1.1, 1.35, 3, **look)
    s = k.windows("plaster_cream", *c, z0, h, [z0 + f + .02 - 0, 1.25], .9, 1.35, 3, skip={(i, 0) for i in range(3)}, doors=[(1.6, z0, 3.0, 2.25), (6.6, z0 + f, 1.8, 2.2)], **look)
    k.window(s, 1.6, z0, 3.0, 2.25, frame="anthracite", leaves=3, sill=None, look="abd"), k.window(s, 6.6, z0 + f, 1.8, 2.2, frame="anthracite", sill=None, look="abd")
    k.balcony(s, 5.9, z0 + f, 3.2, 1.5, "glass")
    k.windows("plaster_cream", *d, z0, h, [1.25, 1.25 + f], 1.1, 1.35, 2, skip={(0, 0)}, **look)
    top = k.gable("tiles_brown", -x, x, -y, y, h, 35, wall="plaster_cream", over=.6)
    k.eaves(-x - .3, x + .3, -y - .58, h - .35, -1, down=[(x - .15, 0)]), k.eaves(-x - .3, x + .3, y + .58, h - .35, 1, down=[(-x + .15, 0)])
    k.chimney(-1.8, .9, h + 1.7, top + .7, "brick_brown"), dish(k, 3.6, -1.1, h + 2.2), flue(k, 1.2, 1.8, h + 2.0)
    # garage
    g0, g1, gy = x, x + 3.6, -y + 1.2
    k.box("concrete", (g0, gy - .05, -.5), (g1 + .05, y - 1.0, .15), skip="ca")
    s = k.wall("plaster_grey", (g0, gy), (g1, gy), .15, 2.95, [(.45, .15, 2.7, 2.2)], solid=.2)
    k.gate(s, .45, .15, 2.7, 2.2)
    k.windows("plaster_grey", (g1, gy), (g1, y - 1.0), .15, 2.95, [1.7], 1.0, .7, 2, **look), k.wall("plaster_grey", (g1, y - 1.0), (g0, y - 1.0), .15, 2.95)
    k.parapet(g0, g1, gy, y - 1.0, 2.95, .3, wall="plaster_grey")
    k.box("paving", (g0 + .2, gy - 5.5, -.2), (g1 - .1, gy, .04), skip="c"), k.box("paving", (-1.0, -y - 4.3, -.2), (.9, -y, .04), skip="c")
    k.box("concrete", (-.9, -y - 1.1, -.2), (.8, -y, .17), skip="cB")
    return k


@thing
def house_villa():
    k = Kit("house_villa", "Modern villa with flat roofs, large panes and a terrace", "Houses", 4)
    f = 3.1
    k.box("concrete", (-8.2, -5.2, -.5), (8.2, 5.2, .2), skip="c")
    k.box("deck", (-8.2, -9.2, -.3), (4.2, -5.2, .18), skip="c", solid=True)
    look = dict(frame="anthracite", sill=None, look="abd")
    s = k.wall("plaster_white", (-7.5, -4.5), (7.5, -4.5), .2, .2 + f, [(.6, .2, 5.4, 2.6), (6.6, .2, 3.0, 2.6), (12.6, .2, 1.3, 2.45)])
    k.window(s, .6, .2, 5.4, 2.6, leaves=4, **look), k.window(s, 6.6, .2, 3.0, 2.6, leaves=2, **look), k.door(s, 12.6, .2, 1.3, 2.45, look="wood", frame="anthracite")
    lamp_on_wall(k, s, 12.2, 2.3)
    k.windows("plaster_white", (7.5, -4.5), (7.5, 4.5), .2, .2 + f, [1.5], 2.2, .8, 3, **look), k.windows("plaster_white", (7.5, 4.5), (-7.5, 4.5), .2, .2 + f, [1.1], 1.8, 1.5, 4, **look), k.windows("plaster_white", (-7.5, 4.5), (-7.5, -4.5), .2, .2 + f, [.5], 2.6, 2.1, 2, **look)
    k.parapet(-7.5, 7.5, -4.5, 4.5, .2 + f, .35, roof="gravel")
    # upper floor, set back and clad with wood, reaching over the terrace
    z = .2 + f + .35
    s = k.wall("planks", (-3.5, -6.0), (6.5, -6.0), z, z + 3.0, [(.7, z + .1, 4.4, 2.5), (6.1, z + .1, 3.2, 2.5)])
    k.window(s, .7, z + .1, 4.4, 2.5, leaves=3, **look), k.window(s, 6.1, z + .1, 3.2, 2.5, leaves=2, **look)
    k.windows("planks", (6.5, -6.0), (6.5, 3.5), z, z + 3.0, [z + 1.0], 1.4, 1.5, 3, **look), k.windows("planks", (6.5, 3.5), (-3.5, 3.5), z, z + 3.0, [z + 1.0], 1.6, 1.5, 3, **look), k.windows("planks", (-3.5, 3.5), (-3.5, -6.0), z, z + 3.0, [z + .1], 2.4, 2.5, 1, **look)
    k.add("plaster_white", face((-3.5, -4.5, z), (6.5, -4.5, z), (6.5, -6.0, z), (-3.5, -6.0, z)))
    k.parapet(-3.5, 6.5, -6.0, 3.5, z + 3.0, .25, wall="plaster_white", roof="gravel")
    for x in (-3.3, 6.3):
        k.box("concrete", (x - .15, -5.95, .18), (x + .15, -5.65, z), solid=True)
    k.rail([(-7.4, 4.3, z - .3), (-7.4, -4.4, z - .3), (-3.6, -4.4, z - .3)], 1.1, "steel")
    k.box("light_grey", (-8.2, -9.2, .18), (-5.6, -8.9, .75), solid=True)
    k.add("curb", box((-2.8, -14.2, -.2), (4.2, -9.6, .12), "c")), k.add("water", face((-2.5, -13.9, .125), (3.9, -13.9, .125), (3.9, -9.9, .125), (-2.5, -9.9, .125)))
    for x in (-4.6, -3.6):  # deck chairs
        k.fine("offwhite", box((x, -8.4, .42), (x + .62, -7.0, .5)), beam((x + .31, -7.05, .46), (x + .31, -6.45, .92), .62, .07)), k.fine("wood", *(cone((x + u, v, .18), (x + u, v, .43), .025) for u in (.06, .56) for v in (-8.3, -7.1)))
    for u in range(4):  # solar panels
        k.add("solar", face((-2.3 + u * 2.1, -1.5, z + 3.3), (-.4 + u * 2.1, -1.5, z + 3.3), (-.4 + u * 2.1, -.5, z + 3.75), (-2.3 + u * 2.1, -.5, z + 3.75))), k.fine("steel", beam((-2.2 + u * 2.1, -.55, z + 3.0), (-2.2 + u * 2.1, -.55, z + 3.7), .04, .04), beam((-.5 + u * 2.1, -.55, z + 3.0), (-.5 + u * 2.1, -.55, z + 3.7), .04, .04))
    return k


@thing
def house_village():
    k = Kit("house_village", "Village house: a floor of stone, above it one of plaster and timber with a bay, as in Anatolia", "Houses", 5)
    x, y = 5.0, 4.0
    a, b, c, d = corners(-x, x, -y, y)
    s = k.windows("stone", *a, -.4, 2.7, [1.0], .8, 1.0, 4, doors=[(4.2, .05, 1.4, 2.2)], skip={(1, 0), (2, 0)}, deep=.35, solid=.5, frame="wood_dark", sill="wood_dark", bars=2)
    k.door(s, 4.2, .05, 1.4, 2.2, .35, "wood_dark", "wood_dark")
    for w in (b, c, d):
        k.windows("stone", *w, -.4, 2.7, [1.3], .7, .8, 3, deep=.35, solid=.5, frame="wood_dark", sill="wood_dark", bars=2)
    look = dict(frame="wood", sill="wood", shutters=None, bars=2, deep=.1)
    o = .7  # the upper floor reaches out
    s = k.windows("plaster_white", (-x, -y - o), (x, -y - o), 2.85, 5.6, [3.65], .85, 1.45, 7, **look)
    for w in (((x, -y - o), (x, y)), ((x, y), (-x, y)), ((-x, y), (-x, -y - o))):
        k.windows("plaster_white", *w, 2.85, 5.6, [3.65], .85, 1.45, 4, **look)
    k.add("wood_dark", box((-x - .04, -y - o - .04, 2.7), (x + .04, y + .04, 2.86)), box((-x - .05, -y - o - .05, 5.5), (x + .05, y + .05, 5.64)))
    for px in np.linspace(-x + .4, x - .4, 7):
        k.fine("wood_dark", beam((px, -y + .1, 1.95), (px, -y - o + .08, 2.72), .1, .12))
    for px in (-x, x):  # posts at the corners and between the windows
        for py in (-y - o, y):
            k.fine("wood_dark", box((px - .07, py - .07, 2.8), (px + .07, py + .07, 5.55)))
    for i in range(1, 7):
        px = -x + 2 * x * i / 7
        k.fine("wood_dark", box((px - .05, -y - o - .02, 2.86), (px + .05, -y - o + .02, 5.5)))
    top = k.hip("tiles_red", -x, x, -y - o, y, 5.64, 24, over=.85, soffit="planks")
    k.chimney(-2.6, 1.2, 6.2, top + .55, "stone", .7)
    k.box("cobbles", (-2.0, -y - 2.6, -.3), (2.0, -y, .05), skip="c")
    k.fine("wood", box((2.4, -y - .55, .38), (4.3, -y - .2, .44)), *(box((p, -y - .5, 0), (p + .07, -y - .25, .38)) for p in (2.5, 4.13)))
    for px in (-3.2, -2.75):  # pots with geraniums
        k.fine("terracotta", turned([(0, 0), (.12, 0), (.17, .3), (.19, .3), (.19, .34), (.15, .34), (.14, .28), (0, .28)], (px, -y - .4, 0), 16))
    return k


def rural(name, title, wall, roof, wide, deep, floors, seed, frame="white", stairs=False, lean=None, slope=21):
    """A plain house as most of a village are: plaster or bare blocks, a low hipped roof, a flue, a dish, a lean-to at the back."""
    k = Kit(name, title, "Houses", seed)
    x, y, f, z0 = wide / 2, deep / 2, 2.75, .45
    h = z0 + f * floors
    socle(k, -x, x, -y, y, z0, look="stone" if seed % 2 else "concrete")
    a, b, c, d = corners(-x, x, -y, y)
    look, sills = dict(frame=frame, sill="concrete", bars=1), [z0 + .9 + f * i for i in range(floors)]
    at, up = .52 * wide, z0 + f * (floors - 1) if stairs else z0
    n = max(int(wide / 2.4), 3)
    s = k.windows(wall, *a, z0, h, sills, 1.15, 1.2, n, doors=[(at, up, 1.0, 2.1)], skip={(i, floors - 1 if stairs else 0) for i in range(n) if abs((i + .5) * wide / n - at - .5) < 1.35}, **look)
    k.door(s, at, up, 1.0, 2.1, look="wood_dark" if seed % 2 else "green")
    for w in (b, c, d):
        k.windows(wall, *w, z0, h, sills, 1.0, 1.15, 2 if w is not c else n - 1, **look)
    px = -x + at + .5
    if stairs:      # one lives above, the animals below: steps outside lead to a landing
        k.box("concrete", (px - 1.0, -y - 1.5, up - .16), (px + 1.0, -y, up))
        steps = 14
        for i in range(steps):
            k.box("concrete", (px + 1.0 + i * .27, -y - 1.1, up - (i + 2) * up / (steps + 1)), (px + 1.0 + (i + 1) * .27, -y - .05, up - (i + 1) * up / (steps + 1)))
        k.box("concrete", (px - .95, -y - 1.45, -.3), (px - .75, -y - 1.25, up - .16))
        for q in (px - .95, px, px + .95):
            k.fine("dark_steel", beam((q, -y - 1.45, up), (q, -y - 1.45, up + .95), .04, .04))
        k.fine("dark_steel", beam((px - .95, -y - 1.45, up + .95), (px + .95, -y - 1.45, up + .95), .04, .04))
    else:
        k.box("concrete", (px - .9, -y - 1.0, -.3), (px + .9, -y, z0 - .2), skip="c"), k.box("concrete", (px - .7, -y - .6, z0 - .2), (px + .7, -y, z0 - .02), skip="c")
    top = k.hip(roof, -x, x, -y, y, h, slope, over=.55, soffit="planks_grey")
    k.chimney(-.25 * wide, .15 * deep, h + .5, top + .6, "brick_red", .5), flue(k, .22 * wide, .2 * deep, h + .9), dish(k, .3 * wide, -.2 * deep, h + .7)
    if lean:        # for wood and beasts
        x0, x1, y1 = -x + .3, -x + .3 + .62 * wide, y + 3.0
        k.wall(lean, (x1, y), (x1, y1), -.3, 2.2), k.wall(lean, (x1, y1), (x0, y1), -.3, 2.0), k.wall(lean, (x0, y1), (x0, y), -.3, 2.2)
        over = [(x0 - .2, y1 + .25, 2.02), (x1 + .2, y1 + .25, 2.02), (x1 + .2, y, 2.72), (x0 - .2, y, 2.72)]
        k.add("corrugated", face(*over), face(*[(q[0], q[1], q[2] - .03) for q in reversed(over)]))
    return k


@thing
def house_rural_white():
    return rural("house_rural_white", "Plain village house of one floor, white, with a shed behind it", "plaster_white", "tiles_red", 10.5, 7.5, 1, 21, lean="plaster_grey")


@thing
def house_rural_cream():
    return rural("house_rural_cream", "Village house of two floors with steps outside, as in Anatolia", "plaster_cream", "tiles_red", 10.0, 8.5, 2, 22, stairs=True)


@thing
def house_rural_brick():
    return rural("house_rural_brick", "Village house of bare bricks that was never plastered", "brick_hollow", "tiles_brown", 11.5, 8.0, 2, 23, frame="wood", stairs=True, lean="planks_grey")


@thing
def house_rural_rough():
    return rural("house_rural_rough", "Old village house of one floor, with a roof of iron sheets", "plaster_ochre", "corrugated", 9.0, 6.5, 1, 24, frame="wood", lean="stone", slope=15)


@thing
def house_rural_blue():
    return rural("house_rural_blue", "Village house of one floor, painted a pale blue", "plaster_blue", "tiles_brown", 9.5, 7.0, 1, 25)


@thing
def house_earth_roof():
    k = Kit("house_earth_roof", "Old stone house of a village with a flat roof of earth, on which grass grows", "Houses", 26)
    x, y, h = 4.4, 3.2, 2.7
    a, b, c, d = corners(-x, x, -y, y)
    s = k.windows("stone", *a, -.4, h, [1.1], .7, .7, 3, doors=[(3.8, .0, 1.0, 1.9)], skip={(1, 0)}, deep=.4, solid=.5, frame="wood_dark", sill="wood_dark", bars=1)
    k.door(s, 3.8, .0, 1.0, 1.9, .4, "wood_dark", "wood_dark")
    for w in (b, c, d):
        k.wall("stone", *w, -.4, h, solid=.5)
    for px in np.linspace(-x + .4, x - .4, 9):      # the ends of the beams
        k.fine("wood_dark", beam((px, -y - .35, h + .06), (px, y + .35, h + .06), .13, .13))
    # Earth on brushwood, rolled every autumn: no edge of it is straight.
    n, m = 14, 10
    gx, gy = np.linspace(-x - .25, x + .25, n), np.linspace(-y - .25, y + .25, m)
    up = h + .32 + k.rng.uniform(-.05, .05, (m, n)) + .16 * (1 - (gx / x) ** 2)[None] * (1 - (gy / y) ** 2)[:, None]
    for j in range(m - 1):
        for i in range(n - 1):
            k.add("turf_dry", face((gx[i], gy[j], up[j, i]), (gx[i + 1], gy[j], up[j, i + 1]), (gx[i + 1], gy[j + 1], up[j + 1, i + 1])), face((gx[i], gy[j], up[j, i]), (gx[i + 1], gy[j + 1], up[j + 1, i + 1]), (gx[i], gy[j + 1], up[j + 1, i])))
    for i in range(n - 1):
        for yy, j, (p, q) in ((gy[0], 0, (i, i + 1)), (gy[-1], m - 1, (i + 1, i))):
            k.add("earth", face((gx[p], yy, h + .12), (gx[q], yy, h + .12), (gx[q], yy, up[j, q]), (gx[p], yy, up[j, p])))
    for j in range(m - 1):
        for xx, i, (p, q) in ((gx[-1], n - 1, (j, j + 1)), (gx[0], 0, (j + 1, j))):
            k.add("earth", face((xx, gy[p], h + .12), (xx, gy[q], h + .12), (xx, gy[q], up[q, i]), (xx, gy[p], up[p, i])))
    k.add("wood_dark", face((gx[0], gy[-1], h + .12), (gx[-1], gy[-1], h + .12), (gx[-1], gy[0], h + .12), (gx[0], gy[0], h + .12)))
    k.solid((-x, -y, h), (x, y, h + .4))
    flue(k, 1.6, .8, h + .5)
    return k


@thing
def house_ruin():
    k = Kit("house_ruin", "Ruin of a stone house: its roof fell in, its walls crumble", "Houses", 27)
    x, y, thick = 4.6, 3.4, .5
    for (ax, ay), (bx, by), holes in (((-x, -y), (x, -y), ((3.6, 4.8), (7.0, 7.9))), ((x, -y), (x, y), ()), ((x, y), (-x, y), ((2.5, 3.4),)), ((-x, y), (-x, -y), ())):
        long, d = np.hypot(bx - ax, by - ay), np.array((bx - ax, by - ay)) / np.hypot(bx - ax, by - ay)
        inside, steps = np.array((-d[1], d[0])), int(round(long / .31))
        at = np.linspace(0, long, steps + 1)
        # Corners stand longest; between them the wall has slumped, and single stones stick out of its edge.
        slump = 2.75 - 1.5 * np.sin(np.pi * at / long) * k.rng.uniform(.5, 1.1) + .55 * np.sin(at * k.rng.uniform(1.1, 1.9) + k.rng.uniform(0, 6)) * np.sin(np.pi * at / long)
        tops = []
        for i in range(steps):
            u, v = at[i], at[i + 1]
            gap = [h for h in holes if h[0] < (u + v) / 2 < h[1]]
            limit = 9 if not gap else .8 if gap[0][1] - gap[0][0] < 1 else .12
            one = k.rng.normal(0, .07)
            tu, tv = (min(max(slump[j] + one + k.rng.normal(0, .05), .3), limit) for j in (i, i + 1))
            p, q = np.array((ax, ay)) + d * u, np.array((ax, ay)) + d * v
            pi, qi = p + inside * thick, q + inside * thick
            ti, tj = (max(t - k.rng.uniform(0, .22), .1) for t in (tu, tv))       # the inner face is lower here, the outer there
            k.add("stone", face((*p, -.4), (*q, -.4), (*q, tv), (*p, tu)), face((*qi, -.4), (*pi, -.4), (*pi, ti), (*qi, tj)), face((*p, tu), (*q, tv), (*qi, tj), (*pi, ti)),
                  face((*q, -.4), (*qi, -.4), (*qi, tj), (*q, tv)), face((*pi, -.4), (*p, -.4), (*p, tu), (*pi, ti)))
            tops.append((tu + tv) / 2)
        for i in range(0, steps, 5):        # a wall that can be hit in pieces of a metre and a half: a village has many ruins
            high = np.array(tops[i:i + 5])
            if (high > .5).sum() > len(high) / 2:
                both = np.stack([np.array((ax, ay)) + d * at[i], np.array((ax, ay)) + d * at[i + len(high)] + inside * thick])
                k.solid((*both.min(0), 0), (*both.max(0), float(np.median(high))))
    for _ in range(90):       # what fell down, most of it along the walls
        side, r = k.rng.integers(4), k.rng.uniform(.12, .38)
        px, py = (k.rng.uniform(-x, x), (y if side else -y) + k.rng.normal(0, .8)) if side < 2 else ((x if side == 2 else -x) + k.rng.normal(0, .8), k.rng.uniform(-y, y))
        lo = np.array((px, py, -.1))
        k.add("stone", tilted(box(lo - (r, r * .8, .05), lo + (r, r * .8, r * 1.1)), k.rng.uniform(0, 90), (k.rng.normal(0, .3), k.rng.normal(0, .3), 1), lo))
    for _ in range(3):
        px, e = k.rng.uniform(-3, 3), k.rng.uniform(-.8, .8)
        k.add("wood_dark", beam((px, -y + .6, .2), (px + e, y - .5, k.rng.uniform(.9, 2.2)), .14, .14))
    k.add("turf_dry", face((-x, -y, .04), (x, -y, .04), (x, y, .04), (-x, y, .04)))
    return k


@thing
def house_row():
    k = Kit("house_row", "Three terraced houses of brick", "Houses", 6)
    w, y, f = 5.6, 4.6, 2.75
    socle(k, -1.5 * w, 1.5 * w, -y, y, .3)
    h = .3 + 2 * f
    colours = ("blue", "red", "green")
    for i in range(3):
        x0 = (i - 1.5) * w
        s = k.windows("brick_red", (x0, -y), (x0 + w, -y), .3, h, [1.1 + f], 1.05, 1.4, 2, doors=[(.7, .3, 1.0, 2.15), (2.7, 1.0, 1.9, 1.5)], bars=1, reveal="offwhite")
        k.door(s, .7, .3, 1.0, 2.15, look=colours[i]), k.window(s, 2.7, 1.0, 1.9, 1.5, leaves=3, bars=1)
        at, _ = s(.45, 2.62)
        k.add("offwhite", box((at[0], -y - .55, 2.62), (at[0] + 1.5, -y, 2.74))), lamp_on_wall(k, s, 1.95, 2.0)
        k.windows("brick_red", (x0 + w, y), (x0, y), .3, h, [1.1, 1.1 + f], 1.2, 1.3, 2, reveal="offwhite")
        k.chimney(x0 + w - .1 if i < 2 else x0 + w - .6, .8, h + 1.6, h + 4.1, "brick_red", .7)
        if i:
            k.fine("light_grey", box((x0 - .03, -y - .03, .3), (x0 + .03, -y, h)))
        k.add("brick_red", box((x0 + .05, -y - 2.9, -.3), (x0 + w - .05, -y - 2.7, .75), "c")), k.add("concrete", box((x0 + .02, -y - 2.93, .75), (x0 + w - .02, -y - 2.67, .81)))
        k.solid((x0 + .05, -y - 2.9, 0), (x0 + w - .05, -y - 2.7, .8)), k.box("paving", (x0 + .6, -y - 2.7, -.2), (x0 + 1.9, -y, .04), skip="c")
    k.windows("brick_red", (1.5 * w, -y), (1.5 * w, y), .3, h, [1.1 + f], .8, 1.2, 1), k.windows("brick_red", (-1.5 * w, y), (-1.5 * w, -y), .3, h, [1.1 + f], .8, 1.2, 1)
    k.gable("slate", -1.5 * w, 1.5 * w, -y, y, h, 36, over=.35, side=.1, wall="brick_red")
    k.eaves(-1.5 * w, 1.5 * w, -y - .33, h - .15, -1, "black", down=[(-1.5 * w + .1, 0), (1.5 * w - .1, 0)]), k.eaves(-1.5 * w, 1.5 * w, y + .33, h - .15, 1, "black")
    return k


def flats(name, title, floors, colour, accent, seed, wide=18.0, deep=12.0, roof="hip", shop=False, rail="bars"):
    """A block of flats as they stand in Turkish towns: balconies at the front and the back, aerials and solar heaters on the roof."""
    k = Kit(name, title, "Apartments", seed)
    x, y, f, z0 = wide / 2, deep / 2, 2.9, .5 if not shop else 3.6
    h = z0 + floors * f
    levels = [z0 + i * f for i in range(floors)]
    a, b, c, d = corners(-x, x, -y, y)
    k.reach = 160
    if shop:
        socle(k, -x, x, -y, y, .12)
        s = k.wall("concrete_plates", *a, .12, z0, [(.5, .12, 6.6, 2.8), (8.1, .12, 1.8, 2.5), (10.9, .12, 6.6, 2.8)])
        k.shopfront(s, .5, .12, 6.6, 2.8), k.shopfront(s, 10.9, .12, 6.6, 2.8), k.door(s, 8.1, .12, 1.8, 2.5, look="anthracite", frame="anthracite", glass=True)
        awning(k, s, .3, 2.98, 7.0, 1.3, "cloth_red"), awning(k, s, 10.7, 2.98, 7.0, 1.3, "cloth_blue")
        board(k, s, .5, 3.0, 6.6, .52, "bakkal", "MARKET", (150, 20, 24)), board(k, s, 10.9, 3.0, 6.6, .52, "eczane", "ECZANE", (12, 92, 60))
        for w in (b, c, d):
            k.windows("concrete_plates", *w, .12, z0, [2.0], 1.2, .8, 4, frame="anthracite", look="d")
    else:
        socle(k, -x, x, -y, y, z0, look="ashlar")
    # The front: a stair in the middle, on both sides a balcony door and windows on every floor.
    holes, fills = [], []
    for z in levels:
        for m in (0, 1):
            turn = lambda u, w: u if m == 0 else wide - u - w
            for u, w, dz, t, kind in ((.9, 1.5, .9, 1.45, "w"), (3.4, 2.3, .02, 2.3, "d"), (6.2, .9, .9, 1.45, "w")):
                holes.append((turn(u, w), z + dz, w, t)), fills.append((turn(u, w), z + dz, w, t, kind))
        if z > z0 or shop:
            holes.append((wide / 2 - .55, z + 1.5 - f / 2 if z > z0 else z + .4, 1.1, 1.3)), fills.append((*holes[-1], "s"))
    if not shop:
        holes.append((wide / 2 - .9, z0, 1.8, 2.3)), fills.append((*holes[-1], "door"))
    s = k.wall(colour, *a, z0, h, holes)
    for u, z, w, t, kind in fills:
        if kind == "door":
            k.door(s, u, z, w, t, look="anthracite", frame="anthracite", glass=True)
            k.add("offwhite", box((-1.6, -y - 1.5, z + 2.45), (1.6, -y, z + 2.6))), lamp_on_wall(k, s, u + w + .3, z + 1.9)
            k.box("concrete", (-1.5, -y - 1.7, -.5), (1.5, -y, z0), skip="cB", solid=True), k.box("concrete", (-1.5, -y - 2.1, -.5), (1.5, -y - 1.7, z0 * .5), skip="cB", solid=True)
        else:
            k.window(s, u, z, w, t, leaves={"w": 2, "d": 2, "s": 1}[kind] if w < 2 else 3, sill=None if kind == "d" else "offwhite", look="d" if kind == "s" else "abcde")
    for z in levels:
        for u in (2.9, wide - 2.9 - 3.1):
            k.balcony(s, u, z, 3.1, 1.35, rail, accent if rail == "wall" else "anthracite", accent)
        k.add(accent, box((-x - .03, -y - .03, z + f - .28), (x + .03, -y, z + f - .10)))
    for i, z in enumerate(levels):  # split air conditioners
        for u in (2.0, wide - 2.8):
            if k.rng.random() < .55:
                at, turn = s(u, z + .35)
                k.fine("offwhite", box((0, -.34, 0), (.8, -.06, .56)).moved(at, turn)), k.fine("grey", cone((.3, -.345, .28), (.3, -.335, .28), .22, sides=20).moved(at, turn))
    k.windows(colour, *b, z0, h, [z + .9 for z in levels], 1.3, 1.45, 3), k.windows(colour, *d, z0, h, [z + .9 for z in levels], 1.3, 1.45, 3)
    holes, fills = [], []
    for z in levels:
        for m in (0, 1):
            turn = lambda u, w: u if m == 0 else wide - u - w
            for u, w, dz, t in ((1.0, 1.4, .9, 1.45), (4.2, 1.6, .02, 2.3), (7.3, .7, 1.3, .8)):
                holes.append((turn(u, w), z + dz, w, t))
    s = k.wall(colour, *c, z0, h, holes)
    for u, z, w, t in holes:
        k.window(s, u, z, w, t, leaves=1 if w < 1 else 2, sill="offwhite" if t < 2 else None, look="d" if w < 1 else "abcde")
    for z in levels:
        for u in (3.6, wide - 3.6 - 2.8):
            k.balcony(s, u, z, 2.8, 1.2, rail, accent if rail == "wall" else "anthracite", accent)
    if roof == "hip":
        top = k.hip("tiles_red", -x, x, -y, y, h + .15, 27, over=.7)
        k.add("offwhite", box((-x - .7, -y - .7, h), (x + .7, y + .7, h + .15)))
        at = [(px, -2.6 - .0, h + .15 + (y + .7 - 2.6) * np.tan(np.radians(27))) for px in (-4.2, 0, 4.2)]
        k.chimney(-3, 1.4, h + 2.0, top + .5, "plaster_white"), k.chimney(3, 1.4, h + 2.0, top + .5, "plaster_white")
    else:
        k.parapet(-x, x, -y, y, h, .9, wall=colour)
        k.box(colour, (-2.2, -.5, h), (2.2, 3.8, h + 2.7), solid=True, skip="cC"), k.box("bitumen", (-2.4, -.7, h + 2.7), (2.4, 4.0, h + 2.85))
        k.fine("grey", box((-.45, -.54, h + .1), (.45, -.5, h + 2.1)))
        at = [(px, -3.4, h) for px in (-6.4, -3.6, 3.6, 6.4)]
    for px, py, pz in at:  # solar water heaters
        k.fine("steel", *(beam((px + u, py + .9, pz - .1), (px + u, py + .9, pz + 1.35), .04, .04) for u in (-.8, .8)), *(beam((px + u, py - .6, pz - .1), (px + u, py + .9, pz + 1.2), .04, .04) for u in (-.8, .8)))
        k.add("solar", face((px - .95, py - .62, pz + .12), (px + .95, py - .62, pz + .12), (px + .95, py + .85, pz + 1.28), (px - .95, py + .85, pz + 1.28))), k.add("light_grey", face((px - .95, py + .85, pz + 1.25), (px + .95, py + .85, pz + 1.25), (px + .95, py - .62, pz + .09), (px - .95, py - .62, pz + .09)))
        k.add("offwhite", cone((px - .9, py + 1.0, pz + 1.55), (px + .9, py + 1.0, pz + 1.55), .27, sides=20))
    for i in range(4):
        dish(k, -x + 1.5 + i * 1.1, y - 1.2 if roof != "hip" else 0, h + (.0 if roof != "hip" else 2.6))
    return k


@thing
def flats_five():
    return flats("flats_five", "Block of flats with five floors, balconies and a tiled roof", 5, "plaster_ochre", "plaster_white", 11)


@thing
def flats_shop():
    return flats("flats_shop", "Block of flats with four floors over a grocery and a pharmacy", 4, "plaster_rose", "offwhite", 12, shop=True, rail="wall")


@thing
def flats_ten():
    return flats("flats_ten", "Block of flats with ten floors and a flat roof", 10, "plaster_white", "plaster_grey", 13, roof="flat", rail="glass")


@thing
def flats_old():
    return flats("flats_old", "Older block of flats with three floors", 3, "plaster_sage", "plaster_white", 14)


@thing
def office_glass():
    k = Kit("office_glass", "Office building with eight floors behind glass", "Work", 21)
    x, y, f, n = 15.0, 9.0, 3.6, 8
    k.reach = 220
    k.box("paving", (-x - 3, -y - 5, -.4), (x + 3, y + 2, .06), skip="c")
    k.box("concrete", (-x + 1, -y + 1, 0), (x - 1, y - 1, n * f + .4), skip="c"), k.solid((-x, -y, 0), (x, y, n * f + .6))
    g = 1.5
    unit = lambda look: lambda: {look: [face((0, 0, .75), (g, 0, .75), (g, 0, f), (0, 0, f))]}
    for a, b in corners(-x, x, -y, y):
        a, b = np.array(a), np.array(b)
        long, turn = np.linalg.norm(b - a), np.arctan2(*(b - a)[::-1])
        d = (b - a) / long
        for i in range(int(long / g)):
            for j in range(n):
                at = (*(a + d * g * i), j * f + .4)
                k.copy(("glass", 0), lambda: {pane_dark: [face((0, 0, .75), (g, 0, .75), (g, 0, f), (0, 0, f))]}, at, turn, near=1e9, glow=(.92, .97, 1, 4, .3))
                k.copy("spandrel", lambda: {"anthracite": [face((0, 0, 0), (g, 0, 0), (g, 0, .75), (0, 0, .75))]}, at, turn, near=1e9)
        for i in range(int(long / g) + 1):
            p = a + d * min(g * i, long - .001)
            k.fine("steel", box((-.03, -.13, 0), (.03, 0, n * f + .4)).moved((*p, .4), turn))
        for j in range(n + 1):
            k.fine("light_grey", box((-.05, -.17, -.05), (long + .05, 0, .05)).moved((*a, j * f + .4), turn))
    # entrance
    k.box("anthracite", (-3.4, -y - 2.6, 3.3), (3.4, -y, 3.6), solid=True)
    for px in (-3.1, 3.1):
        k.add("steel", cone((px, -y - 2.3, 0), (px, -y - 2.3, 3.3), .11, sides=20)), k.pillar(px, -y - 2.3, 0, 3.3, .11)
    s = lambda u, z, v=0.0: (np.array([-3 + u, -y - .16 + v, z]), 0.0)
    k.shopfront(s, 0, .08, 6, 3.0, frame="steel", every=1.5)
    k.parapet(-x, x, -y, y, n * f + .6, 1.1, wall="anthracite", roof="gravel")
    z = n * f + .6
    k.box("sheet_grey", (-5, -3, z), (5, 4, z + 2.8), solid=True, skip="c")
    for px in (-11.5, -8.5, 8.5, 11.5):  # chillers
        k.box("light_grey", (px - 1.2, -2, z + .2), (px + 1.2, 2.4, z + 1.9), solid=True)
        for py in (-.9, .2, 1.3):
            k.fine("dark_steel", cone((px, py, z + 1.9), (px, py, z + 2.0), .48, sides=24))
    k.fine("steel", cone((0, 0, z + 2.8), (0, 0, z + 8), .06, .02))
    k.light("lamp_red", ball((0, 0, z + 8), .09, 10), (1, .05, .03), 400)
    return k


pane_dark = "<material><ambient>.02 .03 .035 1</ambient><diffuse>.02 .03 .035 1</diffuse><pbr><metal><roughness>0.04</roughness><metalness>0.35</metalness></metal></pbr></material>"


@thing
def school():
    k = Kit("school", "School with three floors and a flagpole", "Public", 22)
    x, y, f, z0 = 22.0, 6.5, 3.4, .6
    h = z0 + 3 * f
    k.reach = 180
    socle(k, -x, x, -y, y, z0, look="ashlar")
    a, b, c, d = corners(-x, x, -y, y)
    rows = [z0 + 1 + i * f for i in range(3)]
    s = k.windows("plaster_cream", *a, z0, h, rows, 2.3, 1.7, 14, doors=[(x - 2.2, z0, 4.4, 2.7)], look="de", leaves=3)
    k.shopfront(s, x - 2.2, z0, 4.4, 2.7, frame="white", every=1.1) if False else None
    for u in (0, 2.2):
        k.door(s, x - 2.2 + u, z0, 2.2, 2.7, look="blue", frame="white", glass=True, step=False)
    k.windows("plaster_cream", *c, z0, h, rows, 2.3, 1.7, 14, look="de", leaves=3), k.windows("plaster_cream", *b, z0, h, rows, 1.2, 1.7, 2), k.windows("plaster_cream", *d, z0, h, rows, 1.2, 1.7, 2)
    for i in range(3):
        k.add("plaster_rose", box((-x - .03, -y - .04, z0 + i * f + .15), (x + .03, -y, z0 + i * f + .8)))
    for i in range(1, 14):
        k.add("plaster_white", box((-x + 2 * x * i / 14 - .2, -y - .16, z0), (-x + 2 * x * i / 14 + .2, -y, h)))
    k.hip("tiles_red", -x, x, -y, y, h, 22, over=.8)
    k.add("offwhite", box((-3.4, -y - 3.0, 3.6), (3.4, -y, 3.9)))
    for px in (-3.1, 3.1):
        k.box("plaster_white", (px - .2, -y - 2.9, 0), (px + .2, -y - 2.5, 3.6), solid=True)
    for i in range(4):
        k.box("concrete", (-3.4, -y - 3.0 - .32 * i, -.3), (3.4, -y - (0 if i == 0 else 2.68 + .32 * i), z0 - .15 * i), skip="cB", solid=True)
    board(k, s, x - 3.0, 4.0, 6.0, .7, "okul", "CUMHURİYET İLKOKULU", (24, 50, 110))
    k.add("steel", cone((-9, -y - 5, 0), (-9, -y - 5, 9), .06, .035)), k.pillar(-9, -y - 5, 0, 9, .06), k.fine("gold", ball((-9, -y - 5, 9.05), .09, 10))
    flag(k, (-9, -y - 4.96, 7.1))
    return k


def flag(k, at, wide=2.4):
    """Turkey's, after the law 2893: a star and crescent on red, two to three."""
    from PIL import Image, ImageDraw
    g = 600
    im = Image.new("RGB", (int(g * 1.5), g), (227, 10, 23))
    d = ImageDraw.Draw(im)
    disc = lambda cx, r, c: d.ellipse((cx - r, g / 2 - r, cx + r, g / 2 + r), c)
    disc(g * .5, g * .25, "white"), disc(g * .5625, g * .2, (227, 10, 23))
    cx = g * (.5625 - .2 + 1 / 3 + .125)
    d.polygon([(cx - g * .125 * (1 if i % 2 == 0 else .382) * np.cos(np.pi * i / 5), g / 2 - g * .125 * (1 if i % 2 == 0 else .382) * np.sin(np.pi * i / 5)) for i in range(10)], "white")
    m = poster("flag_tr", im)
    n, w, h = 16, wide, wide / 1.5
    from gltf import Part, merge
    u = np.linspace(0, 1, n + 1)
    p = lambda z: np.column_stack([u * w, .10 * w * u * np.sin(u * 9), np.full(n + 1, z) - .06 * w * u * u])
    uv = lambda v: np.column_stack([u, np.full(n + 1, v)])
    i = np.arange(n)
    q = np.concatenate([p(0), p(h)])
    slope = np.gradient(q[: n + 1, 1], q[: n + 1, 0])
    nn = np.column_stack([slope, -np.ones(n + 1), np.zeros(n + 1)])
    nn = np.concatenate([nn, nn]) / np.linalg.norm(nn, axis=1).repeat(1)[0]
    f = np.concatenate([np.stack([i, i + 1, i + n + 2], 1), np.stack([i, i + n + 2, i + n + 1], 1)])
    k.add(m, Part("", q + at, nn, np.concatenate([uv(1.0), uv(0.0)]), f), Part("", q + at + np.array([0, .004, 0]), -nn, np.concatenate([uv(1.0), uv(0.0)]), f[:, ::-1]))


@thing
def mosque():
    k = Kit("mosque", "Mosque with a dome, a porch and a minaret", "Public", 23)
    x = 7.0
    z = 7.2
    k.reach = 200
    k.box("ashlar", (-x - .3, -x - .3, -.5), (x + .3, x + .3, .5), skip="c")
    for w in corners(-x, x, -x, x):
        front = w[0][1] == -x and w[1][1] == -x
        k.windows("ashlar", *w, .5, z, [1.6, 4.6], 1.1, 1.9, 4, deep=.35, solid=.6, frame="grey", sill="ashlar", bars=3, look="d", doors=[(x - 1.0, .5, 2.0, 3.1)] if front else ())
        if front:
            s = lambda u, v, t=0.0: (np.array([-x + u, -x + t, v]), 0.0)
            k.door(s, x - 1.0, .5, 2.0, 3.1, .35, "wood_dark", "wood")
    k.add("ashlar", box((-x - .18, -x - .18, z), (x + .18, x + .18, z + .35)))
    r = 6.1
    k.add("ashlar", turned([(r + .35, z + .35), (r + .35, z + 2.2), (r + .15, z + 2.35), (r, z + 2.35)], sides=24, smooth=5))
    for i in range(16):
        a = 2 * np.pi * i / 16
        k.copy("drum", lambda: {"glass_dark": [box((-.35, -.03, 0), (.35, .03, 1.1))], "offwhite": [box((-.42, -.02, -.07), (.42, .06, 1.2))]}, ((r + .38) * np.cos(a), (r + .38) * np.sin(a), z + .75), a + np.pi / 2, near=200)
    k.add("zinc", turned([(r * np.cos(v), z + 2.35 + r * .82 * np.sin(v)) for v in np.linspace(0, np.pi / 2, 16)], sides=56, smooth=60))
    k.solid((-x, -x, 0), (x, x, z + .35)), k.pillar(0, 0, z, z + 5.0, 5.2), k.pillar(0, 0, z + 5, z + 7, 3)
    crescent(k, 0, 0, z + 2.35 + r * .82, 1.0)
    for sx in (-1, 1):  # the small domes at the corners
        for sy in (-1, 1):
            k.add("zinc", turned([(1.2 * np.cos(v), z + .35 + 1.1 * np.sin(v)) for v in np.linspace(0, np.pi / 2, 8)], (sx * (x - 1.2), sy * (x - 1.2), 0), 24, 60))
    # the porch: five bays
    y0, y1, h = -x - 3.4, -x, 4.1
    k.box("ashlar", (-x - .3, y0 - .4, -.5), (x + .3, y1, .45), skip="cB", solid=True)
    n = 5
    g = 2 * x / n
    for i in range(n + 1):
        px = -x + i * g
        k.add("offwhite", turned([(.26, .45), (.26, .6), (.19, .7), (.17, 2.7), (.27, 3.0), (.3, 3.0), (.3, 3.12), (0, 3.12)], (px, y0 + .3, 0), 20)), k.pillar(px, y0 + .3, .4, 3.1, .2)
    for i in range(n):
        c = -x + (i + .5) * g
        curve = [(c + (g / 2 - .22) * np.cos(v), 3.1 + 1.0 * np.sin(v)) for v in np.linspace(np.pi, 0, 13)]
        for yy, way in ((y0 + .08, 1), (y0 + .52, -1)):
            for (xa, za), (xb, zb) in zip(curve, curve[1:]):
                q = [(xa, yy, za), (xb, yy, zb), (xb, yy, h + .3), (xa, yy, h + .3)]
                k.add("ashlar", face(*(q if way > 0 else q[::-1])))
        for (xa, za), (xb, zb) in zip(curve, curve[1:]):
            k.add("ashlar", face((xa, y0 + .52, za), (xb, y0 + .52, zb), (xb, y0 + .08, zb), (xa, y0 + .08, za)))
        k.add("ashlar", box((c - g / 2 - .22, y0 + .08, 3.1), (c - g / 2 + .22, y0 + .52, h + .3)))
        k.add("zinc", turned([(1.25 * np.cos(v), h + .3 + .85 * np.sin(v)) for v in np.linspace(0, np.pi / 2, 9)], (c, (y0 + y1) / 2 + .2, 0), 28, 60))
    k.add("ashlar", box((x - .22, y0 + .08, 3.1), (x + .22, y0 + .52, h + .3))), k.box("ashlar", (-x - .3, y0 - .05, h + .25), (x + .3, y1, h + .42), solid=True)
    # the minaret
    mx, my = x + 1.5, -x + 1.2
    k.add("ashlar", box((mx - 1.3, my - 1.3, -.5), (mx + 1.3, my + 1.3, 6.2), "c"), turned([(1.28, 6.2), (1.0, 8.0), (1.0, 20.2), (1.15, 20.5), (1.75, 21.3), (1.75, 21.45), (1.0, 21.45)], (mx, my, 0), 16, 5), turned([(.82, 21.45), (.82, 25.6), (.95, 25.8), (.95, 26.0), (.8, 26.0)], (mx, my, 0), 16, 5))
    k.add("ashlar", turned([(1.75, 21.45), (1.75, 22.4), (1.62, 22.4), (1.62, 21.45)], (mx, my, 0), 24)), k.add("zinc", turned([(1.0, 26.0), (.9, 26.6), (.08, 32.0), (0, 32.0)], (mx, my, 0), 24, 60))
    k.pillar(mx, my, 6, 26, 1.0), k.solid((mx - 1.3, my - 1.3, 0), (mx + 1.3, my + 1.3, 6.2)), k.pillar(mx, my, 21.2, 22.4, 1.75), k.pillar(mx, my, 26, 32, .5)
    crescent(k, mx, my, 32.0, .7)
    k.light("lamp", turned([(1.8, 22.42), (1.85, 22.5), (1.78, 22.52)], (mx, my, 0), 24), (1, .85, .55), 60, 300, 20, (mx, my - 2.2, 22.8))
    return k


def crescent(k, x, y, z, s):
    k.add("gold", cone((x, y, z - .1), (x, y, z + .9 * s), .05 * s, .03 * s), ball((x, y, z + .3 * s), .14 * s, 12), ball((x, y, z + .62 * s), .1 * s, 12))
    outer, inner = arc((x, y, z + 1.25 * s), .34 * s, -235, 55, 20), arc((x, y, z + 1.33 * s), .26 * s, -228, 48, 20)
    for side in (-.02, .02):
        for (a, b, c, d) in zip(outer, outer[1:], inner[1:], inner):
            q = [tuple(np.array(p) + [0, side, 0]) for p in (a, b, c, d)]
            k.add("gold", face(*(q if side < 0 else q[::-1])))


@thing
def fuel_station():
    k = Kit("fuel_station", "Filling station: a roof over four pumps, a shop, a price board", "Public", 24)
    k.box("asphalt", (-15, -13, -.3), (15, 8, .04), skip="c")
    # the shop
    s = k.wall("plaster_white", (-7, 2), (7, 2), .04, 3.9, [(1, .1, 9.4, 2.7), (11.3, .1, 1.7, 2.4)])
    k.shopfront(s, 1, .1, 9.4, 2.7), k.door(s, 11.3, .1, 1.7, 2.4, look="anthracite", frame="anthracite", glass=True, step=False)
    board(k, s, .6, 3.0, 12.8, .7, "istasyon", "ROBOSIM ENERJİ", (190, 60, 12))
    for a, b in (((7, 2), (7, 7.5)), ((7, 7.5), (-7, 7.5)), ((-7, 7.5), (-7, 2))):
        k.windows("plaster_white", a, b, .04, 3.9, [2.4], 1.2, .7, 2, frame="anthracite", look="d")
    k.parapet(-7, 7, 2, 7.5, 3.9, .4)
    # the roof
    k.box("white", (-9, -10.5, 5.0), (9, -.5, 5.7), solid=True), k.add("orange", box((-9.03, -10.53, 5.25), (9.03, -.47, 5.45), "cC"))
    for px in (-5, 5):
        for py in (-8.2, -2.8):
            k.box("light_grey", (px - .22, py - .22, 0), (px + .22, py + .22, 5.0), solid=True)
        k.add("curb", box((px - .75, -8.9, -.1), (px + .75, -2.1, .19), "c")), k.solid((px - .75, -8.9, 0), (px + .75, -2.1, .19))
        for py in (-6.8, -4.2):
            pump(k, px, py, .19)
    for px in (-6, -2, 2, 6):
        for py in (-8, -5.5, -3):
            k.light("lamp", box((px - .35, py - .35, 4.96), (px + .35, py + .35, 5.0), "C"), (.95, .97, 1), 260, 900 if (px, py) in ((-6, -5.5), (2, -5.5)) else 0, 22, (px, py, 4.7))
    # prices
    from PIL import Image, ImageDraw, ImageFont
    im = Image.new("RGB", (400, 1000), (28, 30, 34))
    d, big, small = ImageDraw.Draw(im), ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 92), ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 44)
    d.rectangle((0, 0, 400, 230), (190, 60, 12)), d.text((200, 90), "ROBOSIM", "white", small, anchor="mm"), d.text((200, 150), "ENERJİ", "white", small, anchor="mm")
    for i, (n, v) in enumerate((("BENZİN 95", "45.90"), ("MOTORİN", "44.75"), ("LPG", "24.10"))):
        d.text((200, 300 + i * 235), n, (200, 200, 200), small, anchor="mm"), d.text((200, 395 + i * 235), v, (255, 190, 60), big, anchor="mm")
    m = poster("prices", im)
    k.box("anthracite", (-13.4, -11.6, 0), (-11.4, -11.3, 5.4), solid=True)
    k.light(m, picture_face((-13.38, -11.605, .4), (1.96, 0, 0), (0, 0, 4.9)), (1, .95, .9), 10), k.light(m, picture_face((-11.42, -11.295, .4), (-1.96, 0, 0), (0, 0, 4.9)), (1, .95, .9), 10)
    return k


def pump(k, x, y, z):
    k.box("white", (x - .35, y - .5, z), (x + .35, y + .5, z + 1.75), solid=True), k.add("orange", box((x - .37, y - .52, z + 1.75), (x + .37, y + .52, z + 2.05)))
    for side in (-1, 1):
        k.add("black", box((x + side * .35, y - .3, z + 1.15), (x + side * .36, y + .3, z + 1.6)))
        for v in (-.38, .38):
            k.fine("rubber", path([(x + side * .37, y + v, z + 1.0), (x + side * .52, y + v, z + .55), (x + side * .46, y + v * .8, z + .3), (x + side * .37, y + v * .7, z + .35)], .018, 6)), k.fine("green" if v < 0 else "black", box((x + side * .37, y + v - .05, z + .95), (x + side * .47, y + v + .05, z + 1.12)))


@thing
def shop_corner():
    k = Kit("shop_corner", "Bakery with a flat above it", "Public", 25)
    x, y = 4.6, 4.2
    socle(k, -x, x, -y, y, .12)
    s = k.wall("planks_white", (-x, -y), (x, -y), .12, 3.3, [(.5, .3, 5.4, 2.4), (6.7, .12, 1.5, 2.6)])
    k.shopfront(s, .5, .3, 5.4, 2.4, frame="green"), k.door(s, 6.7, .12, 1.5, 2.6, look="green", frame="green", glass=True)
    awning(k, s, .3, 2.95, 8.6, 1.5, "cloth_green"), board(k, s, .5, 2.98, 8.2, .5, "firin", "TAŞ FIRIN · EKMEK", (22, 60, 40), (240, 215, 150))
    for a, b in (((x, -y), (x, y)), ((x, y), (-x, y)), ((-x, y), (-x, -y))):
        k.windows("brick_brown", a, b, .12, 3.3, [1.7], 1.0, 1.0, 2, look="d")
    for w in corners(-x, x, -y, y):
        k.windows("brick_brown", *w, 3.3, 6.2, [4.2], 1.1, 1.5, 3, shutters="wood" if w[0][1] == -y == w[1][1] else None, bars=1, reveal="offwhite")
    k.add("offwhite", box((-x - .06, -y - .06, 3.3), (x + .06, y + .06, 3.48)))
    top = k.hip("tiles_brown", -x, x, -y, y, 6.2, 30, over=.45)
    k.chimney(1.6, 1.4, 7.0, top + .7)
    for px in (-3.4, -1.6):  # tables in front
        k.fine("wood", turned([(0, .72), (.36, .72), (.36, .75), (0, .75)], (px, -y - 1.6, 0), 24)), k.fine("dark_steel", cone((px, -y - 1.6, 0), (px, -y - 1.6, .72), .025), turned([(0, 0), (.22, 0), (.2, .03), (0, .03)], (px, -y - 1.6, 0), 16))
    return k


@thing
def kiosk():
    k = Kit("kiosk", "Kiosk for newspapers and drinks", "Public", 26)
    x, y = 1.6, 1.1
    k.box("concrete", (-x - .1, -y - .1, -.3), (x + .1, y + .1, .1), skip="c")
    s = k.wall("teal", (-x, -y), (x, -y), .1, 2.6, [(.3, 1.05, 2.6, 1.15)], deep=.1, solid=.1)
    k.shopfront(s, .3, 1.05, 2.6, 1.15, frame="white", every=1.3)
    k.add("light_grey", box((-x + .1, -y - .35, .98), (x - .1, -y, 1.04)))
    for a, b in (((x, -y), (x, y)), ((x, y), (-x, y)), ((-x, y), (-x, -y))):
        k.wall("teal", a, b, .1, 2.6, solid=.1)
    k.box("white", (-x - .5, -y - .8, 2.6), (x + .5, y + .3, 2.78), solid=True), board(k, s, .2, 2.24, 2.8, .32, "bufe", "BÜFE", (16, 80, 88))
    awning(k, s, .1, 2.58, 3.0, 1.0, "cloth_green", .35)
    return k


@thing
def barn():
    k = Kit("barn", "Barn of red boards with a hay loft", "Farm", 31)
    x, y, h = 8.0, 5.0, 4.0
    socle(k, -x, x, -y, y, .3, look="stone")
    s = k.windows("planks_red", (-x, -y), (x, -y), .3, h, [1.7], .9, .9, 6, bars=1, frame="white", sill="white", look="d")
    k.windows("planks_red", (x, y), (-x, y), .3, h, [1.7], .9, .9, 6, bars=1, frame="white", sill="white", look="d")
    top = h + 5 * np.tan(np.radians(42))
    for sx in (-1, 1):
        a, b = ((x, -y), (x, y)) if sx > 0 else ((-x, y), (-x, -y))
        s = k.wall("planks_red", a, b, .3, h, [(3.2, .3, 3.6, 3.4)], deep=.1)
        at, turn = s(3.2, .3)
        for u in (0, 1.8):  # gates with a cross
            put = lambda p: p.moved(at, turn)
            k.add("planks_red", put(box((u, .02, 0), (u + 1.79, .08, 3.4))))
            k.fine("white", *(put(q) for q in (box((u, 0, 0), (u + .14, .03, 3.4)), box((u + 1.65, 0, 0), (u + 1.79, .03, 3.4)), box((u, 0, 0), (u + 1.79, .03, .14)), box((u, 0, 3.26), (u + 1.79, .03, 3.4)), box((u, 0, 1.63), (u + 1.79, .03, 1.77)),
                                              beam((u + .1, .015, .1), (u + 1.7, .015, 1.7), .03, .12), beam((u + .1, .015, 3.3), (u + 1.7, .015, 1.7), .03, .12))))
    k.gable("sheet_grey", -x, x, -y, y, h, 42, over=.5, side=.4, wall="planks_red", ridge="steel")
    for sx in (-1, 1):  # the loft
        k.add("wood_dark", box((sx * x - .02, -.7, h + .9), (sx * x + .02 + sx * .02, .7, h + 2.3))), k.fine("white", *(box((sx * x + sx * .02, a0, b0), (sx * x + sx * .06, a1, b1)) for a0, b0, a1, b1 in ((-.8, h + .8, -.7, h + 2.4), (.7, h + .8, .8, h + 2.4), (-.8, h + 2.3, .8, h + 2.4), (-.8, h + .8, .8, h + .9))))
        k.fine("wood", beam((sx * x, 0, h + 3.1), (sx * (x + 1.2), 0, h + 3.1), .14, .16))
    k.fine("steel", turned([(.28, 0), (.28, .5), (.42, .55), (0, .95)], (0, 0, top + .1), 16))
    return k


@thing
def greenhouse():
    k = Kit("greenhouse", "Greenhouse with beds of vegetables", "Farm", 32)
    x, r, wall = 12.0, 4.0, 1.4
    outline = [(-r, 0), (-r, wall)] + [(-r * np.cos(v), wall + 2.4 * np.sin(v)) for v in np.linspace(0, np.pi, 13)][1:-1] + [(r, wall), (r, 0)]
    for a in np.arange(-x, x + .1, 2.0):
        k.fine("steel", path([(a, p, q) for p, q in outline], .03, 6)) if abs(a) < x else k.add("steel", path([(a, p, q) for p, q in outline], .035, 6))
    k.fine("steel", *(cone((-x, p, q), (x, p, q), .02, sides=6) for p, q in outline[1:-1:2]))
    k.add("foil", *(face((x, a, b), (-x, a, b), (-x, c, d), (x, c, d)) for (a, b), (c, d) in zip(outline, outline[1:])))
    for sx in (-1, 1):
        q = [(sx * x, p, h) for p, h in outline]
        k.add("foil", face(*(q[::-1] if sx > 0 else q)))
    k.solid((-x, -r, 0), (x, -r + .1, 2.6)), k.solid((-x, r - .1, 0), (x, r, 2.6)), k.solid((-x, -r, wall + 1.6), (x, r, wall + 2.4)), k.solid((-x, -r, 0), (-x + .1, r, 3)), k.solid((x - .1, -r, 0), (x, r, 3))
    for y in (-2.9, -1.0, 1.0, 2.9):
        k.box("soil", (-x + .6, y - .5, -.1), (x - .6, y + .5, .22), skip="c")
        for px in np.arange(-x + 1, x - .9, .75):
            k.copy("plant", lambda: {"cloth_green": [ball((0, 0, .45), .26, 8), ball((.12, .1, .75), .2, 8), ball((-.08, -.06, 1.0), .16, 8)], "wood_light": [cone((0, 0, 0), (0, 0, 1.4), .012, sides=5)], "red": [ball((.22, 0, .55), .045, 6), ball((-.1, .22, .7), .045, 6)]}, (px, y, .2), px * 7, near=70)
    return k


@thing
def garage():
    k = Kit("garage", "Garage for two cars", "Houses", 33)
    x, y = 3.4, 3.2
    socle(k, -x, x, -y, y, .12)
    s = k.wall("plaster_grey", (-x, -y), (x, -y), .12, 2.8, [(.4, .12, 2.75, 2.2), (3.65, .12, 2.75, 2.2)])
    k.gate(s, .4, .12, 2.75, 2.2), k.gate(s, 3.65, .12, 2.75, 2.2)
    for a, b in (((x, -y), (x, y)), ((x, y), (-x, y)), ((-x, y), (-x, -y))):
        k.windows("plaster_grey", a, b, .12, 2.8, [1.6], .9, .6, 2)
    k.parapet(-x, x, -y, y, 2.8, .3, wall="plaster_grey")
    return k


@thing
def shed():
    k = Kit("shed", "Garden shed of boards", "Houses", 34)
    x, y = 1.6, 1.2
    s = k.wall("planks", (-x, -y), (x, -y), 0, 2.1, [(.35, .05, .85, 1.85), (1.8, 1.0, .9, .7)], deep=.06, solid=.08)
    k.door(s, .35, .05, .85, 1.85, .06, "planks", "wood_dark", step=False), k.window(s, 1.8, 1.0, .9, .7, .06, "wood_dark", sill="wood_dark", bars=1, look="d")
    for a, b in (((x, -y), (x, y)), ((x, y), (-x, y)), ((-x, y), (-x, -y))):
        k.wall("planks", a, b, 0, 2.1, solid=.08)
    k.gable("bitumen", -x, x, -y, y, 2.1, 24, over=.2, side=.2, thick=.05, wall="planks", ridge="black")
    return k


@thing
def warehouse():
    k = Kit("warehouse", "Warehouse with loading docks", "Work", 35)
    x, y, h = 20.0, 12.0, 8.5
    k.reach = 200
    k.box("concrete", (-x - .05, -y - .05, -.5), (x + .05, y + .05, 1.2), skip="c")
    docks = [(4 + i * 5.2, 1.2, 3.0, 3.2) for i in range(6)]
    s = k.wall("sheet_white", (-x, -y), (x, -y), 1.2, h, [*docks, (37.0, 1.2, 1.1, 2.2)], deep=.12)
    for i, (u, z, w, t) in enumerate(docks):
        k.gate(s, u, z, w, t, .12, "light_grey", .55)
        at, turn = s(u, z)
        k.add("rubber", *(q.moved(at, turn) for q in (box((-.3, -.5, 0), (0, 0, t + .3)), box((w, -.5, 0), (w + .3, 0, t + .3)), box((0, -.5, t), (w, 0, t + .3)), box((.2, -.18, -.45), (.5, 0, -.05)), box((w - .5, -.18, -.45), (w - .2, 0, -.05)))))
        k.fine("yellow", *(q.moved(at, turn) for q in (box((-.32, -.51, 0), (-.24, 0, t)), box((w + .24, -.51, 0), (w + .32, 0, t)))))
        lamp_on_wall(k, s, u + w / 2, z + t + .9)
    k.door(s, 37.0, 1.2, 1.1, 2.2, .12, "grey", "anthracite", step=False)
    k.box("concrete", (16.6, -y - 1.5, 0), (18.6, -y, 1.2), skip="cB", solid=True)
    for i in range(6):
        k.box("concrete", (15.0 + i * .28, -y - 1.5, 0), (16.6, -y, .2 * (i + 1)), skip="cB", solid=True)
    k.rail([(16.7, -y - 1.45, 1.2), (18.5, -y - 1.45, 1.2), (18.5, -y, 1.2)], 1.05, "yellow", 1.2, .018)
    for a, b in (((x, -y), (x, y)), ((x, y), (-x, y)), ((-x, y), (-x, -y))):
        k.windows("sheet_white", a, b, 1.2, h, [6.4], 3.0, 1.1, 5, deep=.08, frame="grey", sill=None, look="d", leaves=3)
    for w in corners(-x, x, -y, y):
        a, b = w
        k.add("blue", box((0, -.05, 0), (np.hypot(*np.subtract(b, a)), 0, .9)).moved((*a, h - 1.2), np.arctan2(b[1] - a[1], b[0] - a[0])))
    k.parapet(-x, x, -y, y, h, .4, wall="sheet_white")
    for px in (-13, -4.5, 4.5, 13):
        k.box("light_grey", (px - 1, -3, h + .1), (px + 1, 1.5, h + 1.6)), k.add("glass_dark", box((px - .9, 4, h), (px + .9, 8, h + .35)))
    k.solid((-x, -y, 0), (x, y, 1.2))
    return k


@thing
def guard_house():
    k = Kit("guard_house", "Gatekeeper's cabin with a barrier", "Work", 36)
    x, y = 1.5, 1.3
    k.box("curb", (-x - .6, -y - .6, -.2), (x + .6, y + .6, .15), skip="c", solid=True)
    s = k.wall("sheet_white", (-x, -y), (x, -y), .15, 2.65, [(.35, 1.05, 2.3, 1.2)], deep=.06, solid=.08)
    k.window(s, .35, 1.05, 2.3, 1.2, .06, "anthracite", 2, "anthracite", look="d")
    for a, b, door in (((x, -y), (x, y), 1), ((x, y), (-x, y), 0), ((-x, y), (-x, -y), 0)):
        long = np.hypot(b[0] - a[0], b[1] - a[1])
        t = k.wall("sheet_white", a, b, .15, 2.65, [(1.5, .15, .85, 2.1), (.3, 1.05, 1.0, 1.2)] if door else [(.35, 1.05, long - .7, 1.2)], deep=.06, solid=.08)
        k.window(t, *((.3, 1.05, 1.0, 1.2) if door else (.35, 1.05, long - .7, 1.2)), .06, "anthracite", 1 if door else 2, "anthracite", look="d")
        k.door(t, 1.5, .15, .85, 2.1, .06, "grey", "anthracite", True, False) if door else None
    k.box("anthracite", (-x - .35, -y - .35, 2.65), (x + .35, y + .35, 2.85), solid=True)
    k.box("orange", (-x + .1, -y - 1.6, 0), (-x + .5, -y - 1.2, 1.05), solid=True)
    k.box("white", (-x + .45, -y - 1.45, .88), (-x + 5.6, -y - 1.35, .98), solid=True), k.fine("red", *(box((-x + .8 + i * .8, -y - 1.455, .875), (-x + 1.2 + i * .8, -y - 1.345, .985)) for i in range(6)))
    return k


@thing
def building_shell():
    k = Kit("building_shell", "Building under construction: frame of concrete, three floors, half of the walls", "Work", 37)
    x, y, f = 9.0, 6.0, 3.1
    for i in range(4):
        z = i * f
        k.box("concrete", (-x, -y, z - .22), (x, y, z), solid=True) if i < 3 else k.box("concrete", (-x, -y, z - .22), (2, y, z), solid=True)
        if i < 3:
            for px in (-x + .2, -3, 3, x - .2):
                for py in (-y + .2, 0, y - .2):
                    k.box("concrete", (px - .2, py - .2, z), (px + .2, py + .2, z + f - .22), solid=True, skip="cC")
    for z, a, b, holes in ((0, (-x + .4, -y + .1), (-3.2, -y + .1), [(1.6, .9, 1.6, 1.3)]), (0, (-3.2 + .4, -y + .1), (2.8, -y + .1), [(1.8, 0, 1.6, 2.2)]), (0, (x - .1, -y + .4), (x - .1, -.2), [(2, .9, 1.4, 1.3)]), (f, (-x + .4, -y + .1), (-3.2, -y + .1), [(1.6, .9, 1.6, 1.3)]),
                           (0, (2.8, y - .1), (-2.8, y - .1), [(2, .9, 1.4, 1.3)]), (0, (-x + .1, -.2), (-x + .1, -y + .4), []), (f, (-x + .1, y - .4), (-x + .1, .2), [(2, .9, 1.4, 1.3)])):
        k.wall("blocks", a, b, z, z + f - .22, holes=[(u, z + v, w, h) for u, v, w, h in holes], deep=.19, solid=.19)
        d = np.subtract(b, a) / np.linalg.norm(np.subtract(b, a))
        inside = np.array([-d[1], d[0]]) * .19
        k.wall("blocks", np.add(b, inside), np.add(a, inside), z, z + f - .22, holes=[(np.linalg.norm(np.subtract(b, a)) - u - w, z + v, w, h) for u, v, w, h in holes], deep=0.001, solid=0)
    for px in (-x + .2, -3, 3, x - .2):  # starter bars
        for py in (-y + .2, 0, y - .2):
            z = 3 * f if px < 2 else 2 * f + f - .22
            k.fine("rust", *(cone((px + u, py + v, z - .1), (px + u, py + v, z + .8), .012, sides=5) for u in (-.13, .13) for v in (-.13, .13)))
    for i in range(2):  # stairs
        for s in range(9):
            k.box("concrete", (4 + s * .3, 1, i * f + s * f / 9 - .1), (4.3 + s * .3 + .02, 2.4, i * f + (s + 1) * f / 9), solid=True)
    k.box("planks", (-6, -y - 2.2, 0), (-4, -y - 1.1, .5), solid=True), k.box("blocks", (-2.5, -y - 2.6, 0), (-.9, -y - 1.6, 1.1), solid=True), k.box("blocks", (-.6, -y - 2.5, 0), (.6, -y - 1.6, .7), solid=True)
    for v in np.arange(-x + .3, x, 1.8):
        k.fine("rust", cone((v, -y + .1, 2 * f), (v, -y + .1, 2 * f + 1.05), .022)), k.fine("planks", box((v, -y + .07, 2 * f + .95), (min(v + 1.8, x), -y + .11, 2 * f + 1.08)))
    return k

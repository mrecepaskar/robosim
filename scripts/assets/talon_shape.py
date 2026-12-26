"""The shape of the X-UAV Talon of 1718 mm span, measured from photographs of the maker and of shops: see docs/talon.md.
Millimetres; x forwards, y left, z up, from the leading edge at the root of the wing."""
import numpy as np
from scipy.interpolate import PchipInterpolator

from gltf import Part
from shapes import loft

SPAN, LENGTH = 1718.0, 1100.0
# The wing: y, leading edge x and z, trailing edge x and z, thickness of the airfoil.
WING = np.array([
    (0, 8, 4, -321, -18, .125), (84, 8, 4, -321, -18, .125), (247, 8, 4, -320, -17, .125), (336, 5, 4, -319, -16, .124), (445, -1, 4, -317, -16, .122), (544, -12, 4, -314, -16, .120),
    (593, -23, 3, -312, -16, .119), (642, -37, 3, -310, -16, .117), (692, -54, 2, -308, -15, .115), (731, -69, 2, -306, -13, .112), (761, -82, 3, -304, -11, .108), (791, -101, 5, -302, -8, .102),
    (811, -118, 7, -298, -5, .096), (830, -140, 10, -290, 0, .088), (845, -167, 13, -276, 5, .078), (854, -192, 14, -255, 9, .065), (859, -215, 14, -232, 12, .05)], float)
AILERON = (334.0, 715.0)  # along the span
AILERON_HINGE = 0.785  # share of the chord at the inner end; the groove runs straight
CAMBER, CAMBER_AT = 0.035, 0.40
# One half of the V-tail: y, z and x of the leading and of the trailing edge, thickness.
TAIL = np.array([(40, -31, -411, -643, .095), (61, -18, -430, -651, .095), (257, 105, -603, -728, .085), (274, 116, -622, -738, .08), (283, 121, -640, -744, .07), (290, 126, -672, -751, .05)], float)
TAIL_HINGE = ((55, -590), (266, -700))  # y, x
TAIL_ANGLE, TAIL_INCIDENCE = np.radians(32.6), np.radians(-1.9)  # nose up is positive; within a degree
# The body: x, half width, top, height of the widest place, bottom, roundness above and below, how much narrower it is at the bottom.
BODY = np.array([
    (324, 55, 3, -51, -105, 2.05, 2.05, 0), (308, 59, 5, -51, -108, 2.1, 2.1, 0), (289, 62.5, 6.5, -50, -111, 2.2, 2.2, .03), (250, 67, 8.5, -48, -116, 2.4, 2.4, .1), (200, 72, 10, -46, -122, 2.7, 2.6, .18),
    (160, 75, 10.5, -44, -127, 2.9, 2.8, .23), (60, 80, 10, -41, -138, 3.4, 3.0, .32), (0, 82, 8, -40, -145, 3.8, 3.0, .37), (-100, 83, 6, -40, -156, 4.6, 3.0, .43), (-200, 82, 0, -40, -167, 4.4, 2.8, .5),
    (-300, 76, -8, -42, -178, 4.0, 2.6, .57), (-352, 71, -8, -43, -184, 3.6, 2.5, .61), (-366, 69, 14, -43, -186, 2.5, 2.4, .64), (-430, 60, 10, -43, -193, 2.2, 2.3, .72), (-500, 53, 5, -43, -200, 2.05, 2.1, .81),
    (-560, 48, 2, -43, -206, 2.0, 2.0, .88), (-600, 46, 0, -43, -206, 2.0, 2.0, .88), (-630, 44, -1, -43, -167, 2.0, 2.0, .7), (-660, 43, -2, -44, -125, 2.0, 2.0, .3), (-690, 41, -3, -44, -86, 2.0, 2.0, 0), (-712, 41, -3, -44, -85, 2.0, 2.0, 0)], float)
RING, TAIL_END, NOSE_SEAM = 324.0, -712.0, 289.0
AXIS, DOME = -51.0, 48.0  # height of the middle of the nose; how far the dome stands out


def table(rows, at):
    return np.array([PchipInterpolator(np.r_[rows[:, 0]], rows[:, k])(at) for k in range(1, rows.shape[1])]).T


def body_ring(x, n=48, grow=0.0):
    """Points around the body, counter-clockwise seen from the front of the right half: (y, z)."""
    order = BODY[::-1]
    w, top, mid, low, above, below, taper = table(order, x)
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    c, s = np.cos(a), np.sin(a)
    p = np.where(s >= 0, above, below)
    y = (w + grow) * np.sign(c) * np.abs(c) ** (2 / p)
    z = np.where(s >= 0, top + grow - mid, mid - low + grow) * np.sign(s) * np.abs(s) ** (2 / p)
    y = y * (1 - taper * np.clip(-z / (mid - low), 0, 1))
    return np.column_stack([y, mid + z])


def body(x0=RING, x1=TAIL_END, steps=None, n=48, grow=0.0):
    xs = steps if steps is not None else np.unique(np.concatenate([np.linspace(x0, x1, 60), BODY[(BODY[:, 0] < x0) & (BODY[:, 0] > x1), 0], [x0, x1]]))[::-1]
    return np.array([np.column_stack([np.full(n, x), body_ring(x, n, grow)]) for x in xs])


def airfoil(share=(0.0, 1.0), thick=.12, camber=CAMBER, n=26, blunt=.004):
    """Around a section from above the end to below it: shares of the chord back from the nose, and up."""
    t = share[0] + (share[1] - share[0]) * (1 - np.cos(np.linspace(0, np.pi, n))) / 2
    half = 5 * thick * (.2969 * np.sqrt(t) - .126 * t - .3516 * t ** 2 + .2843 * t ** 3 - .1036 * t ** 4) + blunt / 2 * t
    m = CAMBER_AT
    mean = np.where(t < m, camber / m ** 2 * (2 * m * t - t ** 2), camber / (1 - m) ** 2 * (1 - 2 * m + 2 * m * t - t ** 2))
    return np.concatenate([np.column_stack([t, mean + half])[::-1], np.column_stack([t, mean - half])[1:]])


def wing_edges(y):
    return table(WING, np.abs(y))


def aileron_x(y):
    """x of the hinge of the aileron: a straight line."""
    le, _, te = table(WING, AILERON[0])[:3]
    return np.interp(np.abs(y), AILERON, [le + AILERON_HINGE * (te - le), -257.0])


def wing_section(y, share=(0.0, 1.0), n=26):
    le_x, le_z, te_x, te_z, thick = wing_edges(y)
    o = airfoil(share, thick, n=n)
    chord = np.hypot(le_x - te_x, le_z - te_z)
    ux, uz = (te_x - le_x) / chord, (te_z - le_z) / chord
    return np.column_stack([le_x + chord * (o[:, 0] * ux + o[:, 1] * uz), np.full(len(o), float(y)), le_z + chord * (o[:, 0] * uz - o[:, 1] * ux)])


def tail_section(d, share=(0.0, 1.0), n=18):
    """d: the y of the place on the left half."""
    z, le, te, thick = table(TAIL, d)
    o = airfoil(share, thick, camber=0, n=n)
    chord = le - te
    s, c = np.sin(TAIL_ANGLE), np.cos(TAIL_ANGLE)
    up = chord * (o[:, 1] + (0.5 - o[:, 0]) * np.tan(TAIL_INCIDENCE))
    return np.column_stack([le - chord * o[:, 0], d - up * s, z + up * c])


def tail_hinge_share(d):
    _, le, te, _ = table(TAIL, d)
    return float((le - np.interp(d, *zip(*TAIL_HINGE))) / (le - te))


def mirrored(part):
    """The right one of a left part."""
    f = np.array([1, -1, 1.0])
    return Part(part.material, part.p * f, part.n * f, part.uv, part.index[:, ::-1])


def wing_share(y):
    """Where the hinge of the aileron lies, as a share of the chord."""
    le, _, te = wing_edges(y)[:3]
    return float((le - aileron_x(y)) / (le - te))


def side_of_wing(x, y, below=False):
    """Height of the upper or lower side of the wing."""
    o = wing_section(y, n=40)
    o = o[39:][::-1] if below else o[:40]
    return float(np.interp(x, o[:, 0], o[:, 2])) if o[0, 0] <= x <= o[-1, 0] else -1e3


def top_of_body(x, y):
    w, top, mid, _, above, _, _ = table(BODY[::-1], x)
    return float(mid + (top - mid) * max(1 - min(abs(y) / w, 1) ** above, 0) ** (1 / above))


def side_of_body(x, z):
    """Half width of the body at a height."""
    w, top, mid, low, above, below, taper = table(BODY[::-1], x)
    share, p = (z - mid) / ((top - mid) if z > mid else (mid - low)), above if z > mid else below
    return float(w * max(1 - min(abs(share), 1) ** p, 0) ** (1 / p) * (1 - taper * max(-share, 0)))


def top(x, y):
    return max(top_of_body(x, y), side_of_wing(x, y))


WING_YS = np.concatenate([np.linspace(0, 700, 15), WING[WING[:, 0] > 700, 0]])


def whole():
    """Simple parts, to lay over the photographs."""
    wing = loft([wing_section(y) for y in WING_YS])
    tail = loft([tail_section(d) for d in np.concatenate([np.linspace(40, 257, 5), TAIL[3:, 0]])])
    a = np.linspace(0, np.pi / 2, 9)
    dome = loft([np.column_stack([np.full(32, RING + DOME * np.sin(t)), 51 * max(np.cos(t), .02) * np.cos(b), AXIS + 51 * max(np.cos(t), .02) * np.sin(b)]) for t in a for b in [np.linspace(0, 2 * np.pi, 32, endpoint=False)]])
    return {"body": [loft(body())], "wing": [wing, mirrored(wing)], "tail": [tail, mirrored(tail)], "dome": [dome]}

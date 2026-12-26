"""Stencilled letters and a small globe as flat pieces, drawn here for the markings of vehicles."""
import numpy as np

SLANT = 0.18
# Convex pieces with four corners; the height of a letter is 1. Width, pieces.
LETTERS = {
    "T": (.74, [[(0, .77), (.74, .77), (.74, 1), (.05, 1)], [(.26, 0), (.50, 0), (.50, .70), (.26, .70)]]),
    "A": (.74, [[(0, 0), (.23, 0), (.23, .54), (0, .54)], [(0, .61), (.23, .61), (.33, .77), (.18, 1)], [(.18, 1), (.33, .77), (.42, .77), (.54, 1)], [(.54, 1), (.42, .77), (.50, .66), (.74, .76)],
                [(.74, .69), (.50, .59), (.50, 0), (.74, 0)], [(.28, .26), (.45, .26), (.45, .46), (.28, .46)]]),
    "L": (.64, [[(0, .37), (.23, .37), (.23, 1), (0, 1)], [(0, .30), (.23, .30), (.32, .23), (.20, 0)], [(.20, 0), (.60, 0), (.64, .23), (.32, .23)]]),
    "N": (.74, [[(0, 0), (.23, 0), (.23, .62), (0, .74)], [(0, .82), (.23, .69), (.31, .77), (.18, 1)], [(.18, 1), (.31, .77), (.42, .77), (.54, 1)], [(.54, 1), (.42, .77), (.50, .66), (.74, .78)], [(.74, .71), (.50, .59), (.50, 0), (.74, 0)]]),
    "U": (.74, [[(0, .37), (.23, .37), (.23, 1), (0, 1)], [(0, .30), (.23, .30), (.33, .23), (.20, 0)], [(.20, 0), (.33, .23), (.42, .23), (.54, 0)], [(.54, 0), (.42, .23), (.50, .33), (.74, .25)], [(.74, .32), (.50, .40), (.50, 1), (.74, 1)]]),
    "V": (.74, [[(0, .50), (.23, .43), (.23, 1), (0, 1)], [(0, .43), (.23, .36), (.40, .25), (.30, 0)], [(.30, 0), (.40, .25), (.50, .36), (.74, .30)], [(.74, .37), (.50, .43), (.50, 1), (.74, 1)]]),
    "X": (.84, [[(0, 0), (.27, 0), (.84, 1), (.57, 1)], [(0, .92), (.27, 1), (.37, .74), (.24, .52)], [(.46, .27), (.59, .49), (.84, .08), (.57, 0)]]),
    "-": (.34, [[(0, .40), (.34, .40), (.34, .62), (0, .62)]]),
}


def text(word, spacing=.09):
    """[(letter, pieces)] with the whole word from 0 to 1 along and 0 to 1 upwards; "O" stays empty for the globe. Also the middle of the O and the length in heights."""
    out, at, globe = [], 0.0, None
    for c in word:
        if c == "O":
            globe, at = at + .5, at + 1.0 + spacing
            continue
        wide, pieces = LETTERS[c]
        out.append((c, [np.array([(at + x + SLANT * y, y) for x, y in p]) for p in pieces]))
        at += wide + spacing
    length = at - spacing + SLANT
    f = np.array([1 / length, 1])
    return [(c, [p * f for p in q]) for c, q in out], None if globe is None else (globe + SLANT / 2) / length, length


def round_piece(x, y, rx, ry=None, wobble=(), turn=0.0, n=22):
    """A closed line around a middle, as pieces with four corners. wobble: (waves, share, phase)."""
    a = np.linspace(0, 2 * np.pi, n + 1)
    r = 1 + sum(k * np.cos(w * a + f) for w, k, f in wobble) if wobble else np.ones_like(a)
    p = np.column_stack([r * rx * np.cos(a), r * (ry or rx) * np.sin(a)]) @ np.array([[np.cos(turn), np.sin(turn)], [-np.sin(turn), np.cos(turn)]]) + [x, y]
    m = np.array([x, y], float)
    return [np.array([m, p[i], p[i + 1], p[i + 2]]) for i in range(0, n, 2)]


def globe(x, y=.5, r=.58):
    """Blue, white and dark pieces in heights of a letter."""
    dark = []  # claws that hold it from two sides
    for side in (1, -1):
        for k in range(3):
            a = np.radians(122 + 24 * k) + (0 if side > 0 else np.pi)
            dark += round_piece(x + .76 * r * np.cos(a), y + .76 * r * np.sin(a), .25 * r, .055 * r, turn=a + .5, n=12)
    blue = round_piece(x, y, r * .95)
    white = (round_piece(x - .24 * r, y + .42 * r, .30 * r, .24 * r, ((3, .22, .5), (5, .12, 0))) + round_piece(x + .34 * r, y - .30 * r, .26 * r, .36 * r, ((3, .20, 2), (4, .12, 0)), .5)
             + round_piece(x - .40 * r, y - .34 * r, .15 * r, .20 * r, ((3, .2, 1),), -.4) + round_piece(x + .52 * r, y + .38 * r, .16 * r, .11 * r, ((4, .2, 0),)))
    return blue, white, dark

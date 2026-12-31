#!/usr/bin/env python3
"""Films one tree without wind, in a wind and at night: it stands still, it sways slowly, the night is dark from its first second on,
its leaves neither flicker nor change at once while the camera flies, no crown vanishes when one comes near, no branch ends as a bare spike,
and in a take every tree keeps its mesh.
The crowns of a wood do not grow through each other.

    scripts/trees_test.py [FOLDER]      needs the built Unreal project; about three minutes, one picture card"""
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import time

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
OUT = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else ROOT + "/logs/trees_test")
failures = 0


def check(what, ok, seen):
    global failures
    failures += not ok
    print(f"{'ok  ' if ok else 'FAIL'} {what}: {seen}", flush=True)


def film(name, wind="", sun="-0.45 0.55 -0.75", way="6 -34 -10 6 0 0 16 60\n7.5 -34 -10 6 0 0 16 60\n", trees=(("oriental_plane", 0),)):
    """The pictures, grey. trees: species and their x."""
    os.makedirs(OUT, exist_ok=True)
    world, path, video = (f"{OUT}/{name}{end}" for end in (".sdf", ".txt", ".mp4"))
    size = 200 + 4 * max(x for _, x in trees)
    stand = "".join(f'<include><uri>model://tree_{one}</uri><name>{one}</name><pose>{x} 0 0 0 0 0</pose></include>' for one, x in trees)
    with open(world, "w") as f:
        f.write(f"""<sdf version="1.9" xmlns:robosim="https://robosim.dev"><world name="{name}">
<robosim:weather sky="clear" season="summer"/>{wind}
<physics type="ode"><max_step_size>0.004</max_step_size><real_time_factor>1</real_time_factor></physics>
<light name="sun" type="directional"><pose>0 0 100 0 0 0</pose><direction>{sun}</direction><diffuse>0.9 0.9 0.9 1</diffuse></light>
<model name="floor"><static>true</static><link name="l"><visual name="v"><geometry><plane><size>{size} {size}</size></plane></geometry></visual></link></model>
{stand}</world></sdf>""")
    with open(path, "w") as f:
        f.write(way)
    if os.path.exists(video):
        os.remove(video)
    log = f"{OUT}/{name}.log"
    with open(log, "w") as f:
        run = subprocess.Popen(["bash", "-c", f'. "{ROOT}/scripts/env.sh"; exec "{ROOT}/scripts/run_unreal.sh" "$@"', "film", world, "-RenderOffscreen", "-ResX=960", "-ResY=540", "-nosound",
                                f"-RobosimPath={path}", f"-RobosimVideo={video}", "-RobosimVideoLines=540", "-RobosimTakes"], stdin=subprocess.DEVNULL, stdout=f, stderr=f,
                               start_new_session=True, env=dict(os.environ, GZ_PARTITION=f"trees_test_{os.getpid()}", XDG_STATE_HOME=OUT + "/state"))
    limit = time.monotonic() + 150
    while run.poll() is None and time.monotonic() < limit and "Video skipped" not in open(log, errors="replace").read():
        time.sleep(0.3)
    if run.poll() is None:
        os.killpg(run.pid, signal.SIGTERM)
        try:
            run.wait(20)
        except subprocess.TimeoutExpired:
            os.killpg(run.pid, signal.SIGKILL)
    said = open(log, errors="replace").read()
    broken = re.findall(r"[^\n]*(?:Failed to compile Material|error: reference)[^\n]*", said)
    check(f"{name}: the materials compile", not broken, broken[:1] or "yes")
    pictures, source = [], cv2.VideoCapture(video)
    while (got := source.read())[0]:
        pictures.append(cv2.cvtColor(got[1], cv2.COLOR_BGR2GRAY).astype(np.float32))
    if len(pictures) < 60:
        sys.exit(f"FAIL {name}: only {len(pictures)} pictures, see {log}")
    return pictures


def moved(pictures):
    """How much the crown differs after half a second, grey levels."""
    a, b = (cv2.GaussianBlur(pictures[k][60:330, 250:710], (0, 0), 1.5) for k in (45, 75))
    return float(np.abs(a - b).mean())


def pace(pictures):
    """How often the crown swings, in Hz: half of the power of its motion along the picture is slower than that."""
    seen = [p.astype(np.uint8) for p in pictures[45::4]]
    at = cv2.goodFeaturesToTrack(seen[0][60:330, 250:710], 400, .02, 6) + np.float32([250, 60])
    way, good = [at[:, 0]], np.ones(len(at), bool)
    for a, b in zip(seen, seen[1:]):
        at, found, _ = cv2.calcOpticalFlowPyrLK(a, b, at, None, winSize=(21, 21), maxLevel=3)
        good &= found[:, 0] > 0
        way.append(at[:, 0])
    x = np.array(way)[:, good, 0]
    t = np.linspace(-1, 1, len(x))
    x = x - np.stack([np.polyval(np.polyfit(t, one, 1), t) for one in x.T], 1)
    x = x[:, x.std(0) > .25]
    power = (np.abs(np.fft.rfft(x * np.hanning(len(x))[:, None], 1024, axis=0)) ** 2).sum(1)
    return float(np.fft.rfftfreq(1024, 4 / 60)[np.searchsorted(np.cumsum(power) / power.sum(), .5)])


def flicker(pictures):
    """What differs between two pictures after the motion of the camera is taken away, as a share of its edges, for an airy crown before the sky has more of them; and the largest share of the crown in which much changes at once."""
    small = [p[190:350, 380:580].astype(np.uint8) for p in pictures[8:]]
    y, x = np.mgrid[0:160, 0:200].astype(np.float32)
    left, edges, sudden = [], [], []
    for a, b in zip(small, small[1:]):
        flow = cv2.calcOpticalFlowFarneback(b, a, None, .5, 3, 21, 3, 7, 1.5, 0)
        off = cv2.absdiff(cv2.remap(a, x + flow[..., 0], y + flow[..., 1], cv2.INTER_CUBIC), b)[10:-10, 10:-10].astype(np.float32)
        b = b.astype(np.float32)
        edges.append(np.hypot(cv2.Sobel(b, cv2.CV_32F, 1, 0) / 8, cv2.Sobel(b, cv2.CV_32F, 0, 1) / 8)[10:-10, 10:-10].mean())
        left.append(off.mean()), sudden.append((cv2.blur(off, (9, 9)) > 25).mean())
    return float(np.mean(left) / np.mean(edges)), float(max(sudden))


def filled(picture):
    """How much of its outline a bough of a far tree fills when it is 28 pixels large. One without gaps looks like a single huge leaf."""
    cover = cv2.imread(picture, cv2.IMREAD_UNCHANGED)[1536:, 512:1024, 3].astype(np.float32) / 255
    small = cv2.resize(cover, (28, 28), interpolation=cv2.INTER_AREA)
    drawn = np.clip((1.3 * small - 0.2) / 0.6, 0, 1)
    outline = np.zeros(small.shape, np.uint8)
    cv2.fillConvexPoly(outline, cv2.convexHull(cv2.findNonZero((drawn > 0.3).astype(np.uint8))), 1)
    return drawn[outline > 0].mean()


def points(file):
    """The places and the texture coordinates of a mesh."""
    rows = {"v": [], "vt": []}
    for line in open(file):
        key, *rest = line.split(None, 3)
        if key in rows:
            rows[key].append(line.split()[1:4 if key == "v" else 3])
    return [np.array(rows[key], float) for key in ("v", "vt")]


def triangles(file):
    """The places of the corners of each triangle, and their texture coordinates."""
    at, uv = points(file)
    corners = np.array([[[int(n or 0) - 1 for n in c.split("/")[:2]] for c in line.split()[1:4]] for line in open(file) if line.startswith("f ")])
    return at[corners[..., 0]], uv[corners[..., 1]]


def girth(file, sheet, low, high):
    """Half the width of a crown in its lower, middle and upper part, the heights in metres of its ends given: of what one sees of it, not of the clear corners of its pictures."""
    p, t = triangles(file)
    size = np.linalg.norm(np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]), axis=1)
    rng = np.random.default_rng(1)
    one, a, b = rng.choice(len(p), 300000, p=size / size.sum()), np.sqrt(rng.random(300000)), rng.random(300000)
    w = np.stack([1 - a, a * (1 - b), a * b], 1)[:, :, None]
    p, t = (p[one] * w).sum(1), (t[one] * w).sum(1) % 1
    t[:, 1] = 1 - t[:, 1]     # a file of the kind OBJ counts from below
    p = p[sheet[(t[:, 1] * (len(sheet) - 1)).astype(int), (t[:, 0] * (len(sheet) - 1)).astype(int), 3] > 128]
    return np.array([np.percentile(np.hypot(*p[abs((p[:, 2] - low) / (high - low) - part) < .12][:, :2].T), 92) for part in (.25, .5, .75)])


for name in ("nordmann_fir", "oriental_beech"):
    crown = f"{ROOT}/assets/models/tree_{name}/meshes/tree_crown"
    sheet = cv2.imread(f"{ROOT}/assets/models/tree_{name}/textures/{name}_sheet.png", cv2.IMREAD_UNCHANGED)
    ends = np.percentile(points(crown + ".obj")[0][:, 2], [.5, 99.5])
    ratio = girth(crown + "_far1.obj", sheet, *ends) / girth(crown + ".obj", sheet, *ends)
    check(f"{name}: from afar the crown is as wide as near by", 0.75 < ratio.min() and ratio.max() < 1.25, " ".join(f"{r:.2f}" for r in ratio))
    up = points(f"{ROOT}/assets/models/tree_{name}/meshes/tree_stem.obj")[1][:, 1]
    sky = np.floor((1 - up) / 128)     # a file of the kind OBJ counts from below
    check(f"{name}: its wood knows how much of the sky it sees", sky.min() >= 1 and sky.max() <= 16 and len(set(sky)) > 4, f"{sky.min():.0f} to {sky.max():.0f}")

for name in ("black_sea", "oak"):
    files = [f"{ROOT}/assets/models/forest_{name}_trees/meshes/{one}" for one in os.listdir(f"{ROOT}/assets/models/forest_{name}_trees/meshes") if one.endswith("_crown.obj.instances")]
    at = np.vstack([np.loadtxt(one, ndmin=2)[:, :2] for one in files])
    twice = len(at) - len(np.unique(np.round(at, 1), axis=0))
    check(f"forest_{name}: no two trees in one place", twice < 1e-3 * len(at), f"{twice} of {len(at)}")


def holes_in_grass(name):
    """The share of a meadow around the origin without a tuft of grass within a metre: there one sees smooth ground, like a pond."""
    from scipy.spatial import cKDTree
    folder = f"{ROOT}/assets/models/forest_{name}_floor/meshes"
    tufts = cKDTree(np.vstack([np.loadtxt(f"{folder}/{one}", ndmin=2)[:, :2] for one in os.listdir(folder) if one.startswith("grass") and one.endswith(".instances")]))
    spots = np.random.default_rng(1).uniform(-60, 60, (40000, 2))
    near = tufts.query_ball_point(spots, 4)
    meadow = np.array([len(one) for one in near]) > 60     # below the trees there are fewer
    holes = 0
    for k in np.flatnonzero(meadow & (tufts.query(spots)[0] > 1)):
        way = tufts.data[near[k]] - spots[k]
        way = way[np.hypot(*way.T) < 2.4]
        holes += len(set((np.arctan2(way[:, 1], way[:, 0]) // (np.pi / 4)).astype(int))) == 8     # with grass on all sides: a road is no hole
    return holes / meadow.sum()


share = holes_in_grass("black_sea")     # what is left lies below single trees
check("forest_black_sea: no holes in the grass of its meadow", share < .0012, f"{share:.2%}")
sheets = [cv2.imread(f"{ROOT}/assets/models/tree_{name}/textures/{name}_sheet.png", cv2.IMREAD_UNCHANGED) for name in ("dead_spruce", "oriental_spruce")]
near = cv2.imread(f"{ROOT}/assets/models/tree_nordmann_fir/textures/nordmann_fir_sheet.png", cv2.IMREAD_UNCHANGED)[:1536, :1536].astype(float)
light = ((near[..., :3] / 255) ** 2.2 @ [.1, .6, .3])[near[..., 3] > 200]
check("on a twig of a fir one tells needles and shoots apart, it is no lobed leaf", light.std() / light.mean() > 0.7, f"contrast {light.std() / light.mean():.2f}")
boughs = [s[s.shape[0] * 3 // 4:, s.shape[1] // 4:s.shape[1] * 3 // 4] for s in sheets]     # the lowest quarter of the sheet holds pictures of whole boughs
holes = lambda b: float((cv2.morphologyEx((b[..., 3] > 128).astype(np.uint8), cv2.MORPH_CLOSE, np.ones((31, 31))) > (b[..., 3] > 128)).sum() / (b[..., 3] > 128).sum())
dead, alive = map(holes, boughs)
check("from afar one sees through the boughs of a dead spruce", dead > .6 and dead > 1.5 * alive, f"gaps {dead:.2f} of the wood, of a living one {alive:.2f}")
twigs = [np.median(p[p[..., 3] > 128][:, :3].mean(1)) for p in (sheets[0][:len(sheets[0]) * 3 // 4], boughs[0])]
check("and they are as bright as its twigs near by", .75 < twigs[1] / twigs[0] < 1.33, f"{twigs[1] / twigs[0]:.2f}")


def longest(p):
    """The longest edge of each triangle."""
    e = np.stack([p[:, 1] - p[:, 0], p[:, 2] - p[:, 1], p[:, 0] - p[:, 2]], 1)
    return e[np.arange(len(e)), np.linalg.norm(e, axis=2).argmax(1)]


def spike(name):
    """How far the end of a branch is from the nearest spray at most, in lengths of a spray."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    from scipy.spatial import cKDTree
    wood, sprays = (triangles(f"{ROOT}/assets/models/{name}/meshes/tree_{part}.obj")[0] for part in ("stem", "crown"))
    spots, which = np.unique(np.round(wood.reshape(-1, 3), 3), axis=0, return_inverse=True)
    which = which.reshape(-1, 3)
    branch = connected_components(coo_matrix((np.ones(2 * len(which)), (which[:, :2].T.ravel("F"), which[:, 1:].T.ravel("F"))), (len(spots), len(spots))))[1]
    start = np.unique(branch[which[:, 0]], return_index=True)[1]
    ends = wood[[*start[1:] - 1, len(wood) - 1]].mean(1)     # a tube is written from where it begins to its tip
    long = np.median(np.linalg.norm(longest(sprays), axis=1))
    places = np.concatenate([sprays.reshape(-1, 3), sprays.mean(1)])
    return cKDTree(places).query(ends)[0].max() / long


for name in ("tree_hornbeam_young", "tree_oriental_beech", "tree_pedunculate_oak", "tree_sessile_oak_young"):
    far = spike(name)
    check(f"{name}: no branch ends as a bare spike", far < .75, f"at most {far:.2f} of a spray away")


def afloat(name):
    """Share of the twigs whose foot touches no wood: in summer leaves hide that, in winter they hang in the air."""
    from scipy.spatial import cKDTree
    folder = f"{ROOT}/assets/models/{name}/meshes/tree_"
    foot = triangles(folder + "crown.obj")[0][::4, :2].mean(1)
    steps = np.linspace(0, 1, 9)[:, None, None]
    wood = triangles(folder + "stem.obj")[0]
    along = np.concatenate([wood[:, a] * steps + wood[:, b] * (1 - steps) for a, b in ((0, 1), (1, 2), (2, 0))]).reshape(-1, 3)
    return (cKDTree(along).query(foot)[0] > .08).mean()


for name in ("tree_oriental_beech", "tree_sweetgum", "tree_sessile_oak_young", "tree_birch"):
    share = afloat(name)
    check(f"{name}: bare twigs sit on branches", share < .05, f"{share:.0%} hang in the air")


def tresses(name):
    """Of a weeping tree: how high above the ground its shoots end and how far below their twigs, metres, and by how much the two differ from what the wind is told."""
    at, uv = triangles(f"{ROOT}/assets/models/{name}/meshes/tree_crown.obj")
    hangs = (np.floor(uv[..., 0]) - 1) / 4
    down = hangs.max(1) - hangs.min(1) - np.ptp(at[..., 2], axis=1)
    return float(np.percentile(at[..., 2], 3)), float(hangs.max()), float(np.median(np.abs(down)))


low, long, off = tresses("tree_weeping_willow")
check("the shoots of a weeping willow hang free, and one sees its trunk below them", 1 < low < 4.5 and long > 4 and off < .25, f"end {low:.1f} m above the ground, up to {long:.1f} m long, off by {off:.2f} m")


def leaf(name, level):
    """How many times as large as they are the leaves of a crown are drawn there."""
    sys.path.insert(0, ROOT + "/scripts/assets")
    import trees
    p, t = triangles(f"{ROOT}/assets/models/tree_{name}/meshes/tree_crown_far{level}.obj")
    size = lambda q: np.sqrt(abs(np.cross(q[:, 1] - q[:, 0], q[:, 2] - q[:, 0])))
    one = trees.SPECIES[name]
    whole = (1 - t[..., 1] % 1).mean(1) > .75
    shows = np.where(whole, np.where(t[..., 0].mean(1) < .5, *trees.pictured(one)), 1) * 4 * trees.reaches(one)     # metres in a sheet of such pictures
    return float(np.median(np.sqrt(np.linalg.norm(np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]), axis=1)) / size(t) / shows))


for name in ("oriental_beech", "sessile_oak", "oriental_spruce"):
    large = [leaf(name, level) for level in range(3)]
    check(f"{name}: leaves do not grow with the distance", max(large) < 2.2, " ".join(f"{v:.1f}" for v in large))


def mixed():
    """A forest is no even mixture: every species keeps its share, neighbours are often of one kind, and dead trees stand in groups."""
    sys.path.insert(0, ROOT + "/scripts/assets")
    from scipy.ndimage import gaussian_filter
    from beyond import stands
    from species import FORESTS
    shares = FORESTS["black_sea"]["trees"]
    rng = np.random.default_rng(3)
    side = 200      # trees, 5 m from each other

    def field(metres):
        a = gaussian_filter(rng.normal(0, 1, (side, side)), metres / 5 / 2)
        return ((a - a.min()) / (a.max() - a.min())).ravel()
    kind = stands(shares, [field(80) for _ in shares], [field(32) for _ in shares], rng).reshape(side, side)
    part = np.bincount(kind.ravel(), minlength=len(shares)) / kind.size
    want = np.array(list(shares.values())) / sum(shares.values())
    check("every species has its share of the forest", (abs(part - want) < .1 * want + .003).all(), f"off by {abs(part - want).max():.2%} at most")
    alike = float((kind[:, 1:] == kind[:, :-1]).mean())
    check("neighbours are often of one species, yet not always", 1.5 * (want ** 2).sum() < alike < .85, f"{alike:.0%}, in an even mixture {(want ** 2).sum():.0%}")
    dead = kind == list(shares).index("dead_spruce")
    near = float(dead[:, 1:][dead[:, :-1]].mean())
    check("dead trees stand in groups", near > 4 * dead.mean(), f"beside a dead tree {near:.0%} are dead, of all {dead.mean():.0%}")


def crowns():
    """Of a crowded wood stay those whose crowns have room, and every tree that goes had a stronger neighbour."""
    sys.path.insert(0, ROOT + "/scripts/assets")
    from forest import rivals
    rng = np.random.default_rng(1)
    at, wide, share = rng.uniform(0, 200, (4000, 2)), rng.uniform(4, 14, 4000), np.full(4000, .76)
    lives = rivals(at, wide, 2 * wide, share, rng)
    apart = np.hypot(*(at[:, None] - at[None, lives]).transpose(2, 0, 1)) / (wide[:, None] + wide[None, lives]) * 2
    apart[np.flatnonzero(lives), np.arange(lives.sum())] = 9
    check("no two crowns grow through each other", apart[lives].min() >= .76, f"{apart[lives].min():.2f} of both radii")
    check("whoever had room stays", (apart[~lives].min(1) < .76).all(), f"{lives.sum()} of 4000 trees")


def outer(name):
    """Behind the end of the land the wood goes on with trees that stand on the hills there, not with a painted slope."""
    folder = f"{ROOT}/assets/models/forest_{name}"
    at = np.vstack([np.loadtxt(f"{folder}_trees/meshes/{one}", ndmin=2) for one in os.listdir(f"{folder}_trees/meshes") if one.endswith("_beyond_crown.obj.instances")])
    away = abs(at[:, :2]).max(1)
    check(f"{name}: trees on the hills behind the land", len(at) > 30000 and away.min() > 1280 and away.max() > 2000, f"{len(at)}, from {away.min():.0f} to {away.max():.0f} m")
    from scipy.spatial import cKDTree
    hills = np.array([line.split()[1:4] for line in open(f"{folder}_beyond/meshes/hills.obj") if line.startswith("v ")], float)
    off, near = cKDTree(hills[:, :2]).query(at[:, :2])
    close = off < 3
    check(f"{name}: they stand on the ground", abs(at[close, 2] - hills[near[close], 2]).max() < 6, f"{abs(at[close, 2] - hills[near[close], 2]).max():.1f} m off at most, of {close.sum()}")


for name in ("black_sea", "sweetgum"):
    outer(name)
crowns()
sheets = [f"{ROOT}/assets/models/tree_{name}/textures/{name}_sheet.png" for name in ("black_pine", "turkish_pine", "sessile_oak", "oriental_beech", "hazel", "alder", "ash")]
full = float(np.mean([filled(one) for one in sheets]))
check("boughs of far trees have gaps", 0.25 < full < 0.65, f"{full:.0%} filled")
mixed()
calm = film("calm")
windy = film("windy", '<robosim:wind speed="9" direction="250"/>', way="6 -34 -10 6 0 0 16 60\n14 -34 -10 6 0 0 16 60\n")
night = film("night", sun="0.4 0.5 0.35")
glide = film("glide", way="6 -70 -30 22 0 0 16 60\n7.5 -118 -36 26 0 0 16 60\n")     # over the distances where simpler meshes begin
still, sways = moved(calm), moved(windy)
check("without wind the tree stands still", still < 2.5, f"{still:.2f}")
check("in a wind of 9 m/s it sways", sways > 3 * max(still, 0.3), f"{sways:.2f}")
swings = pace(windy)
check("a high tree swings slowly, as measured ones do", 0.1 < swings < 0.42, f"{swings:.2f} Hz")
day, first, last = (float(p.mean()) for p in (calm[60], night[60], night[-1]))
check("a second after it opened at night it is dark", first < 0.5 * day and first < 1.5 * last + 8, f"{first:.0f}, at last {last:.0f}, by day {day:.0f}")
rest, sudden = flicker(glide)
# One comes near to a tree from 150 m to 50 m, and in the same way to an empty place: what differs is the tree.
near, turns = ("dead_spruce", "dead_pine", "scots_pine", "oriental_spruce"), 1.0
places = [600 * k + 300 * empty for k in range(len(near)) for empty in (0, 1)]
way = "\n".join("".join(f"{6 + (turns + .5) * i + turns * u:.3f} {x} {-d * .8:.2f} {12 + d * .6:.2f} {x} 0 12 50\n" for u, d in ((u, 150 * 3 ** -u) for u in np.linspace(0, 1, 11)))
                for i, x in enumerate(places))
come = film("come", way=way, trees=[(one, 600 * k) for k, one in enumerate(near)])
each = len(come) // len(places)
for k, one in enumerate(near):
    seen = []
    for i in range(0, each, 6):     # what lies within 11 m of the middle of the crown, so that none of it is ever outside the picture
        r = int(1029 * 11 / (150 * 3 ** -(i / 60)))
        a, b = (cv2.GaussianBlur(come[(2 * k + e) * each + i], (0, 0), 1)[max(270 - r, 0):270 + r, 480 - r:480 + r] for e in (0, 1))
        seen.append((abs(a - b) > 8).mean())
    check(f"{one}: its crown does not vanish when one comes near", min(seen) > .75 * max(seen), " ".join(f"{v / max(seen):.2f}" for v in seen))
# A tree keeps in a take the mesh of the nearest place: who went away from it sees at last another one than who always stood there.
back = [f"{{:.3f}} 0 {-d} 40 0 0 12 60" for d in (30, 400, 900)]
way = "\n".join([back[2].format(6), back[2].format(7), "", *(line.format(8 + .5 * k) for k, line in enumerate(back)), back[2].format(9.5)]) + "\n"
film("keep", way=way, trees=(("scots_pine", 0),))
used = [[int(n) for n in one.split()] for one in re.findall(r"parts by mesh((?: \d+)+)", open(f"{OUT}/keep.log", errors="replace").read())]
check("a tree keeps its mesh while the camera flies away", len(used) == 2 and used[0][0] == 0 and used[1][0] == sum(used[1]) > 0, f"parts by mesh, who stood there {used[0]}, who went there {used[-1]}")
check("leaves do not flicker while the camera flies", rest < .30, f"{rest:.2f} of the edges")     # every second picture blurred by half a pixel: 0.37; tufts that change by 3 %: 0.34
check("no part of a crown changes at once", sudden < .01, f"{sudden:.1%}")


def collected():
    """Training data from a world with a tree: from its first moment on and as often as was asked for, however long each picture takes."""
    folder, world = f"{OUT}/collected", f"{OUT}/collected.sdf"
    shutil.rmtree(folder, ignore_errors=True)
    sensor = ('<model name="eye"><static>true</static><pose>0 -20 6 0 0 1.57</pose><link name="l"><sensor name="c" type="camera"><update_rate>30</update_rate><topic>c</topic><camera>'
              '<horizontal_fov>1.2</horizontal_fov><image><width>640</width><height>360</height></image><clip><near>0.1</near><far>300</far></clip></camera></sensor></link></model>'
              '<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>'
              '<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>')
    with open(world, "w") as f:
        f.write(open(f"{OUT}/windy.sdf").read().replace("</world>", sensor + "</world>"))
    with open(f"{OUT}/collected.log", "w") as f:
        run = subprocess.Popen(["bash", "-c", f'. "{ROOT}/scripts/env.sh"; exec "{ROOT}/scripts/run_unreal.sh" "$@"', "collect", world, "-RenderOffscreen", "-ResX=320", "-ResY=180", "-nosound",
                                f"-RobosimDataset={folder}", "-RobosimDatasetEvery=0.1"], stdin=subprocess.DEVNULL, stdout=f, stderr=f, start_new_session=True,
                               env=dict(os.environ, GZ_PARTITION=f"trees_test_{os.getpid()}", XDG_STATE_HOME=OUT + "/state"))
    limit, times = time.monotonic() + 90, []
    while run.poll() is None and time.monotonic() < limit and len(times) < 12:
        time.sleep(1)
        try:
            times = [one["sim_time"] for one in json.load(open(folder + "/annotations.json"))["images"]]
        except (OSError, ValueError):
            pass
    if run.poll() is None:
        os.killpg(run.pid, signal.SIGTERM)
        try:
            run.wait(20)
        except subprocess.TimeoutExpired:
            os.killpg(run.pid, signal.SIGKILL)
    check("training data begin with the world", bool(times) and times[0] < .11, times[:1])
    check("none of the pictures asked for is left out", len(times) >= 12 and np.abs(np.diff(times) - .1).max() < .01, [round(t, 3) for t in times[:12]])


collected()
sys.exit(failures > 0)

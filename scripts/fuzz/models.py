"""Models with something wrong in them; the program has to refuse or bear them. usage: scripts/fuzz/models.py SEED SECONDS"""
import faulthandler; faulthandler.enable()
import math, os, random, sys, time
R = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, R + "/dist/robosim/api")
import robosim
rnd = random.Random(int(sys.argv[1])); out = f"{R}/logs/fuzz/models{sys.argv[1]}"; os.makedirs(out, exist_ok=True)
BAD = ["0", "-1", "nan", "inf", "1e300", "1e-300", "1e12", "", "x", "1e-9"]
def num(good, p=0.12): return rnd.choice(BAD) if rnd.random() < p else str(good)
def nums(*good): return " ".join(num(g) for g in good)
def mesh(i):
    kind = rnd.choice(["empty", "nofaces", "flat", "one", "nan", "range", "good", "huge", "degenerate", "garbage"]); f = f"{out}/m{i}.obj"
    v = [(-1, -1, -1), (1, -1, -1), (1, 1, -1), (-1, 1, 1), (0, 0, 1)]; t = [(1, 2, 3), (1, 3, 4), (1, 2, 5), (2, 3, 5), (3, 4, 5), (4, 1, 5)]
    if kind == "empty": v, t = [], []
    if kind == "nofaces": t = []
    if kind == "flat": v = [(a, b, 0) for a, b, c in v]
    if kind == "one": t = t[:1]
    if kind == "nan": v[2] = ("nan", "nan", "inf")
    if kind == "range": t[0] = (1, 2, 99)
    if kind == "huge": v = [(a * 1e30, b, c) for a, b, c in v]
    if kind == "degenerate": t = [(1, 1, 1), (2, 2, 3)]
    open(f, "w").write("garbage \0\1" if kind == "garbage" else "".join("v %s %s %s\n" % p for p in v) + "".join("f %d %d %d\n" % p for p in t)); return f, kind
def shape(i):
    k = rnd.choice(["box", "sphere", "cylinder", "capsule", "ellipsoid", "cone", "plane", "mesh", "mesh", "polyline", "heightmap", "empty"])
    if k == "box": return f"<box><size>{nums(1, 1, 1)}</size></box>"
    if k == "sphere": return f"<sphere><radius>{num(.5)}</radius></sphere>"
    if k in ("cylinder", "capsule", "cone"): return f"<{k}><radius>{num(.5)}</radius><length>{num(1)}</length></{k}>"
    if k == "ellipsoid": return f"<ellipsoid><radii>{nums(.5, .4, .3)}</radii></ellipsoid>"
    if k == "plane": return f"<plane><normal>{nums(0, 0, 1)}</normal><size>{nums(1, 1)}</size></plane>"
    if k == "mesh":
        f, kind = mesh(i); return f"<mesh{rnd.choice(['', '', ' optimization=\"convex_hull\"', ' optimization=\"convex_decomposition\"'])}><!--{kind}--><uri>file://{f}</uri><scale>{nums(1, 1, 1)}</scale></mesh>"
    if k == "polyline": return "<polyline>" + "".join(f"<point>{nums(a, b)}</point>" for a, b in rnd.sample([(0, 0), (1, 0), (1, 1), (0, 1)], rnd.randint(1, 4))) + f"<height>{num(1)}</height></polyline>"
    if k == "heightmap": return f"<heightmap><uri>file://{rnd.choice([R + '/README.md', '/no.png'])}</uri><size>{nums(10, 10, 1)}</size></heightmap>"
    return "<empty/>"
def link(i, name):
    s = shape(i); inertia = "" if rnd.random() < .3 else f"<inertial{rnd.choice(['', ' auto=\"true\"'])}><mass>{num(1)}</mass><inertia><ixx>{num(.1)}</ixx><iyy>{num(.1)}</iyy><izz>{num(.1)}</izz></inertia></inertial>"
    return f"<link name='{name}'><pose>{nums(0, 0, 1, 0, 0, 0) if rnd.random() < .3 else '0 0 1 0 0 0'}</pose>{inertia}<collision name='c'><geometry>{s}</geometry></collision><visual name='v'><geometry>{s}</geometry></visual></link>"
def model(i):
    joint = ""
    if rnd.random() < .4:
        joint = link(i + 100000, "b") + f"<joint name='j' type='{rnd.choice(['revolute', 'prismatic', 'ball', 'fixed', 'universal', 'screw', 'gearbox', 'x'])}'><parent>{rnd.choice(['a', 'a', 'a', 'world', 'none', 'b'])}</parent><child>b</child><axis><xyz>{nums(0, 0, 1)}</xyz><limit><lower>{num(-1)}</lower><upper>{num(1)}</upper><effort>{num(10)}</effort></limit></axis></joint>"
    return f"<sdf version='1.9'><model name='m{i}'>{'<static>true</static>' if rnd.random() < .2 else ''}{link(i, 'a')}{joint}</model></sdf>"
w = robosim.World(R + "/scripts/fuzz/world.sdf"); w.step(10); end = time.time() + float(sys.argv[2]); i = ok = 0; left = {}; bad = 0
while time.time() < end:
    i += 1; text = model(i); open(out + "/last.sdf", "w").write(text); m = None
    try: m = w.spawn(text, position=(rnd.uniform(-3, 3), rnd.uniform(-3, 3), 1)); ok += 1; left[m.name] = text
    except robosim.Error as e: open(out + "/why.txt", "a").write(str(e)[:150].replace("\n", " ") + "\n")
    open(out + '/left.txt', 'w').write('\n'.join(left.values()))
    t = time.time(); w.step(30)
    if time.time() - t > 3: print("SLOW", round(time.time() - t, 1), text, flush=True)
    for name in ("scout", "van", "barrel"):
        p = w.model(name).position
        if not all(math.isfinite(x) and abs(x) < 1e5 for x in p): print("LOST", name, p, "after", text, flush=True); os._exit(3)
    if m and rnd.random() < .8: (m.remove(), left.pop(m.name, 0))
w.close(); print(f"seed {sys.argv[1]}: {i} models, {ok} taken")

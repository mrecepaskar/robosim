"""Random and broken words for every setting; the world has to go on, with finite numbers. usage: scripts/fuzz/settings.py SEED SECONDS"""
import faulthandler, math, os, random, re, resource, sys, time
faulthandler.enable()
R = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, R + "/dist/robosim/api")
import robosim
resource.setrlimit(resource.RLIMIT_AS, (10 << 30, 10 << 30))
seed, seconds = int(sys.argv[1]), float(sys.argv[2])
rnd = random.Random(seed); out = f"{R}/logs/fuzz/out{seed}"; os.makedirs(out, exist_ok=True); os.chdir(out)
WHATS = {"wind": "blow for record to from speed direction turbulence gusts", "weather": "sky rain snow fog clouds sun lightning storm", "temperature": "ground lapse swing day sun to in",
 "video": "bitrate camera codec keys listen pixels port rate size sound stop to", "map": "all center from high low resolution size to", "route": "heeds loop model points speed stop",
 "motor": "good model motor speed thrust vibration", "battery": "capacity cells charge efficiency idle model name push resistance temperature",
 "sensor": "clear reset sensor dead stuck bias drift wander airspeed scale blocked ice heater iron soft motors accuracy satellites jamming spoof delay accel_bias gyro_bias accel_scale misalignment accel_range gyro_range warms",
 "sound": "file kind level loop loudest microphone model noise on pitch rate record stop volume", "camera": "camera focal fov k1 k2 k3 p1 p2 reset zoom band palette f_number focus vignetting aberration rolling dirt scratches crack dead"}
NAMED = {"model": ["scout", "van", "barrel", "ground", "scout_0", "", "a" * 3000, "/", "van/x"], "camera": ["day", "thermal", "depth", "", "x"], "band": ["nir", "swir", "mwir", "lwir", "x"],
 "to": [out + "/a.mp4", out + "/a.wav", out + "/a.pgm", out + "/no/such/a.mp4", "/proc/a.mp4", out, "", "10", "nonsense://x"], "codec": ["h264", "h265", "mjpeg", "yuv", "vp9", ""], "sky": ["fog", "storm", "clear", "blizzard", "", "Fog"],
 "points": ["1,1 5,5", "1,1", "", "nan,1 2,2", "1,1 1,1 1,1", "1e300,0 -1e300,0", "1,1,1 2", "a,b c,d", "1,1 " * 3000], "kind": ["siren", "engine", "none", "hum", "x"], "file": [R + "/README.md", "/dev/null", "/no", out],
 "stop": ["all", "van", "", "x"], "sensor": ["imu_sensor", "navsat_sensor", "scout", "air_pressure_sensor", "magnetometer_sensor", "airspeed", "x"], "record": [R + "/README.md", "/no", out, ""], "center": ["0,0", "nan,0", "1"], "size": ["10", "640x480", "0x0", "-1", "10,10", "1e9", "999999x999999", "64x64"]}
VALUES = ["nan", "inf", "-inf", "0", "-0", "1", "-1", "0.5", "2", "4", "10", "100", "-100", "1e-300", "1e300", "1e9", "-1e9", "9999999999999999999", "0x10", "", "yes", "no", "1,2,3", "1,2", ",,", "=", "%s%n", "ü", "1e-5", "0.001", "\t"]
def value(key): return rnd.choice(NAMED[key]) if key in NAMED and rnd.random() < 0.8 else rnd.choice(VALUES)
w = robosim.World(R + "/scripts/fuzz/world.sdf"); w.step(10)
heard = {k: list(dict.fromkeys(v.split())) for k, v in WHATS.items()}
for what in heard:
    try: heard[what] += [k for k in w.tell(what) if k not in heard[what]]
    except robosim.Error as e: print("asking", what, e)
log = open(out + "/said.txt", "w"); end = time.time() + seconds; n = ok = 0
while time.time() < end:
    what = rnd.choice(list(heard)); words = ""
    must = {"route": "model", "motor": "model", "battery": "model", "sound": "model", "sensor": "sensor", "camera": "camera", "video": "camera"}.get(what)
    keys = ([must] if must and rnd.random() < 0.9 else []) + rnd.sample(heard[what], min(len(heard[what]), rnd.randint(0, 4)))
    for k in keys:
        v = (rnd.choice(NAMED[k][:4]) if k == must and rnd.random() < 0.8 else value(k)); form = rnd.random()
        words += f' {k}="{v}"' if form < 0.8 else f" {k}={v}" if form < 0.93 else f" {k}" if form < 0.97 else f' {k}="{v}'
    log.write(f"{what}: {words[:400]}\n"); log.flush(); n += 1; t = time.time()
    try: w.tell(what, words); ok += 1; log.write("  ok\n")
    except robosim.Error as e: log.write(f"  {str(e)[:200]}\n")
    except UnicodeDecodeError as e: print("NOT UTF-8", what, words[:200])
    a = time.time(); w.step(rnd.choice([1, 5, 50])); b = time.time()
    if a - t > 1 or b - a > 3: print(f"SLOW {a - t:.1f} s to tell, {b - a:.1f} s to step: {what} {words[:300]}", flush=True)
    for name in ("scout", "van", "barrel"):
        p = w.model(name).position
        if not all(math.isfinite(x) and abs(x) < 1e6 for x in p): print("LOST", name, p, "after", what, words[:300], flush=True); w.close(); sys.exit(3)
    if n % 200 == 0:
        ram = int(re.search(r"VmRSS:\s+(\d+)", open("/proc/self/status").read())[1]) // 1024
        log.write(f"ram {ram} MB\n")
w.close(); print(f"seed {seed}: {n} said, {ok} taken, ram {ram} MB")

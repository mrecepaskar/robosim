"""Turns a recorded pose stream into height.csv and a pass/fail verdict."""
import json
import sys

sim, model, out = sys.argv[1:]
track = []
for line in open(f"{out}/pose.jsonl"):
    try:
        msg = json.loads(line)
    except json.JSONDecodeError:
        continue  # the last line may be cut off
    stamp = msg["header"]["stamp"]
    t = int(stamp.get("sec", 0)) + int(stamp.get("nsec", 0)) * 1e-9
    for pose in msg["pose"]:
        if pose.get("name") == model:
            p = pose.get("position", {})
            track.append((t, p.get("x", 0.0), p.get("y", 0.0), p.get("z", 0.0)))
if not track:
    sys.exit(f"{sim}: FAIL, no poses for {model}")

with open(f"{out}/height.csv", "w") as f:
    f.write("t,x,y,z\n")
    f.writelines("%.3f,%.4f,%.4f,%.4f\n" % row for row in track)

ground = track[0][3]
up = next((t for t, _, _, z in track if z > ground + 0.2), None)
peak = max(z for *_, z in track) - ground
hover = [r for r in track if up and up + 6 < r[0] < up + 9]  # before the land command
landed = "Disarmed" in open(f"{out}/px4.log").read()
height = sum(r[3] for r in hover) / len(hover) - ground if hover else 0.0
drift = max((r[1] ** 2 + r[2] ** 2) ** 0.5 for r in track)
ok = abs(height - 5) < 0.5 and landed and abs(track[-1][3] - ground) < 0.1
print(f"{sim}: {'PASS' if ok else 'FAIL'} hover={height:.2f}m peak={peak:.2f}m "
      f"max_drift={drift:.2f}m landed={landed} samples={len(track)}")
sys.exit(not ok)

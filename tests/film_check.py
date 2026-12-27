#!/usr/bin/env python3
"""A film made by the command `film` of RobosimScript: film_check.py FILE.mp4. As many pictures as lines in FILE.mp4.mouse, one sixtieth of a second of
simulation from each to the next except where it rested, and a mouse that glides."""
import subprocess
import sys

rows = [[float(x) for x in line.split()] for line in open(sys.argv[1] + ".mouse")]
pictures = int(subprocess.run(["ffprobe", "-v", "error", "-count_packets", "-show_entries", "stream=nb_read_packets", "-of", "csv=p=0", sys.argv[1]], capture_output=True, text=True).stdout.strip().strip(","))
steps = [b[1] - a[1] for a, b in zip(rows, rows[1:])]
rests = [s for s in steps if s > 0.1]
held = sum(s == 0 for s in steps)  # the world waits while a model is being dragged into it
even = held < 20 and all(abs(s - 1 / 60) < 0.0045 for s in steps if 0 < s <= 0.1)  # the time is written after whole steps of the physics
far = max(max(abs(b[2] - a[2]), abs(b[3] - a[3])) for a, b in zip(rows[5:], rows[6:]))
checks = {f"{pictures} pictures, {len(rows)} lines": pictures == len(rows) > 200, f"even steps, {len(rests)} rest": even and len(rests) == 1, f"the mouse moves {far:.3f} at most": far < 0.12, "pressed": any(r[4] for r in rows)}
for words, good in checks.items():
    print("ok  " if good else "FAIL", words)
sys.exit(not all(checks.values()))

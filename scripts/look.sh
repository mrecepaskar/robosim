#!/usr/bin/env bash
# Draws a world offscreen for half a minute: pictures from the screen, a video from
# the recorder, both in logs/look. Prints how much the two differ.
# usage: look.sh WORLD.sdf [Unreal arguments, e.g. "-RobosimCamera=X=-300 Y=200 Z=120"]
. "$(dirname "$0")/env.sh"
export GZ_PARTITION=robosim_look; OUT="$ROOT/logs/look"; rm -rf "$OUT"; mkdir -p "$OUT"
WORLD="$1"; shift
timeout -s TERM -k 15 "${SECONDS_TO_RUN:-40}" "$ROOT/scripts/run_unreal.sh" "$WORLD" -RenderOffscreen \
  -ResX=1920 -ResY=1080 -nosound -RobosimShots="$OUT" -RobosimShotEvery=3 -RobosimVideo="$OUT/look.mp4" "$@" >"$OUT/log.txt" 2>&1
ffmpeg -v error -y -sseof -2 -i "$OUT/look.mp4" -frames:v 1 "$OUT/video.png"
python3 - "$OUT" <<'P'
import glob
import sys

import numpy as np
from PIL import Image

out = sys.argv[1]
screen = Image.open(sorted(glob.glob(out + "/0*.png"))[-1]).convert("RGB")
video = Image.open(out + "/video.png").convert("RGB")
a, b = (np.asarray(i).astype(float)[120:] for i in (screen, video))
print("mean screen", a.mean((0, 1)).round(1), "video", b.mean((0, 1)).round(1), "difference", np.abs(a - b).mean().round(1))
pair = Image.new("RGB", (960, 1080))
pair.paste(screen.resize((960, 540)), (0, 0))
pair.paste(video.resize((960, 540)), (0, 540))
pair.save(out + "/pair.png")
P

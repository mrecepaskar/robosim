"""Where rain falls out of the clouds that bring showers, for src/clouds.cpp: from the water of their files, see clouds.py.

    scripts/assets/cloud_rain.py > src/cloud_rain.inc

Each kind has two maps of 64 by 64 numbers as hexadecimal digits: the share of the cover from which on there is a cloud at all, and
how hard it rains there; 0 to 255."""
import os

import cv2
import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..")
SIDE = 64
print("// Made by scripts/assets/cloud_rain.py out of assets/skies: name, from which cover on, how hard it rains.")
for kind in ("cumulus_congestus", "cumulonimbus_calvus", "cumulonimbus"):
    whole = cv2.imread(f"{ROOT}/assets/skies/{kind}.png", 0).astype(np.float32) / 255
    side = whole.shape[1] // 8
    layers = whole.reshape(-1, side, 8, side).transpose(0, 2, 1, 3).reshape(-1, side, side)
    order, water = layers[0], layers[1:]
    # The water of the shader, and only that of the lower two thirds: higher up all is ice that stays there.
    column = (3 * (np.clip(water[: len(water) * 2 // 3] - 0.4, 0, None) / 0.6) ** 2).mean(0)
    step = side // SIDE
    # Drops spread on their way down.
    column = cv2.GaussianBlur(np.tile(column, (3, 3)), (0, 0), step * 0.8)[side:2 * side, side:2 * side]
    small = lambda a: a.reshape(SIDE, step, SIDE, step).mean((1, 3))
    rain, order = small(column), small(order)
    # Only where the cloud is deep: from the thirtieth of its water on, and as hard as asked for in the middle.
    rain = np.clip((rain / np.percentile(rain, 98.5) - 0.12) / 0.6, 0, 1)
    rain = rain * rain * (3 - 2 * rain)
    text = ["".join(f"{int(v * 255 + 0.5):02x}" for v in m.ravel()) for m in (order, rain)]
    lines = lambda t: "\n ".join(f'"{t[i:i + 128]}"' for i in range(0, len(t), 128))
    print(f'{{"{kind}",\n {lines(text[0])},\n {lines(text[1])}}},')
    import sys
    print(kind, "rains on", (rain > 0.1).mean().round(3), "of the map, hard on", (rain > 0.7).mean().round(3), file=sys.stderr)
    if "-v" in sys.argv: cv2.imwrite(f"{ROOT}/logs/bulut/iz_{kind}.png", np.hstack([cv2.resize((a * 255).astype(np.uint8), (512, 512), interpolation=0) for a in (order, rain)] + [cv2.resize((layers[1:].max(0) * 255).astype(np.uint8), (512, 512))]))

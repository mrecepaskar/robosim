#!/usr/bin/env python3
"""One picture of many models from their thumbnails. usage: sheet.py OUT.jpg COLUMNS WIDTH MODEL_FOLDER..."""
import json
import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

out, columns, wide = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
folders = [Path(f) for f in sys.argv[4:] if (Path(f) / "thumbnails/1.jpg").is_file()]
named = wide >= 200
high = round(wide * 200 / 320)
line = 26 if named else 0
sheet = Image.new("RGB", (columns * wide, -(-len(folders) // columns) * (high + line)), (24, 27, 33))
font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 14) if named else None
for i, f in enumerate(folders):
    x, y = i % columns * wide, i // columns * (high + line)
    sheet.paste(Image.open(f / "thumbnails/1.jpg").resize((wide - 4, high - 4), Image.LANCZOS), (x + 2, y + 2))
    if named:
        about = json.loads((f / "library.json").read_text()) if (f / "library.json").is_file() else {}
        ImageDraw.Draw(sheet).text((x + 6, y + high + 3), about.get("title", f.name), (225, 228, 235), font)
sheet.save(out, quality=86)
print(out, sheet.size, len(folders))

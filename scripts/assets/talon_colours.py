#!/usr/bin/env python3
"""robosim_talon in other colours, without the marks of its team, so that many can be told apart in one sky. They share its meshes and textures.
usage: talon_colours.py, after talon.py"""
import json
import re
import shutil
from pathlib import Path

VEHICLES = Path(__file__).resolve().parents[2] / "vehicles"
WHITE, BLACK, RED, BLUE, YELLOW, GREY, ORANGE = (.84, .84, .83), (.03, .032, .035), (.52, .02, .018), (.02, .09, .36), (.86, .56, .02), (.17, .18, .19), (.84, .24, .02)
COLOURS = {  # wing, body, tail with the controls, stripes
    "talon_red": ("red", RED, WHITE, RED, WHITE), "talon_blue": ("blue", BLUE, WHITE, BLUE, YELLOW),
    "talon_yellow": ("yellow", YELLOW, BLACK, YELLOW, BLACK), "talon_grey": ("grey", GREY, GREY, ORANGE, ORANGE)}


def main():
    source = VEHICLES / "robosim_talon"
    text = (source / "model.sdf").read_text()
    for name, (word, wing, body, tail, stripe) in COLOURS.items():
        out = re.sub(r"[ \t]*<visual name=\"sticker_[^\"]*\">.*?</visual>\n?", "", text, flags=re.S)
        out = out.replace('<model name="robosim_talon"', f'<model name="{name}"')

        def paint(m):
            part = m.group(1)
            if re.fullmatch(r"(left|right)_aileron|wing", part):
                c = wing
            elif re.fullmatch(r"(left|right)_ruddervator|tail", part):
                c = tail
            elif part == "body":
                c = body
            elif part == "lines":
                c = tuple(.6 * v for v in wing)
            elif part.startswith("ink_") or part == "arrow":
                c = stripe
            else:
                return m.group(0)
            c = " ".join(f"{v:.3f}" for v in c) + " 1"
            return re.sub(r"<(ambient|diffuse)>[^<]*<", lambda k: f"<{k.group(1)}>{c}<", m.group(0))

        out = re.sub(r"<visual name=\"([^\"]*)\">.*?</visual>", paint, out, flags=re.S)
        folder = VEHICLES / name
        folder.mkdir(exist_ok=True)
        (folder / "model.sdf").write_text(out)
        shutil.copy(source / "px4.params", folder)
        (folder / "model.config").write_text(f'<?xml version="1.0"?>\n<model><name>{name}</name><version>1.0</version><sdf version="1.9">model.sdf</sdf>'
                                             f'<description>robosim_talon in {word}, without marks</description></model>\n')
        about = json.loads((source / "library.json").read_text())
        about["title"] = f"X-UAV Talon, {word}"
        (folder / "library.json").write_text(json.dumps(about) + "\n")
        print(name)


main()

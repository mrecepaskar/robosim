#!/usr/bin/env python3
"""How near are pictures of robosim to real ones? Measures light, colour and texture of two sets of pictures of the same kind of place.

usage: compare_pictures.py REAL... -- SIMULATED...        needs OpenCV

The two sets should have the same height, look and lens: what a leaf is in one must be as many pixels in the other. All pictures are
brought to 960 pixels of width. It prints the middle of each set, and from where to where eight of ten real pictures lie."""
import sys

import cv2
import numpy as np

ROWS = {"dark": "lightness of the darkest twentieth, 0 to 100", "middle": "lightness of the middle", "light": "lightness of the lightest twentieth", "black": "share of nearly black, %",
        "colour_lit": "colourfulness of what is lit", "colour_dark": "colourfulness of the shadows", "hue_lit": "hue of what is lit, degrees; 90 yellow, 180 green",
        "hues": "hues of what is lit: from the 10th to the 90th of a hundred, degrees", "fine": "contrast of leaves: up to 2 pixels", "clumps": "contrast of boughs: 2 to 10 pixels", "crowns": "contrast of crowns: 10 to 60 pixels"}


def measure(file):
    image = cv2.imread(file)
    if image is None:
        sys.exit(f"compare_pictures: cannot read {file}")
    image = cv2.resize(image, (960, round(960 * image.shape[0] / image.shape[1])), interpolation=cv2.INTER_AREA)
    light, a, b = cv2.split(cv2.cvtColor(image.astype(np.float32) / 255, cv2.COLOR_BGR2LAB))
    colour, hue = np.hypot(a, b), np.degrees(np.arctan2(b, a)) % 360
    one, four, many = (cv2.GaussianBlur(light, (0, 0), s) for s in (1, 4, 24))
    lit, dark = light > np.percentile(light, 60), light < np.percentile(light, 25)
    return dict(zip(ROWS, (np.percentile(light, 5), np.median(light), np.percentile(light, 95), 100 * (light < 15).mean(), np.median(colour[lit]), np.median(colour[dark]),
                           np.median(hue[lit]), np.percentile(hue[lit], 90) - np.percentile(hue[lit], 10), (light - one).std(), (one - four).std(), (four - many).std())))


def main():
    if "--" not in sys.argv or sys.argv[-1] == "--" or sys.argv[1] == "--":
        sys.exit(__doc__)
    at = sys.argv.index("--")
    real, simulated = ([measure(f) for f in files] for files in (sys.argv[1:at], sys.argv[at + 1:]))
    print(f"| {len(real)} real, {len(simulated)} simulated pictures | real | from, to | robosim |\n|---|---|---|---|")
    for key, what in ROWS.items():
        values = [r[key] for r in real]
        print(f"| {what} | {np.median(values):.1f} | {np.percentile(values, 10):.1f} to {np.percentile(values, 90):.1f} | {np.median([s[key] for s in simulated]):.1f} |")


if __name__ == "__main__":
    main()

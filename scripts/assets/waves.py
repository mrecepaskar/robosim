#!/usr/bin/env python3
"""Writes the picture from which M_Water makes its waves: a square of wind sea two octaves wide, thousands of waves that run towards +x and a little aside, with sharp
crests and flat troughs as water has them. It repeats without a seam. Red, green: slope along x and y; blue: height; alpha: the slope squared, so that the smaller
copies of the picture know how rough what they no longer show is."""
import argparse

import cv2
import numpy as np
from scipy.ndimage import map_coordinates

N, FROM, TO = 1024, 16, 64        # waves over the whole picture: the longest and the shortest


def square(seed=4, steep=.17, sharp=1.25):
    rng = np.random.default_rng(seed)
    k = np.fft.fftfreq(N, 1 / N)
    kx, ky = np.meshgrid(k, k)
    r = np.hypot(kx, ky)
    r[0, 0] = 1
    band = np.clip(np.log2(r / FROM) / .7 + .5, 0, 1) * np.clip(np.log2(TO / r) / .7 + .5, 0, 1)
    along = np.clip(kx / r, 0, 1) ** 5
    slope = np.sqrt(band * along) / r                                    # the same share of the slopes in each octave
    wave = slope / r * (rng.normal(size=(N, N)) + 1j * rng.normal(size=(N, N)))
    high = lambda w: np.real(np.fft.ifft2(w)) * N * N
    d = lambda w: (high(w * 2j * np.pi * kx), high(w * 2j * np.pi * ky))      # per width of the picture
    size = np.sqrt(sum((s ** 2).mean() for s in d(wave)))
    wave *= steep / size
    # Water below a crest moves towards it: that makes it sharp.
    h, dx, dy = high(wave), sharp * high(wave * 1j * kx / r), sharp * high(wave * 1j * ky / r)
    y, x = np.mgrid[0:N, 0:N].astype(float)
    u, v = x.copy(), y.copy()
    look = lambda a, v, u: map_coordinates(a, [v, u], order=3, mode="grid-wrap")
    for _ in range(12):
        u, v = .5 * u + .5 * (x - look(dx, v, u) * N), .5 * v + .5 * (y - look(dy, v, u) * N)
    h = look(h, v, u)
    f = np.fft.fft2(h) / N / N
    f *= np.exp(-(r / 300) ** 4)
    return high(f), *d(f)


def main():
    ask = argparse.ArgumentParser(description=__doc__)
    ask.add_argument("file")
    file = ask.parse_args().file
    h, sx, sy = square()
    size = np.sqrt((sx ** 2 + sy ** 2).mean())
    sx, sy, rise = sx / size, sy / size, h.std()
    h = (h - h.mean()) / rise
    byte = lambda a: (np.clip(a, 0, 1) * 255).round().astype(np.uint8)
    cv2.imwrite(file, np.dstack([byte(.5 + h / 10), byte(.5 + sy / 8), byte(.5 + sx / 8), byte((sx ** 2 + sy ** 2) / 10)]))
    print(f"waves: height {rise / size:.5f} of the width for a slope of 1, skewness {(h ** 3).mean():.2f}, largest slope {np.hypot(sx, sy).max():.1f}")


if __name__ == "__main__":
    main()

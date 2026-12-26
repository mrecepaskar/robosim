#!/usr/bin/env python3
"""How evenly a film moves. Follows points of the picture from frame to frame; a film that goes in steps has frames in
which everything moves more or less than in those around them.
usage: evenness.py FILM [FROM TO] (seconds)   prints the unevenness of each second that moves; needs OpenCV"""
import sys

import cv2
import numpy as np


def shifts(path, begin, end):
    film = cv2.VideoCapture(path)
    rate = film.get(cv2.CAP_PROP_FPS)
    film.set(cv2.CAP_PROP_POS_MSEC, begin * 1000)
    last, out = None, []
    for _ in range(int((end - begin) * rate)):
        ok, frame = film.read()
        if not ok:
            break
        frame = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        frame = cv2.resize(frame, (1280, 720), interpolation=cv2.INTER_AREA)
        if last is not None:
            points = cv2.goodFeaturesToTrack(last, 400, 0.005, 12)
            if points is None:
                out.append((np.nan, np.nan))
            else:
                there, found, _ = cv2.calcOpticalFlowPyrLK(last, frame, points, None, winSize=(31, 31), maxLevel=5)
                back, again, _ = cv2.calcOpticalFlowPyrLK(frame, last, there, None, winSize=(31, 31), maxLevel=5)
                good = (found & again).ravel().astype(bool) & (np.linalg.norm((back - points).reshape(-1, 2), axis=1) < 0.5)
                way = (there - points).reshape(-1, 2)[good]
                out.append(tuple(np.median(way, 0)) if len(way) > 15 else (np.nan, np.nan))
        last = frame
    return np.array(out), rate


def unevenness(way):
    """Of each frame against the mean of its two neighbours, as a part of the motion."""
    return np.linalg.norm(way[1:-1] - (way[:-2] + way[2:]) / 2, axis=1) / np.maximum(np.linalg.norm(way[1:-1], axis=1), 1e-9)


if __name__ == "__main__":
    begin, end = (float(sys.argv[2]), float(sys.argv[3])) if len(sys.argv) > 3 else (0, 1e4)
    film = cv2.VideoCapture(sys.argv[1])
    end = min(end, film.get(cv2.CAP_PROP_FRAME_COUNT) / film.get(cv2.CAP_PROP_FPS))
    way, rate = shifts(sys.argv[1], begin, end)
    size = np.linalg.norm(way, axis=1)
    n, all_of_them = int(rate), []
    for s in range(0, len(way) - n + 1, n):
        part = way[s:s + n]
        if np.isnan(part).any(1).mean() > 0.2 or np.nanmedian(size[s:s + n]) < 1:
            continue
        u = unevenness(part)
        u = u[~np.isnan(u)]
        all_of_them.append(np.median(u))
        print(f"{begin + s / rate:6.1f} s: {np.nanmedian(size[s:s + n]):6.2f} points a frame, uneven by {np.median(u) * 100:5.1f} % (worst tenth {np.quantile(u, .9) * 100:5.1f} %)")
    if all_of_them:
        print(f"unevenness: {np.median(all_of_them) * 100:.1f} % in the middle second, {max(all_of_them) * 100:.1f} % in the worst")

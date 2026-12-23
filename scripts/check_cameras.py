#!/usr/bin/env python3
"""Reads the cameras of an x500_depth through ROS 2 and checks rate, time stamps and,
against the true camera height, the depth values.
usage: check_cameras.py MODEL OUTPUT_FOLDER   (needs the bridge from camera_check.sh)"""
import sys
import time

import numpy as np
import rclpy
from PIL import Image as Picture
from sensor_msgs.msg import CameraInfo, Image
from tf2_msgs.msg import TFMessage

model, out = sys.argv[1:3]
# Reliable: best effort drops parts of 6 MB images on a busy computer.
color, depth, infos, height, flown = [], [], [], {}, []
rclpy.init()
node = rclpy.create_node("check_cameras")


def tf(msg):
    for t in msg.transforms:
        height[t.child_frame_id] = t.transform.translation.z
        if t.child_frame_id == model:
            q = t.transform.rotation
            flown.append((t.header.stamp.sec + t.header.stamp.nanosec * 1e-9, t.transform.translation.z, q.w, q.x, q.y, q.z))


node.create_subscription(Image, "/color", color.append, 5)
node.create_subscription(Image, "/depth", depth.append, 5)
node.create_subscription(CameraInfo, "/depth_info", infos.append, 5)
node.create_subscription(TFMessage, "/tf_in", tf, 10)
end = time.time() + 60
while time.time() < end and (len(color) < 20 or len(depth) < 20 or not infos):
    rclpy.spin_once(node, timeout_sec=0.1)
color.clear(), depth.clear()  # the first ones include start-up
end = time.time() + 6
while time.time() < end:
    rclpy.spin_once(node, timeout_sec=0.1)

ok = True


def check(name, good, detail):
    global ok
    ok &= bool(good)
    print(f"{name}: {'PASS' if good else 'FAIL'} {detail}")


def stamps(images):
    return np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in images])


for name, images in (("color", color), ("depth", depth)):
    if len(images) < 2:
        check(name, False, f"only {len(images)} images")
        continue
    t = stamps(images)
    rate = (len(t) - 1) / (t[-1] - t[0])
    check(name, np.all(np.diff(t) > 0) and rate > 25,
          f"{images[-1].width}x{images[-1].height} {images[-1].encoding} frame={images[-1].header.frame_id} "
          f"{rate:.1f} Hz of simulation time, longest gap {np.diff(t).max() * 1e3:.0f} ms")

if color:
    m = color[-1]
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
    Picture.fromarray(a).save(f"{out}/color.png")
    check("color content", 25 < a.mean() < 230 and a.std() > 5, f"mean {a.mean():.0f} spread {a.std():.0f}")
if depth and infos:
    m, k = depth[-1], infos[-1].k
    d = np.frombuffer(m.data, np.float32).reshape(m.height, m.width)
    # Where was the drone at the time of the image, and where do its pixels put the flat ground?
    track, at = np.array(flown), m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    base, w, x, y, z = (np.interp(at, track[:, 0], track[:, i]) for i in range(1, 6))
    left, up = (k[2] - np.arange(m.width) - 0.5)[None] / k[0], (k[5] - np.arange(m.height) - 0.5)[:, None] / k[4]
    fall = -(2 * (x * z - w * y) + 2 * (y * z + w * x) * left + (1 - 2 * (x * x + y * y)) * up)
    h = np.where(np.isfinite(d) & (fall > 0.05), d * fall, np.nan)
    got, spread = np.nanmedian(h), np.nanpercentile(h, 95) - np.nanpercentile(h, 5)
    links = {n: z for n, z in height.items() if n.startswith(model)}
    np.save(f"{out}/depth.npy", d)
    show = np.nan_to_num(d, posinf=20, neginf=0).clip(0, 20) / 20
    Picture.fromarray((255 * (1 - show)).astype(np.uint8)).save(f"{out}/depth.png")
    true = base + sum(links.get(n, 0) for n in TRUE if n != model) if (TRUE := [
        n for n in links if n == model or n.endswith("/camera_link") or n.endswith("/StereoOV7251")
        or n.endswith("/OakD-Lite")]) else float("nan")
    check("depth against true height", abs(got - true) < 0.02, f"{got:.3f} m, true {true:.3f} m, 5-95% spread {spread:.3f} m")
print("frames:", {n: round(z, 3) for n, z in height.items() if "rotor" not in n})
print("cameras:", "PASS" if ok else "FAIL")
sys.exit(not ok)

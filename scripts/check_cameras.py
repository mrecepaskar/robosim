#!/usr/bin/env python3
"""Reads the cameras of an x500_depth through ROS 2 and checks rate, time stamps and,
against the true camera height, the depth values.
usage: check_cameras.py MODEL OUTPUT_FOLDER   (needs the bridge from camera_check.sh)"""
import sys
import time

import numpy as np
import rclpy
from PIL import Image as Picture
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_msgs.msg import TFMessage

model, out = sys.argv[1:3]
color, depth, infos, height = [], [], [], {}
rclpy.init()
node = rclpy.create_node("check_cameras")


def tf(msg):
    for t in msg.transforms:
        height[t.child_frame_id] = t.transform.translation.z


node.create_subscription(Image, "/color", color.append, qos_profile_sensor_data)
node.create_subscription(Image, "/depth", depth.append, qos_profile_sensor_data)
node.create_subscription(CameraInfo, "/depth_info", infos.append, qos_profile_sensor_data)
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
    # Level camera over flat ground: height = depth * (row - cy) / f, for every row.
    rows = np.arange(m.height)[:, None] + 0.5 - k[5]
    h = np.where(np.isfinite(d) & (rows > 20), d * rows / k[4], np.nan)
    h = h[:, m.width // 2 - 40:m.width // 2 + 40]
    got, spread = np.nanmedian(h), np.nanpercentile(h, 95) - np.nanpercentile(h, 5)
    links = {n: z for n, z in height.items() if n.startswith(model)}
    np.save(f"{out}/depth.npy", d)
    show = np.nan_to_num(d, posinf=20, neginf=0).clip(0, 20) / 20
    Picture.fromarray((255 * (1 - show)).astype(np.uint8)).save(f"{out}/depth.png")
    true = sum(links.get(n, 0) for n in TRUE) if (TRUE := [
        n for n in links if n == model or n.endswith("/camera_link") or n.endswith("/StereoOV7251")
        or n.endswith("/OakD-Lite")]) else float("nan")
    check("depth against true height", abs(got - true) < 0.02, f"{got:.3f} m, true {true:.3f} m, 5-95% spread {spread:.3f} m")
print("frames:", {n: round(z, 3) for n, z in height.items() if "rotor" not in n})
print("cameras:", "PASS" if ok else "FAIL")
sys.exit(not ok)

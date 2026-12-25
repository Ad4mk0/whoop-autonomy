#!/usr/bin/env python3
"""Checks the simulated camera's picture and frame rate. Runs in the container."""

import os
import signal
import subprocess
import sys
import time
from pathlib import Path

os.environ.setdefault("GZ_PARTITION", "whoop")

import cv2
import numpy as np
from gz.msgs10.image_pb2 import Image
from gz.transport13 import Node

SIM = Path(__file__).resolve().parent.parent / "sim"
sys.path.insert(0, str(SIM))
import lens
import world
frames = []


def on_image(m):
    frames.append((time.monotonic(), m.header.stamp.sec + m.header.stamp.nsec * 1e-9,
                   m.width, m.height, bytes(m.data)))
    del frames[:-300]


sim = subprocess.Popen([str(SIM / "start.sh")], start_new_session=True)
try:
    node = Node()
    node.subscribe(Image, "/fpv", on_image)
    end = time.monotonic() + 25
    while len(frames) < 20 and time.monotonic() < end and sim.poll() is None:
        time.sleep(0.1)
    if len(frames) < 20:
        print(Path("/tmp/whoop/gazebo.log").read_text(errors="replace")[-1500:])
        sys.exit("FAIL  no pictures")
    frames.clear()
    time.sleep(8)
    got = list(frames)
finally:
    os.killpg(sim.pid, signal.SIGTERM)

real = got[-1][0] - got[0][0]
fps, speed = (len(got) - 1) / real, (got[-1][1] - got[0][1]) / real
_, _, w, h, data = got[-1]
img = np.frombuffer(data, np.uint8).reshape(h, w, 3)
t0 = time.perf_counter()
maps = lens.make_maps(w, h, world.CAMERA_HFOV)
t1 = time.perf_counter()
img = lens.bend(img, maps)
bend_ms = (time.perf_counter() - t1) * 1000
colour = float(np.abs(img[..., 0].astype(int) - img[..., 2]).mean())
if len(sys.argv) > 1:
    cv2.imwrite(sys.argv[1], img[..., ::-1])
ok = fps > 24 and speed > 0.8 and colour > 3 and img.std() > 10
print(f"{'PASS' if ok else 'FAIL'}  camera: {w}x{h}, {fps:.1f} pictures/s, "
      f"simulator at {speed:.2f}x real time, colour difference {colour:.0f}, lens step {bend_ms:.1f} ms")
sys.exit(not ok)

#!/usr/bin/env python3
"""Lays the drone on its side by a wall, resets it, and checks it is ready to fly. Runs in the container."""

import math
import os
import re
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path

os.environ.setdefault("GZ_PARTITION", "whoop")
SIM = Path(__file__).resolve().parent.parent / "sim"
sys.path.insert(0, str(SIM))

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.odometry_pb2 import Odometry
from gz.msgs10.pose_pb2 import Pose
from gz.transport13 import Node

import world

now = {}


def on_odom(m):
    p, q = m.pose.position, m.pose.orientation
    now.update(x=p.x, y=p.y, z=p.z,
               tilt=math.degrees(math.acos(max(-1, min(1, 1 - 2 * (q.x ** 2 + q.y ** 2))))))


sim = subprocess.Popen([str(SIM / "start.sh")], start_new_session=True)
try:
    node = Node()
    node.subscribe(Odometry, "/odom", on_odom)
    end = time.monotonic() + 25
    while not now and time.monotonic() < end:
        time.sleep(0.1)
    time.sleep(5)
    side = Pose(name="whoop")
    side.position.x, side.position.y, side.position.z = 2.75, 2.4, 0.2
    side.orientation.x, side.orientation.w = -math.sqrt(0.5), math.sqrt(0.5)
    node.request("/world/room/set_pose", side, Pose, Boolean, 1000)
    time.sleep(4)
    fallen = dict(now)
    socket.socket(socket.AF_INET, socket.SOCK_DGRAM).sendto(b"reset", ("127.0.0.1", 9011))
    time.sleep(4)
    log = Path("/tmp/whoop/betaflight.log").read_text(errors="replace")
    roll, pitch = map(float, re.findall(r"att=\((-?[\d.]+),(-?[\d.]+)", log)[-1])
finally:
    os.killpg(sim.pid, signal.SIGTERM)
off = math.hypot(now["x"] - world.START[0], now["y"] - world.START[1])
ok = fallen["tilt"] > 60 and now["tilt"] < 2 and off < 0.1 and abs(roll) < 2 and abs(pitch) < 2
print(f"{'PASS' if ok else 'FAIL'}  reset: tilt {fallen['tilt']:.0f} -> {now['tilt']:.0f} deg, "
      f"{off:.2f} m from start, Betaflight thinks {roll:.0f}/{pitch:.0f} deg")
sys.exit(not ok)

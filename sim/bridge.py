#!/usr/bin/env python3
"""Serves the simulated camera on TCP 9010, newest picture first.

Any UDP packet to 9011 puts the drone back at the start, upright.

Each picture: 'WHOP', width, height, simulated time (s), then BGR bytes.
"""

import math
import os
import socket
import struct
import threading

os.environ.setdefault("GZ_PARTITION", "whoop")

import numpy as np
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.image_pb2 import Image
from gz.msgs10.pose_pb2 import Pose
from gz.transport13 import Node

import lens
import world

HEADER = struct.Struct("<4sHHd")
new = threading.Condition()
latest = [0, None]
maps = lens.make_maps(*world.CAMERA_SIZE, world.CAMERA_HFOV)


def on_image(m):
    img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)[..., ::-1]
    out = lens.bend(img, maps)
    t = m.header.stamp.sec + m.header.stamp.nsec * 1e-9
    with new:
        latest[0] += 1
        latest[1] = HEADER.pack(b"WHOP", lens.OUT_W, lens.OUT_H, t) + out.tobytes()
        new.notify_all()


def serve(conn):
    seen = 0
    with conn:
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        conn.settimeout(2)
        while True:
            with new:
                new.wait_for(lambda: latest[0] != seen)
                seen, data = latest
            try:
                conn.sendall(data)
            except OSError:
                return


def reset_loop(node):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", 9011))
    x, y, z, yaw = world.START
    pose = Pose(name="whoop")
    pose.position.x, pose.position.y, pose.position.z = x, y, z
    pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    while True:
        sock.recv(64)
        print("reset", node.request("/world/room/set_pose", pose, Pose, Boolean, 1000), flush=True)


if __name__ == "__main__":
    node = Node()
    threading.Thread(target=reset_loop, args=(node,), daemon=True).start()
    node.subscribe(Image, "/fpv", on_image)
    server = socket.create_server(("0.0.0.0", 9010))
    while True:
        threading.Thread(target=serve, args=(server.accept()[0],), daemon=True).start()

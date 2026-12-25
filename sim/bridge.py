#!/usr/bin/env python3
"""Serves the simulated camera on TCP 9010, newest picture first.

Each picture: 'WHOP', width, height, simulated time (s), then BGR bytes.
"""

import os
import socket
import struct
import threading

os.environ.setdefault("GZ_PARTITION", "whoop")

import numpy as np
from gz.msgs10.image_pb2 import Image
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


if __name__ == "__main__":
    node = Node()
    node.subscribe(Image, "/fpv", on_image)
    server = socket.create_server(("0.0.0.0", 9010))
    while True:
        threading.Thread(target=serve, args=(server.accept()[0],), daemon=True).start()

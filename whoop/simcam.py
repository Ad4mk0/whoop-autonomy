"""Receives the simulated camera. Keeps only the newest picture."""

import socket
import struct
import threading
import time

import numpy as np

HEADER = struct.Struct("<4sHHd")


class SimCamera(threading.Thread):
    def __init__(self, addr=("127.0.0.1", 9010)):
        super().__init__(name="SimCamera", daemon=True)
        self.addr = addr
        self._latest = None
        self._halt = threading.Event()

    def latest(self, max_age=0.5):
        """(picture BGR, time.monotonic() on arrival, simulated time) or None if old."""
        x = self._latest
        return x if x and time.monotonic() - x[1] <= max_age else None

    def stop(self):
        self._halt.set()

    def run(self):
        while not self._halt.is_set():
            try:
                with socket.create_connection(self.addr, timeout=2) as s, s.makefile("rb") as f:
                    while not self._halt.is_set():
                        magic, w, h, t = HEADER.unpack(self._exactly(f, HEADER.size))
                        if magic != b"WHOP":
                            raise ConnectionError("bad picture header")
                        img = np.frombuffer(self._exactly(f, w * h * 3), np.uint8)
                        self._latest = (img.reshape(h, w, 3), time.monotonic(), t)
            except OSError:
                self._halt.wait(0.5)

    @staticmethod
    def _exactly(f, n):
        data = f.read(n)
        if len(data) != n:
            raise ConnectionError("simulator closed")
        return data

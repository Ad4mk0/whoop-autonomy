"""Connects elrs-groundstation to the simulator instead of the radio.

SimSerial looks like the serial port of the ELRS transmitter. It takes the same
CRSF frames and passes the channels to Betaflight SITL, so the control and
safety code under test is exactly the code that flies the real drone.
"""

import os
import socket
import struct
import sys
import time
from pathlib import Path

ELRS = Path(os.environ.get("ELRS_GROUNDSTATION",
                           Path(__file__).resolve().parents[2] / "elrs-groundstation"))
if not (ELRS / "host" / "link.py").exists():
    sys.exit(f"elrs-groundstation not found at {ELRS}; set ELRS_GROUNDSTATION")
sys.path.insert(0, str(ELRS / "host"))

import crsf  # noqa: E402


class SimSerial:
    in_waiting = 0

    def __init__(self, addr=("127.0.0.1", 9004)):
        self.addr = addr
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.parser = crsf.FrameParser()

    def write(self, data):
        for fr in self.parser.feed(data):
            if fr.type == crsf.FrameType.RC_CHANNELS_PACKED:
                us = [crsf.ch_to_us(c) for c in crsf.unpack_channels(fr.payload)]
                self.sock.sendto(struct.pack("<d16H", time.time(), *us), self.addr)
        return len(data)

    def read(self, n):
        return b""

    def reset_output_buffer(self):
        pass

    def close(self):
        self.sock.close()

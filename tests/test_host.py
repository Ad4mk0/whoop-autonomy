#!/usr/bin/env python3
"""PC-side tests. No simulator needed: python3 tests/test_host.py

With ./sim.sh running, add --live to fly through elrs-groundstation's control loop.
"""

import math
import socket
import struct
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT), str(ROOT / "sim")]

import numpy as np

import lens
import world
from whoop.simcam import HEADER, SimCamera
from whoop.simlink import SimSerial

import crsf
from link import Link
from nn_stub import NNStub


class FakePocketLink(Link):
    axes = None

    def _read_pocket(self, now):
        return None if self.axes is None else list(self.axes)


def pocket(roll=0.0, pitch=0.0, thr=0.0, yaw=0.0, arm=False):
    mid = lambda v: round(crsf.CH_MID + v * (crsf.CH_MAX - crsf.CH_MID))
    lo = crsf.CH_MIN
    return [mid(roll), mid(pitch), round(lo + thr * (crsf.CH_MAX - lo)), mid(yaw),
            crsf.CH_MAX if arm else lo, lo, lo, lo]


def test_channels_reach_betaflight_format():
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("127.0.0.1", 0)); rx.settimeout(1)
    s = SimSerial(rx.getsockname())
    ch = [crsf.CH_MID] * 16
    ch[2], ch[4] = crsf.CH_MIN, crsf.CH_MAX
    s.write(crsf.pack_channels(ch))
    data = rx.recv(200)
    assert len(data) == 40
    _, *us = struct.unpack("<d16H", data)
    assert abs(us[0] - 1500) <= 1 and us[2] < 1000 and us[4] > 2000, us


def test_split_and_damaged_frames():
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("127.0.0.1", 0)); rx.settimeout(0.2)
    s = SimSerial(rx.getsockname())
    f = crsf.pack_channels([crsf.CH_MID] * 16)
    s.write(f[:7]); s.write(f[7:])
    assert len(rx.recv(200)) == 40
    s.write(f[:-1] + bytes([f[-1] ^ 1]))
    try:
        rx.recv(200)
    except socket.timeout:
        return
    raise AssertionError("damaged frame was passed on")


def test_lens():
    mx, my = lens.make_maps(*world.CAMERA_SIZE, world.CAMERA_HFOV)
    w, h = world.CAMERA_SIZE
    assert mx.min() >= 0 and mx.max() <= w - 1, (mx.min(), mx.max())
    assert my.min() >= 0 and my.max() <= h - 1, (my.min(), my.max())
    # 30 degrees right of centre must come from 30 degrees in the flat picture
    f_in = w / 2 / math.tan(world.CAMERA_HFOV / 2)
    col = round((lens.OUT_W - 1) / 2 + 30 / 120 * lens.OUT_W)
    got = math.degrees(math.atan((mx[lens.OUT_H // 2, col] - (w - 1) / 2) / f_in))
    assert abs(got - 30) < 0.5, got


def test_import_betaflight():
    sys.path.insert(0, str(ROOT / "tools"))
    import import_betaflight as bf
    dump = """set dshot_idle_value = 750
set craft_name = SECRET
set expresslrs_uid = 1,2,3,4,5,6
profile 0
set d_roll = 40
set d_min_roll = 30
set d_pitch = 46
set d_min_pitch = 0
set d_yaw = 0
set d_min_yaw = 0
set d_max_gain = 37
set d_max_advance = 20
set p_roll = 64
profile 1
set p_roll = 99
rateprofile 0
set roll_srate = 54
rateprofile 1
set roll_srate = 11
"""
    out = bf.convert(bf.parse(dump), (4, 5, 0))
    assert (out["d_roll"], out["d_max_roll"]) == ("30", "40")       # names swapped in 4.6
    assert (out["d_pitch"], out["d_max_pitch"]) == ("46", "46")     # 0 meant "not used"
    assert (out["p_roll"], out["roll_srate"], out["motor_idle"]) == ("64", "54", "750")
    assert "craft_name" not in out and "expresslrs_uid" not in out


def test_camera_newest_and_stale():
    srv = socket.create_server(("127.0.0.1", 0))
    cam = SimCamera(srv.getsockname()); cam.start()
    c, _ = srv.accept()
    for v in (1, 2):
        c.sendall(HEADER.pack(b"WHOP", 4, 2, v) + bytes([v]) * 24)
    end = time.monotonic() + 1
    while time.monotonic() < end and not (cam.latest() and cam.latest()[2] == 2):
        time.sleep(0.01)
    img, _, t = cam.latest()
    assert t == 2 and img.shape == (2, 4, 3) and (img == 2).all()
    time.sleep(0.25)
    assert cam.latest(max_age=0.2) is None
    cam.stop(); c.close(); srv.close()


def live():
    """Take off and lose the Pocket, watching only the camera."""
    cam = SimCamera(); cam.start()
    link = FakePocketLink(SimSerial(), NNStub(), allow_tx=True)
    link.axes = pocket(); link.start()
    time.sleep(1.5)
    assert cam.latest(), "no pictures: is ./sim.sh running?"
    print(link.set_tx(True)); assert link.tx_on
    time.sleep(6)
    ground = cam.latest()[0].astype(int)
    link.axes = pocket(arm=True); time.sleep(0.5)
    link.axes = pocket(thr=0.46, arm=True); time.sleep(1.0)
    air = cam.latest()[0].astype(int)
    moved = np.abs(air - ground).mean()
    print(f"picture change after takeoff: {moved:.1f}")
    link.axes = None; time.sleep(3.0)
    a = cam.latest()[0].astype(int); time.sleep(0.5); b = cam.latest()[0].astype(int)
    still = np.abs(a - b).mean()
    print(f"picture change after losing the Pocket: {still:.2f} (at rest)")
    link.stop(); cam.stop()
    assert moved > 5 and still < 1
    print("live flight ok")


if __name__ == "__main__":
    tests = [v for k, v in list(globals().items()) if k.startswith("test_")]
    for t in tests:
        t(); print("PASS ", t.__name__)
    print(f"{len(tests)}/{len(tests)} passed")
    if "--live" in sys.argv:
        live()

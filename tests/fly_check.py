#!/usr/bin/env python3
"""Flies the simulated whoop and checks it reacts the right way. Runs in the container."""

import math
import os
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

os.environ.setdefault("GZ_PARTITION", "whoop")

from gz.msgs10.odometry_pb2 import Odometry
from gz.transport13 import Node

SIM = Path(__file__).resolve().parent.parent / "sim"
sys.path.insert(0, str(SIM))
import world

state = {}
lock = threading.Lock()


def on_odom(m):
    p, q = m.pose.position, m.pose.orientation
    t = m.header.stamp.sec + m.header.stamp.nsec * 1e-9
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
    tilt = math.degrees(math.acos(max(-1, min(1, 1 - 2 * (q.x ** 2 + q.y ** 2)))))
    with lock:
        old = dict(state)
        state.update(t=t, at=time.monotonic(), x=p.x, y=p.y, z=p.z, yaw=yaw, tilt=tilt)
        dt = t - old.get("t", t)
        if dt > 0:
            for k in "xyz":
                v = (state[k] - old[k]) / dt
                state["v" + k] = 0.8 * old.get("v" + k, 0) + 0.2 * v


class Pilot:
    """Holds height with throttle; other sticks are given in -1..1."""

    def __init__(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.i, self.throttle = 0.0, 0.0
        self.track = []
        self.gap = self.stale = 0.0             # worst pause in commands, oldest position used
        self.sent = None

    def send(self, roll=0, pitch=0, thr=0, yaw=0, arm=False):
        us = [1500 + 500 * roll, 1500 + 500 * pitch, 1000 + 1000 * thr, 1500 + 500 * yaw,
              2000 if arm else 1000] + [1000] * 11
        now = time.monotonic()
        self.gap, self.sent = max(self.gap, now - (self.sent or now)), now
        self.sock.sendto(struct.pack("<d16H", time.time(), *map(int, us)), ("127.0.0.1", 9004))

    def hold(self, s):
        """Sticks that return to the starting point, so drift cannot reach a wall."""
        ex, ey = world.START[0] - s["x"], world.START[1] - s["y"]
        # Betaflight softens small stick movements: 0.06 gives only about 0.5 degrees
        ax, ay = 0.5 * ex - 0.8 * s.get("vx", 0), 0.5 * ey - 0.8 * s.get("vy", 0)
        c, n = math.cos(s["yaw"]), math.sin(s["yaw"])
        lim = lambda v: max(-0.3, min(0.3, v))
        return {"pitch": lim(c * ax + n * ay), "roll": lim(n * ax - c * ay)}

    def fly(self, seconds, height=1.1, **sticks):
        with lock:
            start = dict(state)
        s, limit = start, time.monotonic() + 5 * seconds
        while s["t"] < start["t"] + seconds and time.monotonic() < limit:   # simulated time
            with lock:
                s = dict(state)
            now = time.monotonic()
            self.stale = max(self.stale, now - s["at"])
            e = height - s["z"]
            self.i = max(-0.2, min(0.2, self.i + e * 0.01 * 0.10))
            self.throttle = max(0.05, min(0.6, 0.30 + self.i + 0.25 * e - 0.18 * s.get("vz", 0)))
            self.send(thr=self.throttle, arm=True, **(sticks or self.hold(s)))
            self.track.append(s)
            time.sleep(0.01)
        with lock:
            return start, dict(state)


def main():
    results = []

    def check(name, ok, detail):
        results.append(ok)
        print(f"{'PASS' if ok else 'FAIL'}  {name}: {detail}", flush=True)

    sim = subprocess.Popen([str(SIM / "start.sh"), "--no-camera"], start_new_session=True)
    try:
        node = Node()
        node.subscribe(Odometry, "/odom", on_odom)
        p = Pilot()
        end = time.monotonic() + 25
        while "vz" not in state and time.monotonic() < end and sim.poll() is None:
            p.send(); time.sleep(0.02)
        if "vz" not in state:
            sys.exit("simulator did not start")
        end = time.monotonic() + 7
        t0, w0 = state["t"], time.monotonic()
        while time.monotonic() < end:
            p.send(); time.sleep(0.01)
        check("speed", 0.8 < (state["t"] - t0) / (time.monotonic() - w0) < 1.1,
              f"{(state['t'] - t0) / (time.monotonic() - w0):.2f}x real time")
        check("stays put disarmed", state["z"] < 0.05, f"height {state['z']:.3f} m")

        for _ in range(50):                     # Betaflight only arms at zero throttle
            p.send(arm=True); time.sleep(0.01)
        p.fly(5)
        p.track.clear()
        p.fly(3)
        zs = [s["z"] for s in p.track]
        check("hover", max(abs(z - 1.1) for z in zs) < 0.12,
              f"height {min(zs):.2f}..{max(zs):.2f} m, throttle stick {p.throttle:.0%}")
        check("level", max(s["tilt"] for s in p.track) < 5,
              f"worst tilt {max(s['tilt'] for s in p.track):.1f} deg")

        a, b = p.fly(0.6, pitch=0.25)
        off = max(math.hypot(q["x"] - world.START[0], q["y"] - world.START[1]) for q in p.track)
        check("holds position", off < 0.3, f"at most {off:.2f} m off")
        check("pitch stick forward", b["vx"] > 0.2, f"forward speed {b['vx']:+.2f} m/s")
        p.fly(2.5)
        a, b = p.fly(0.6, roll=0.25)
        check("roll stick right", b["vy"] - a["vy"] < -0.2, f"sideways speed change {b['vy'] - a['vy']:+.2f} m/s (right is -)")
        p.fly(2.5)
        a, b = p.fly(0.5, yaw=0.3)
        turn = math.degrees(math.remainder(b["yaw"] - a["yaw"], 2 * math.pi))
        check("yaw stick right", turn < -3, f"turned {turn:+.0f} deg (right is -)")

        print(f"      worst pause in commands {p.gap * 1000:.0f} ms, oldest position {p.stale * 1000:.0f} ms; "
              f"at x={b['x']:.2f} y={b['y']:.2f} z={b['z']:.2f}")
        check("test itself ran smoothly", p.gap < 0.1 and p.stale < 0.1, "no long pauses")
        with lock:
            z0 = state["z"]
        time.sleep(3)
        check("signal lost", z0 > 0.5 and state["z"] < 0.1, f"height {z0:.2f} -> {state['z']:.2f} m")
    finally:
        os.killpg(sim.pid, signal.SIGTERM)
        for f in ("betaflight.log", "gazebo.log"):
            path = Path("/tmp/whoop") / f
            if path.exists() and not (results and all(results)):
                print(f"--- {f}\n" + "\n".join(path.read_text(errors="replace").replace("[FLASH", "\n[FLASH").splitlines()[-12:]))
    print(f"{sum(results)}/{len(results)} passed")
    sys.exit(0 if results and all(results) else 1)


main()

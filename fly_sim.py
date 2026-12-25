#!/usr/bin/env python3
"""Fly the simulated whoop with the Pocket. Start ./sim.sh first.

Keys: t transmit on/off, k kill, c clear kill, r back to start (disarmed), q quit.
"""

import argparse
import socket

import cv2
import numpy as np

from whoop.simcam import SimCamera
from whoop.simlink import SimSerial

from link import Link           # elrs-groundstation
from nn_stub import NNStub


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--joystick", help="event device of the Pocket, if not found by itself")
    args = ap.parse_args()

    cam = SimCamera()
    link = Link(SimSerial(), NNStub(), allow_tx=True, joystick=args.joystick)
    cam.start()
    link.start()
    msg = "press t to transmit"
    try:
        while True:
            x = cam.latest()
            if x:
                view = cv2.resize(x[0], (960, 540), interpolation=cv2.INTER_LINEAR)
            else:
                view = np.zeros((540, 960, 3), np.uint8)
                cv2.putText(view, "no picture: is ./sim.sh running?", (180, 270), 0, 1, (255, 255, 255), 2)
            while link.log:
                msg = link.log.popleft()
            state = f"{'TX' if link.tx_on else 'tx off'}  {'ARMED' if link.control.armed else 'disarmed'}  {link.decision.source.value}"
            for y, text in ((30, state), (525, msg)):
                cv2.putText(view, text, (12, y), 0, 0.7, (0, 0, 0), 4)
                cv2.putText(view, text, (12, y), 0, 0.7, (255, 255, 255), 1)
            cv2.imshow("whoop simulator", view)
            key = cv2.waitKey(15) & 0xFF
            if key == ord("t"):
                msg = link.set_tx(not link.tx_on) or msg
            elif key == ord("k"):
                link.kill()
            elif key == ord("c"):
                msg = "kill cleared" if link.clear_kill() else "disarm on the Pocket first"
            elif key == ord("r"):
                if link.tx_on and link.control.armed:
                    msg = "disarm first, then r"
                else:
                    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as u:
                        u.sendto(b"reset", ("127.0.0.1", 9011))
                    msg = "back at the start"
            elif key == ord("q"):
                if link.can_quit():
                    break
                msg = "disarm first (or press k)"
    finally:
        link.stop()
        cam.stop()
        link.join(1)


if __name__ == "__main__":
    main()

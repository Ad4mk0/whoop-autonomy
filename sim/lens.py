"""Turns Gazebo's flat picture into what a wide FPV lens shows.

The result covers 120 degrees across, evenly spaced by angle. The real lens
sees more (173 degrees published), so real video must be cropped to the same
120 degrees before it is compared with this. MEASURE that crop with a
checkerboard; it is not known yet.
"""

import math

import cv2
import numpy as np

OUT_W, OUT_H = 320, 180
OUT_HFOV = math.radians(120)


def make_maps(in_w, in_h, in_hfov):
    f_in = in_w / 2 / math.tan(in_hfov / 2)
    f_out = OUT_W / OUT_HFOV                        # pixels per radian
    x, y = np.meshgrid(np.arange(OUT_W) - (OUT_W - 1) / 2,
                       np.arange(OUT_H) - (OUT_H - 1) / 2)
    r = np.hypot(x, y)
    k = f_in * np.tan(r / f_out) / np.maximum(r, 1e-9)
    return ((x * k + (in_w - 1) / 2).astype(np.float32),
            (y * k + (in_h - 1) / 2).astype(np.float32))


def bend(img, maps):
    return cv2.remap(img, *maps, cv2.INTER_LINEAR)

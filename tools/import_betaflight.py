#!/usr/bin/env python3
"""Turns a real drone's Betaflight 'dump all' into settings for the simulator.

    python3 tools/import_betaflight.py dump_all.txt > sim/drone.txt

Only listed flight settings are copied, so names, serial numbers and binding IDs
in the dump never reach the output.
"""

import re
import sys

COPY = re.compile(r"""^(
    [pifs]_(roll|pitch|yaw) | angle_\w+ | horizon_\w+ | anti_gravity_\w+ | tpa_\w+
  | iterm_(rotation|relax|relax_type|relax_cutoff|windup) | pidsum_limit(_yaw)?
  | throttle_boost(_cutoff)? | feedforward_\w+ | thrust_linear | motor_output_limit
  | dterm_lpf\w+ | dterm_notch_\w+ | gyro_lpf\w+ | yaw_lowpass_hz
  | (yaw_)?deadband | min_check | max_check | airmode_start_throttle_percent
  | failsafe_(delay|throttle|procedure|recovery_delay|stick_threshold)
  | thr_mid | thr_expo | rates_type | quickrates_rc_expo | throttle_limit_\w+
  | (roll|pitch|yaw)_(rc_rate|expo|srate|rate_limit)
)$""", re.X)
# Not available in the simulator: dynamic notch, dynamic idle (needs motor RPM),
# battery sag compensation. Motor direction does not matter: the model matches it.


def parse(text):
    """Global settings plus the first PID profile and first rate profile."""
    out, section = {}, "master"
    for line in text.splitlines():
        line = line.strip()
        if m := re.match(r"(profile|rateprofile) (\d+)$", line):
            section = m[1] + m[2]
        elif m := re.match(r"set (\w+) = (.+)$", line):
            if section in ("master", "profile0", "rateprofile0"):
                out.setdefault(m[1], m[2])
    return out


def convert(s, version):
    new = {k: v for k, v in s.items() if COPY.match(k)}
    if version < (4, 6):
        # Before 4.6 d_roll was the maximum and d_min_roll the normal value.
        for a in ("roll", "pitch", "yaw"):
            top, low = int(s[f"d_{a}"]), int(s[f"d_min_{a}"])
            new[f"d_{a}"] = str(low if low else top)
            new[f"d_max_{a}"] = str(top)
        new["motor_idle"] = s["dshot_idle_value"]
    else:
        for k in ("d_roll", "d_pitch", "d_yaw", "d_max_roll", "d_max_pitch", "d_max_yaw", "motor_idle"):
            new[k] = s[k]
    new["d_max_gain"], new["d_max_advance"] = s["d_max_gain"], s["d_max_advance"]
    # The sliders would recalculate the numbers copied above.
    for k in ("pids_mode", "gyro_filter", "dterm_filter"):
        new[f"simplified_{k}"] = "OFF"
    return new


def main():
    text = open(sys.argv[1]).read()
    m = re.search(r"# Betaflight / \S+ \(\w+\) (\d+)\.(\d+)\.(\d+)", text)
    if not m:
        sys.exit("no Betaflight version found: is this the output of 'dump all'?")
    version = tuple(map(int, m.groups()))
    print(f"# From a real drone running Betaflight {'.'.join(m.groups())}, by tools/import_betaflight.py")
    for k, v in sorted(convert(parse(text), version).items()):
        print(f"set {k} = {v}")


if __name__ == "__main__":
    main()

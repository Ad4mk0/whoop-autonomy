# whoop-autonomy

Teaching a small ducted drone to fly around a room by itself, first in simulation.

![What the simulated camera sees](docs/sim-view.png)

**Status:** the simulator flies. Recording, training and autonomous flight are not built yet.

## How it fits together

| Repository | Job |
|---|---|
| [c5vrx-groundstation](https://github.com/Ad4mk0/c5vrx-groundstation) | receives the drone's video |
| [elrs-groundstation](https://github.com/Ad4mk0/elrs-groundstation) | sends controls; the pilot can take over at any time |
| whoop-autonomy | simulator, and later the neural net |

The simulator runs real Betaflight 2026.12.2 on a model of a BETAFPV Meteor75 Pro II.
Controls pass through the same elrs-groundstation code that flies the real drone:

```
Pocket (USB) -> elrs-groundstation control loop -> Betaflight SITL <-> Gazebo -> camera -> PC
```

## Run it

Needs Linux with Docker, an Intel or AMD graphics chip, and elrs-groundstation cloned
next to this repository (or set `ELRS_GROUNDSTATION`). Everything else is in the
container, defined in [`sim/Dockerfile`](sim/Dockerfile): Ubuntu 22.04, Gazebo Harmonic,
Betaflight SITL and the Python packages. The image takes about 2.2 GB.

```
./sim.sh build          # once
./sim.sh                # simulator, leave it running
./sim.sh fly            # second terminal: video window and Pocket
```

To run the PC side without the container, install `numpy`, `opencv-python` and
`pyserial`, then use `python3 fly_sim.py`.

Connect the Pocket as a USB joystick. Arm switch off and throttle down, press `t`,
then arm. `k` kills, `c` clears the kill, `q` quits. The drone is always in Angle mode.

The simulator never opens the radio's serial port, so it cannot move the real drone.

## Tests

```
python3 tests/test_host.py          # PC side, no simulator needed
./sim.sh test                       # takeoff, hover, stick directions, signal loss, camera
python3 tests/test_host.py --live   # through elrs-groundstation, with ./sim.sh running
```

## What is known and what is guessed

| Value | Source |
|---|---|
| 27.98 g drone, 14.1 g battery (LAVA II 580 mAh), 80 mm wheelbase | published |
| thrust 6.33 times the weight | published; assumed to include the battery |
| motor response, drag, inertia, sensor noise | guessed |
| camera tilt, room and gate sizes | guessed, marked `MEASURE` in `sim/world.py` |
| lens | even 120 degree view; the real one is wider and not yet measured |
| analog video noise, video delay, battery sag, ground and wall effects | not simulated |

A net trained here will not fly the real drone until the guesses are replaced
with measurements.

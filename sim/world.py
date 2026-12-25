#!/usr/bin/env python3
"""Writes the Gazebo world: a room, two coloured gates and the whoop.

Values marked MEASURE are guesses to replace with real measurements.
"""

import math
import sys

# BETAFPV Meteor75 Pro II, analog, with a LAVA II 580 mAh battery
MASS = 0.02798 + 0.0141                 # kg, published weights
THRUST_TO_WEIGHT = 6.33                 # published, taken as all-up weight
WHEELBASE = 0.080                       # m, published
CAMERA_HFOV = 2.31                      # rad. Flat picture; sim/lens.py bends it
CAMERA_TILT = math.radians(20)          # MEASURE
CAMERA_SIZE, CAMERA_HZ = (480, 270), 30

ROOM = (6.0, 5.0, 2.7)                  # MEASURE: x, y, height in m
GATE_HOLE, GATE_BAR = 0.8, 0.08         # MEASURE
GATES = [                               # x, y, centre height, heading, colour
    (0.0, 1.4, 1.1, 0.0, (1.0, 0.25, 0.0)),
    (0.0, -1.4, 1.1, math.pi, (0.0, 0.35, 1.0)),
]
START = (-1.5, 0.0, 0.03, 0.0)          # x, y, z, heading: open floor between the gates


def box(name, pose, size, rgb):
    c = " ".join(f"{v:.2f}" for v in rgb)
    geo = f"<geometry><box><size>{size[0]} {size[1]} {size[2]}</size></box></geometry>"
    return (f'<collision name="{name}_c"><pose>{pose}</pose>{geo}</collision>'
            f'<visual name="{name}_v"><pose>{pose}</pose>{geo}<material>'
            f"<ambient>{c} 1</ambient><diffuse>{c} 1</diffuse></material></visual>")


def static(name, pose, parts):
    return (f'<model name="{name}"><static>true</static><pose>{pose}</pose>'
            f'<link name="l">{"".join(parts)}</link></model>')


def room():
    x, y, h = ROOM
    t = 0.1
    parts = [
        box("floor", f"0 0 {-t/2} 0 0 0", (x, y, t), (0.45, 0.33, 0.22)),
        box("ceiling", f"0 0 {h+t/2} 0 0 0", (x, y, t), (0.9, 0.9, 0.9)),
        box("north", f"0 {y/2+t/2} {h/2} 0 0 0", (x, t, h), (0.82, 0.80, 0.74)),
        box("south", f"0 {-y/2-t/2} {h/2} 0 0 0", (x, t, h), (0.74, 0.79, 0.82)),
        box("east", f"{x/2+t/2} 0 {h/2} 0 0 0", (t, y, h), (0.80, 0.76, 0.70)),
        box("west", f"{-x/2-t/2} 0 {h/2} 0 0 0", (t, y, h), (0.70, 0.72, 0.70)),
        # Things to see: door, window, shelf, sofa, rug
        box("door", f"{x/2-.02} -1.2 1.0 0 0 0", (0.04, 0.9, 2.0), (0.35, 0.20, 0.10)),
        box("window", f"1.0 {y/2-.02} 1.5 0 0 0", (1.4, 0.04, 1.1), (0.55, 0.75, 0.95)),
        box("shelf", f"{-x/2+.18} -1.5 0.9 0 0 0", (0.35, 1.0, 1.8), (0.25, 0.18, 0.12)),
        box("sofa", f"0 {-y/2+.35} 0.3 0 0 0", (1.9, 0.7, 0.6), (0.20, 0.30, 0.22)),
        box("rug", "0 0 0.003 0 0 0", (2.4, 1.3, 0.006), (0.55, 0.10, 0.12)),
    ]
    return static("room", "0 0 0 0 0 0", parts)


def gate(i, x, y, z, yaw, rgb):
    d, b = GATE_HOLE / 2 + GATE_BAR / 2, GATE_BAR
    full = GATE_HOLE + 2 * b
    return static(f"gate{i}", f"{x} {y} {z} 0 0 {yaw}", [
        box("top", f"0 0 {d} 0 0 0", (b, full, b), rgb),
        box("bottom", f"0 0 {-d} 0 0 0", (b, full, b), rgb),
        box("left", f"0 {d} 0 0 0 0", (b, full, b), rgb).replace(
            f"{b} {full} {b}", f"{b} {b} {full}"),
        box("right", f"0 {-d} 0 0 0 0", (b, full, b), rgb).replace(
            f"{b} {full} {b}", f"{b} {b} {full}"),
    ])


def whoop(camera=True):
    x, y, z, yaw = START
    w, h = CAMERA_SIZE
    cam = "" if not camera else f"""
<sensor name="fpv" type="camera"><pose>0.03 0 0.02 0 {-CAMERA_TILT:.4f} 0</pose>
 <always_on>1</always_on><update_rate>{CAMERA_HZ}</update_rate><topic>/fpv</topic>
 <camera><horizontal_fov>{CAMERA_HFOV:.4f}</horizontal_fov>
  <image><width>{w}</width><height>{h}</height></image><clip><near>0.02</near><far>30</far></clip>
 </camera></sensor>"""
    return f"""<model name="whoop"><pose>{x} {y} {z} 0 0 {yaw}</pose>
<link name="base">
 <inertial><mass>{MASS}</mass><inertia><ixx>1.5e-5</ixx><iyy>2.1e-5</iyy><izz>3.2e-5</izz></inertia></inertial>
 <collision name="ducts"><geometry><box><size>0.1 0.1 0.03</size></box></geometry>
  <surface><friction><ode><mu>0.6</mu><mu2>0.6</mu2></ode></friction></surface></collision>
 <visual name="body"><geometry><cylinder><radius>0.054</radius><length>0.016</length></cylinder></geometry>
  <material><ambient>.1 .1 .1 1</ambient><diffuse>.1 .1 .1 1</diffuse></material></visual>{cam}
</link>
<plugin filename="WhoopPlugin" name="WhoopPlugin">
 <wheelbase>{WHEELBASE}</wheelbase>
 <max_thrust_per_motor>{MASS * 9.80665 * THRUST_TO_WEIGHT / 4:.4f}</max_thrust_per_motor>
</plugin>
<plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
 <odom_frame>world</odom_frame><robot_base_frame>base</robot_base_frame><dimensions>3</dimensions>
 <odom_publish_frequency>100</odom_publish_frequency><odom_topic>/odom</odom_topic></plugin>
</model>"""


def world(camera=True):
    gates = "".join(gate(i, *g) for i, g in enumerate(GATES, 1))
    render = "" if not camera else (
        '<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">'
        "<render_engine>ogre2</render_engine></plugin>")
    return f"""<?xml version="1.0"?>
<sdf version="1.9"><world name="room">
<physics name="2ms" type="ignored"><max_step_size>0.002</max_step_size><real_time_factor>1</real_time_factor></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
{render}
<scene><ambient>0.55 0.55 0.55 1</ambient><background>0.8 0.8 0.8 1</background><shadows>false</shadows></scene>
<light type="point" name="lamp"><pose>0 0 2.5 0 0 0</pose><diffuse>.7 .68 .6 1</diffuse>
 <attenuation><range>12</range><constant>0.6</constant><linear>0.1</linear><quadratic>0.02</quadratic></attenuation></light>
{room()}{gates}{whoop(camera)}
</world></sdf>
"""


if __name__ == "__main__":
    print(world("--no-camera" not in sys.argv))

"""Contact-driven Pollen transfer and outtake. Robot coordinates, dimensions in inches."""

import itertools
import math

import numpy as np

from footprint import INCH

FREE_RPM = 4350
INERTIA = 0.00028  # kg m², provisional wheel and reflected motor inertia
OPEN, CLOSED = 0.50, 0.76
TRAVEL = 0.12  # seconds
STROKE = 0.06  # metres
GEARING = 1.5
DRAG = 0.5 * 1.2 * 0.47 * math.pi * (1.4 * INCH) ** 2
# Centre of the 72 mm Rhino from the GLB. The nominal 4.40 inch hood
# is too loose on its own. The counter-roller gap and compliance model
# the observed pinch. Verify both against the assembled mechanism.
AXLE = (1.24, 9.13)
RADIUS = 0.036 / INCH
GAP = 2.60
COUNTER = 0.50
RPM_PER_RAD_S = 60 / math.tau
# Overlapping contact patches stand in for the moving tubing/belt.
# The last roller lifts the ball from the bend into the flywheel.
ROLLERS = [(0.1 + j * 0.92, 5.88, 1.1) for j in range(8)] + [(0.52, 7.55, 1.1)]
COUNTERS = [
    (
        AXLE[0] - (RADIUS + GAP + COUNTER) * math.cos(a),
        AXLE[1] + (RADIUS + GAP + COUNTER) * math.sin(a),
        COUNTER,
    )
    for a in np.radians([-8, 7.65, 23.3])
]
WHEELS = [(*AXLE, RADIUS), *COUNTERS, *ROLLERS]
SLOTS = [(-2.25, 5.54), (-0.12, 3.48), (2.72, 3.48), (5.56, 3.48)]
BEND = [
    (0.1 - 3.965 * math.sin(a), 5.88 - 3.93 * math.cos(a)) for a in np.linspace(0, math.pi / 2, 10)
]
BEND += [(-3.5, 7.45), (-2.97, 8.65)]
# Capsule centre radius includes the 0.13 inch thickness.
HOOD = [
    (AXLE[0] - 4.53 * math.cos(a), AXLE[1] + 4.53 * math.sin(a))
    for a in np.radians(np.linspace(-6, 23.3, 6))
]


def xyz(*args):
    return " ".join(str(x * INCH) for x in args)


def bodies():
    parts = []
    fixed = 'mass="0" contype="0" conaffinity="2" priority="1" friction=".15" solref=".004 1"'

    def box(name, x, y, z, hx, hy, hz):
        parts.append(
            f'<geom name="{name}" type="box" pos="{xyz(x, y, z)}" size="{xyz(hx, hy, hz)}" {fixed}/>'
        )

    def guide(name, a, b):
        parts.append(
            f'<geom name="{name}" type="capsule" fromto="{xyz(a[0], 0, a[1], b[0], 0, b[1])}" size="{xyz(0.13)}" {fixed}/>'
        )

    def wheel(name, x, z, r, inertia):
        parts.append(f"""<body pos="{xyz(x, 0, z)}">
          <joint name="{name}" type="hinge" axis="0 1 0" armature="{inertia}"/>
          <geom name="{name}" type="cylinder" size="{xyz(r, 1)}" euler="90 0 0"
                mass=".01" contype="0" conaffinity="2" priority="2" condim="3"
                friction="1.1" solref=".004 1" solimp=".35 .45 .004"/>
        </body>""")

    box("bed", 3.8, 0, 1.93, 3.8, 1.55, 0.15)
    box("end", 7.9, 0, 3, 0.1, 1.55, 1.5)
    for side in (-1, 1):
        box(f"rail{side}", 2, side * 1.54, 6, 6, 0.1, 5)
    for name, path in (("guide", BEND), ("hood", HOOD)):
        for j, (a, b) in enumerate(itertools.pairwise(path)):
            guide(f"{name}{j}", a, b)
    for j, (x, z, r) in enumerate(ROLLERS):
        wheel(f"feed{j}", x, z, r, 0.00002)
    parts.append(f"""<body pos="{xyz(-3.5, 0, 7.15)}">
      <joint name="gate" type="slide" axis="-1 0 0"/>
      <geom name="stop" type="box" size="{xyz(1.45, 1, 0.12)}" mass=".03"
            contype="0" conaffinity="2" priority="1" solref=".004 1"/>
    </body>""")
    wheel("flywheel", *AXLE, RADIUS, INERTIA)
    for j, counter in enumerate(COUNTERS):
        wheel(f"counter{j}", *counter, 0.000003)
    return "".join(parts)


class Launcher:
    def __init__(self, data):
        self.fly = data.joint("flywheel")
        self.stop = data.joint("gate")
        self.feeds = [data.joint(f"feed{j}") for j in range(len(ROLLERS))]
        self.counters = [data.joint(f"counter{j}") for j in range(len(COUNTERS))]
        self.shots = 0
        self.airborne = set()
        self.stroke = 0

    def snapshot(self):
        return tuple(j.qpos[0] for j in (self.fly, *self.counters, *self.feeds))

    @property
    def rpm(self):
        return self.fly.qvel[0] * RPM_PER_RAD_S

    @property
    def gate(self):
        return CLOSED - (CLOSED - OPEN) * self.stop.qpos[0] / STROKE

    def step(self, game, dt, power, transfer, gate, intake):
        omega = self.fly.qvel[0]
        torque = (FREE_RPM * power / RPM_PER_RAD_S - omega) * INERTIA / (0.28 if power else 0.9)
        # Speed-error coupling approximates compliant belts. Reflect load
        # torque through the gearing, including slip when torque saturates.
        for joint in self.counters:
            drive = max(-0.05, min(0.05, (-GEARING * omega - joint.qvel[0]) * 0.002))
            joint.qfrc_applied[0] = drive
            torque += GEARING * drive
        self.fly.qfrc_applied[0] = torque
        # The intake assists along the bed. Transfer alone drives the
        # two ends of the bend, including when idling against the stop.
        for j, joint in enumerate(self.feeds):
            speed = transfer * 42
            if 0 < j < len(ROLLERS) - 1 and intake > 0 and transfer >= 0:
                speed = max(speed, intake * 65)
            joint.qfrc_applied[0] = max(-0.065, min(0.065, (speed - joint.qvel[0]) * 0.003))
        # Rate-limit the servo setpoint. Contact can displace the actual stop.
        goal = STROKE * (CLOSED - gate) / (CLOSED - OPEN)
        self.stroke += max(-dt * STROKE / TRAVEL, min(dt * STROKE / TRAVEL, goal - self.stroke))
        self.stop.qfrc_applied[0] = (
            3000 * (self.stroke - self.stop.qpos[0]) - 16 * self.stop.qvel[0]
        )
        # Count upward departures above the last roller. No impulses,
        # pose changes or RPM corrections are applied at this crossing.
        for i in tuple(game.held):
            if game.balls[i, 2] > 12 * INCH and game.velocities[i, 2] > 0:
                game.held.remove(i)
                self.shots += 1
                self.airborne.add(i)
        for i in tuple(self.airborne):
            force = game.forces[i, :3]
            if game.balls[i, 2] < 1.5 * INCH:
                force[:] = 0
                self.airborne.remove(i)
            else:
                v = game.velocities[i, :3]
                force[:] = -DRAG * np.linalg.norm(v) * v

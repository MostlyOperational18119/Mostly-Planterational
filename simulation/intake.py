"""Two servo pivots and a driven roller. Robot-local geometry in inches."""

import math

import numpy as np

from footprint import INCH
from game import FLOWERS, START

# Centres in the Wall-E GLB relative to the mean wheel centre on the floor.
PIVOT = np.array([-6.02, 0, 4.84])
ROLLER = np.array([-8.81, 0, 4.40])
LIP = np.array([-11.50, -0.22, 1.72])
RADIUS = 1.92
CROSSBAR = np.array([-11.07, 0, 4.03])
BAR_SIZE = (0.38, 4.72, 0.97)
LIP_SIZE = (0.69, 7.44, 0.245)
HALF_WIDTH = 4.55
# Provisional linkage curves. Zero radians is the CAD pose. The raised
# positions fold the assembly inside the measured front wall clearance.
ARM_UP, NECTAR, POLLEN = 2.0, 0.27, 0.0
RAMP_UP, RAMP_DOWN = 2.1, -0.235
# Servo presets from Intake.java.
ARM_CURVE = ([0.15, 0.78, 0.87], [ARM_UP, NECTAR, POLLEN])
RAMP_CURVE = ([0.08, 0.75], [RAMP_UP, RAMP_DOWN])


def xyz(point):
    return " ".join(map(str, np.array(point) * INCH))


def bodies():
    # Bit 4 contacts field obstacles. The roller and lip also contact free
    # pieces (bit 2). Linkage internals do not collide with the chassis.
    return f"""
    <body name="arm" pos="{xyz(PIVOT)}" gravcomp="1">
      <joint name="lift" type="hinge" axis="0 1 0" range="0 {math.degrees(ARM_UP)}" armature=".002"/>
      <geom name="crossbar" type="box" pos="{xyz(CROSSBAR - PIVOT)}" size="{xyz(BAR_SIZE)}"
            mass=".12" contype="4" conaffinity="0"/>
      <body name="roller" pos="{xyz(ROLLER - PIVOT)}" gravcomp="1">
        <joint name="spin" type="hinge" axis="0 1 0" armature=".0003"/>
        <geom name="rubber" type="cylinder" size="{xyz([RADIUS, HALF_WIDTH])}" euler="90 0 0"
              mass=".16" contype="4" conaffinity="2" friction="1 .002 .0005" solref=".015 1"/>
      </body>
    </body>
    <body name="ramp" pos="{xyz(PIVOT)}" gravcomp="1">
      <joint name="fold" type="hinge" axis="0 1 0" range="{math.degrees(RAMP_DOWN)} {math.degrees(RAMP_UP)}" armature=".002"/>
      <geom name="lip" type="box" pos="{xyz(LIP - PIVOT)}" size="{xyz(LIP_SIZE)}"
            mass=".12" contype="4" conaffinity="2"/>
    </body>"""


ACTUATORS = """
<actuator>
  <position joint="lift" kp="24" kv=".72" forcerange="-2.5 2.5"/>
  <position joint="fold" kp="24" kv=".72" forcerange="-2.5 2.5"/>
  <velocity joint="spin" kv=".035" forcerange="-.35 .35"/>
</actuator>"""


class Intake:
    def __init__(self, model, data):
        self.d = data
        self.arm = data.joint("lift")
        self.ramp = data.joint("fold")
        self.roller = data.joint("spin")
        self.arm.qpos[0] = data.ctrl[0] = ARM_UP
        self.ramp.qpos[0] = data.ctrl[1] = RAMP_UP
        self.rubber = model.geom("rubber").id
        self.lip = model.geom("lip").id
        self.pieces = {model.body(f"piece{i}").geomadr[0]: i for i in range(len(START))}

    def command(self, dt, power, servo, ramp):
        # Limit requested travel before the torque-limited position servos.
        for i, (value, curve) in enumerate(((servo, ARM_CURVE), (ramp, RAMP_CURVE))):
            desired = np.interp(value, *curve)
            if i == 0:
                self.target = desired
            delta = desired - self.d.ctrl[i]
            self.d.ctrl[i] += max(-6 * dt, min(6 * dt, delta))
        self.d.ctrl[2] = -34 * power

    def snapshot(self):
        return self.arm.qpos[0], self.ramp.qpos[0], self.roller.qpos[0]

    def pickup(self, game):
        if self.roller.qvel[0] > -2:
            return None
        # The dropped flower lip reaches the base of the stack while the
        # roller is lifted. Approximate the flexible flower feed at the lip.
        if self.arm.qpos[0] > ARM_UP - 0.12 and self.ramp.qpos[0] < RAMP_DOWN + 0.08:
            a = self.d.qpos[2]
            c, s = math.cos(a), math.sin(a)
            lip = self.d.geom_xpos[self.lip, :2] / INCH
            for flower in FLOWERS:
                dx, dy = flower - lip
                if not (0 < c * dx + s * dy < 4.15 and abs(-s * dx + c * dy) < 4.5):
                    continue
                for i, (kind, _) in enumerate(START):
                    if kind != "Pollen" or i in game.supply or i in game.held:
                        continue
                    pos = game.balls[i, :3] / INCH
                    if pos[2] < 2 and np.linalg.norm(pos[:2] - flower) < 1:
                        return i
            return None
        # Floor pickup requires actual rubber contact, at the correct height.
        # A moving arm crossing the Nectar preset shouldn't scoop Nectar.
        for a, b in self.d.contact.geom:
            if self.rubber != a and self.rubber != b:
                continue
            i = self.pieces.get(b if a == self.rubber else a)
            if i is None or i in game.held:
                continue
            kind = START[i][0]
            if kind == "Pollen":
                target = POLLEN
            elif kind == game.alliance.title() + " Nectar":
                target = NECTAR
            else:
                continue
            if (
                abs(self.arm.qpos[0] - target) < 0.09
                and abs(self.target - target) < 0.04
                and game.balls[i, 2] < 2.5 * INCH
            ):
                return i
        return None


def outlines(angles):
    """Planar footprints of the moving collision shapes, in robot inches."""
    arm, ramp, _ = angles
    for centre, angle, size in (
        (ROLLER, arm, None),
        (CROSSBAR, arm, BAR_SIZE),
        (LIP, ramp, LIP_SIZE),
    ):
        c, s = math.cos(angle), math.sin(angle)
        dx, _, dz = centre - PIVOT
        x = PIVOT[0] + dx * c + dz * s
        y = centre[1]
        hx, hy = (
            (RADIUS, HALF_WIDTH) if size is None else (abs(c) * size[0] + abs(s) * size[2], size[1])
        )
        yield [(x - hx, y - hy), (x + hx, y - hy), (x + hx, y + hy), (x - hx, y + hy)]

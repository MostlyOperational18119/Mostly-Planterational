"""BIOBUZZ mechanisms. Layout in field inches, MuJoCo dynamics in SI."""

import math

import numpy as np

from footprint import INCH
from launcher import SLOTS, Launcher

PIVOTS = ((72, 84.75, 43.95), (72, 59.25, 43.95))
LIMIT = math.radians(30)
REST = (LIMIT, -LIMIT)
# Two opposing 970A plungers on each HIVE. The axle-to-plunger offset
# comes from the STEP. Engagement and force curve need a real tip trace.
ARM = 3.54 * INCH
ENGAGE = math.radians(19)
DAMPING = 290.0  # N s/m, provisional
# Diameter (in), mass (lb), from the team field notes.
PIECES = {"Pollen": (2.8, 0.055), "Red Nectar": (3.6, 0.091), "Blue Nectar": (3.6, 0.091)}
FLOWERS = [(48.60, 140.04), (95.40, 3.96), (3.96, 48.60), (140.04, 95.40)]


def damper_torque(angle, velocity, coefficient=DAMPING):
    """Virtual work: plunger speed = d(stroke)/d(angle) * angular speed."""
    if angle * velocity <= 0 or abs(angle) <= ENGAGE:
        return 0.0
    # Only the plunger on the approaching stop compresses. No suction on return.
    lever = ARM * math.cos(abs(angle) - ENGAGE)
    return -coefficient * lever**2 * velocity


def layout():
    # Active pieces on the tiles and in flowers, plus the three nectar per upper CELL.
    for x, y in FLOWERS:
        for layer in range(4):
            yield "Pollen", (x, y, 1.4 + 2.89 * layer)
    for j in range(4):
        yield "Pollen", (2.71, 141.26 - 2.89 * j, 1.4)
        yield "Pollen", (141.29, 2.74 + 2.89 * j, 1.4)
    for side in (1, -1):
        nectar = "Red Nectar" if side == 1 else "Blue Nectar"
        for j in range(3):
            yield nectar, (72 - 9.50 * side, 72 + (13.75 + j * 3.62) * side, 49.94)
        # Sideline supply. A test feed moves one of these into play at a time.
        for j in range(8):
            yield "Pollen", (72 + side * (25.41 + 2.8 * j), 72 + 74.05 * side, 1.4)
        for j in range(5):
            yield (
                nectar,
                (
                    72 + 3.62 * (j - 1 if j < 3 else j - 3.5),
                    72 + side * (74.57 if j < 3 else 77.71),
                    1.8,
                ),
            )


START = list(layout())


def meters(values):
    return " ".join(str(v * INCH) for v in values)


TRAY = [
    (15.5, 0, 12.85, 6, 10, 0.15),
    (15.5, 0, -1.6, 6, 10, 0.15),
    (9.35, 0, 5.8, 0.1, 10, 7.4),
    (15.5, -10.1, 5.6, 6, 0.12, 7.2),
    (15.5, 10.1, 5.6, 6, 0.12, 7.2),
]


def game_xml():
    # Bit 1 = chassis, bit 2 = game pieces. Solid keep-outs for the drive
    # must not obstruct a ball entering or falling out of a moving CELL.
    parts = [
        '<geom type="plane" size="0 0 .1" contype="0" conaffinity="2" friction=".55 .004 .001"/>'
    ]
    for x, y in FLOWERS:
        for dx in (-1.725, 1.725):
            for dy in (-1.725, 1.725):
                parts.append(
                    f'<geom type="cylinder" pos="{meters((x + dx, y + dy, 10.6))}" size="{meters((0.52, 10.6))}" contype="0" conaffinity="2"/>'
                )
    for i, pivot in enumerate(PIVOTS):
        # COM above the pivot makes the empty HIVE bistable. Mass, COM and
        # inertia are estimates. The effective 47 mm offset matches the
        # practice thresholds (8 Pollen, 5 Nectar, or 3 of each).
        parts.append(f'''<body name="hive{i}" pos="{meters(pivot)}">
            <joint type="hinge" axis="0 1 0" range="-30 30" damping=".045" solreflimit=".006 1"/>
            <inertial pos="0 0 .047" mass="2" diaginertia=".10 .30 .31"/>''')
        for sign in (-1, 1):
            # Open outer end, with floor, inner back and side walls. Dimensions
            # taken with the CELL transformed back to its level pose.
            for x, y, z, hx, hy, hz in TRAY:
                parts.append(
                    f'<geom type="box" pos="{meters((sign * x, y, z))}" size="{meters((hx, hy, hz))}" contype="0" conaffinity="2" friction=".27 .002 .0004"/>'
                )
        parts.append("</body>")
    for i, (kind, pos) in enumerate(START):
        diameter, weight = PIECES[kind]
        parts.append(f'''<body name="piece{i}" pos="{meters(pos)}">
          <freejoint/>
          <geom type="sphere" size="{diameter * INCH / 2}" mass="{weight * 0.45359237}"
                contype="2" conaffinity="2" condim="6" friction=".35 .002 .0005"/>
        </body>''')
    return "".join(parts)


class Game:
    def __init__(self, data, intake):
        self.intake = intake
        self.d = data
        self.launcher = Launcher(data)
        # The last bodies in game_xml are two hinges followed by free pieces.
        n = len(START)
        self.angles = data.qpos[-7 * n - 2 : -7 * n]
        self.hinge_rates = data.qvel[-6 * n - 2 : -6 * n]
        self.hinge_torques = data.qfrc_applied[-6 * n - 2 : -6 * n]
        self.angles[:] = REST
        self.balls = data.qpos[-7 * n :].reshape(-1, 7)
        self.velocities = data.qvel[-6 * n :].reshape(-1, 6)
        self.forces = data.qfrc_applied[-6 * n :].reshape(-1, 6)
        self.supply = {i for i, (_, (_, y, _)) in enumerate(START) if not 0 < y < 144}
        self.held = []
        self.alliance = "red"
        self.next_transfer = 0
        self.damping = DAMPING

    def place(self, i, pos):
        self.balls[i] = [*(np.asarray(pos) * INCH), 1, 0, 0, 0]
        self.velocities[i] = 0

    def feed(self, hive, nectar=False):
        """Test fixture: place a supply ball just above the raised tray."""
        angle = self.angles[hive]
        if abs(angle) < math.radians(25):
            return False
        kind = ("Red Nectar" if hive == 0 else "Blue Nectar") if nectar else "Pollen"
        for i in sorted(self.supply):
            if START[i][0] != kind or (START[i][1][1] > 144) != (hive == 0):
                continue
            x, y, z = PIVOTS[hive]
            # Spread test loads along the CELL so repeated drops don't
            # build a stack on one side and bias the balance measurement.
            spacing = PIECES[kind][0] + 0.02
            slots = range(-2, 3) if nectar else range(-3, 4)
            candidates = [(x - math.copysign(13, angle), y + j * spacing, z + 9.5) for j in slots]

            def clearance(pos):
                return np.min(np.linalg.norm(self.balls[:, :3] / INCH - pos, axis=1))

            pos = max(candidates, key=clearance)
            if clearance(pos) > 3.7:
                self.place(i, pos)
                self.supply.remove(i)
                return True
            return False
        return False

    def store(self, i, preload=False):
        # Nectar is wider than this Pollen channel. Keep its old abstract
        # storage and prevent Pollen behind it from bypassing the blockage.
        if START[i][0] != "Pollen":
            self.held.append(i)
            self.place(i, (5 * i, -20, 1.8))
            return True
        if any(START[j][0] != "Pollen" for j in self.held):
            return False
        # Seed preloads along the channel. New pickups enter only at
        # the mouth, with the chassis velocity at that point.
        x, y, a = self.d.qpos[:3]
        u, z = SLOTS[len(self.held) if preload else -1]
        offset = np.array([u * math.cos(a), u * math.sin(a)])
        pos = np.array([x / INCH + offset[0], y / INCH + offset[1], z])
        if any(np.linalg.norm(self.balls[j, :3] / INCH - pos) < 2.8 for j in self.held):
            return False
        self.held.append(i)
        self.place(i, pos)
        self.velocities[i, :2] = self.d.qvel[:2] + self.d.qvel[2] * INCH * np.array(
            [-offset[1], offset[0]]
        )
        return True

    def preload(self, count):
        for i in sorted(self.supply):
            if not count:
                break
            if START[i][0] == "Pollen" and (START[i][1][1] > 144) == (self.alliance == "red"):
                self.supply.remove(i)
                self.store(i, preload=True)
                count -= 1

    def transfer(self, power):
        # Intake capture and manual ejection remain discrete handoffs.
        x, y, a = self.d.qpos[:3]
        origin = np.array([x, y]) / INCH
        forward = np.array([math.cos(a), math.sin(a)])
        if power > 0 and len(self.held) < 4:
            i = self.intake.pickup(self)
            if i is None or not self.store(i):
                return
        elif power < 0 and self.held:
            i = self.held[-1]
            roller = self.d.geom("rubber").xpos[:2] / INCH
            reach = max(
                11.0,
                np.linalg.norm(roller - origin) + 3.9,
                np.linalg.norm(self.d.geom("lip").xpos[:2] / INCH - origin) + 2.6,
            )
            target = origin + reach * forward
            if np.any(target < 2) or np.any(target > 142):
                return
            if any(np.linalg.norm(target - flower) < 5 for flower in FLOWERS):
                return
            pos = (*target, PIECES[START[i][0]][0] / 2)
            if np.min(np.linalg.norm(self.balls[:, :3] / INCH - pos, axis=1)) < 3.65:
                return
            self.place(self.held.pop(), pos)
            self.velocities[i, :2] = self.d.qvel[:2] + 0.85 * forward
        else:
            return
        self.next_transfer = self.d.time + 0.18

    def step(self, intake=0):
        if intake and self.d.time >= self.next_transfer:
            self.transfer(intake)
        for i in range(2):
            self.hinge_torques[i] = damper_torque(self.angles[i], self.hinge_rates[i], self.damping)

    def snapshot(self):
        positions = self.balls[:, :3] / INCH
        x, y, a = self.d.qpos[:3]
        for j, i in enumerate(self.held):
            if START[i][0] == "Pollen":
                continue
            u, v = (j % 2) * 4 - 3, (j // 2) * 4 - 2
            positions[i] = (
                x / INCH + u * math.cos(a) - v * math.sin(a),
                y / INCH + u * math.sin(a) + v * math.cos(a),
                6,
            )
        return np.concatenate((self.angles, [len(self.held)], positions.ravel())).astype("f4")

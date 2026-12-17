"""Desktop outtake mechanics in SI units. The JVM owns speed and feed control."""

import math

import numpy as np

from footprint import INCH

# Rhino axle (-1.24, 0, 9.13) inches in the current GLB. Approximate the
# Pollen centre at release using the team's 4.40 inch hood and 23.3° end.
# In controller coordinates the axle is forward of centre. The ball
# exits behind the axle, tangent to the hood toward the intake (+X).
HOOD_END = math.radians(23.3)
BALL_PATH_RADIUS = (4.40 - 1.40) * INCH
OFFSET = 1.24 * INCH - BALL_PATH_RADIUS * math.cos(HOOD_END)
HEIGHT = 9.13 * INCH + BALL_PATH_RADIUS * math.sin(HOOD_END)
FREE_RPM = 4350  # measured at nominal voltage
INERTIA = 0.00020  # estimated effective kg m², including counter-rollers
WHEEL_RADIUS = 0.036
EFFICIENCY = 0.65  # kinetic energy transferred to the ball vs total removed
SPEED_RATIO = 0.63  # ball speed / rim speed, fitted at 42 inches
OPEN, CLOSED = 0.50, 0.76
TRAVEL = 0.12  # seconds for the gate stroke
# A sphere in air at room temperature. The perforated shell is approximated.
DRAG = 0.5 * 1.2 * 0.47 * math.pi * (1.4 * INCH) ** 2


class Launcher:
    def __init__(self, mass):
        self.mass = mass
        self.rpm = 0.0
        self.gate = CLOSED
        self.progress = 0.0
        self.shots = 0
        self.airborne = set()

    def step(self, game, dt, power, transfer, gate):
        # First-order motor/load response. FLOAT coasts longer at zero power.
        tau = 0.28 if power else 0.9
        self.rpm += (FREE_RPM * power - self.rpm) * (-math.expm1(-dt / tau))
        travel = dt * (CLOSED - OPEN) / TRAVEL
        self.gate += max(-travel, min(travel, gate - self.gate))

        for i in tuple(self.airborne):
            force = game.forces[i, :3]
            if game.balls[i, 2] < 1.5 * INCH:
                force[:] = 0
                self.airborne.remove(i)
            else:
                v = game.velocities[i, :3]
                force[:] = -DRAG * np.linalg.norm(v) * v

        i = game.next_pollen()
        # Transfer idles at .30 when Java cancels a feed. Stop advancing
        # the queue immediately even while the gate is closing.
        if i is None or self.gate > OPEN + 0.02 or transfer <= 0.30 or self.rpm < 100:
            self.progress = 0.0
            return
        self.progress += dt * transfer / 0.75
        if self.progress < 0.25:
            return
        self.progress = 0.0
        game.held.pop(0)
        self.release(game, i)

    def release(self, game, i):
        x, y, a = game.d.qpos[:3]
        vx, vy, yaw = game.d.qvel[:3]
        c, s = math.cos(a), math.sin(a)
        omega = self.rpm * math.tau / 60
        speed = WHEEL_RADIUS * omega * SPEED_RATIO
        horizontal = speed * math.sin(HOOD_END)
        game.place(i, np.array([x + OFFSET * c, y + OFFSET * s, HEIGHT]) / INCH)
        game.velocities[i, :3] = [
            vx - yaw * OFFSET * s + horizontal * c,
            vy + yaw * OFFSET * c + horizontal * s,
            speed * math.cos(HOOD_END),
        ]
        # 1/2 I (w_before² - w_after²) = projectile energy / efficiency.
        self.rpm = (
            math.sqrt(max(0.0, omega**2 - self.mass * speed**2 / (INERTIA * EFFICIENCY)))
            * 60
            / math.tau
        )
        self.airborne.add(i)
        self.shots += 1

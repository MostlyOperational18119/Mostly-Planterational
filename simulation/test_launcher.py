"""Exercise the launcher against free MuJoCo bodies without Java or private CAD."""

import math
import unittest

import numpy as np

from game import START
from launcher import CLOSED, FREE_RPM, OFFSET, OPEN
from world import INCH, Field, footprint


class LauncherTest(unittest.TestCase):
    def setUp(self):
        self.field = Field(footprint("measured"), (16, 84.75))
        self.game = self.field.game
        self.launcher = self.game.launcher
        self.game.preload(1)
        self.piece = self.game.held[0]

    def run_motor(self, steps, gate=OPEN, transfer=0.75, rpm=2300):
        for _ in range(steps):
            self.field.step(0, 0, 0, power=rpm / FREE_RPM, transfer=transfer, gate=gate)

    def test_abort_feed_then_resume(self):
        self.run_motor(600, CLOSED)
        self.assertEqual(self.launcher.shots, 0)
        self.run_motor(160)
        self.assertEqual(self.launcher.gate, OPEN)
        self.run_motor(200, CLOSED, 0.30)
        self.assertEqual(self.launcher.shots, 0)
        self.assertEqual(self.launcher.gate, CLOSED)
        self.run_motor(185)
        self.assertEqual(self.launcher.shots, 1)
        self.assertFalse(self.game.held)
        self.assertLess(self.launcher.rpm, 2220)
        self.run_motor(800)
        self.assertAlmostEqual(self.launcher.rpm, 2300, delta=2)
        self.assertEqual(self.launcher.shots, 1)
        x, y, z = self.game.balls[self.piece, :3] / INCH
        self.assertTrue(60 < x < 65 and 74 < y < 95 and 48 < z < 53)

    def test_slow_shot_falls_short(self):
        self.launcher.rpm = 1500
        self.run_motor(900, rpm=1500)
        self.assertEqual(self.launcher.shots, 1)
        self.assertLess(self.game.balls[self.piece, 2] / INCH, 2)

    def test_rotating_chassis_adds_velocity_at_release(self):
        self.launcher.rpm = 2300
        self.game.d.qpos[2] = math.pi / 2
        self.game.d.qvel[:3] = [1.0, 2.0, 3.0]
        self.launcher.release(self.game, self.game.held.pop())
        velocity = self.game.velocities[self.piece, :3]
        self.assertAlmostEqual(velocity[0], 1 - 3 * OFFSET)
        self.assertGreater(velocity[1], 2)
        self.assertGreater(velocity[2], 0)
        self.assertTrue(np.isfinite(velocity).all())

    def test_far_side_shot_follows_intake_even_when_aimed_away(self):
        for heading, direction in ((0, 1), (math.pi, -1)):
            with self.subTest(heading=heading):
                field = Field(footprint("measured"), (124, 84.75), heading)
                game = field.game
                game.preload(1)
                piece = game.held.pop()
                game.launcher.rpm = 2450
                game.launcher.release(game, piece)
                start = game.balls[piece, :3].copy()
                for _ in range(100):
                    field.step(0, 0, 0)
                dx, dy, dz = (game.balls[piece, :3] - start) / INCH
                roller = field.data.geom("rubber").xpos
                self.assertGreater((roller[0] - start[0]) * dx, 0)
                self.assertGreater(direction * dx, 12)
                self.assertAlmostEqual(dy, 0, delta=0.01)
                self.assertGreater(dz, 10)

    def test_nectar_blocks_the_feed(self):
        self.game.held.clear()
        i = next(i for i in self.game.supply if START[i][0] == "Red Nectar")
        self.game.supply.remove(i)
        self.game.store(i)
        self.run_motor(600)
        self.assertEqual(self.launcher.shots, 0)
        self.assertEqual(self.game.held, [i])

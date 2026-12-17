"""Exercise the launcher against free MuJoCo bodies without Java or private CAD."""

import math
import unittest

import numpy as np

from game import START
from launcher import CLOSED, FREE_RPM, OPEN
from world import INCH, Field, footprint


class LauncherTest(unittest.TestCase):
    def setUp(self):
        self.field = Field(footprint("measured"), (16, 84.75))
        self.game = self.field.game
        self.launcher = self.game.launcher

    def advance(self, steps, gate=OPEN, transfer=0.75, rpm=2450):
        for _ in range(steps):
            self.field.step(0, 0, 0, power=rpm / FREE_RPM, transfer=transfer, gate=gate)

    def test_physical_feed_and_flywheel_load(self):
        self.game.preload(1)
        piece = self.game.held[0]
        model = self.field.model
        ball = model.body(f"piece{piece}").geomadr[0]
        contacts = set()
        previous = self.game.balls[piece, :3].copy()
        for j in range(900):
            self.advance(1, CLOSED if j < 700 else OPEN)
            for a, b in self.field.data.contact.geom:
                if ball in (a, b):
                    contacts.add(model.geom(b if a == ball else a).name)
            current = self.game.balls[piece, :3]
            # No relocation from a queue to the exit. Even at 7 m/s the
            # centre can travel only 14 mm in a 2 ms tick.
            self.assertLess(np.linalg.norm(current - previous), 0.014)
            previous = current.copy()
            if j == 699:
                self.assertIn("stop", contacts)
                self.assertNotIn("flywheel", contacts)
                self.assertEqual(self.launcher.shots, 0)
                before = self.launcher.rpm
            if self.launcher.shots:
                break
        self.assertIn("flywheel", contacts)
        self.assertIn("feed0", contacts)
        self.assertIn("counter2", contacts)
        self.assertTrue(any(name.startswith("guide") for name in contacts))
        self.assertEqual(self.launcher.shots, 1)
        self.assertFalse(self.game.held)
        self.assertLess(self.launcher.rpm, before - 100)
        self.assertGreater(np.linalg.norm(self.game.velocities[piece, 3:]), 1)
        self.advance(900)
        self.assertAlmostEqual(self.launcher.rpm, 2450, delta=2)
        x, y, z = self.game.balls[piece, :3] / INCH
        self.assertTrue(60 < x < 65 and 74 < y < 95 and 48 < z < 53)

    def test_pickup_waits_for_clear_space_at_transfer_entrance(self):
        first, second = 16, 18
        self.assertTrue(self.game.store(first))
        start = self.game.balls[first, :3].copy()
        self.assertFalse(self.game.store(second))
        self.advance(200, CLOSED)
        self.assertLess(self.game.balls[first, 0], start[0] - 2.8 * INCH)
        self.assertTrue(self.game.store(second))
        positions = self.game.snapshot()[3:].reshape(-1, 3)
        np.testing.assert_allclose(positions[first], self.game.balls[first, :3] / INCH)
        self.assertEqual(self.game.held, [first, second])

    def test_unpowered_mechanism_stalls_then_recovers(self):
        self.game.preload(1)
        piece = self.game.held[0]
        self.advance(600, rpm=0)
        self.assertEqual(self.game.held, [piece])
        self.assertEqual(self.launcher.shots, 0)
        self.assertTrue(6 < self.game.balls[piece, 2] / INCH < 10)
        # Full startup torque can clear the jam. This shot falls short.
        self.advance(700, rpm=FREE_RPM)
        self.assertEqual(self.launcher.shots, 1)
        self.assertLess(self.game.balls[piece, 2], 2 * INCH)

    def test_closed_gate_holds_four_and_open_gate_alone_cannot_feed(self):
        self.game.preload(4)
        self.advance(700, CLOSED)
        self.assertEqual(self.launcher.shots, 0)
        self.assertAlmostEqual(self.launcher.gate, CLOSED, delta=0.003)
        self.advance(300, transfer=0)
        self.assertAlmostEqual(self.launcher.gate, OPEN, delta=0.003)
        self.assertEqual(len(self.game.held), 4)
        self.advance(700)
        self.assertEqual(self.launcher.shots, 4)

    def test_reclosing_gate_before_or_after_the_ball_passes(self):
        # Early closure stops the ball. Once past the stop, cancelling
        # the command cannot pull it back out of the flywheel.
        for ticks, expected in ((15, 0), (60, 1)):
            with self.subTest(ticks=ticks):
                field = Field(footprint("measured"), (16, 84.75))
                field.game.preload(1)
                for j in range(1100):
                    feeding = 700 <= j < 700 + ticks
                    field.step(
                        0,
                        0,
                        0,
                        power=2450 / FREE_RPM,
                        transfer=0.75 if feeding else 0.3,
                        gate=OPEN if feeding else CLOSED,
                    )
                self.assertEqual(field.game.launcher.shots, expected)
                self.assertEqual(len(field.game.held), 1 - expected)

    def test_moving_robot_carries_lateral_velocity_into_flight(self):
        self.game.preload(1)
        piece = self.game.held[0]
        for j in range(900):
            self.field.step(
                0, 0.2, 0, power=2450 / FREE_RPM, transfer=0.75, gate=CLOSED if j < 700 else OPEN
            )
            if self.launcher.shots:
                break
        self.assertEqual(self.launcher.shots, 1)
        vy = self.game.velocities[piece, 1]
        self.assertGreater(vy, 0.2)
        self.assertAlmostEqual(vy, self.field.data.qvel[1], delta=0.06)

    def test_slow_shot_falls_short(self):
        self.game.preload(1)
        piece = self.game.held[0]
        self.advance(700, CLOSED, rpm=1500)
        self.advance(900, rpm=1500)
        self.assertEqual(self.launcher.shots, 1)
        self.assertLess(self.game.balls[piece, 2] / INCH, 2)

    def test_far_side_shot_follows_intake_even_when_aimed_away(self):
        for heading, direction in ((0, 1), (math.pi, -1)):
            with self.subTest(heading=heading):
                field = Field(footprint("measured"), (124, 84.75), heading)
                game = field.game
                game.preload(1)
                piece = game.held[0]
                for j in range(700):
                    field.step(0, 0, 0, power=2450 / FREE_RPM, transfer=0.75, gate=CLOSED)
                start = game.balls[piece, :3].copy()
                for j in range(210):
                    field.step(0, 0, 0, power=2450 / FREE_RPM, transfer=0.75, gate=OPEN)
                dx, dy, dz = (game.balls[piece, :3] - start) / INCH
                roller = field.data.geom("rubber").xpos
                self.assertGreater((roller[0] - start[0]) * dx, 0)
                self.assertGreater(direction * dx, 12)
                self.assertAlmostEqual(dy, 0, delta=0.5)
                self.assertGreater(dz, 10)

    def test_nectar_blocks_the_feed(self):
        i = next(i for i in self.game.supply if START[i][0] == "Red Nectar")
        self.game.supply.remove(i)
        self.game.store(i)
        pollen = next(j for j in self.game.supply if START[j][0] == "Pollen")
        self.assertFalse(self.game.store(pollen))
        self.advance(600)
        self.assertEqual(self.launcher.shots, 0)
        self.assertEqual(self.game.held, [i])

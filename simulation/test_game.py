"""Calibration loads and interactions on the CAD-independent MuJoCo field."""

import math
import unittest

import numpy as np

from game import DAMPING, REST, START, damper_torque
from world import INCH, Field, footprint


def field_at(x=24, y=24):
    return Field(footprint("measured"), (x, y), math.pi)


def advance(field, steps, power=0, servo=0):
    for _ in range(steps):
        field.step(0, 0, 0, power, servo)


class HiveTest(unittest.TestCase):
    def test_stable_preload_and_sideline(self):
        f = field_at()
        advance(f, 1500)
        np.testing.assert_allclose(f.game.angles, REST, atol=0.001)
        for i in f.game.supply:
            np.testing.assert_allclose(f.game.balls[i, :3] / INCH, START[i][1], atol=0.01)

    def test_practice_field_loads(self):
        for pollen, nectar in ((3, 3), (0, 5), (8, 0)):
            with self.subTest(pollen=pollen, nectar=nectar):
                f = field_at()
                g = f.game
                if not nectar:
                    for i, (kind, (_, _, z)) in enumerate(START):
                        if kind == "Red Nectar" and z > 40:
                            g.place(i, (20 + 5 * (i % 3), 40, 1.8))
                advance(f, 150)
                count = pollen or nectar - 3
                for _ in range(count - 1):
                    self.assertTrue(g.feed(0, not pollen))
                    advance(f, 300)
                advance(f, 2500)
                self.assertAlmostEqual(g.angles[0], REST[0], delta=0.002)
                self.assertTrue(g.feed(0, not pollen))
                advance(f, 3300)
                self.assertAlmostEqual(g.angles[0], -REST[0], delta=0.002)
                self.assertAlmostEqual(g.angles[1], REST[1], delta=0.002)
                self.assertFalse(np.any((g.balls[:, 2] > 20 * INCH) & (g.balls[:, 1] > 72 * INCH)))

    def test_dampers_only_resist_compression(self):
        for direction in (1, -1):
            a = direction * math.radians(27)
            self.assertEqual(damper_torque(a, -direction), 0)
            self.assertEqual(damper_torque(a / 2, direction), 0)
            self.assertLess(damper_torque(a, direction) * direction, 0)

    def test_blue_arrives_slower_with_damper(self):
        def speed(coefficient):
            f = field_at()
            f.game.damping = coefficient
            advance(f, 150)
            for _ in range(3):
                self.assertTrue(f.game.feed(1))
                advance(f, 300)
            for _ in range(2500):
                advance(f, 1)
                if f.game.angles[1] > math.radians(29):
                    return f.game.hinge_rates[1]
            self.fail("Blue HIVE never tipped")

        self.assertLess(speed(DAMPING), speed(0))


class PieceTest(unittest.TestCase):
    def test_collect_from_flower_and_eject(self):
        f = field_at(21, 48.6)
        advance(f, 150, 0.8, 0.15)
        self.assertFalse(f.game.held)
        for j in range(850):
            f.step(0.12 if 280 <= j < 460 else 0, 0, 0, 0.8, 0.15, ramp=0.75)
        self.assertEqual(len(f.game.held), 4)
        i = f.game.held[-1]
        f.data.qpos[0] = 35 * INCH
        advance(f, 50, -0.6, 0.87)
        self.assertEqual(len(f.game.held), 3)
        self.assertLess(f.game.balls[i, 0], 24 * INCH)
        self.assertFalse(f.contacts())

    def test_nectar_height_and_color(self):
        f = field_at()
        i = next(i for i in f.game.supply if START[i][0] == "Blue Nectar")
        f.game.supply.remove(i)
        f.game.place(i, (14, 24, 1.8))
        advance(f, 300, 0.8, 0.78)
        self.assertFalse(f.game.held)
        f.game.alliance = "blue"
        advance(f, 250, 0.8, 0.87)
        self.assertFalse(f.game.held)
        advance(f, 300, 0.8, 0.78)
        self.assertEqual(f.game.held, [i])


class MechanismTest(unittest.TestCase):
    def test_lift_contact_and_spin(self):
        f = field_at()
        f.game.place(16, (14, 24, 1.4))
        advance(f, 100, 0.8, 0.87)
        self.assertFalse(f.game.held)
        lift, ramp, spin = f.intake.snapshot()
        self.assertTrue(0.5 < lift < 1.5)
        self.assertAlmostEqual(ramp, 2.1, delta=0.005)
        self.assertLess(spin, 0)
        advance(f, 180, 0.8, 0.87)
        self.assertEqual(f.game.held, [16])
        advance(f, 120, -0.6, 0.87)
        self.assertFalse(f.game.held)
        self.assertGreater(f.intake.roller.qvel[0], 0)

    def test_lowered_roller_cannot_collect_out_of_reach(self):
        f = field_at()
        f.game.place(16, (11.6, 24, 1.4))
        advance(f, 400, 0.8, 0.87)
        self.assertFalse(f.game.held)

    def test_flower_blocks_ramp_during_deployment(self):
        f = field_at(15.5, 48.6)
        for _ in range(450):
            contacts = f.step(0, 0, 0, 0.8, 0.15, ramp=0.75)
        self.assertIn("back-flower", contacts)
        self.assertGreater(f.intake.snapshot()[1], 1)
        self.assertFalse(f.game.held)

    def test_roller_ground_clearance_increases_at_nectar_height(self):
        f = field_at()
        advance(f, 300, 0, 0.87)
        pollen = f.data.geom("rubber").xpos[2] / INCH
        advance(f, 250, 0, 0.78)
        nectar = f.data.geom("rubber").xpos[2] / INCH
        self.assertAlmostEqual(pollen, 4.4, delta=0.01)
        self.assertAlmostEqual(nectar - pollen, 0.8, delta=0.05)

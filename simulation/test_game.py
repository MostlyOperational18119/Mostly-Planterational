"""Calibration loads and interactions on the CAD-independent MuJoCo field."""

import math
import unittest

import numpy as np

from game import DAMPING, REST, START, damper_torque
from world import INCH, Field, footprint


def field_at(x=24, y=24):
    return Field(footprint("measured"), (x, y))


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
                    return f.data.qvel[4]
            self.fail("Blue HIVE never tipped")

        self.assertLess(speed(DAMPING), speed(0))


class PieceTest(unittest.TestCase):
    def test_collect_from_flower_and_eject(self):
        f = field_at(15.5, 48.6)
        advance(f, 150, 0.8, 0.15)
        self.assertFalse(f.game.held)
        advance(f, 550, 0.8, 0.87)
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
        advance(f, 50, 0.8, 0.78)
        self.assertFalse(f.game.held)
        f.game.alliance = "blue"
        advance(f, 50, 0.8, 0.87)
        self.assertFalse(f.game.held)
        advance(f, 50, 0.8, 0.78)
        self.assertEqual(f.game.held, [i])

import math
import unittest

import numpy as np

from world import Field, Odometry, footprint


class FieldTest(unittest.TestCase):
    def setUp(self):
        self.field = Field(footprint("measured"), (24, 24))

    def test_turn_rotates_forward_into_field_y(self):
        self.field.data.qpos[2] = math.pi / 2
        for _ in range(250):
            self.field.step(0.4, 0, 0)
        x, y, heading, vx, vy, _ = self.field.state()
        # The CAD ramp centre is slightly off-axis, so accelerating can induce a small yaw.
        self.assertAlmostEqual(x, 24, delta=0.01)
        self.assertGreater(y, 32)
        self.assertAlmostEqual(heading, math.pi / 2, delta=0.001)
        self.assertAlmostEqual(vx, 0, delta=0.01)
        self.assertGreater(vy, 25)

    def test_wall_blocks_motion_then_releases(self):
        for _ in range(600):
            contacts = self.field.step(-0.7, 0, 0)
        self.assertEqual(contacts, {"back"})
        self.assertAlmostEqual(self.field.state()[0], 7.7, delta=0.15)
        for _ in range(180):
            contacts = self.field.step(0.4, 0, 0)
        self.assertFalse(contacts)
        self.assertGreater(self.field.state()[0], 12)

    def test_start_in_hive_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "intersects"):
            Field(footprint("measured"), (72, 80))

    def test_strafe_keeps_moving_after_release(self):
        for _ in range(100):
            self.field.step(0, 0.5, 0)
        before = self.field.state()
        self.field.step(0, 0, 0)
        after = self.field.state()
        self.assertGreater(after[1], before[1])
        self.assertLess(after[4], before[4])
        self.assertTrue(np.isfinite(after).all())


class OdometryTest(unittest.TestCase):
    def test_delay_and_scale_only_affect_linear_odometry(self):
        sensor = Odometry((24, 40), 20, 1.1)
        start = (24, 40, 0, 0, 0, 0)
        moved = (26, 36, 0.2, 4, -2, 1)
        sensor.read(0, start)
        np.testing.assert_allclose(sensor.read(0.01, moved), np.zeros(6))
        np.testing.assert_allclose(sensor.read(0.031, moved), [2.2, -4.4, 0.2, 4.4, -2.2, 1])

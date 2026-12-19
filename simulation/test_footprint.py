import unittest

import numpy as np

from footprint import clearance, measure
from wall_check import contacts


class FootprintTest(unittest.TestCase):
    def test_asymmetric_body_rotates_about_wheel_reference(self):
        hull = np.array([[-0.1, -0.2], [0.3, -0.2], [0.3, 0.1], [-0.1, 0.1]])
        angles = np.arange(0, 360, 90)
        gaps = clearance(hull, angles, 0.15)
        np.testing.assert_allclose(gaps, [0.05, -0.15, -0.05, 0.05])
        np.testing.assert_array_equal(contacts(hull, 0.15, angles), gaps < 0)

    def test_game_pieces_do_not_change_either_footprint(self):
        wheels = [("Wheel Core", True, np.array([[x, 0, z]])) for x in (1, 3) for z in (2, 4)]
        parts = wheels + [
            ("arm", False, np.array([[2, 0, 5]])),
            ("am-5851 Pollen", True, np.array([[100, 0, 100]])),
            ("Blue Alliance Nectar Half", False, np.array([[9, 0, 9]])),
        ]
        hulls, excluded, _, origin = measure(parts)
        self.assertEqual(len(excluded), 2)
        np.testing.assert_allclose(origin, [2, 0, 3])
        self.assertEqual(hulls["Drivetrain"].max(), 1)
        self.assertEqual(hulls["Assembly"].max(), 2)

    def test_articulated_ramp_is_not_counted_twice(self):
        wheels = [
            ("Wheel Core", True, np.array([[x, 0, z]])) for x in (-0.1, 0.1) for z in (-0.1, 0.1)
        ]
        parts = wheels + [("FlowerL", False, np.array([[0, 0, 0.3]]))]
        self.assertEqual(measure(parts)[0]["Assembly"][:, 1].max(), 0.3)
        fixed = measure(parts, articulated=True)[0]["Assembly"]
        self.assertEqual(fixed[:, 1].max(), 0.1)

    def test_only_detached_channel_is_excluded(self):
        wheels = [
            ("Wheel Core", True, np.array([[x, 0, z]])) for x in (-0.1, 0.1) for z in (-0.1, 0.1)
        ]
        name = "1120 Series U-Channel (3 Hole, 96mm Length) 1120-0003-0096"
        corners = np.array([[-0.048, -0.024, -0.024], [0.048, 0.024, 0.024]])
        floating = corners + [0.02696, 0.17970, -0.28672]
        mounted = corners + [0, 0.1, -0.15]
        hulls, excluded, _, _ = measure(wheels + [(name, False, floating), (name, False, mounted)])
        self.assertEqual(excluded, [name])
        self.assertAlmostEqual(hulls["Assembly"][:, 1].min(), -0.174)

    def test_only_two_detached_gears_are_excluded(self):
        wheels = [
            ("Wheel Core", True, np.array([[x, 0, z]])) for x in (-0.1, 0.1) for z in (-0.1, 0.1)
        ]
        name = "Spur gear (24 teeth)"
        corners = np.array([[-0.004, -0.019, -0.019], [0.004, 0.019, 0.019]])
        gears = [
            (name, False, corners + centre)
            for centre in (
                [0.04445, -0.13955, 0.26580],
                [-0.00827, -0.13956, 0.26579],
                [0.04445, 0, 0.15],
                [-0.00827, 0, 0.15],
            )
        ]
        hulls, excluded, bounds, _ = measure(wheels + gears)
        self.assertEqual(excluded, [name, name])
        self.assertEqual(len(bounds), 6)
        self.assertAlmostEqual(hulls["Assembly"][:, 1].max(), 0.169)

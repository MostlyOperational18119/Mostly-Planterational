"""Offline importer tests using synthetic glTF data."""

import unittest

import numpy as np

from assets3d import material_color
from footprint import instances


class SceneTest(unittest.TestCase):
    def test_onshape_swatches_are_linearized_once(self):
        for swatch, expected in [
            ((67, 72, 77), [0.05612849, 0.06480327, 0.07421357]),
            ((255, 209, 0), [1, 0.63759687, 0]),
        ]:
            rgb = [c / 255 for c in swatch]
            mat = {"pbrMetallicRoughness": {"baseColorFactor": rgb + [1]}}
            np.testing.assert_allclose(
                material_color(mat, onshape=True, field=False), expected, atol=1e-7
            )
            self.assertEqual(material_color(mat, onshape=False, field=True), rgb)

    def test_nested_gltf_transforms_and_wheel_group(self):
        doc = {
            "scenes": [{"nodes": [0]}],
            "nodes": [
                {"name": "NEW DT <1>", "translation": [2, 0, 0], "children": [1]},
                {"name": "Mecanum Wheel Set", "rotation": [0, 0, 1, 0], "children": [2]},
                {"name": "Wheel Core", "translation": [1, 0, 0], "mesh": 3},
            ],
        }
        [(name, drive, mesh, world, wheel)] = instances(doc, moving_groups=True)
        self.assertEqual((name, drive, mesh, wheel), ("Wheel Core", True, 3, 1))
        np.testing.assert_allclose(world[:3, 3], [1, 0, 0])

"""CAD-independent checks for the desktop 3D viewer."""

import math
import unittest
from unittest.mock import patch

import mujoco
import numpy as np

from assets3d import material_color
from footprint import instances
from intake import LIP, ROLLER
from launcher import WHEELS
from scene import Camera, Scene, intake_transforms, pose, wheel_step
from world import BOXES, INCH, Field, footprint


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

    def test_chase_camera_turns_with_robot_and_orbit_stays_above_floor(self):
        camera = Camera()
        camera.preset("chase")
        eye, view = camera.transform(23, 47, math.pi / 2, 1)
        self.assertAlmostEqual(eye[0], 23)
        self.assertLess(eye[1], 47)
        centre = view @ [23, 47, 5, 1]
        np.testing.assert_allclose(centre[:2], 0, atol=1e-9)
        camera.orbit(0, -9999)
        self.assertGreater(camera.transform(0, 0, 0, 1)[0][2], 5)

    def test_shot_camera_stays_on_our_side_of_both_hives(self):
        for alliance, y, sign in (("red", 84.75, 1), ("blue", 59.25, -1)):
            camera = Camera(alliance)
            camera.preset("shot")
            for x, heading in ((14, 0), (124, math.pi)):
                eye, _ = camera.transform(x, y, heading, 1)
                self.assertGreater(sign * (eye[1] - y), 0)

    def test_wheels_rotate_in_pairs_when_strafing(self):
        centres = np.array([[5, 6, 2], [5, -6, 2], [-5, 6, 2], [-5, -6, 2]])
        start = [0, 0, 0, 0]
        radius = 52 / 25.4
        np.testing.assert_allclose(wheel_step(start, [1, radius, 0, 0], centres), 1)
        np.testing.assert_allclose(wheel_step(start, [1, 0, radius, 0], centres), [-1, 1, 1, -1])
        np.testing.assert_allclose(wheel_step(start, start, centres), 0)

    def test_all_four_flower_positions_block_the_chassis(self):
        hull = footprint("measured")
        for start in ((48.6, 134), (95.4, 10), (10, 48.6), (134, 95.4)):
            with self.subTest(start=start), self.assertRaisesRegex(ValueError, "intersects"):
                Field(hull, start)

    def test_mesh_centres_match_physics_at_intermediate_angles(self):
        f = Field(footprint("measured"), (24, 24))
        for _ in range(110):
            f.step(0, 0, 0, 0.8, 0.87, ramp=0.75)

        mujoco.mj_forward(f.model, f.data)
        _, roller, ramp = intake_transforms(*f.intake.snapshot())
        for key, transform, centre in (("rubber", roller, ROLLER), ("lip", ramp, LIP)):
            position = (pose(*f.state()[:2], f.state()[2] + math.pi) @ transform @ [*centre, 1])[:3]
            np.testing.assert_allclose(position, f.data.geom(key).xpos / INCH, atol=1e-6)

    @patch("scene.load", return_value=None)
    def test_procedural_view_without_private_files(self, _load):
        meta = {
            "boxes": BOXES,
            "rotors": np.array([[0.0] * len(WHEELS), [1.0] * len(WHEELS)]),
            "outtake": [(0, 0, 0, 0, 0.76, 0), (0, 0, 0, 0, 0.50, 0)],
            "mechanism": [(2, 2.1, 0), (0, -0.235, 1)],
            "hull": (footprint("measured") / INCH).tolist(),
            "delay_ms": 0,
            "odom_scale": 1,
        }
        try:
            scene = Scene(meta, (160, 120))
        except RuntimeError as exc:
            if "No standalone OpenGL" in str(exc):
                self.skipTest(str(exc))
            raise
        rows = [[0, 24, 24, 0] + [0] * 13 + [""]]
        pixels = scene.draw(rows, 0)
        self.assertEqual(len(pixels), 160 * 120 * 4)
        self.assertGreater(np.frombuffer(pixels, dtype=np.uint8)[::4].std(), 5)
        scene.camera.preset("feed")
        closed = scene.draw(rows, 0)
        self.assertNotEqual(closed, scene.draw(rows * 2, 1))
        self.assertEqual(closed, scene.draw(rows, 0))
        scene.camera.preset("intake")
        raised = scene.draw(rows, 0)
        self.assertNotEqual(raised, scene.draw(rows * 2, 1))
        self.assertEqual(raised, scene.draw(rows, 0))
        scene.camera.preset("follow")
        scene.overlay = True
        self.assertNotEqual(pixels, scene.draw(rows, 0))
        scene.resize((320, 240))
        self.assertEqual(len(scene.draw(rows, 0)), 320 * 240 * 4)
        scene.camera.preset("hive")
        scene.overlay = False
        clear = scene.draw(rows, 0)
        self.assertTrue(scene.frame.depth_mask)
        with patch.dict(scene.skins, clear=True):
            bare = scene.draw(rows, 0)
        self.assertNotEqual(clear, bare)
        self.assertEqual(clear, scene.draw(rows, 0))
        self.assertEqual(scene.ctx.error, "GL_NO_ERROR")


class DisplayScaleTest(unittest.TestCase):
    def test_viewer_uses_backing_pixels_and_keeps_mouse_in_points(self):
        from unittest.mock import Mock

        import pygame as pg

        from viewer import Viewer

        display = Mock(size=(1272, 790))
        display.get_surface.return_value = pg.Surface(display.size)
        with (
            patch("viewer.pg.Window", return_value=display) as window,
            patch("scene.Scene") as scene,
            patch.dict("os.environ", SIM_VIEW="3d"),
        ):
            view = Viewer({}, replay=True)
        self.assertTrue(window.call_args.kwargs["allow_high_dpi"])
        self.assertEqual(scene.call_args.args[1], (880, 648))
        height = view.fonts[22].get_height()

        display.get_surface.return_value = pg.Surface((2544, 1580))
        view.camera_event(pg.event.Event(pg.WINDOWDISPLAYCHANGED))
        view.scene.resize.assert_called_once_with((1760, 1296))
        self.assertEqual(view.px(28, 64), (56, 128))
        self.assertGreater(view.fonts[22].get_height(), height)
        view.camera_event(
            pg.event.Event(pg.MOUSEMOTION, buttons=(1, 0, 0), pos=(40, 100), rel=(7, 3))
        )
        view.scene.camera.orbit.assert_called_once_with(7, 3)

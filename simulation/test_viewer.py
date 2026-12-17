"""Frontend selection, shared field map and macOS controls without a visible window."""

import os
import sys
import unittest
from unittest.mock import Mock, patch

import viewer
from world import BOXES, INCH, footprint

if sys.platform == "darwin":
    try:
        import cocoa_viewer as cocoa
    except ImportError:
        cocoa = None
else:
    cocoa = None


class ViewerTest(unittest.TestCase):
    def test_pygame_on_other_platforms_and_explicit_override(self):
        for platform, ui in (("linux", ""), ("win32", ""), ("darwin", "pygame")):
            with (
                self.subTest(platform=platform),
                patch.object(sys, "platform", platform),
                patch.dict(os.environ, SIM_UI=ui),
                patch.object(viewer, "Viewer") as pygame,
            ):
                viewer.make_viewer({}, replay=True)
                pygame.assert_called_once_with({}, True)

    def test_map_scales_coordinates_and_obstacle_sizes(self):
        meta = {
            "boxes": BOXES,
            "delay_ms": 0,
            "odom_scale": 1,
            "hull": (footprint("measured") / INCH).tolist(),
        }
        field = viewer.MapSurface(meta)
        rows = [[0, 24, 24, 0] + [0] * 13 + [""]]
        for side in (648, 1296):
            surface = field.draw(rows, 0, side)
            self.assertEqual(surface.get_size(), (side, side))
            self.assertEqual(
                surface.get_at(field.px(60 * 4.5, 648 - 78 * 4.5)), viewer.pg.Color("#3c5066")
            )
            self.assertEqual(len(field.frame(rows, 0, side)), side * side * 4)


@unittest.skipIf(cocoa is None, "AppKit unavailable")
class CocoaTest(unittest.TestCase):
    def test_native_default(self):
        with patch.dict(os.environ, SIM_UI=""), patch.object(cocoa, "CocoaViewer") as native:
            viewer.make_viewer({}, replay=True)
            native.assert_called_once_with({}, True, viewer.MapSurface)

    def test_frame_step_and_resume(self):
        view = cocoa.CocoaViewer.__new__(cocoa.CocoaViewer)
        view.play_button = Mock()
        view.times = [0, 0.006, 0.014]
        view.playing = True
        view.t = 0.009
        view.step(-1)
        self.assertEqual(view.t, 0.006)
        self.assertFalse(view.playing)
        view.step(1)
        self.assertEqual(view.t, 0.014)
        view.toggle()
        self.assertEqual(view.t, 0)
        self.assertTrue(view.playing)

    def test_manual_buttons_keep_short_taps_and_ignore_unfocused_gamepad(self):
        view = cocoa.CocoaViewer.__new__(cocoa.CocoaViewer)
        view.poll_close = Mock(return_value=False)
        view.window = Mock()
        view.window.isKeyWindow.return_value = False
        view.keys = set()
        view.pressed = {"x"}
        with patch.object(cocoa, "GCController") as controllers:
            self.assertEqual(view.controls(), ([0, 0, 0], 32))
            self.assertEqual(view.controls(), ([0, 0, 0], 0))
            controllers.controllers.assert_not_called()

"""
Tests for mirror_pipeline.py on synthetic mirror images. Off the robot, plain Python:

    python3 -m venv .venv && .venv/bin/pip install numpy opencv-python-headless
    .venv/bin/python -m unittest limelight/test_mirror_pipeline.py

The images are drawn, not photographed: a grey floor ring, coloured discs for balls, a green
block for a robot. They prove the geometry, the filters and the packing, not the colour
thresholds, which only the field under event lighting can tune.

`python test_mirror_pipeline.py golden` prints the packed output of the standard scene, which
MirrorFrameTest.java decodes, so the two sides of the wire format are tested against each other.
"""

import math
import os
import sys
import unittest

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mirror_pipeline as mp  # noqa: E402

W, H = 1280, 960
CX, CY = mp.CENTER_X, mp.CENTER_Y
GREY = (128, 128, 128)
YELLOW = (0, 220, 240)
RED = (30, 30, 220)
BLUE = (220, 60, 20)
GREEN = (40, 90, 40)


def at(angle_deg, r):
    a = math.radians(angle_deg)
    return int(round(CX + r * math.cos(a))), int(round(CY - r * math.sin(a)))


def scene():
    """Floor ring, our robot in the middle, three balls, one robot-coloured block, a tape line."""
    img = np.zeros((H, W, 3), np.uint8)
    cv2.circle(img, (int(CX), int(CY)), mp.R_OUTER + 5, GREY, -1)
    cv2.circle(img, (int(CX), int(CY)), mp.R_INNER - 5, (20, 20, 20), -1)
    cv2.circle(img, at(30, 300), 10, YELLOW, -1)
    cv2.circle(img, at(200, 250), 12, RED, -1)
    cv2.circle(img, at(300, 420), 3, BLUE, -1)           # a far ball, ~6 px across
    block = np.array([at(84, 350), at(100, 350), at(100, 480), at(84, 480)], np.int32)
    cv2.fillPoly(img, [block], GREEN)
    cv2.line(img, at(150, 200), at(150, 460), RED, 2)    # red tape: floor, not a ball
    return img


def decode(out):
    """Python mirror of MirrorFrame.decode, for the tests."""
    assert len(out) == mp.OUT_SLOTS
    hdr = out[0]
    r_in, r_out = out[4] >> 12, out[4] & 0xFFF
    balls = []
    for v in out[mp.BALL_SLOT0:mp.SCAN_SLOT0]:
        if v:
            balls.append(((v >> 14) * 360.0 / 1024, ((v >> 2) & 0xFFF) / 4.0, v & 3))
    scan = []
    for v in out[mp.SCAN_SLOT0:]:
        for b in (v >> 16, (v >> 8) & 0xFF, v & 0xFF):
            scan.append(None if b == 0 else math.inf if b == 255
                        else r_in + (b - 1) / 253.0 * (r_out - r_in))
    return dict(magic=hdr >> 16, version=(hdr >> 8) & 0xFF, flags=hdr & 0xFF, check=out[1],
                frame=out[2], seen=out[3] >> 16, hopper=((out[3] >> 12) & 15, (out[3] >> 8) & 15,
                                                         (out[3] >> 4) & 15),
                r_in=r_in, r_out=r_out, balls=balls, scan=scan)


def run(img, llrobot=None):
    _, _, out = mp.runPipeline(img.copy(), llrobot or [0] * 8)
    return out


def angle_diff(a, b):
    return abs((a - b + 180) % 360 - 180)


class MirrorPipelineTest(unittest.TestCase):

    def setUp(self):
        mp.MASK_SECTORS = []
        mp.HOPPER_ROI = None
        mp._cache.clear()

    def test_every_slot_is_a_24_bit_integer(self):
        for v in run(scene()):
            self.assertIsInstance(v, int)
            self.assertTrue(0 <= v < 1 << 24, v)

    def test_header(self):
        d = decode(run(scene()))
        self.assertEqual((d["magic"], d["version"], d["check"]), (mp.MAGIC, mp.VERSION, mp.CHECK_WORD))
        self.assertEqual((d["r_in"], d["r_out"]), (mp.R_INNER, mp.R_OUTER))

    def test_frame_counter_advances(self):
        a, b = decode(run(scene()))["frame"], decode(run(scene()))["frame"]
        self.assertEqual(b, (a + 1) & 0xFFFFFF)

    def test_finds_the_three_balls_nearest_first(self):
        d = decode(run(scene()))
        self.assertEqual(d["seen"], 3)
        self.assertEqual([t for _, _, t in d["balls"]], [mp.RED, mp.POLLEN, mp.BLUE])
        for (ang, rad, _), (want_a, want_r) in zip(d["balls"], [(200, 250), (30, 300), (300, 420)]):
            self.assertLess(angle_diff(ang, want_a), 0.6)
            self.assertAlmostEqual(rad, want_r, delta=0.75)

    def test_tape_line_is_not_a_ball(self):
        types = [t for _, _, t in decode(run(scene()))["balls"]]
        self.assertEqual(types.count(mp.RED), 1)

    def test_free_space_sees_the_block_and_nothing_else(self):
        scan = decode(run(scene()))["scan"]
        # The block spans 84-100 degrees from r = 350: sectors 10 (80-88), 11 and 12 (96-104).
        # Its inner edge is a straight chord, so mid-block it is nearer: 350 cos 8 = 346.6.
        for s in (10, 11, 12):
            self.assertAlmostEqual(scan[s], 348, delta=3, msg="sector %d" % s)
        for s, r in enumerate(scan):
            if s not in (10, 11, 12):
                self.assertEqual(r, math.inf, "sector %d" % s)

    def test_balls_and_tape_do_not_block_free_space(self):
        scan = decode(run(scene()))["scan"]
        for ang in (30, 200, 300, 150):
            self.assertEqual(scan[int(ang // mp.SECTOR_DEG)], math.inf)

    def test_masked_sector_hides_balls_and_reads_no_data(self):
        mp.MASK_SECTORS = [(24.0, 40.0)]       # covers sectors 3 (24-32) and 4 (32-40) fully
        d = decode(run(scene()))
        self.assertNotIn(mp.POLLEN, [t for _, _, t in d["balls"]])
        self.assertIsNone(d["scan"][3])
        self.assertIsNone(d["scan"][4])

    def test_more_than_twelve_balls_sends_the_nearest_and_flags_it(self):
        img = scene()
        for i in range(15):
            cv2.circle(img, at(i * 24 + 5, 200 + i * 15), 6, YELLOW, -1)
        d = decode(run(img))
        self.assertEqual(d["seen"], 18)
        self.assertTrue(d["flags"] & mp.FLAG_TRUNCATED)
        self.assertEqual(len(d["balls"]), mp.MAX_BALLS)
        radii = [r for _, r, _ in d["balls"]]
        self.assertEqual(radii, sorted(radii))

    def test_llrobot_overrides_the_geometry(self):
        d = decode(run(scene(), [1, CX, CY, 180, 460, 0, 0, 0]))
        self.assertTrue(d["flags"] & mp.FLAG_OVERRIDE)
        self.assertEqual((d["r_in"], d["r_out"]), (180, 460))
        mp._cache.clear()
        self.assertFalse(decode(run(scene()))["flags"] & mp.FLAG_OVERRIDE)

    def test_hopper_counts(self):
        img = scene()
        cv2.rectangle(img, (0, 0), (200, 120), GREY, -1)
        for x in (30, 80):
            cv2.circle(img, (x, 60), 15, YELLOW, -1)
        cv2.circle(img, (140, 60), 15, BLUE, -1)
        mp.HOPPER_ROI = (0, 0, 200, 120)
        d = decode(run(img))
        self.assertTrue(d["flags"] & mp.FLAG_HOPPER)
        self.assertEqual(d["hopper"], (2, 0, 1))

    def test_empty_floor(self):
        img = np.zeros((H, W, 3), np.uint8)
        cv2.circle(img, (int(CX), int(CY)), mp.R_OUTER + 5, GREY, -1)
        d = decode(run(img))
        self.assertEqual(d["balls"], [])
        self.assertTrue(all(r == math.inf for r in d["scan"]))

    def test_runs_at_640x480_too(self):
        img = cv2.resize(scene(), (640, 480))
        llrobot = [1, CX / 2, CY / 2, mp.R_INNER // 2, mp.R_OUTER // 2, 0, 0, 0]
        d = decode(run(img, llrobot))
        self.assertEqual(sorted(t for _, _, t in d["balls"]), [mp.POLLEN, mp.RED, mp.BLUE])


def golden():
    mp._cache.clear()
    mp._frame = 41                 # so the golden frame number is 42
    print(", ".join(str(v) for v in run(scene())))


if __name__ == "__main__":
    if sys.argv[1:] == ["golden"]:
        golden()
    else:
        unittest.main()

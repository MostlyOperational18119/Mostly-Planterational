"""
Tests for mirror_pipeline.py on synthetic mirror images. Off the robot, plain Python:

    python3 -m venv .venv && .venv/bin/pip install numpy opencv-python-headless
    .venv/bin/python -m unittest limelight/test_mirror_pipeline.py

The images are drawn, not photographed: a grey floor ring, coloured discs for balls, a green
block for a robot carrying a blue ROBOT SIGN and a held pollen. They prove the geometry, the filters and the packing, not the colour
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
    """Floor ring, our robot in the middle, four balls on the floor, a tape line, and another
    robot: a green block from r 350 across 84-100 degrees, with a blue sign and a pollen on it."""
    img = np.zeros((H, W, 3), np.uint8)
    cv2.circle(img, (int(CX), int(CY)), mp.R_OUTER + 5, GREY, -1)
    cv2.circle(img, (int(CX), int(CY)), mp.R_INNER - 5, (20, 20, 20), -1)
    cv2.circle(img, at(30, 300), 10, YELLOW, -1)
    cv2.circle(img, at(200, 250), 12, RED, -1)
    cv2.circle(img, at(300, 420), 3, BLUE, -1)           # a far ball, ~6 px across
    block = np.array([at(84, 350), at(100, 350), at(100, 480), at(84, 480)], np.int32)
    cv2.fillPoly(img, [block], GREEN)
    sign = np.array([at(87, 380), at(97, 380), at(97, 430), at(87, 430)], np.int32)
    cv2.fillPoly(img, [sign], BLUE)                       # ~10 degrees wide, on the robot
    cv2.circle(img, at(85.5, 455), 6, YELLOW, -1)         # pollen held on the robot
    cv2.circle(img, at(92, 320), 10, RED, -1)             # red nectar on the floor in front of it
    cv2.line(img, at(150, 200), at(150, 460), RED, 2)    # red tape: floor, not a ball
    return img


def decode(out):
    """Python mirror of MirrorFrame.decode, for the tests."""
    assert len(out) == mp.OUT_SLOTS
    hdr = out[0]
    r_in, r_out = out[4] >> 12, out[4] & 0xFFF
    balls = []
    for v in out[mp.BALL_SLOT0:mp.PATCH_SLOT0]:
        if v:
            balls.append(((v >> 14) * 360.0 / 1024, ((v >> 2) & 0xFFF) / 4.0, v & 3))
    patches = []
    for v in out[mp.PATCH_SLOT0:mp.SCAN_SLOT0]:
        if v:
            patches.append(((v >> 14) * 360.0 / 1024, ((v >> 8) & 63) / 2.0,
                            r_in + ((v >> 1) & 127) / 127.0 * (r_out - r_in),
                            mp.BLUE if v & 1 else mp.RED))
    scan = []
    for v in out[mp.SCAN_SLOT0:]:
        for b in (v >> 16, (v >> 8) & 0xFF, v & 0xFF):
            scan.append(None if b == 0 else math.inf if b == 255
                        else r_in + (b - 1) / 253.0 * (r_out - r_in))
    return dict(magic=hdr >> 16, version=(hdr >> 8) & 0xFF, flags=hdr & 0xFF, check=out[1],
                frame=out[2], seen=out[3] >> 16, hopper=((out[3] >> 12) & 15, (out[3] >> 8) & 15,
                                                         (out[3] >> 4) & 15),
                patches_seen=out[3] & 15, r_in=r_in, r_out=r_out, balls=balls,
                patches=patches, scan=scan)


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

    def test_finds_the_four_floor_balls_nearest_first(self):
        d = decode(run(scene()))
        self.assertEqual(d["seen"], 4)
        self.assertEqual([t for _, _, t in d["balls"]], [mp.RED, mp.POLLEN, mp.RED, mp.BLUE])
        want = [(200, 250), (30, 300), (92, 320), (300, 420)]
        for (ang, rad, _), (want_a, want_r) in zip(d["balls"], want):
            self.assertLess(angle_diff(ang, want_a), 0.6)
            self.assertAlmostEqual(rad, want_r, delta=0.75)

    def test_tape_line_is_not_a_ball(self):
        for ang, _, _ in decode(run(scene()))["balls"]:
            self.assertGreater(angle_diff(ang, 150), 5)

    def test_sign_on_the_robot_is_a_blue_patch_not_a_ball(self):
        d = decode(run(scene()))
        self.assertEqual(d["patches_seen"], 1)
        (ang, wid, rad, typ), = d["patches"]
        self.assertEqual(typ, mp.BLUE)
        self.assertLess(angle_diff(ang, 92), 1)
        self.assertAlmostEqual(wid, 10, delta=1)
        self.assertAlmostEqual(rad, 405, delta=6)
        self.assertNotIn(mp.BLUE, [t for a, _, t in d["balls"] if angle_diff(a, 92) < 10])

    def test_pollen_held_on_a_robot_is_dropped(self):
        d = decode(run(scene()))
        self.assertFalse([b for b in d["balls"] if angle_diff(b[0], 85.5) < 3 and b[1] > 400])
        self.assertEqual(d["patches_seen"], 1)

    def test_known_limit_a_sign_with_nothing_solid_in_front_reads_as_a_ball(self):
        # The on-the-floor test needs something non-floor nearer than the sign on its ray. A
        # sign on a robot whose lower body looks like floor (bare grey aluminium) is therefore
        # sent as a nectar ball, and the robot itself is invisible to the free-space scan. Only
        # its size gives it away (a 6.5 in rectangle, not a 3.6 in ball), which needs the mirror
        # calibration, so the Control Hub would have to check it. This test pins the behaviour.
        img = scene()
        cv2.fillPoly(img, [np.array([at(250, 300), at(262, 300), at(262, 340), at(250, 340)],
                                    np.int32)], RED)
        d = decode(run(img))
        self.assertEqual(d["patches_seen"], 1)          # only the real sign
        self.assertTrue([b for b in d["balls"] if angle_diff(b[0], 256) < 2 and b[2] == mp.RED])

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

    # ------------------------------------------------------------ vertical edges

    def grey_robot(self, img, a0=200, a1=220, r0=300, sign=False):
        """A robot the floor's colour, seen corner-on: two faces in slightly different greys
        (lit and shaded), from r0 out to the rim. Its vertical corners image as radial lines
        at a0, the middle and a1; it has no colour, and no sign unless asked."""
        mid = (a0 + a1) / 2.0
        lit = np.array([at(a0, r0), at(mid, r0), at(mid, 480), at(a0, 480)], np.int32)
        shade = np.array([at(mid, r0), at(a1, r0), at(a1, 480), at(mid, 480)], np.int32)
        cv2.fillPoly(img, [lit], (150, 150, 150))
        cv2.fillPoly(img, [shade], (112, 112, 112))
        if sign:
            cv2.fillPoly(img, [np.array([at(a0 + 3, r0 + 40), at(a1 - 3, r0 + 40),
                                         at(a1 - 3, r0 + 80), at(a0 + 3, r0 + 80)], np.int32)], RED)
        return img

    def test_a_floor_coloured_robot_is_invisible_by_colour_alone(self):
        mp.EDGE_DETECT = False
        try:
            scan = decode(run(self.grey_robot(scene())))["scan"]
        finally:
            mp.EDGE_DETECT = True
        for sec in (25, 26, 27):
            self.assertEqual(scan[sec], math.inf, "sector %d" % sec)

    def test_its_vertical_edges_find_it_from_where_it_meets_the_floor(self):
        scan = decode(run(self.grey_robot(scene())))["scan"]
        # 200-220 degrees: sectors 25 (200-208), 26, 27 (216-224). Its base chord is nearest
        # mid-face: 300 cos 5 = 299.
        for sec in (25, 26, 27):
            self.assertAlmostEqual(scan[sec], 300, delta=6, msg="sector %d" % sec)
        # Nothing else in view grew an obstacle (24 and 28 may catch a corner edge's drift).
        for sec, r in enumerate(scan):
            if sec not in (10, 11, 12, 24, 25, 26, 27, 28):
                self.assertEqual(r, math.inf, "sector %d" % sec)

    def test_a_sign_on_a_grey_robot_is_a_sign_not_a_ball(self):
        d = decode(run(self.grey_robot(scene(), sign=True)))
        reds =[p for p in d["patches"] if p[3] == mp.RED]
        self.assertEqual(len(reds), 1)
        self.assertLess(angle_diff(reds[0][0], 210), 1)
        self.assertFalse([b for b in d["balls"] if angle_diff(b[0], 210) < 10 and b[1] > 300])

    def test_edges_survive_mild_blur_and_sensor_noise(self):
        # 3 px of blur and noise sigma 8 (of 255): still found, no false sectors. (Swept off-line
        # up to 5 px of blur: still no false sectors, but a faint corner, a 16-level step, is
        # found late, up to 100 px further out. Focus the dome.)
        img = cv2.GaussianBlur(self.grey_robot(scene()).astype(np.float32), (0, 0), 1.5)
        img += np.random.default_rng(1).normal(0, 8, img.shape)
        scan = decode(run(np.clip(img, 0, 255).astype(np.uint8)))["scan"]
        for sec in (25, 26, 27):
            self.assertAlmostEqual(scan[sec], 305, delta=20, msg="sector %d" % sec)
        for sec, r in enumerate(scan):
            if sec not in (10, 11, 12, 24, 25, 26, 27, 28):
                self.assertEqual(r, math.inf, "sector %d" % sec)

    def test_balls_beside_a_grey_robot_stay_balls(self):
        img = self.grey_robot(scene())
        cv2.circle(img, at(210, 260), 10, YELLOW, -1)     # on the floor just in front of it
        d = decode(run(img))
        self.assertTrue([b for b in d["balls"] if angle_diff(b[0], 210) < 1 and b[2] == mp.POLLEN])

    def test_faint_tile_seams_are_not_edges(self):
        img = scene()
        for k in range(-4, 5):                            # a 24 in grid, ~80 px, off-centre
            x = int(CX + 37 + 80 * k)
            y = int(CY + 23 + 80 * k)
            cv2.line(img, (x, 0), (x, H), (120, 120, 120), 1)
            cv2.line(img, (0, y), (W, y), (120, 120, 120), 1)
        cv2.line(img, at(330, 160), at(330, 470), (120, 120, 120), 1)   # one exactly radial
        scan = decode(run(img))["scan"]
        for sec, r in enumerate(scan):
            if sec not in (10, 11, 12):
                self.assertEqual(r, math.inf, "sector %d" % sec)

    def test_known_limit_white_tape_exactly_along_a_ray_reads_as_an_edge(self):
        # Bright tape lying exactly along a ray looks like a vertical edge. The Control Hub has
        # to veto it with the field map and the pose. This test pins the behaviour.
        img = scene()
        cv2.line(img, at(330, 200), at(330, 470), (245, 245, 245), 3)
        scan = decode(run(img))["scan"]
        self.assertAlmostEqual(scan[41], 200, delta=6)   # 328-336 degrees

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
        self.assertEqual(d["seen"], 19)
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
        self.assertEqual(sorted(t for _, _, t in d["balls"]), [mp.POLLEN, mp.RED, mp.RED, mp.BLUE])
        self.assertEqual([p[3] for p in d["patches"]], [mp.BLUE])


def golden():
    mp._cache.clear()
    mp._frame = 41                 # so the golden frame number is 42
    print(", ".join(str(v) for v in run(scene())))


if __name__ == "__main__":
    if sys.argv[1:] == ["golden"]:
        golden()
    else:
        unittest.main()

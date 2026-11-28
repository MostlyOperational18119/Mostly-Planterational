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
    for v in out[mp.PATCH_SLOT0:mp.OBJECT_SLOT0]:
        if v:
            patches.append(((v >> 14) * 360.0 / 1024, ((v >> 8) & 63) / 2.0,
                            r_in + ((v >> 1) & 127) / 127.0 * (r_out - r_in),
                            mp.BLUE if v & 1 else mp.RED))
    def rad(b, top=255):
        return r_in + b / float(top) * (r_out - r_in)
    objects = []
    for i in range(mp.MAX_OBJECTS):
        a, b = out[mp.OBJECT_SLOT0 + 2 * i], out[mp.OBJECT_SLOT0 + 2 * i + 1]
        if a == 0 and b == 0:
            continue
        start, end = a >> 14, (a >> 4) & 0x3FF
        span = (end - start) % mp.ROWS
        near_row = start + round((a & 0xF) / 15.0 * span)
        objects.append(dict(a0=start * mp.ROW_DEG, a1=(end + 1) * mp.ROW_DEG % 360,
                            near_deg=(near_row + 0.5) * mp.ROW_DEG % 360,
                            near=rad(b >> 16), at_start=rad((b >> 9) & 0x7F, 127),
                            at_end=rad((b >> 2) & 0x7F, 127), found=b & 3))
    meta = out[mp.META_SLOT]
    return dict(magic=hdr >> 16, version=(hdr >> 8) & 0xFF, flags=hdr & 0xFF, check=out[1],
                frame=out[2], seen=out[3] >> 16, hopper=((out[3] >> 12) & 15, (out[3] >> 8) & 15,
                                                         (out[3] >> 4) & 15),
                patches_seen=out[3] & 15, r_in=r_in, r_out=r_out, balls=balls,
                patches=patches, objects=objects, objects_seen=meta >> 20,
                mask=((meta >> 10) & 0x3FF, meta & 0x3FF))


def covers(o, ang):
    """The obstacle's angular span (counter-clockwise from a0 to a1) includes ang, +-1 degree."""
    span = (o["a1"] - o["a0"]) % 360 or 360
    return (ang - o["a0"] + 1) % 360 <= span + 2


def at_angle(d, ang):
    """The obstacles covering a direction."""
    return [o for o in d["objects"] if covers(o, ang)]


def outside(d, *ranges):
    """Obstacles that don't lie within any of the given (from, to) degree ranges."""
    def inside(o, lo, hi):
        return (o["a0"] - lo) % 360 <= (hi - lo) % 360 and (o["a1"] - lo) % 360 <= (hi - lo) % 360
    return [o for o in d["objects"] if not any(inside(o, lo, hi) for lo, hi in ranges)]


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

    def test_the_block_is_one_obstacle_with_its_edges_to_a_degree(self):
        d = decode(run(scene()))
        self.assertEqual(d["objects_seen"], 1)
        (o,) = d["objects"]
        # Edges to within a degree: rows are 0.5 degrees, plus pixel rounding at the corners.
        self.assertLessEqual(angle_diff(o["a0"], 84), 1)
        self.assertLessEqual(angle_diff(o["a1"], 100), 1)
        # Its inner edge is a straight chord: 350 at the corners, 350 cos 8 = 346.6 mid-block.
        self.assertAlmostEqual(o["near"], 346.6, delta=2)
        self.assertAlmostEqual(o["at_start"], 350, delta=3)
        self.assertAlmostEqual(o["at_end"], 350, delta=3)
        self.assertLess(angle_diff(o["near_deg"], 92), 1.5)   # the chord's middle
        self.assertTrue(o["found"] & mp.BY_COLOUR)

    def test_balls_and_tape_do_not_block_their_directions(self):
        d = decode(run(scene()))
        for ang in (30, 200, 300, 150):
            self.assertEqual(at_angle(d, ang), [], "at %d degrees" % ang)

    def test_an_obstacle_across_zero_degrees_is_one_obstacle(self):
        img = scene()
        cv2.fillPoly(img, [np.array([at(350, 300), at(10, 300), at(10, 400), at(350, 400)],
                                    np.int32)], GREEN)
        d = decode(run(img))
        o = at_angle(d, 0)
        self.assertEqual(len(o), 1)
        self.assertLessEqual(angle_diff(o[0]["a0"], 350), 1)
        self.assertLessEqual(angle_diff(o[0]["a1"], 10), 1)

    def test_two_walls_at_a_corner_are_one_obstacle_each_with_its_nearest_point(self):
        # Seen from inside, two straight walls meeting at a corner. Near the rim an oblique
        # wall's radius moves several pixels per row; it must stay one obstacle, not break
        # into one-row pieces. The corner is a break in slope, so each wall is its own
        # obstacle, and each one's nearest point is where it is square on to us.
        img = np.zeros((H, W, 3), np.uint8)
        cv2.circle(img, (int(CX), int(CY)), mp.R_OUTER + 5, GREY, -1)
        cx, cy = int(CX), int(CY)
        cv2.rectangle(img, (cx + 260, cy - 470), (cx + 470, cy + 470), GREEN, -1)   # x >= 260
        cv2.rectangle(img, (cx - 470, cy - 470), (cx + 470, cy - 330), GREEN, -1)   # y <= -330
        d = decode(run(img))
        self.assertEqual(d["objects_seen"], 2)
        x_wall, y_wall = d["objects"]                         # nearest first
        self.assertAlmostEqual(x_wall["near"], 260, delta=3)
        self.assertLess(angle_diff(x_wall["near_deg"], 0), 7)  # 15ths of its ~108° span
        self.assertLess(angle_diff(x_wall["a0"], 360 - 56.4), 1.5)   # where it leaves the rim
        self.assertAlmostEqual(y_wall["near"], 330, delta=3)
        self.assertLess(angle_diff(y_wall["near_deg"], 90), 7)
        self.assertLess(angle_diff(y_wall["a1"], 135.4), 1.5)
        self.assertLess(angle_diff(x_wall["a1"], y_wall["a0"]), 1.5)   # they meet at the corner

    def test_a_robot_partly_behind_another_is_split_from_it(self):
        img = scene()
        cv2.fillPoly(img, [np.array([at(260, 250), at(275, 250), at(275, 300), at(260, 300)],
                                    np.int32)], GREEN)
        cv2.fillPoly(img, [np.array([at(270, 380), at(290, 380), at(290, 440), at(270, 440)],
                                    np.int32)], GREEN)
        d = decode(run(img))
        near = sorted(o["near"] for o in d["objects"] if not covers(o, 92))
        self.assertEqual(len(near), 2)
        self.assertAlmostEqual(near[0], 249, delta=4)
        self.assertAlmostEqual(near[1], 374, delta=3)     # a chord: 380 cos 10 mid-face

    def test_more_than_seven_obstacles_sends_the_nearest_and_flags_it(self):
        img = scene()
        for i in range(9):
            a = 120 + i * 25
            cv2.fillPoly(img, [np.array([at(a, 200 + 20 * i), at(a + 6, 200 + 20 * i),
                                         at(a + 6, 470), at(a, 470)], np.int32)], GREEN)
        d = decode(run(img))
        self.assertEqual(d["objects_seen"], 10)            # the nine plus the block
        self.assertTrue(d["flags"] & mp.FLAG_OBJECTS_TRUNCATED)
        near = [o["near"] for o in d["objects"]]
        self.assertEqual(len(near), mp.MAX_OBJECTS)
        self.assertEqual(near, sorted(near))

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
            d = decode(run(self.grey_robot(scene())))
        finally:
            mp.EDGE_DETECT = True
        for ang in (200, 210, 220):
            self.assertEqual(at_angle(d, ang), [], "at %d degrees" % ang)

    def test_its_vertical_edges_find_it_from_where_it_meets_the_floor(self):
        d = decode(run(self.grey_robot(scene())))
        # Its three corners, at 200, 210 and 220 degrees, each start at r = 300. Between them
        # its faces are plain, with no vertical edges, so each corner is its own obstacle; the
        # Control Hub joins them (they are close together in inches, at one distance).
        for ang in (200, 210, 220):
            o = at_angle(d, ang)
            self.assertEqual(len(o), 1, "at %d degrees" % ang)
            self.assertAlmostEqual(o[0]["near"], 300, delta=4)
            self.assertTrue(o[0]["found"] & mp.BY_EDGE)
        self.assertEqual(outside(d, (83, 101), (198, 222)), [])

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
        d = decode(run(np.clip(img, 0, 255).astype(np.uint8)))
        for ang in (200, 210, 220):
            o = at_angle(d, ang)
            self.assertTrue(o, "at %d degrees" % ang)
            self.assertAlmostEqual(min(x["near"] for x in o), 305, delta=20)
        self.assertEqual(outside(d, (82, 102), (197, 223)), [])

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
        self.assertEqual(outside(decode(run(img)), (83, 101)), [])

    def test_known_limit_white_tape_exactly_along_a_ray_reads_as_an_edge(self):
        # Bright tape lying exactly along a ray looks like a vertical edge. The Control Hub has
        # to veto it with the field map and the pose. This test pins the behaviour.
        img = scene()
        cv2.line(img, at(330, 200), at(330, 470), (245, 245, 245), 3)
        o = at_angle(decode(run(img)), 330)
        self.assertEqual(len(o), 1)
        self.assertAlmostEqual(o[0]["near"], 200, delta=6)

    def test_a_masked_range_hides_balls_and_obstacles_and_is_sent(self):
        mp.MASK_SECTORS = [(24.0, 40.0)]
        img = scene()
        cv2.fillPoly(img, [np.array([at(26, 250), at(38, 250), at(38, 300), at(26, 300)],
                                    np.int32)], GREEN)
        d = decode(run(img))
        self.assertNotIn(mp.POLLEN, [t for _, _, t in d["balls"]])
        self.assertEqual(at_angle(d, 32), [])
        self.assertTrue(d["flags"] & mp.FLAG_MASK)
        self.assertEqual(d["mask"], (48, 80))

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
        self.assertEqual(d["objects"], [])
        self.assertEqual(d["objects_seen"], 0)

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

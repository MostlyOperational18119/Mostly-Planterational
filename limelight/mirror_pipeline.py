"""
BIOBUZZ mirror-camera pipeline: a Limelight 3A Python (SnapScript) pipeline.

The Limelight looks at a convex mirror dome and sees the floor all round the robot as a ring:
our own robot in the middle, the floor further out, and the far field squeezed into the outer
edge. Each frame this script finds:

  * balls: pollen (yellow), red nectar and blue nectar, as an image angle and a pixel radius;
  * obstacles (robots, walls, the HIVE): for every 0.5 degrees, where the floor stops. An
    obstacle starts where the floor stops looking like floor (colour), or where vertical edges
    start (shape), whichever is nearer; see "Vertical edges" below. Neighbouring directions
    whose radius doesn't jump are one obstacle, sent as its start and end angle, nearest
    radius and the radius at each end;
  * sign candidates: red or blue patches standing on an obstacle, not lying on the floor. Every
    robot carries ROBOT SIGNS with a solid red or blue rectangle at least 6.5 x 2.5 in, on two
    surfaces at least 90 degrees apart (R401, R402), so these give other robots' alliances;
  * the hopper: how many balls of each colour are in a fixed area of the image (optional).

A coloured blob counts as lying on the floor only if it is nearer than the first obstacle along
its ray (free-space pixels treat ball colours as floor, so a ball never blocks its own ray).
Anything further out is on something: a red or blue one is a sign candidate, a yellow one (pollen
held by another robot) is dropped. The Control Hub joins obstacles into robots (in inches, which
this script doesn't know: it splits on small pixel jumps and the Hub re-joins), removes the
walls and HIVE with the Pinpoint pose, and tells a sign from a held nectar ball by its angular
width at that robot's distance (6.5 in against 3.6 in).

Vertical edges: with the camera's axis vertical, every vertical edge in the world (a robot's
corners, standoffs, channel and wheel sides, wall posts) images as a RADIAL line. So a robot
shows up even when it is the floor's colour, or faces us with its signs on its sides: the scan
unwraps the ring into a polar image (one row per 0.5 degrees), and looks along each row for a
run of pixels with strong contrast across angles and little along the radius. The run's inner
end is the edge's foot, where the robot meets the floor. Edges beside ball-coloured pixels don't
count (balls, signs and coloured tape have their own handling). Floor tape and tile seams
mostly cross the rays, so they fail the "radial" test; one lying exactly along a ray can still
fool it, which the Control Hub can veto with the field map and the pose.

It does NOT turn pixels into inches. The mirror calibration (pixel radius -> floor distance) and
the camera's orientation on the robot live on the Control Hub, in MirrorFrame / its source, where
they can be tuned live and unit tested. This script only needs to know where the mirror is in the
image (CENTER_X/Y, R_INNER, R_OUTER), which the Control Hub can also override through llrobot.

Paste this file into the Limelight web UI (pipeline type "Python"). Keep the copy in the repo
(limelight/mirror_pipeline.py) the source of truth.

------------------------------------------------------------------------------------------------
Output: llpython, 32 numbers. The FTC SDK's LLResult.getPythonOutput() keeps only the first 32,
so everything is packed: every slot is an integer in [0, 2^24), which a float32 still holds
exactly. MirrorFrame.java decodes it; change both together and bump VERSION.

  [0]  header    MAGIC(8) << 16 | VERSION(8) << 8 | flags(8)
                 flags: 1 = balls truncated (more seen than sent), 2 = hopper area enabled,
                        4 = geometry overridden from llrobot, 8 = sign candidates truncated,
                        16 = obstacles truncated, 32 = a masked range is in [31]
  [1]  check     CHECK_WORD; the Control Hub rejects the frame unless it arrives exactly,
                 which proves 24-bit integers survive the trip
  [2]  frame     frame counter, wraps at 2^24; repeated results have the same number
  [3]  counts    ballsSeen(8) << 16 | hopperPollen(4) << 12 | hopperRed(4) << 8 | hopperBlue(4) << 4
                 | patchesSeen(4)
  [4]  geometry  R_INNER(12) << 12 | R_OUTER(12), in pixels
  [5..12]  balls on the floor, nearest first (smallest radius), up to 8; 0 = no ball
                 angle(10) << 14 | radius in quarter pixels(12) << 2 | type(2)
                 angle: image angle, 1024 steps per turn, counter-clockwise from image +x
                        (image up is 90 degrees)
                 type: 1 pollen, 2 red nectar, 3 blue nectar
  [13..16] sign candidates, nearest first, up to 4; 0 = none
                 angle(10) << 14 | angular width in half degrees(6) << 8 | radius(7) << 1 | colour(1)
                 radius: R_INNER + r / 127 * (R_OUTER - R_INNER) px, of the patch's centre
                 colour: 0 red, 1 blue. Width is at least 1, so a real patch is never 0
  [17..30] obstacles, nearest first, up to 7, two slots each; both 0 = none
                 A: startRow(10) << 14 | endRow(10) << 4 | nearAt(4)
                 B: nearest(8) << 16 | atStart(7) << 9 | atEnd(7) << 2 | found(2)
                 rows: 0.5 degrees each (row i is image angles [i/2, i/2 + 0.5)), start to end
                       counter-clockwise, inclusive; one going all the way round has
                       end = start - 1
                 nearAt: where the nearest point is, in 15ths of the way from start to end
                         (a wall seen across a corner has its nearest point on one wall, its
                         ends on two; the Hub needs all three to recognise it)
                 found: 1 = by colour, 2 = by vertical edges (both can be set); never 0
                 radii: nearest R_INNER + b / 255 * (R_OUTER - R_INNER) px; the ends / 127
                 Directions in no obstacle are clear out to R_OUTER, unless masked or the list
                 was truncated.
  [31] meta      obstaclesSeen(4) << 20 | maskStartRow(10) << 10 | maskEndRow(10)
                 the first MASK_SECTORS range, rows [start, end), if flag 32

llrobot (input, optional): if llrobot[0] == 1, llrobot[1..4] replace CENTER_X, CENTER_Y,
R_INNER, R_OUTER. The Control Hub sends it once at init (updatePythonInputs blocks).
------------------------------------------------------------------------------------------------
"""

import math

import cv2
import numpy as np

# ---------------------------------------------------------------- mirror geometry (calibrate)
# Where the dome is in the image, in pixels. Measure on the camera's stream: CENTER is the
# dome's axis, R_INNER is just outside our own robot's outline, R_OUTER is the dome's rim
# (or the image's short side, whichever is smaller).
CENTER_X = 640.0
CENTER_Y = 480.0
R_INNER = 150
R_OUTER = 470

# Image-angle sectors (degrees, counter-clockwise from image +x) hidden by the mast or anything
# else in the way. Balls and obstacles there are ignored; the first range is sent to the Hub.
MASK_SECTORS = []  # e.g. [(265.0, 275.0)]

# ---------------------------------------------------------------- colours (OpenCV HSV: H 0-180)
# Placeholders. Tune on the field under event lighting, from the Limelight's stream.
POLLEN_LO, POLLEN_HI = (18, 110, 100), (38, 255, 255)
RED_LO_1, RED_HI_1 = (0, 130, 80), (8, 255, 255)        # red wraps round H = 0 ...
RED_LO_2, RED_HI_2 = (170, 130, 80), (180, 255, 255)    # ... so it takes two ranges
BLUE_LO, BLUE_HI = (100, 130, 60), (125, 255, 255)

# Floor: the grey tiles and white tape. Anything that is neither floor nor a ball is an obstacle.
FLOOR_MAX_S = 70
FLOOR_MIN_V = 40

# ---------------------------------------------------------------- blob filters
MIN_BALL_AREA_PX = 8          # a ball 6 ft away is only ~4-6 px across at 1280x960
MAX_BALL_AREA_PX = 20000
MIN_BOX_FILL = 0.45           # blob area / bounding-box area; a disc or ellipse is ~0.6-0.8
FILL_CHECK_MIN_AREA_PX = 30   # smaller blobs are too few pixels to judge their shape

# ---------------------------------------------------------------- obstacles
ROWS = 720                    # directions: 0.5 degrees each
ROW_DEG = 360.0 / ROWS
OBSTACLE_RUN_PX = 3           # this many non-floor pixels in a row make an obstacle (not noise)
COLOUR_MARGIN_PX = 4          # pixels this close to a ball colour count as floor, and edges there
                              # don't count: a blurred ball's halo is neither grey nor coloured
JUMP_PX = 4                   # neighbouring directions whose radii differ by more (and by more
                              # than the trend from the row before) are separate obstacles.
                              # Deliberately small: the Hub re-joins in inches

# ---------------------------------------------------------------- vertical edges (radial lines)
EDGE_DETECT = True
EDGE_MIN_CONTRAST = 12        # brightness step across the edge (0-255) that counts; tune on the field
EDGE_RATIO = 2.0              # contrast across angles must be this many times that along the radius
EDGE_RUN_PX = 12              # this long a radial run makes a vertical edge, not a speck or a seam

# ---------------------------------------------------------------- hopper (optional)
# Rectangle (x0, y0, x1, y1) in full-image pixels where the hopper shows, or None.
HOPPER_ROI = None
HOPPER_MIN_AREA_PX = 30

# ---------------------------------------------------------------- sign candidates
# A ROBOT SIGN's colour rectangle is 6.5 x 2.5 in at least; at 12 ft that is still ~20 px of
# area at 1280x960. Smaller red/blue patches on an obstacle are dropped as noise.
MIN_PATCH_AREA_PX = 20

DRAW = True                   # annotate the stream; turn off to save a few ms

# ---------------------------------------------------------------- wire format
MAGIC = 0xB1
VERSION = 3
CHECK_WORD = 0xA5C3E7
OUT_SLOTS = 32
MAX_BALLS = 8
MAX_PATCHES = 4
BALL_SLOT0 = 5
PATCH_SLOT0 = BALL_SLOT0 + MAX_BALLS       # 13
OBJECT_SLOT0 = PATCH_SLOT0 + MAX_PATCHES   # 17
MAX_OBJECTS = 7
META_SLOT = OBJECT_SLOT0 + 2 * MAX_OBJECTS  # 31
FLAG_TRUNCATED, FLAG_HOPPER, FLAG_OVERRIDE, FLAG_PATCHES_TRUNCATED = 1, 2, 4, 8
FLAG_OBJECTS_TRUNCATED, FLAG_MASK = 16, 32
BY_COLOUR, BY_EDGE = 1, 2
POLLEN, RED, BLUE = 1, 2, 3

_frame = 0
_cache = {}   # per-geometry precomputation: crop window, ring mask, polar maps


def _geometry(llrobot):
    """CENTER_X, CENTER_Y, R_INNER, R_OUTER, overridden from llrobot if it asks."""
    if llrobot is not None and len(llrobot) >= 5 and llrobot[0] == 1:
        return float(llrobot[1]), float(llrobot[2]), int(llrobot[3]), int(llrobot[4]), True
    return CENTER_X, CENTER_Y, R_INNER, R_OUTER, False


def _image_angle_deg(dx, dy):
    """Counter-clockwise from image +x, image up = 90; dy is in image rows (down positive)."""
    return math.degrees(math.atan2(-dy, dx)) % 360.0


def _masked(angle_deg):
    for a, b in MASK_SECTORS:
        if (a <= angle_deg < b) if a <= b else (angle_deg >= a or angle_deg < b):
            return True
    return False


def _prepare(shape, cx, cy, r_in, r_out):
    """Everything that depends only on the image size and geometry, computed once."""
    key = (shape[0], shape[1], cx, cy, r_in, r_out, tuple(MASK_SECTORS))
    if _cache.get("key") == key:
        return _cache
    h, w = shape[0], shape[1]
    x0, y0 = max(0, int(cx - r_out)), max(0, int(cy - r_out))
    x1, y1 = min(w, int(math.ceil(cx + r_out)) + 1), min(h, int(math.ceil(cy + r_out)) + 1)

    # Ring mask over the crop: between R_INNER and R_OUTER, minus masked sectors.
    ys, xs = np.mgrid[y0:y1, x0:x1]
    dx, dy = xs - cx, ys - cy
    rr = np.hypot(dx, dy)
    ring = (rr >= r_in) & (rr <= r_out)
    if MASK_SECTORS:
        ang = np.degrees(np.arctan2(-dy, dx)) % 360.0
        for a, b in MASK_SECTORS:
            ring &= ~(((ang >= a) & (ang < b)) if a <= b else ((ang >= a) | (ang < b)))
    ring_u8 = ring.astype(np.uint8) * 255

    # Polar maps: row i is image angle (i + 0.5) * ROW_DEG, column j is radius R_INNER + j, in
    # crop coordinates. Both scans (colour and edges) run on this unwrapped ring.
    radii = np.arange(r_in, r_out + 1, dtype=np.float64)
    row_deg = (np.arange(ROWS) + 0.5) * ROW_DEG
    th = np.radians(row_deg)[:, None]
    map_x = (cx + radii[None, :] * np.cos(th) - x0).astype(np.float32)
    map_y = (cy - radii[None, :] * np.sin(th) - y0).astype(np.float32)
    row_masked = np.array([_masked(d) for d in row_deg])

    _cache.clear()
    _cache.update(key=key, crop=(x0, y0, x1, y1), ring=ring_u8, radii=radii,
                  map_x=map_x, map_y=map_y, row_masked=row_masked)
    return _cache


def _colour_masks(hsv, ring):
    pollen = cv2.inRange(hsv, POLLEN_LO, POLLEN_HI)
    red = cv2.inRange(hsv, RED_LO_1, RED_HI_1) | cv2.inRange(hsv, RED_LO_2, RED_HI_2)
    blue = cv2.inRange(hsv, BLUE_LO, BLUE_HI)
    return [(POLLEN, pollen & ring), (RED, red & ring), (BLUE, blue & ring)]


def _blobs(masks, min_area):
    """Every blob in each colour mask: (x, y, type, bbox, area, contour), in mask pixels.

    One pass per colour, so a ball touching tape or a ball of another colour stays separate.
    findContours finds them (about 8x faster than connected components on these sparse masks);
    each blob's area and centroid then come from its own pixels (the contour filled, ANDed with
    the mask, over its bounding box), which stays right for the 2-6 px blobs of far balls, where
    contour moments come out zero.
    """
    found = []
    for typ, mask in masks:
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in contours:
            x, y, w, h = cv2.boundingRect(c)
            if w * h < min_area:
                continue
            own = np.zeros((h, w), np.uint8)
            cv2.drawContours(own, [c], -1, 255, -1, offset=(-x, -y))
            own &= mask[y:y + h, x:x + w]
            m = cv2.moments(own, binaryImage=True)
            area = m["m00"]
            if area < min_area:
                continue
            found.append((x + m["m10"] / area, y + m["m01"] / area, typ, (x, y, w, h), area, c))
    return found


def _ball_shaped(area, bbox):
    """A ball's image is a disc, squashed into an ellipse towards the rim; either fills about
    0.6-0.8 of its box. Tape lines and robot edges fill much less."""
    _, _, w, h = bbox
    if area > MAX_BALL_AREA_PX:
        return False
    return area < FILL_CHECK_MIN_AREA_PX or area >= MIN_BOX_FILL * w * h


def _angular_width_deg(contour, cx, cy, centre_deg):
    """How wide a blob looks from the mirror's centre, degrees."""
    pts = contour[:, 0, :].astype(np.float64)
    ang = np.degrees(np.arctan2(-(pts[:, 1] - cy), pts[:, 0] - cx))
    rel = (ang - centre_deg + 180.0) % 360.0 - 180.0
    return float(rel.max() - rel.min())


def _first_run(b, k):
    """Per row of boolean b, the column where the first run of k Trues starts, or -1."""
    n = b.shape[1] - k + 1
    if n <= 0:
        return np.full(b.shape[0], -1)
    run = b[:, :n].copy()
    for i in range(1, k):
        run &= b[:, i:n + i]
    return np.where(run.any(axis=1), run.argmax(axis=1), -1)


def _edge_rows(v, near_colour_u8, g):
    """Per polar row, the radius where the first vertical edge (a radial run) starts; inf if none.

    v is the brightness (HSV V) of the crop; near_colour_u8 is every pixel within
    COLOUR_MARGIN_PX of a ball colour.
    """
    mx, my = g["map_x"], g["map_y"]
    p = cv2.remap(v, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    p = np.vstack([p[-1:], p, p[:1]])                     # angle wraps round: pad a row each way
    # Sobel 3x3 answers 4x the step across two samples; /4 makes both "contrast across the edge".
    across = np.abs(cv2.Sobel(p, cv2.CV_32F, 0, 1, ksize=3))[1:-1] / 4.0   # across angles
    along = np.abs(cv2.Sobel(p, cv2.CV_32F, 1, 0, ksize=3))[1:-1] / 4.0    # along the radius
    edge = (across >= EDGE_MIN_CONTRAST) & (across >= EDGE_RATIO * along)

    # Not beside a ball, sign or coloured tape; widened once more across rows, since rows near
    # the rim are ~4 px apart.
    near = cv2.remap(near_colour_u8, mx, my, cv2.INTER_NEAREST) > 0
    near = near | np.roll(near, 1, axis=0) | np.roll(near, -1, axis=0)
    edge &= ~near
    edge[g["row_masked"]] = False

    # A real vertical edge is rarely exactly radial (camera tilt, mirror off-centre): let a run
    # drift to the next row.
    edge = edge | np.roll(edge, 1, axis=0) | np.roll(edge, -1, axis=0)
    first = _first_run(edge, EDGE_RUN_PX)
    return np.where(first >= 0, g["radii"][np.maximum(first, 0)], np.inf)


def _row_hits(not_floor_u8, edge_rows, g):
    """Per direction (row), the radius where the floor stops, inf if clear, NaN if masked; and
    what found it (BY_COLOUR, BY_EDGE or both, where they agree within a pixel)."""
    p = cv2.remap(not_floor_u8, g["map_x"], g["map_y"], cv2.INTER_NEAREST) > 0
    first = _first_run(p, OBSTACLE_RUN_PX)
    by_colour = np.where(first >= 0, g["radii"][np.maximum(first, 0)], np.inf)
    by_edge = edge_rows if edge_rows is not None else np.full(ROWS, np.inf)
    hit = np.minimum(by_colour, by_edge)
    found = np.where(np.isfinite(hit),
                     np.where(by_colour <= hit + 1, BY_COLOUR, 0) | np.where(by_edge <= hit + 1, BY_EDGE, 0),
                     0)
    hit = np.where(g["row_masked"], np.nan, hit)
    return hit, found


def _objects(hit, found):
    """Runs of neighbouring directions whose radius doesn't jump more than JUMP_PX: dicts with
    start, end, near_row (rows, inclusive, counter-clockwise), near, at_start, at_end (px) and
    found."""
    n = len(hit)
    ok = np.isfinite(hit)
    nxt, prv = np.roll(np.arange(n), -1), np.roll(np.arange(n), 1)
    h = np.where(ok, hit, 0.0)                              # clear/masked: no inf - inf
    step = h[nxt] - h
    # Joined if the radius barely changes, or changes at the same rate as the step before: a
    # wall seen obliquely near the rim moves several pixels per row, smoothly; one object
    # behind another jumps. Splitting on value alone cut such walls into one-row pieces.
    # (Checked against the step after too, for the first row of a wall entering the ring.)
    nxt2 = np.roll(np.arange(n), -2)
    smooth = ok[prv] & (np.abs(step - (h - h[prv])) <= JUMP_PX)
    smooth |= ok[nxt2] & (np.abs(step - (h[nxt2] - h[nxt])) <= JUMP_PX)
    link = ok & ok[nxt] & ((np.abs(step) <= JUMP_PX) | smooth)
    link[~ok] = False
    if not ok.any():
        return []
    breaks = np.flatnonzero(~link)
    start = (breaks[-1] + 1) % n if len(breaks) else 0      # walk from just after a break
    out, cur = [], None
    for k in range(n):
        i = (start + k) % n
        if ok[i]:
            i, r = int(i), float(hit[i])        # plain Python numbers: they go into llpython
            if cur is None:
                cur = dict(start=i, end=i, near=r, near_row=i, at_start=r, at_end=r, found=0)
            cur["end"] = i
            cur["at_end"] = r
            if r < cur["near"]:
                cur["near"], cur["near_row"] = r, i
            cur["found"] |= int(found[i])
        if cur is not None and not link[i]:
            out.append(cur)
            cur = None
    if cur is not None:
        out.append(cur)
    return out


def _obstacle_at(hit, ang_deg):
    """The floor's end along a direction, over the row and its neighbours (a blob's centre may
    sit on the boundary between rows); inf if clear or masked."""
    i = int(ang_deg / ROW_DEG) % ROWS
    h = hit[[(i - 1) % ROWS, i, (i + 1) % ROWS]]
    h = h[np.isfinite(h)]
    return float(h.min()) if len(h) else math.inf


def _radius_q(r, r_in, r_out, top):
    return max(0, min(top, int(round((r - r_in) / float(r_out - r_in) * top))))


def _near_at(o):
    """Where the nearest point is, 0-15 of the way from start to end."""
    span = (o["end"] - o["start"]) % ROWS
    return int(round(((o["near_row"] - o["start"]) % ROWS) / float(span) * 15)) if span else 0


def pack(frame, flags, balls_seen, hopper, r_in, r_out, balls, objects,
         patches_seen=0, patches=(), mask_rows=None):
    """The 32-slot llpython array. balls: (angle_deg, radius_px, type), nearest first;
    patches: (angle_deg, width_deg, radius_px, type RED or BLUE), nearest first; objects: from
    _objects, nearest first; mask_rows: (start, end) rows of the masked range, or None."""
    out = [0] * OUT_SLOTS
    out[0] = MAGIC << 16 | VERSION << 8 | (flags & 0xFF)
    out[1] = CHECK_WORD
    out[2] = frame & 0xFFFFFF
    hp, hr, hb = (min(15, n) for n in hopper)
    out[3] = min(255, balls_seen) << 16 | hp << 12 | hr << 8 | hb << 4 | min(15, patches_seen)
    out[4] = (int(r_in) & 0xFFF) << 12 | (int(r_out) & 0xFFF)
    for i, (ang, rad, typ) in enumerate(balls[:MAX_BALLS]):
        a = int(round(ang / 360.0 * 1024)) % 1024
        q = min(0xFFF, int(round(rad * 4)))
        out[BALL_SLOT0 + i] = a << 14 | q << 2 | (typ & 3)
    for i, (ang, wid, rad, typ) in enumerate(patches[:MAX_PATCHES]):
        a = int(round(ang / 360.0 * 1024)) % 1024
        wq = max(1, min(63, int(round(wid * 2))))
        rq = max(0, min(127, int(round((rad - r_in) / float(r_out - r_in) * 127))))
        out[PATCH_SLOT0 + i] = a << 14 | wq << 8 | rq << 1 | (1 if typ == BLUE else 0)
    for i, o in enumerate(objects[:MAX_OBJECTS]):
        out[OBJECT_SLOT0 + 2 * i] = (o["start"] & 0x3FF) << 14 | (o["end"] & 0x3FF) << 4 | _near_at(o)
        out[OBJECT_SLOT0 + 2 * i + 1] = (_radius_q(o["near"], r_in, r_out, 255) << 16
                                         | _radius_q(o["at_start"], r_in, r_out, 127) << 9
                                         | _radius_q(o["at_end"], r_in, r_out, 127) << 2
                                         | (o["found"] & 3))
    ms, me = mask_rows if mask_rows is not None else (0, 0)
    out[META_SLOT] = min(15, len(objects)) << 20 | (ms & 0x3FF) << 10 | (me & 0x3FF)
    return out


def runPipeline(image, llrobot):
    global _frame
    _frame = (_frame + 1) & 0xFFFFFF
    cx, cy, r_in, r_out, overridden = _geometry(llrobot)
    g = _prepare(image.shape, cx, cy, r_in, r_out)
    x0, y0, x1, y1 = g["crop"]

    hsv = cv2.cvtColor(image[y0:y1, x0:x1], cv2.COLOR_BGR2HSV)
    ring = g["ring"]
    masks = _colour_masks(hsv, ring)

    # Free space: anything that is neither grey floor nor ball-coloured is an obstacle. Ball
    # colours count as floor so a ball (or red/blue tape) never blocks its own ray.
    # The margin round them counts too: a blurred ball has a half-saturated halo that is
    # neither grey nor ball-coloured, and would otherwise block its own ray.
    colour = masks[0][1] | masks[1][1] | masks[2][1]
    k = 2 * COLOUR_MARGIN_PX + 1
    near_colour = cv2.dilate(colour, np.ones((k, k), np.uint8))
    floor = (hsv[:, :, 1] <= FLOOR_MAX_S) & (hsv[:, :, 2] >= FLOOR_MIN_V)
    floor |= near_colour > 0
    edge_rows = _edge_rows(hsv[:, :, 2], near_colour, g) if EDGE_DETECT else None
    hit, found = _row_hits((~floor).astype(np.uint8) * 255, edge_rows, g)
    objects = sorted(_objects(hit, found), key=lambda o: o["near"])

    # Coloured blobs, in full-image coordinates. Nearer than the first obstacle on its ray: on
    # the floor, so a ball if ball-shaped. Further out: on something, so a red/blue sign
    # candidate, or held pollen (dropped).
    balls, boxes, patches = [], [], []
    for bx, by, typ, (x, y, w, h), area, c in _blobs(masks, min(MIN_BALL_AREA_PX, MIN_PATCH_AREA_PX)):
        fx, fy = bx + x0, by + y0
        ang, rad = _image_angle_deg(fx - cx, fy - cy), math.hypot(fx - cx, fy - cy)
        on_floor = rad < _obstacle_at(hit, ang)
        if on_floor:
            if area >= MIN_BALL_AREA_PX and _ball_shaped(area, (x, y, w, h)):
                balls.append((ang, rad, typ))
                boxes.append((x + x0, y + y0, w, h))
        elif typ != POLLEN and area >= MIN_PATCH_AREA_PX:
            wid = _angular_width_deg(c + np.array([[x0, y0]]), cx, cy, ang)
            patches.append((ang, wid, rad, typ))
    order = sorted(range(len(balls)), key=lambda i: balls[i][1])
    balls = [balls[i] for i in order]
    boxes = [boxes[i] for i in order]
    patches.sort(key=lambda p: p[2])

    # Hopper.
    hopper = (0, 0, 0)
    if HOPPER_ROI is not None:
        hx0, hy0, hx1, hy1 = HOPPER_ROI
        hh = cv2.cvtColor(image[hy0:hy1, hx0:hx1], cv2.COLOR_BGR2HSV)
        full = np.full(hh.shape[:2], 255, np.uint8)
        types = [b[2] for b in _blobs(_colour_masks(hh, full), HOPPER_MIN_AREA_PX)
                 if _ball_shaped(b[4], b[3])]
        hopper = (types.count(POLLEN), types.count(RED), types.count(BLUE))

    flags = (FLAG_TRUNCATED if len(balls) > MAX_BALLS else 0) \
        | (FLAG_HOPPER if HOPPER_ROI is not None else 0) \
        | (FLAG_OVERRIDE if overridden else 0) \
        | (FLAG_PATCHES_TRUNCATED if len(patches) > MAX_PATCHES else 0) \
        | (FLAG_OBJECTS_TRUNCATED if len(objects) > MAX_OBJECTS else 0)
    mask_rows = None
    if MASK_SECTORS:
        a, b = MASK_SECTORS[0]
        mask_rows = (int(round(a / ROW_DEG)) % ROWS, int(round(b / ROW_DEG)) % ROWS)
        flags |= FLAG_MASK
    llpython = pack(_frame, flags, len(balls), hopper, r_in, r_out, balls, objects,
                    len(patches), patches, mask_rows)

    if DRAW:
        _draw(image, cx, cy, r_in, r_out, boxes, balls, objects, patches)

    # The Limelight's crosshair "target": the nearest ball's box, as a contour.
    if boxes:
        x, y, w, h = boxes[0]
        nearest = np.array([[[x, y]], [[x + w, y]], [[x + w, y + h]], [[x, y + h]]], np.int32)
    else:
        nearest = np.array([[]])
    return nearest, image, llpython


def _draw(image, cx, cy, r_in, r_out, boxes, balls, objects, patches):
    c = (int(round(cx)), int(round(cy)))
    cv2.circle(image, c, int(r_in), (255, 255, 255), 1)
    cv2.circle(image, c, int(r_out), (255, 255, 255), 1)
    colour = {POLLEN: (0, 255, 255), RED: (0, 0, 255), BLUE: (255, 0, 0)}
    for (x, y, w, h), (_, _, typ) in zip(boxes, balls):
        cv2.rectangle(image, (x - 2, y - 2), (x + w + 1, y + h + 1), colour[typ], 2)
    for o in objects[:MAX_OBJECTS]:          # an arc along each obstacle's nearest radius
        a0, a1 = o["start"] * ROW_DEG, (o["end"] + 1) * ROW_DEG
        if a1 <= a0:
            a1 += 360
        r = int(o["near"])
        cv2.ellipse(image, c, (r, r), 0, -a1, -a0, (0, 255, 0), 2)
    for ang, wid, rad, typ in patches:   # an arc across each sign candidate
        cv2.ellipse(image, c, (int(rad), int(rad)), 0,
                    -(ang + wid / 2), -(ang - wid / 2), colour[typ], 3)

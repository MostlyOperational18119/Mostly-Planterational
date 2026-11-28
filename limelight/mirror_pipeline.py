"""
BIOBUZZ mirror-camera pipeline: a Limelight 3A Python (SnapScript) pipeline.

The Limelight looks at a convex mirror dome and sees the floor all round the robot as a ring:
our own robot in the middle, the floor further out, and the far field squeezed into the outer
edge. Each frame this script finds:

  * balls: pollen (yellow), red nectar and blue nectar, as an image angle and a pixel radius;
  * free space: in 45 sectors of 8 degrees, how far out the floor is clear (robots, walls);
  * the hopper: how many balls of each colour are in a fixed area of the image (optional).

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
                        4 = geometry overridden from llrobot
  [1]  check     CHECK_WORD; the Control Hub rejects the frame unless it arrives exactly,
                 which proves 24-bit integers survive the trip
  [2]  frame     frame counter, wraps at 2^24; repeated results have the same number
  [3]  counts    ballsSeen(8) << 16 | hopperPollen(4) << 12 | hopperRed(4) << 8 | hopperBlue(4) << 4
  [4]  geometry  R_INNER(12) << 12 | R_OUTER(12), in pixels
  [5..16]  balls, nearest first (smallest radius), up to 12; 0 = no ball
                 angle(10) << 14 | radius in quarter pixels(12) << 2 | type(2)
                 angle: image angle, 1024 steps per turn, counter-clockwise from image +x
                        (image up is 90 degrees)
                 type: 1 pollen, 2 red nectar, 3 blue nectar
  [17..31] free space, 3 sectors per slot (sector 3k in the top byte), 45 sectors:
                 sector i covers image angles [8i, 8i + 8) degrees
                 0 = no data (masked, e.g. the mast), 255 = clear out to R_OUTER,
                 1..254 = first obstacle at R_INNER + (b - 1) / 253 * (R_OUTER - R_INNER) px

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
# else in the way. Balls there are ignored and free-space sectors entirely inside read "no data".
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

# ---------------------------------------------------------------- free-space scan
SECTOR_DEG = 8
SECTORS = 360 // SECTOR_DEG   # 45
RAYS_PER_SECTOR = 4           # 180 rays in all; each sector reports its nearest obstacle
OBSTACLE_RUN_PX = 3           # this many non-floor pixels in a row make an obstacle (not noise)

# ---------------------------------------------------------------- hopper (optional)
# Rectangle (x0, y0, x1, y1) in full-image pixels where the hopper shows, or None.
HOPPER_ROI = None
HOPPER_MIN_AREA_PX = 30

DRAW = True                   # annotate the stream; turn off to save a few ms

# ---------------------------------------------------------------- wire format
MAGIC = 0xB1
VERSION = 1
CHECK_WORD = 0xA5C3E7
OUT_SLOTS = 32
MAX_BALLS = 12
BALL_SLOT0 = 5
SCAN_SLOT0 = BALL_SLOT0 + MAX_BALLS  # 17
FLAG_TRUNCATED, FLAG_HOPPER, FLAG_OVERRIDE = 1, 2, 4
POLLEN, RED, BLUE = 1, 2, 3

_frame = 0
_cache = {}   # per-geometry precomputation: crop window, ring mask, ray sample indices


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

    # Ray samples: for each of 180 rays, one pixel per unit radius from R_INNER to R_OUTER,
    # as flat indices into the crop. Rays leaving the crop are clamped (only at image edges).
    radii = np.arange(r_in, r_out + 1, dtype=np.float64)
    ray_deg = np.array([s * SECTOR_DEG + (k + 0.5) * SECTOR_DEG / RAYS_PER_SECTOR
                        for s in range(SECTORS) for k in range(RAYS_PER_SECTOR)])
    rad = np.radians(ray_deg)[:, None]
    px = np.clip(np.rint(cx + radii[None, :] * np.cos(rad)).astype(np.int64) - x0, 0, x1 - x0 - 1)
    py = np.clip(np.rint(cy - radii[None, :] * np.sin(rad)).astype(np.int64) - y0, 0, y1 - y0 - 1)
    flat = py * (x1 - x0) + px
    ray_masked = np.array([_masked(d) for d in ray_deg])

    _cache.clear()
    _cache.update(key=key, crop=(x0, y0, x1, y1), ring=ring_u8, ray_flat=flat,
                  ray_masked=ray_masked, radii=radii)
    return _cache


def _colour_masks(hsv, ring):
    pollen = cv2.inRange(hsv, POLLEN_LO, POLLEN_HI)
    red = cv2.inRange(hsv, RED_LO_1, RED_HI_1) | cv2.inRange(hsv, RED_LO_2, RED_HI_2)
    blue = cv2.inRange(hsv, BLUE_LO, BLUE_HI)
    return [(POLLEN, pollen & ring), (RED, red & ring), (BLUE, blue & ring)]


def _blobs(masks, min_area):
    """Ball-like blobs in each colour mask: (x, y, type, bbox) in mask pixels.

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
            if area < min_area or area > MAX_BALL_AREA_PX:
                continue
            # A ball's image is a disc, squashed into an ellipse towards the rim; either fills
            # about 0.6-0.8 of its box. Tape lines and robot edges fill much less.
            if area >= FILL_CHECK_MIN_AREA_PX and area < MIN_BOX_FILL * w * h:
                continue
            found.append((x + m["m10"] / area, y + m["m01"] / area, typ, (x, y, w, h)))
    return found


def _scan(obstacle, g):
    """Per sector, the radius of the nearest obstacle run, or None if clear; -1 if masked."""
    samples = obstacle.reshape(-1)[g["ray_flat"]]          # rays x radii, bool
    run = samples[:, : samples.shape[1] - OBSTACLE_RUN_PX + 1].copy()
    for k in range(1, OBSTACLE_RUN_PX):
        run &= samples[:, k: samples.shape[1] - OBSTACLE_RUN_PX + 1 + k]
    hit = run.any(axis=1)
    first = np.where(hit, run.argmax(axis=1), -1)
    out = []
    for s in range(SECTORS):
        rays = range(s * RAYS_PER_SECTOR, (s + 1) * RAYS_PER_SECTOR)
        live = [r for r in rays if not g["ray_masked"][r]]
        if not live:
            out.append(-1)
            continue
        hits = [g["radii"][first[r]] for r in live if first[r] >= 0]
        out.append(min(hits) if hits else None)
    return out


def _scan_byte(r, r_in, r_out):
    if r == -1:
        return 0
    if r is None:
        return 255
    return 1 + int(round((r - r_in) / float(r_out - r_in) * 253))


def pack(frame, flags, balls_seen, hopper, r_in, r_out, balls, scan_bytes):
    """The 32-slot llpython array. balls: (angle_deg, radius_px, type), nearest first."""
    out = [0] * OUT_SLOTS
    out[0] = MAGIC << 16 | VERSION << 8 | (flags & 0xFF)
    out[1] = CHECK_WORD
    out[2] = frame & 0xFFFFFF
    hp, hr, hb = (min(15, n) for n in hopper)
    out[3] = min(255, balls_seen) << 16 | hp << 12 | hr << 8 | hb << 4
    out[4] = (int(r_in) & 0xFFF) << 12 | (int(r_out) & 0xFFF)
    for i, (ang, rad, typ) in enumerate(balls[:MAX_BALLS]):
        a = int(round(ang / 360.0 * 1024)) % 1024
        q = min(0xFFF, int(round(rad * 4)))
        out[BALL_SLOT0 + i] = a << 14 | q << 2 | (typ & 3)
    for s in range(0, SECTORS, 3):
        out[SCAN_SLOT0 + s // 3] = scan_bytes[s] << 16 | scan_bytes[s + 1] << 8 | scan_bytes[s + 2]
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

    # Balls, in full-image coordinates.
    balls, boxes = [], []
    for bx, by, typ, (x, y, w, h) in _blobs(masks, MIN_BALL_AREA_PX):
        fx, fy = bx + x0, by + y0
        balls.append((_image_angle_deg(fx - cx, fy - cy), math.hypot(fx - cx, fy - cy), typ))
        boxes.append((x + x0, y + y0, w, h))
    order = sorted(range(len(balls)), key=lambda i: balls[i][1])
    balls = [balls[i] for i in order]
    boxes = [boxes[i] for i in order]

    # Free space: not floor and not a ball is an obstacle (balls lie on the floor).
    floor = (hsv[:, :, 1] <= FLOOR_MAX_S) & (hsv[:, :, 2] >= FLOOR_MIN_V)
    for _, m in masks:
        floor |= m > 0
    scan = _scan(~floor, g)
    scan_bytes = [_scan_byte(r, r_in, r_out) for r in scan]

    # Hopper.
    hopper = (0, 0, 0)
    if HOPPER_ROI is not None:
        hx0, hy0, hx1, hy1 = HOPPER_ROI
        hh = cv2.cvtColor(image[hy0:hy1, hx0:hx1], cv2.COLOR_BGR2HSV)
        full = np.full(hh.shape[:2], 255, np.uint8)
        types = [t for _, _, t, _ in _blobs(_colour_masks(hh, full), HOPPER_MIN_AREA_PX)]
        hopper = (types.count(POLLEN), types.count(RED), types.count(BLUE))

    flags = (FLAG_TRUNCATED if len(balls) > MAX_BALLS else 0) \
        | (FLAG_HOPPER if HOPPER_ROI is not None else 0) \
        | (FLAG_OVERRIDE if overridden else 0)
    llpython = pack(_frame, flags, len(balls), hopper, r_in, r_out, balls, scan_bytes)

    if DRAW:
        _draw(image, cx, cy, r_in, r_out, boxes, balls, scan)

    # The Limelight's crosshair "target": the nearest ball's box, as a contour.
    if boxes:
        x, y, w, h = boxes[0]
        nearest = np.array([[[x, y]], [[x + w, y]], [[x + w, y + h]], [[x, y + h]]], np.int32)
    else:
        nearest = np.array([[]])
    return nearest, image, llpython


def _draw(image, cx, cy, r_in, r_out, boxes, balls, scan):
    c = (int(round(cx)), int(round(cy)))
    cv2.circle(image, c, int(r_in), (255, 255, 255), 1)
    cv2.circle(image, c, int(r_out), (255, 255, 255), 1)
    colour = {POLLEN: (0, 255, 255), RED: (0, 0, 255), BLUE: (255, 0, 0)}
    for (x, y, w, h), (_, _, typ) in zip(boxes, balls):
        cv2.rectangle(image, (x - 2, y - 2), (x + w + 1, y + h + 1), colour[typ], 2)
    for s, r in enumerate(scan):
        if r is None or r == -1:
            continue
        a = math.radians((s + 0.5) * SECTOR_DEG)
        p = (int(cx + r * math.cos(a)), int(cy - r * math.sin(a)))
        cv2.circle(image, p, 4, (0, 255, 0), -1)

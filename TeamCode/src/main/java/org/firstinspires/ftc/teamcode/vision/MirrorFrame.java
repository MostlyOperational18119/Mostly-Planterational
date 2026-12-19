package org.firstinspires.ftc.teamcode.vision;

import org.firstinspires.ftc.teamcode.field.Alliance;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * One frame of the mirror camera, decoded from the Limelight's Python output
 * ({@code LLResult.getPythonOutput()}, 32 numbers). The camera side is
 * {@code limelight/mirror_pipeline.py}; its docstring is the wire format, and the two must change
 * together (bump {@link #VERSION}).
 *
 * <p>Everything here is still in <em>image</em> terms: image angles (radians, counter-clockwise
 * from image +x) and radii in pixels from the mirror's centre. Turning that into robot-frame
 * inches is {@link MirrorCalibration}'s job, so this class has no tunable numbers and no SDK
 * imports.
 *
 * <p>Other robots arrive in two parts. The {@link #obstacles} show where something stands (a
 * robot, a wall, the HIVE), with their edges to about a degree. The {@link #patches} are red or
 * blue blobs standing on an obstacle rather than lying on the floor: candidates for the ROBOT
 * SIGNS every robot must carry (R401/R402: a solid red or blue rectangle at least 6.5 × 2.5 in, on
 * two surfaces ≥ 90° apart). Joining obstacles into robots, removing the field structure, and
 * telling a sign from a held nectar ball is {@link RobotTracker}'s job.
 */
public final class MirrorFrame {

    public static final int SLOTS = 32;
    public static final int MAGIC = 0xB1;
    public static final int VERSION = 3;
    public static final int CHECK_WORD = 0xA5C3E7;
    public static final int MAX_BALLS = 8;
    public static final int MAX_PATCHES = 4;
    public static final int MAX_OBSTACLES = 7;
    /** The camera's directions: 0.5° each. */
    public static final int ROWS = 720;
    public static final double ROW_RAD = 2 * Math.PI / ROWS;

    private static final int BALL_SLOT0 = 5;
    private static final int PATCH_SLOT0 = BALL_SLOT0 + MAX_BALLS;
    private static final int OBSTACLE_SLOT0 = PATCH_SLOT0 + MAX_PATCHES;
    private static final int META_SLOT = OBSTACLE_SLOT0 + 2 * MAX_OBSTACLES;
    private static final int FLAG_TRUNCATED = 1, FLAG_HOPPER = 2, FLAG_OVERRIDE = 4,
            FLAG_PATCHES_TRUNCATED = 8, FLAG_OBSTACLES_TRUNCATED = 16, FLAG_MASK = 32;

    public enum BallType { POLLEN, RED_NECTAR, BLUE_NECTAR }

    /** A ball where the camera sees it. */
    public static final class Ball {
        public final BallType type;
        /** Counter-clockwise from image +x, [0, 2π). */
        public final double imageAngle;
        /** From the mirror's centre, pixels (quarter-pixel resolution). */
        public final double radiusPx;

        Ball(BallType type, double imageAngle, double radiusPx) {
            this.type = type;
            this.imageAngle = imageAngle;
            this.radiusPx = radiusPx;
        }
    }

    /** A red or blue patch standing on an obstacle: probably a ROBOT SIGN, maybe a held ball. */
    public static final class Patch {
        public final Alliance colour;
        /** Of its centre, counter-clockwise from image +x, [0, 2π). */
        public final double imageAngle;
        /** How wide it looks from the mirror's centre, radians (half-degree resolution, ≤ 31.5°). */
        public final double angularWidth;
        /** Of its centre, pixels from the mirror's centre (about 1/127 of the ring's width). */
        public final double radiusPx;

        Patch(Alliance colour, double imageAngle, double angularWidth, double radiusPx) {
            this.colour = colour;
            this.imageAngle = imageAngle;
            this.angularWidth = angularWidth;
            this.radiusPx = radiusPx;
        }
    }

    /**
     * Something standing on the floor, over a run of neighbouring directions whose radius doesn't
     * jump: where the floor stops. The camera splits generously (it can't tell inches); pieces of
     * one robot may arrive as several obstacles.
     */
    public static final class Obstacle {
        /** Image angle where its first row starts, [0, 2π). */
        public final double startAngle;
        /** Counter-clockwise extent, radians, (0, 2π]: whole rows, so a multiple of 0.5°. */
        public final double span;
        /** Image angle of its nearest point (to about 1/15 of its span). */
        public final double nearAngle;
        /** Pixels from the centre: its nearest point (1/255 of the ring), its ends (1/127). */
        public final double nearRadiusPx, startRadiusPx, endRadiusPx;
        /** What found it: colour (not floor, not a ball), vertical edges, or both. */
        public final boolean byColour, byEdge;

        Obstacle(double startAngle, double span, double nearAngle, double nearRadiusPx,
                 double startRadiusPx, double endRadiusPx, boolean byColour, boolean byEdge) {
            this.startAngle = startAngle;
            this.span = span;
            this.nearAngle = nearAngle;
            this.nearRadiusPx = nearRadiusPx;
            this.startRadiusPx = startRadiusPx;
            this.endRadiusPx = endRadiusPx;
            this.byColour = byColour;
            this.byEdge = byEdge;
        }

        /** Image angle of the middle of its first row, where {@link #startRadiusPx} was seen. */
        public double firstRowAngle() {
            return wrap(startAngle + ROW_RAD / 2);
        }

        /** Image angle of the middle of its last row, where {@link #endRadiusPx} was seen. */
        public double lastRowAngle() {
            return wrap(startAngle + span - ROW_RAD / 2);
        }

        /** It spans this image angle. */
        public boolean covers(double imageAngle) {
            return wrap(imageAngle - startAngle) < span;
        }
    }

    /** The camera's frame counter (wraps at 2^24). A repeat of the last number is the same frame. */
    public final int frame;
    /** Balls the camera found; more than {@link #balls} holds if {@link #truncated}. */
    public final int ballsSeen;
    /** The nearest balls on the floor (smallest radius) first, at most {@link #MAX_BALLS}. */
    public final List<Ball> balls;
    public final boolean truncated;
    /** Sign candidates the camera found; more than {@link #patches} holds if {@link #patchesTruncated}. */
    public final int patchesSeen;
    /** The nearest sign candidates first, at most {@link #MAX_PATCHES}. */
    public final List<Patch> patches;
    public final boolean patchesTruncated;
    /** Obstacles the camera found (counted to 15); more than {@link #obstacles} holds if truncated. */
    public final int obstaclesSeen;
    /** The nearest obstacles first, at most {@link #MAX_OBSTACLES}. Directions in none are clear. */
    public final List<Obstacle> obstacles;
    public final boolean obstaclesTruncated;
    /** The camera counts the hopper; if false the hopper counts are meaningless zeros. */
    public final boolean hopperCounted;
    public final int hopperPollen, hopperRed, hopperBlue;
    /** The mirror geometry came from llrobot (the Control Hub) rather than the script's constants. */
    public final boolean geometryOverridden;
    /** The floor ring the camera searched, pixels. */
    public final int innerRadiusPx, outerRadiusPx;
    /** A range the camera can't see (the mast): image angles [start, end), counter-clockwise. */
    public final boolean hasMask;
    public final double maskStartAngle, maskEndAngle;

    private MirrorFrame(int[] v, List<Ball> balls, List<Patch> patches, List<Obstacle> obstacles,
                        int innerRadiusPx, int outerRadiusPx) {
        int flags = v[0] & 0xFF, counts = v[3], meta = v[META_SLOT];
        this.frame = v[2];
        this.ballsSeen = counts >> 16;
        this.balls = balls;
        this.truncated = (flags & FLAG_TRUNCATED) != 0;
        this.patchesSeen = counts & 0xF;
        this.patches = patches;
        this.patchesTruncated = (flags & FLAG_PATCHES_TRUNCATED) != 0;
        this.obstaclesSeen = meta >> 20;
        this.obstacles = obstacles;
        this.obstaclesTruncated = (flags & FLAG_OBSTACLES_TRUNCATED) != 0;
        this.hopperCounted = (flags & FLAG_HOPPER) != 0;
        this.geometryOverridden = (flags & FLAG_OVERRIDE) != 0;
        this.hopperPollen = (counts >> 12) & 0xF;
        this.hopperRed = (counts >> 8) & 0xF;
        this.hopperBlue = (counts >> 4) & 0xF;
        this.innerRadiusPx = innerRadiusPx;
        this.outerRadiusPx = outerRadiusPx;
        this.hasMask = (flags & FLAG_MASK) != 0;
        this.maskStartAngle = ((meta >> 10) & 0x3FF) * ROW_RAD;
        this.maskEndAngle = (meta & 0x3FF) * ROW_RAD;
    }

    /** The nearest obstacle spanning an image angle, or null if that direction is clear. */
    public Obstacle obstacleAt(double imageAngle) {
        for (Obstacle o : obstacles) if (o.covers(imageAngle)) return o;
        return null;
    }

    /**
     * Decodes one Python output, or returns {@code null} if it isn't a frame of this version:
     * wrong length, wrong magic or version, the check word altered in transit (which would mean
     * 24-bit integers don't survive the trip), or a slot that isn't such an integer. A pipeline
     * that isn't the mirror script (AprilTags, say) outputs zeros, so it decodes as null too.
     */
    public static MirrorFrame decode(double[] out) {
        if (out == null || out.length < SLOTS) return null;
        int[] v = new int[SLOTS];
        for (int i = 0; i < SLOTS; i++) {
            double d = out[i];
            if (!(d >= 0 && d < (1 << 24)) || d != Math.rint(d)) return null;
            v[i] = (int) d;
        }
        if (v[0] >> 16 != MAGIC || ((v[0] >> 8) & 0xFF) != VERSION || v[1] != CHECK_WORD) return null;

        int innerPx = v[4] >> 12, outerPx = v[4] & 0xFFF;
        if (outerPx <= innerPx) return null;
        double ring = outerPx - innerPx;

        List<Ball> balls = new ArrayList<>(MAX_BALLS);
        for (int i = BALL_SLOT0; i < PATCH_SLOT0; i++) {
            int b = v[i];
            int type = b & 3;
            if (type == 0) continue;
            balls.add(new Ball(BallType.values()[type - 1],
                    (b >> 14) * (2 * Math.PI / 1024), ((b >> 2) & 0xFFF) / 4.0));
        }

        List<Patch> patches = new ArrayList<>(MAX_PATCHES);
        for (int i = PATCH_SLOT0; i < OBSTACLE_SLOT0; i++) {
            int p = v[i];
            if (p == 0) continue;
            patches.add(new Patch((p & 1) != 0 ? Alliance.BLUE : Alliance.RED,
                    (p >> 14) * (2 * Math.PI / 1024),
                    Math.toRadians(((p >> 8) & 0x3F) / 2.0),
                    innerPx + ((p >> 1) & 0x7F) / 127.0 * ring));
        }

        List<Obstacle> obstacles = new ArrayList<>(MAX_OBSTACLES);
        for (int k = 0; k < MAX_OBSTACLES; k++) {
            int a = v[OBSTACLE_SLOT0 + 2 * k], b = v[OBSTACLE_SLOT0 + 2 * k + 1];
            if (a == 0 && b == 0) continue;
            int start = a >> 14, end = (a >> 4) & 0x3FF;
            if (start >= ROWS || end >= ROWS) return null;
            int lastStep = Math.floorMod(end - start, ROWS);         // rows after the first
            int nearRow = start + (int) Math.round((a & 0xF) / 15.0 * lastStep);
            obstacles.add(new Obstacle(start * ROW_RAD, (lastStep + 1) * ROW_RAD,
                    wrap((nearRow + 0.5) * ROW_RAD),
                    innerPx + (b >> 16) / 255.0 * ring,
                    innerPx + ((b >> 9) & 0x7F) / 127.0 * ring,
                    innerPx + ((b >> 2) & 0x7F) / 127.0 * ring,
                    (b & 1) != 0, (b & 2) != 0));
        }

        return new MirrorFrame(v, Collections.unmodifiableList(balls),
                Collections.unmodifiableList(patches), Collections.unmodifiableList(obstacles),
                innerPx, outerPx);
    }

    /** An angle in [0, 2π). */
    static double wrap(double a) {
        a %= 2 * Math.PI;
        return a < 0 ? a + 2 * Math.PI : a;
    }
}

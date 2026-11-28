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
 * <p>Everything here is still in <em>image</em> terms: an image angle (radians, counter-clockwise
 * from image +x) and a radius in pixels from the mirror's centre. Turning that into robot-frame
 * inches (the mirror calibration and the camera's orientation on the robot) is the next layer's
 * job, so this class has no tunable numbers and no SDK imports.
 *
 * <p>Other robots arrive in two parts. The free-space sectors show where something stands (a
 * robot, a wall, the HIVE). The {@link #patches} are red or blue blobs standing on such an
 * obstacle rather than lying on the floor: candidates for the ROBOT SIGNS every robot must carry
 * (R401/R402: a solid red or blue rectangle at least 6.5 × 2.5 in, on two surfaces ≥ 90° apart).
 * Grouping sectors into robots, discarding the field structure, and telling a sign (6.5 in wide)
 * from a nectar ball held on a robot (3.6 in) at that robot's distance is the next layer's job.
 */
public final class MirrorFrame {

    public static final int SLOTS = 32;
    public static final int MAGIC = 0xB1;
    public static final int VERSION = 2;
    public static final int CHECK_WORD = 0xA5C3E7;
    public static final int MAX_BALLS = 8;
    public static final int MAX_PATCHES = 4;
    public static final int SECTORS = 45;
    public static final double SECTOR_RAD = 2 * Math.PI / SECTORS;

    private static final int BALL_SLOT0 = 5;
    private static final int PATCH_SLOT0 = BALL_SLOT0 + MAX_BALLS;
    private static final int SCAN_SLOT0 = PATCH_SLOT0 + MAX_PATCHES;
    private static final int FLAG_TRUNCATED = 1, FLAG_HOPPER = 2, FLAG_OVERRIDE = 4,
            FLAG_PATCHES_TRUNCATED = 8;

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
    /** The camera counts the hopper; if false the hopper counts are meaningless zeros. */
    public final boolean hopperCounted;
    public final int hopperPollen, hopperRed, hopperBlue;
    /** The mirror geometry came from llrobot (the Control Hub) rather than the script's constants. */
    public final boolean geometryOverridden;
    /** The floor ring the camera searched, pixels. */
    public final int innerRadiusPx, outerRadiusPx;
    private final double[] sectorRadiusPx;

    private MirrorFrame(int frame, int ballsSeen, List<Ball> balls, List<Patch> patches, int flags,
                        int counts, int innerRadiusPx, int outerRadiusPx, double[] sectorRadiusPx) {
        this.frame = frame;
        this.ballsSeen = ballsSeen;
        this.balls = balls;
        this.truncated = (flags & FLAG_TRUNCATED) != 0;
        this.patchesSeen = counts & 0xF;
        this.patches = patches;
        this.patchesTruncated = (flags & FLAG_PATCHES_TRUNCATED) != 0;
        this.hopperCounted = (flags & FLAG_HOPPER) != 0;
        this.geometryOverridden = (flags & FLAG_OVERRIDE) != 0;
        this.hopperPollen = (counts >> 12) & 0xF;
        this.hopperRed = (counts >> 8) & 0xF;
        this.hopperBlue = (counts >> 4) & 0xF;
        this.innerRadiusPx = innerRadiusPx;
        this.outerRadiusPx = outerRadiusPx;
        this.sectorRadiusPx = sectorRadiusPx;
    }

    /**
     * The nearest obstacle in sector {@code i} (image angles {@code [i, i+1) · SECTOR_RAD}),
     * pixels from the centre; {@link Double#POSITIVE_INFINITY} if the floor is clear out to
     * {@link #outerRadiusPx}; {@link Double#NaN} if the sector is masked (the mast) and has no data.
     */
    public double sectorRadiusPx(int i) {
        return sectorRadiusPx[i];
    }

    /** Centre of sector {@code i}, image angle, radians. */
    public static double sectorAngle(int i) {
        return (i + 0.5) * SECTOR_RAD;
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

        List<Ball> balls = new ArrayList<>(MAX_BALLS);
        for (int i = BALL_SLOT0; i < PATCH_SLOT0; i++) {
            int b = v[i];
            int type = b & 3;
            if (type == 0) continue;
            balls.add(new Ball(BallType.values()[type - 1],
                    (b >> 14) * (2 * Math.PI / 1024), ((b >> 2) & 0xFFF) / 4.0));
        }

        List<Patch> patches = new ArrayList<>(MAX_PATCHES);
        for (int i = PATCH_SLOT0; i < SCAN_SLOT0; i++) {
            int p = v[i];
            if (p == 0) continue;
            patches.add(new Patch((p & 1) != 0 ? Alliance.BLUE : Alliance.RED,
                    (p >> 14) * (2 * Math.PI / 1024),
                    Math.toRadians(((p >> 8) & 0x3F) / 2.0),
                    innerPx + ((p >> 1) & 0x7F) / 127.0 * (outerPx - innerPx)));
        }

        double[] sectors = new double[SECTORS];
        for (int s = 0; s < SECTORS; s++) {
            int slot = v[SCAN_SLOT0 + s / 3];
            int b = (slot >> (8 * (2 - s % 3))) & 0xFF;
            sectors[s] = b == 0 ? Double.NaN
                    : b == 255 ? Double.POSITIVE_INFINITY
                    : innerPx + (b - 1) / 253.0 * (outerPx - innerPx);
        }

        return new MirrorFrame(v[2], v[3] >> 16, Collections.unmodifiableList(balls),
                Collections.unmodifiableList(patches), v[0] & 0xFF, v[3], innerPx, outerPx, sectors);
    }
}

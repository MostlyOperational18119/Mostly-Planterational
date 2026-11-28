package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.math.Pose;

/**
 * Recent robot poses, keyed by wall-clock time, so a camera measurement can be placed where the
 * robot was when its frame was captured (architecture doc §7.4).
 *
 * <p>A frame is ~30–50 ms old by the time it is used. Two uses:
 * <ul>
 *   <li><b>Aiming</b> needs only heading ({@link #headingAt}): if the robot turned through Δ
 *       since the shutter fired, the target's bearing now is the measured bearing minus Δ.
 *       Without that correction a fast aim overshoots, because it keeps turning on an error
 *       that is already gone.</li>
 *   <li><b>The mirror camera's robot tracker</b> needs the whole pose ({@link #poseAt}): it
 *       turns what the camera saw into field positions, and at 60 in/s the robot moves 2–3 in
 *       in 40 ms.</li>
 * </ul>
 *
 * <p>Keyed on {@code System.currentTimeMillis()}, <b>not</b> {@code nanoTime()}: the Limelight's
 * timestamps are wall clock, and mixing the domains gives an offset of the device's uptime.
 *
 * <p>Fixed size and allocation-free to record; 256 entries is ~1.5 s at 6 ms per loop, far
 * beyond {@code Vision.MAX_AGE_MS}. Pedro's {@code Pose} is from its plain core jar; no SDK.
 */
public final class PoseHistory {

    private static final int CAPACITY = 256;

    private final long[] times = new long[CAPACITY];
    private final double[] xs = new double[CAPACITY], ys = new double[CAPACITY];
    private final double[] headings = new double[CAPACITY];
    private int count;
    private int newest = -1;

    /** Call once per loop, after {@code follower.update()}, with times that never decrease. */
    public void record(long timeMs, double x, double y, double heading) {
        newest = (newest + 1) % CAPACITY;
        times[newest] = timeMs;
        xs[newest] = x;
        ys[newest] = y;
        headings[newest] = heading;
        if (count < CAPACITY) count++;
    }

    /**
     * The heading at {@code timeMs}, interpolated between the two records around it. NaN if
     * {@code timeMs} is older than everything held — the caller should then use the raw
     * measurement rather than a guess. After the newest record, the newest heading.
     */
    public double headingAt(long timeMs) {
        int later = laterIndex(timeMs);
        if (later < 0) return Double.NaN;
        int earlier = (later - 1 + CAPACITY) % CAPACITY;
        double f = fraction(timeMs, later);
        return f == 1 ? headings[later] : headings[earlier] + f * wrap(headings[later] - headings[earlier]);
    }

    /**
     * The pose at {@code timeMs}, interpolated as {@link #headingAt}; null if {@code timeMs} is
     * older than everything held. After the newest record, the newest pose (not extrapolated).
     */
    public Pose poseAt(long timeMs) {
        int later = laterIndex(timeMs);
        if (later < 0) return null;
        int earlier = (later - 1 + CAPACITY) % CAPACITY;
        double f = fraction(timeMs, later);
        if (f == 1) return new Pose(xs[later], ys[later], headings[later]);
        return new Pose(xs[earlier] + f * (xs[later] - xs[earlier]),
                ys[earlier] + f * (ys[later] - ys[earlier]),
                headings[earlier] + f * wrap(headings[later] - headings[earlier]));
    }

    /**
     * The index of the first record at or after {@code timeMs} whose predecessor is at or before
     * it (or the newest, if {@code timeMs} is past it); −1 if {@code timeMs} is too old.
     */
    private int laterIndex(long timeMs) {
        if (count == 0) return -1;
        if (timeMs >= times[newest]) return newest;
        // Walk back from the newest: the lookups are always for the last few tens of ms.
        int later = newest;
        for (int n = 1; n < count; n++) {
            int earlier = (later - 1 + CAPACITY) % CAPACITY;
            if (times[earlier] <= timeMs) return later;
            later = earlier;
        }
        return -1;
    }

    /** How far from the record before {@code later} to {@code later} {@code timeMs} lies; 1 at or past it. */
    private double fraction(long timeMs, int later) {
        if (later == newest && timeMs >= times[newest]) return 1;
        int earlier = (later - 1 + CAPACITY) % CAPACITY;
        long span = times[later] - times[earlier];
        return span == 0 ? 1 : (double) (timeMs - times[earlier]) / span;
    }

    /** {@code angle} wrapped to (−π, π]. */
    public static double wrap(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }
}

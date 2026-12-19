package org.firstinspires.ftc.teamcode.vision;

import com.pedropathing.math.Pose;

/**
 * Turns the mirror camera's image terms into the robot's: a pixel radius into a floor distance,
 * and an image angle into a bearing. Pure math, no SDK (Pedro's {@code Pose} is plain core).
 *
 * <p><b>Distance</b> comes from a measured table, not a model of the dome: with the robot on the
 * field, place markers on the floor at known distances from the dome's axis (tile corners work)
 * and record each one's pixel radius from the Limelight's stream. Between points it interpolates;
 * outside the table it returns NaN rather than guess. The mirror squeezes far distances into the
 * last few pixels, so a straight line past the last point would be badly wrong.
 *
 * <p><b>Bearing</b>: robot frame, radians, counter-clockwise positive (Pedro's convention, left
 * is +). {@code forwardImageAngle} is the image angle that looks straight ahead. Looking at a
 * mirror reverses left and right, so whether image counter-clockwise is robot counter-clockwise
 * depends on how the camera views the dome. Check it once: put something on the robot's left
 * and see which way its image angle moves from forward. {@code mirrored} flips it.
 *
 * <p>The dome's axis need not be the robot's centre: {@code cameraXIn, cameraYIn} is where it
 * stands, in the robot frame (+x forward, +y left), inches.
 *
 * <p><b>Balls</b> are not on the floor: the camera sees a ball's centre, 1.4–1.8 in up, and the
 * table (measured with floor markers) puts that ray where it meets the floor, beyond the ball.
 * With the dome {@code domeHeightIn} above the floor, similar triangles bring it back by
 * (H − z) / H ({@link #ballDistance}): about 10% at 17 in. Approximate, since a dome has no single
 * viewpoint; 0 leaves ball distances uncorrected.
 */
public final class MirrorCalibration {

    private final double[] radiiPx, distancesIn;
    public final double forwardImageAngle;
    public final boolean mirrored;
    public final double cameraXIn, cameraYIn;
    /** The mirror's height above the floor, inches; 0 = unknown (no ball correction). */
    public final double domeHeightIn;

    /**
     * @param radiusToDistance {@code {radiusPx, floorDistanceIn}} pairs, radius increasing and
     *                         distance increasing (the mirror puts further floor further out)
     * @throws IllegalArgumentException if a point isn't a pair, or either column doesn't increase
     */
    public MirrorCalibration(double[][] radiusToDistance, double forwardImageAngle,
                             boolean mirrored, double cameraXIn, double cameraYIn) {
        this(radiusToDistance, forwardImageAngle, mirrored, cameraXIn, cameraYIn, 0);
    }

    /** @param domeHeightIn the mirror's height above the floor, for {@link #ballDistance}; 0 = none */
    public MirrorCalibration(double[][] radiusToDistance, double forwardImageAngle,
                             boolean mirrored, double cameraXIn, double cameraYIn, double domeHeightIn) {
        int n = radiusToDistance.length;
        radiiPx = new double[n];
        distancesIn = new double[n];
        for (int i = 0; i < n; i++) {
            double[] p = radiusToDistance[i];
            if (p.length != 2) throw new IllegalArgumentException("point " + i + " is not {radiusPx, distanceIn}");
            if (i > 0 && !(p[0] > radiiPx[i - 1] && p[1] > distancesIn[i - 1])) {
                throw new IllegalArgumentException("radius and distance must both increase, at point " + i);
            }
            radiiPx[i] = p[0];
            distancesIn[i] = p[1];
        }
        this.forwardImageAngle = forwardImageAngle;
        this.mirrored = mirrored;
        this.cameraXIn = cameraXIn;
        this.cameraYIn = cameraYIn;
        this.domeHeightIn = domeHeightIn;
    }

    /** Floor distance from the dome's axis, inches; NaN outside the measured table, or if NaN. */
    public double floorDistance(double radiusPx) {
        int n = radiiPx.length;
        if (n < 2 || !(radiusPx >= radiiPx[0] && radiusPx <= radiiPx[n - 1])) return Double.NaN;
        int i = 1;
        while (radiiPx[i] < radiusPx) i++;
        double f = (radiusPx - radiiPx[i - 1]) / (radiiPx[i] - radiiPx[i - 1]);
        return distancesIn[i - 1] + f * (distancesIn[i] - distancesIn[i - 1]);
    }

    /** The pixel radius for a floor distance (the table read backwards); NaN outside it. */
    public double radiusFor(double distanceIn) {
        int n = distancesIn.length;
        if (n < 2 || !(distanceIn >= distancesIn[0] && distanceIn <= distancesIn[n - 1])) return Double.NaN;
        int i = 1;
        while (distancesIn[i] < distanceIn) i++;
        double f = (distanceIn - distancesIn[i - 1]) / (distancesIn[i] - distancesIn[i - 1]);
        return radiiPx[i - 1] + f * (radiiPx[i] - radiiPx[i - 1]);
    }

    /**
     * Floor distance from the dome's axis of a ball whose centre, {@code centreHeightIn} above the
     * floor, is seen at {@code radiusPx}; NaN outside the table.
     */
    public double ballDistance(double radiusPx, double centreHeightIn) {
        return floorDistance(radiusPx) * ballScale(centreHeightIn);
    }

    /** Where a ball {@code distanceIn} from the dome's axis is seen (inverse of {@link #ballDistance}). */
    public double ballRadiusPx(double distanceIn, double centreHeightIn) {
        return radiusFor(distanceIn / ballScale(centreHeightIn));
    }

    private double ballScale(double z) {
        return domeHeightIn > z ? (domeHeightIn - z) / domeHeightIn : 1;
    }

    /** Where the dome's axis is, in the pose's frame, with the robot at {@code pose}: {x, y}. */
    public double[] cameraAt(Pose pose) {
        double h = pose.heading(), c = Math.cos(h), s = Math.sin(h);
        return new double[] {pose.x() + c * cameraXIn - s * cameraYIn,
                pose.y() + s * cameraXIn + c * cameraYIn};
    }

    /** Bearing from the dome's axis, robot frame, radians in (−π, π], CCW +. */
    public double bearing(double imageAngle) {
        return wrap((mirrored ? -1 : 1) * (imageAngle - forwardImageAngle));
    }

    /** The image angle that looks along {@code bearing} (the inverse of {@link #bearing}). */
    public double imageAngle(double bearing) {
        double a = forwardImageAngle + (mirrored ? -1 : 1) * bearing;
        a %= 2 * Math.PI;
        return a < 0 ? a + 2 * Math.PI : a;
    }

    static double wrap(double a) {
        a = (a + Math.PI) % (2 * Math.PI);
        if (a < 0) a += 2 * Math.PI;
        return a - Math.PI;
    }
}

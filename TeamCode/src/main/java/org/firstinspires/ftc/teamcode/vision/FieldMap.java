package org.firstinspires.ftc.teamcode.vision;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * What on the field isn't a robot: the walls (everything outside the field's bounds) and fixed
 * structures such as the HIVES, as axis-aligned rectangles. {@link RobotTracker} drops obstacle
 * points near any of them. Pure data, no SDK.
 *
 * <p>Give it in the same frame as the pose the tracker is fed. The autos' poses are relative to
 * their start ({@code AutoPaths.START} is the origin), so the map for a match is built from the
 * start's position; every start faces along a field axis, so the rectangles stay axis-aligned.
 */
public final class FieldMap {

    /** No field: nothing is ever structure. For tests and an unknown start. */
    public static final FieldMap NONE = new FieldMap(Double.NEGATIVE_INFINITY, Double.NEGATIVE_INFINITY,
            Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY);

    public final double minX, minY, maxX, maxY;
    private final List<double[]> structures;

    /** The field's inside faces of the walls, inches, in the pose's frame. */
    public FieldMap(double minX, double minY, double maxX, double maxY) {
        this(minX, minY, maxX, maxY, Collections.<double[]>emptyList());
    }

    private FieldMap(double minX, double minY, double maxX, double maxY, List<double[]> structures) {
        this.minX = Math.min(minX, maxX);
        this.minY = Math.min(minY, maxY);
        this.maxX = Math.max(minX, maxX);
        this.maxY = Math.max(minY, maxY);
        this.structures = structures;
    }

    /** This map plus a fixed structure covering the rectangle between two corners. */
    public FieldMap withStructure(double x0, double y0, double x1, double y1) {
        List<double[]> s = new ArrayList<>(structures);
        s.add(new double[] {Math.min(x0, x1), Math.min(y0, y1), Math.max(x0, x1), Math.max(y0, y1)});
        return new FieldMap(minX, minY, maxX, maxY, Collections.unmodifiableList(s));
    }

    /** At or beyond a wall, or on a structure, allowing {@code marginIn} for error. */
    public boolean isStructure(double x, double y, double marginIn) {
        if (x <= minX + marginIn || x >= maxX - marginIn || y <= minY + marginIn || y >= maxY - marginIn) {
            return true;
        }
        for (double[] r : structures) {
            if (x >= r[0] - marginIn && x <= r[2] + marginIn && y >= r[1] - marginIn && y <= r[3] + marginIn) {
                return true;
            }
        }
        return false;
    }
}

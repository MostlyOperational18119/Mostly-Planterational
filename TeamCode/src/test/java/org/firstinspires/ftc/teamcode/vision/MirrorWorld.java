package org.firstinspires.ftc.teamcode.vision;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Alliance;

import java.util.ArrayList;
import java.util.List;

/**
 * A simulated field as the mirror camera's script would report it: each sector's ray is cast
 * from the dome against round robots, rectangular structures and the field walls, and the first
 * hit becomes that sector's obstacle radius, encoded exactly as {@code mirror_pipeline.py}
 * packs it (format version 2). Signs are added as patches by hand.
 */
final class MirrorWorld {

    static final int R_IN = 150, R_OUT = 470;
    /** 0.4 in per pixel, 10 in at the inner edge to 138 in at the rim; forward is image up. */
    static final MirrorCalibration CAL = new MirrorCalibration(
            new double[][] {{R_IN, 10}, {R_OUT, 138}}, Math.PI / 2, false, 0, 0);

    final List<double[]> robots = new ArrayList<>();      // {x, y, radius}
    final List<double[]> boxes = new ArrayList<>();       // {x0, y0, x1, y1}
    double[] walls;                                       // {minX, minY, maxX, maxY} or null
    private final List<int[]> patches = new ArrayList<>(); // packed slot values
    private int frame;

    MirrorWorld robot(double x, double y) {
        robots.add(new double[] {x, y, 9});
        return this;
    }

    /** A patch at bearing {@code bearing} (robot frame), {@code widthIn} wide {@code distIn} away. */
    MirrorWorld patch(Alliance colour, double bearing, double widthIn, double distIn) {
        double ang = CAL.imageAngle(bearing);
        int a = (int) Math.round(ang / (2 * Math.PI) * 1024) % 1024;
        int w = (int) Math.max(1, Math.min(63, Math.round(Math.toDegrees(widthIn / distIn) * 2)));
        double r = CAL.radiusFor(distIn);
        int rq = (int) Math.max(0, Math.min(127, Math.round((r - R_IN) / (R_OUT - R_IN) * 127)));
        patches.add(new int[] {a << 14 | w << 8 | rq << 1 | (colour == Alliance.BLUE ? 1 : 0)});
        return this;
    }

    void clearPatches() {
        patches.clear();
    }

    /** What the camera would report with us at {@code us}. */
    MirrorFrame frame(Pose us) {
        double[] out = new double[MirrorFrame.SLOTS];
        out[0] = MirrorFrame.MAGIC << 16 | MirrorFrame.VERSION << 8;
        out[1] = MirrorFrame.CHECK_WORD;
        out[2] = ++frame;
        out[3] = Math.min(15, patches.size());
        out[4] = R_IN << 12 | R_OUT;
        for (int i = 0; i < Math.min(MirrorFrame.MAX_PATCHES, patches.size()); i++) {
            out[5 + MirrorFrame.MAX_BALLS + i] = patches.get(i)[0];
        }
        int[] bytes = new int[MirrorFrame.SECTORS];
        for (int s = 0; s < MirrorFrame.SECTORS; s++) {
            double b = us.heading() + CAL.bearing(MirrorFrame.sectorAngle(s));
            double d = cast(us.x(), us.y(), Math.cos(b), Math.sin(b));
            double r = CAL.radiusFor(d);
            bytes[s] = Double.isNaN(r) ? 255 : 1 + (int) Math.round((r - R_IN) / (R_OUT - R_IN) * 253);
        }
        int slot0 = 5 + MirrorFrame.MAX_BALLS + MirrorFrame.MAX_PATCHES;
        for (int s = 0; s < MirrorFrame.SECTORS; s += 3) {
            out[slot0 + s / 3] = bytes[s] << 16 | bytes[s + 1] << 8 | bytes[s + 2];
        }
        MirrorFrame f = MirrorFrame.decode(out);
        if (f == null) throw new AssertionError("encoder produced an invalid frame");
        return f;
    }

    /** Distance along a ray to the first thing it hits, or infinity. */
    private double cast(double ox, double oy, double dx, double dy) {
        double best = Double.POSITIVE_INFINITY;
        for (double[] c : robots) {
            double fx = ox - c[0], fy = oy - c[1];
            double bq = fx * dx + fy * dy, cq = fx * fx + fy * fy - c[2] * c[2];
            double disc = bq * bq - cq;
            if (disc < 0) continue;
            double t = -bq - Math.sqrt(disc);
            if (t > 0) best = Math.min(best, t);
        }
        for (double[] r : boxes) best = Math.min(best, slab(ox, oy, dx, dy, r, false));
        if (walls != null) best = Math.min(best, slab(ox, oy, dx, dy, walls, true));
        return best;
    }

    /** Ray against an axis-aligned box: entering it, or (inside) leaving it. */
    private static double slab(double ox, double oy, double dx, double dy, double[] r, boolean exit) {
        double t0 = Double.NEGATIVE_INFINITY, t1 = Double.POSITIVE_INFINITY;
        double[] o = {ox, oy}, d = {dx, dy}, lo = {r[0], r[1]}, hi = {r[2], r[3]};
        for (int k = 0; k < 2; k++) {
            if (Math.abs(d[k]) < 1e-12) {
                if (o[k] < lo[k] || o[k] > hi[k]) return Double.POSITIVE_INFINITY;
                continue;
            }
            double a = (lo[k] - o[k]) / d[k], b = (hi[k] - o[k]) / d[k];
            t0 = Math.max(t0, Math.min(a, b));
            t1 = Math.min(t1, Math.max(a, b));
        }
        if (t0 > t1) return Double.POSITIVE_INFINITY;
        double t = exit ? t1 : t0;
        return t > 0 ? t : Double.POSITIVE_INFINITY;
    }
}

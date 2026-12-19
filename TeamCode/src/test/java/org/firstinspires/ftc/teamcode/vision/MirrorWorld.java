package org.firstinspires.ftc.teamcode.vision;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Alliance;

import java.util.ArrayList;
import java.util.List;

/**
 * A simulated field as the mirror camera's script would report it: a ray for each of its 720
 * directions is cast from the dome against round robots, rectangular structures and the field
 * walls; the hits are split into obstacles by the script's rules (a jump of more than
 * {@link #JUMP_PX} that doesn't follow the trend) and encoded as {@code mirror_pipeline.py}
 * packs them (format version 3). Signs are added as patches by hand. Balls are sent as the
 * script sends them: those on the floor in front of the first obstacle on their ray, inside the
 * ring, nearest first, at most {@link MirrorFrame#MAX_BALLS}.
 */
public final class MirrorWorld {

    static final int R_IN = 150, R_OUT = 470;
    static final double JUMP_PX = 4;
    /** 0.4 in per pixel, 10 in at the inner edge to 138 in at the rim; forward is image up. */
    public static final MirrorCalibration CAL = new MirrorCalibration(
            new double[][] {{R_IN, 10}, {R_OUT, 138}}, Math.PI / 2, false, 0, 0);

    public final MirrorCalibration cal;
    public final List<double[]> robots = new ArrayList<>();      // {x, y, radius}
    public final List<double[]> balls = new ArrayList<>();       // {x, y, type ordinal}
    /** A sector the camera can't see, rows [start, end), or null. */
    public int[] mask;
    public final List<double[]> boxes = new ArrayList<>();       // {x0, y0, x1, y1}
    public double[] walls;                                       // {minX, minY, maxX, maxY} or null
    private final List<int[]> patches = new ArrayList<>(); // packed slot values
    private int frame;

    public MirrorWorld() {
        this(CAL);
    }

    /** With another calibration (a dome height, say): the camera "sees" through it. */
    public MirrorWorld(MirrorCalibration cal) {
        this.cal = cal;
    }

    public MirrorWorld ball(MirrorFrame.BallType type, double x, double y) {
        balls.add(new double[] {x, y, type.ordinal()});
        return this;
    }

    public MirrorWorld robot(double x, double y) {
        robots.add(new double[] {x, y, 9});
        return this;
    }

    /** A patch at bearing {@code bearing} (robot frame), {@code widthIn} wide {@code distIn} away. */
    MirrorWorld patch(Alliance colour, double bearing, double widthIn, double distIn) {
        double ang = cal.imageAngle(bearing);
        int a = (int) Math.round(ang / (2 * Math.PI) * 1024) % 1024;
        int w = (int) Math.max(1, Math.min(63, Math.round(Math.toDegrees(widthIn / distIn) * 2)));
        double r = cal.radiusFor(distIn);
        int rq = (int) Math.max(0, Math.min(127, Math.round((r - R_IN) / (R_OUT - R_IN) * 127)));
        patches.add(new int[] {a << 14 | w << 8 | rq << 1 | (colour == Alliance.BLUE ? 1 : 0)});
        return this;
    }

    void clearPatches() {
        patches.clear();
    }

    /** What the camera would report with us at {@code us}. */
    public MirrorFrame frame(Pose us) {
        MirrorFrame f = MirrorFrame.decode(output(us));
        if (f == null) throw new AssertionError("encoder produced an invalid frame");
        return f;
    }

    /** The script's 32 numbers, as {@code LLResult.getPythonOutput()} would return them. */
    public double[] output(Pose us) {
        int n = MirrorFrame.ROWS;
        double[] hit = new double[n];
        for (int i = 0; i < n; i++) {
            double b = us.heading() + cal.bearing((i + 0.5) * MirrorFrame.ROW_RAD);
            double r = cal.radiusFor(cast(us.x(), us.y(), Math.cos(b), Math.sin(b)));
            hit[i] = Double.isNaN(r) ? Double.POSITIVE_INFINITY : r;      // beyond the rim: clear
        }
        List<int[]> objs = objects(hit);                // {start, end, nearRow}
        objs.sort((a, c) -> Double.compare(hit[a[2]], hit[c[2]]));

        // Balls: in the ring, not masked, in front of the first obstacle on their row.
        List<double[]> seen = new ArrayList<>();                  // {angle, radius, type}
        for (double[] ball : balls) {
            MirrorFrame.BallType type = MirrorFrame.BallType.values()[(int) ball[2]];
            double dx = ball[0] - us.x(), dy = ball[1] - us.y();
            double r = cal.ballRadiusPx(Math.hypot(dx, dy), BallMap.centreHeight(type));
            if (Double.isNaN(r) || r < R_IN || r > R_OUT) continue;
            double ang = cal.imageAngle(Math.atan2(dy, dx) - us.heading());
            int row = (int) (ang / MirrorFrame.ROW_RAD) % n;
            if (mask != null && Math.floorMod(row - mask[0], n) < Math.floorMod(mask[1] - mask[0], n)) continue;
            if (r >= hit[row]) continue;
            seen.add(new double[] {ang, r, type.ordinal() + 1});
        }
        seen.sort((a, c) -> Double.compare(a[1], c[1]));

        double[] out = new double[MirrorFrame.SLOTS];
        out[0] = MirrorFrame.MAGIC << 16 | MirrorFrame.VERSION << 8
                | (objs.size() > MirrorFrame.MAX_OBSTACLES ? 16 : 0)
                | (seen.size() > MirrorFrame.MAX_BALLS ? 1 : 0) | (mask != null ? 32 : 0);
        out[1] = MirrorFrame.CHECK_WORD;
        out[2] = ++frame;
        out[3] = Math.min(255, seen.size()) << 16 | Math.min(15, patches.size());
        for (int i = 0; i < Math.min(MirrorFrame.MAX_BALLS, seen.size()); i++) {
            double[] b = seen.get(i);
            int a = (int) Math.round(b[0] / (2 * Math.PI) * 1024) % 1024;
            out[5 + i] = a << 14 | Math.min(0xFFF, (int) Math.round(b[1] * 4)) << 2 | (int) b[2];
        }
        out[4] = R_IN << 12 | R_OUT;
        int patch0 = 5 + MirrorFrame.MAX_BALLS, obj0 = patch0 + MirrorFrame.MAX_PATCHES;
        for (int i = 0; i < Math.min(MirrorFrame.MAX_PATCHES, patches.size()); i++) {
            out[patch0 + i] = patches.get(i)[0];
        }
        for (int k = 0; k < Math.min(MirrorFrame.MAX_OBSTACLES, objs.size()); k++) {
            int[] o = objs.get(k);
            int span = Math.floorMod(o[1] - o[0], n);
            int nearAt = span == 0 ? 0 : (int) Math.round(Math.floorMod(o[2] - o[0], n) / (double) span * 15);
            out[obj0 + 2 * k] = o[0] << 14 | o[1] << 4 | nearAt;
            out[obj0 + 2 * k + 1] = q(hit[o[2]], 255) << 16 | q(hit[o[0]], 127) << 9
                    | q(hit[o[1]], 127) << 2 | 1;                         // "found by colour"
        }
        out[obj0 + 2 * MirrorFrame.MAX_OBSTACLES] = Math.min(15, objs.size()) << 20
                | (mask != null ? mask[0] << 10 | mask[1] : 0);
        return out;
    }

    private static int q(double r, int top) {
        return (int) Math.max(0, Math.min(top, Math.round((r - R_IN) / (R_OUT - R_IN) * top)));
    }

    /** The script's split: neighbouring rows join if the radius barely changes or follows its trend. */
    private static List<int[]> objects(double[] hit) {
        int n = hit.length;
        boolean[] ok = new boolean[n], link = new boolean[n];
        for (int i = 0; i < n; i++) ok[i] = !Double.isInfinite(hit[i]);
        for (int i = 0; i < n; i++) {
            int nx = (i + 1) % n, nx2 = (i + 2) % n, pv = (i + n - 1) % n;
            if (!ok[i] || !ok[nx]) continue;
            double step = hit[nx] - hit[i];
            boolean smooth = (ok[pv] && Math.abs(step - (hit[i] - hit[pv])) <= JUMP_PX)
                    || (ok[nx2] && Math.abs(step - (hit[nx2] - hit[nx])) <= JUMP_PX);
            link[i] = Math.abs(step) <= JUMP_PX || smooth;
        }
        List<int[]> out = new ArrayList<>();
        int start = 0;
        for (int i = 0; i < n; i++) if (!link[i]) start = (i + 1) % n;
        int[] cur = null;
        for (int k = 0; k < n; k++) {
            int i = (start + k) % n;
            if (ok[i]) {
                if (cur == null) cur = new int[] {i, i, i};
                cur[1] = i;
                if (hit[i] < hit[cur[2]]) cur[2] = i;
            }
            if (cur != null && !link[i]) {
                out.add(cur);
                cur = null;
            }
        }
        if (cur != null) out.add(cur);
        return out;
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

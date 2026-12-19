package org.firstinspires.ftc.teamcode.field;

import com.pedropathing.math.Pose;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * The shortest way between two places that keeps the robot clear of the HIVEs and alliance-wall flower,
 * as straight legs. Pure geometry, no SDK: tier-1 testable.
 *
 * <p>Each keep-out is grown by the robot's radius plus {@link FieldMap#CLEARANCE_IN}, so the
 * robot can turn anywhere along the way without a corner reaching an obstacle. The shortest route
 * round convex obstacles bends only at their corners, so the candidates are the grown boxes'
 * corners (those inside the field and outside every other box), and a search over that handful
 * of points finds it. A few points and a few dozen segment tests: microseconds, cheap enough to
 * run at each decision (not each loop).
 */
public final class Router {

    private Router() {}

    /** A route: its points from start to goal, and its length in inches. */
    public static final class Route {
        public final List<Pose> points;
        public final double lengthIn;

        public Route(List<Pose> points, double lengthIn) {
            this.points = Collections.unmodifiableList(points);
            this.lengthIn = lengthIn;
        }
    }

    /**
     * The route from {@code from} to {@code to}. A box the start (or goal) is already inside is
     * ignored for legs leaving it (or reaching it), so a robot that has strayed close to a HIVE
     * can still get out. Waypoints carry {@code to}'s heading; the path decides how to turn.
     */
    public static Route route(Pose from, Pose to) {
        double grow = FieldMap.robotRadius() + FieldMap.CLEARANCE_IN;
        List<FieldMap.Box> boxes = new ArrayList<>();
        List<FieldMap.Box> raw = new ArrayList<>();
        for (FieldMap.Box b : FieldMap.KEEP_OUT) {
            boxes.add(b.grown(grow));
            raw.add(b);
        }

        // Give the intake extra room as the follower rounds the flower on the way to park.
        // The deliberate pickup runs separately, from the staging pose outside this box.
        boxes.add(FieldMap.nearFlower().grown(grow + 3));
        raw.add(FieldMap.nearFlower());

        List<double[]> nodes = new ArrayList<>();
        nodes.add(new double[]{from.x(), from.y()});
        nodes.add(new double[]{to.x(), to.y()});
        for (FieldMap.Box b : boxes) {
            double[][] corners = {{b.xMin, b.yMin}, {b.xMin, b.yMax},
                    {b.xMax, b.yMin}, {b.xMax, b.yMax}};
            for (double[] c : corners) {
                if (!FieldMap.inField(new Pose(c[0], c[1], 0))) continue;
                boolean inside = false;
                for (FieldMap.Box o : boxes) inside |= o.contains(c[0], c[1]);
                if (!inside) nodes.add(c);
            }
        }

        // Dijkstra from node 0 to node 1, over clear segments.
        int n = nodes.size();
        double[] dist = new double[n];
        int[] prev = new int[n];
        boolean[] done = new boolean[n];
        java.util.Arrays.fill(dist, Double.POSITIVE_INFINITY);
        java.util.Arrays.fill(prev, -1);
        dist[0] = 0;
        for (int iter = 0; iter < n; iter++) {
            int u = -1;
            for (int i = 0; i < n; i++) if (!done[i] && (u < 0 || dist[i] < dist[u])) u = i;
            if (u < 0 || Double.isInfinite(dist[u])) break;
            done[u] = true;
            if (u == 1) break;
            for (int v = 0; v < n; v++) {
                if (done[v] || !clear(nodes.get(u), nodes.get(v), from, to, boxes, raw)) continue;
                double d = dist[u] + Math.hypot(nodes.get(v)[0] - nodes.get(u)[0],
                        nodes.get(v)[1] - nodes.get(u)[1]);
                if (d < dist[v]) {
                    dist[v] = d;
                    prev[v] = u;
                }
            }
        }

        List<Pose> points = new ArrayList<>();
        if (Double.isInfinite(dist[1])) {
            // Boxed in (unexpected with the default field layout): go straight, the best there is.
            points.add(from);
            points.add(to);
            return new Route(points, from.distance(to));
        }
        for (int v = 1; v >= 0; v = prev[v]) {
            double[] p = nodes.get(v);
            points.add(v == 0 ? from : v == 1 ? to : new Pose(p[0], p[1], to.heading()));
        }
        Collections.reverse(points);
        return new Route(points, dist[1]);
    }

    /**
     * Whether the leg a–b crosses no grown box. A leg leaving (or reaching) a start (or goal)
     * inside a grown box is let through that box, but still not through the obstacle itself:
     * a robot stopped beside a HIVE must not plan its way out across it.
     */
    private static boolean clear(double[] a, double[] b, Pose from, Pose to,
                                 List<FieldMap.Box> boxes, List<FieldMap.Box> raw) {
        for (int i = 0; i < boxes.size(); i++) {
            FieldMap.Box box = boxes.get(i);
            boolean exempt = (touches(a, from) || touches(b, from)) && box.contains(from.x(), from.y())
                    || (touches(a, to) || touches(b, to)) && box.contains(to.x(), to.y());
            FieldMap.Box test = box;
            if (exempt) {
                test = raw.get(i);
                // Already on the obstacle itself (unexpected): let it get off any way it can.
                if (test.contains(from.x(), from.y()) || test.contains(to.x(), to.y())) continue;
            }
            if (test.crosses(a[0], a[1], b[0], b[1])) return false;
        }
        return true;
    }

    private static boolean touches(double[] node, Pose p) {
        return node[0] == p.x() && node[1] == p.y();
    }
}

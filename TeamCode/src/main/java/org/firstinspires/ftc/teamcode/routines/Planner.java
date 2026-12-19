package org.firstinspires.ftc.teamcode.routines;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.FieldMap;
import org.firstinspires.ftc.teamcode.field.GameRules;
import org.firstinspires.ftc.teamcode.field.Router;

import java.util.ArrayList;
import java.util.EnumSet;
import java.util.List;
import java.util.Set;

/**
 * Decides what the robot does next from what it knows now: where it is, how long is left, how
 * much it holds, and which CELL is up. Pure: no hardware, no Ivy, so every decision is
 * tier-1 testable. {@link PlannedRoutine} asks it at each decision point and carries the plan
 * out.
 *
 * <p>The rule, in order:
 * <ol>
 *   <li><b>Shoot</b> if holding anything and some shooting spot for a CELL that may be up can be
 *       reached, shot from, and parked from in the time left. Cheapest such spot wins.
 *   <li><b>Collect</b> at the cheapest unvisited pickup if the robot has room for what it
 *       gives ({@link GameRules#MAX_POSSESSION}) and there is time to collect and park.
 *       Prefer pickups that also leave time for a shot. Recheck the clock after intake.
 *   <li><b>Park</b> otherwise. Parking itself is always planned for: nothing is chosen that
 *       would leave too little time to reach the LOADING ZONE.
 * </ol>
 * Times are estimates: route length at {@link #DRIVE_IN_PER_S} plus fixed allowances. They are
 * deliberately pessimistic; a plan that runs long is cut off by the OpMode's deadline.
 */
@Configurable
public final class Planner {

    /** Average speed over a route, starts and stops included, in/s. <b>Estimate.</b> */
    public static double DRIVE_IN_PER_S = 30;
    /** Added to every drive for turning and settling at the end, ms. */
    public static double DRIVE_OVERHEAD_MS = 800;
    /** Extra time for the separate turn and strafe into the back-wall lane. */
    public static double LINE_ALIGN_MS = 500;
    /** Extra creep after braking at the nominal flower approach. Calibrate with the ramp down. */
    private static final double MAX_FLOWER_EXTRA_REACH_IN = 2.5;
    public static double FLOWER_EXTRA_REACH_IN = MAX_FLOWER_EXTRA_REACH_IN;

    static double flowerExtraReach() {
        return Math.max(0, Math.min(MAX_FLOWER_EXTRA_REACH_IN, FLOWER_EXTRA_REACH_IN));
    }

    /** Minimum stationary intake time for a late flower pickup before parking. */
    public static double FLOWER_MIN_DWELL_MS = 500;

    /** Let the ramp swing down while clear of the flower base. */
    public static double FLOWER_DEPLOY_MS = 400;
    /** Aiming, ranging and spin-up before the feed, ms (beyond the settle). */
    public static double AIM_ALLOWANCE_MS = 1500;
    /** Kept in hand when checking that the park still fits, ms. */
    public static double PARK_MARGIN_MS = 1000;
    /**
     * What a feed is expected to take when planning, ms: the feed ends once the HIVE tips, so
     * planning on its cap ({@code ShootingRoutines.FIELD_FEED_MS}, 6.5 s) made the planner
     * park with 4 pollen held and 18 s left. A shot that runs longer is cut short when it is
     * time to leave for park ({@code PlannedRoutine}), so park still fits. <b>Measure</b>:
     * from the gate opening to the HIVE tipping.
     */
    public static double FEED_ESTIMATE_MS = 2500;

    private Planner() {}

    /** What the planner knows when it decides. */
    public static final class Situation {
        /** Initial odometry pose, retained when the robot crosses the field. */
        public Pose start;
        public Pose pose;
        public double elapsedMs, deadlineMs;
        /** Pieces held: an estimate, since nothing on the robot counts them. */
        public int held = GameRules.PRELOAD_COUNT;
        /** The side vision last saw up, or null if unknown (not seen since the last shot). */
        public Cell.Side up;
        /** A guess when {@link #up} is unknown: the side our last shot should have tipped up. */
        public Cell.Side likely;
        /** Sides found not up since the last shot: a spot was visited and its CELL was down. */
        public final Set<Cell.Side> notUp = EnumSet.noneOf(Cell.Side.class);
        /** Pickups not visited yet. */
        public final List<FieldMap.Pickup> pickups = new ArrayList<>(FieldMap.pickups());
    }

    public enum Kind { SHOOT, COLLECT, PARK }

    /** A decision: what to do, where, the route there, and why (for telemetry). */
    public static final class Plan {
        public final Kind kind;
        public final FieldMap.ShotSpot spot;
        public final FieldMap.Pickup pickup;
        /** The goal pose of the drive, and the route to it. */
        public final Pose goal;
        public final Router.Route route;
        /** Estimated time for this step alone, ms. */
        public final double ms;
        public final String why;

        Plan(Kind kind, FieldMap.ShotSpot spot, FieldMap.Pickup pickup, Pose goal,
             Router.Route route, double ms, String why) {
            this.kind = kind;
            this.spot = spot;
            this.pickup = pickup;
            this.goal = goal;
            this.route = route;
            this.ms = ms;
            this.why = why;
        }

        @Override
        public String toString() {
            String where = spot != null ? spot.name : pickup != null ? pickup.name : "LOADING ZONE";
            return kind + " at " + where + " (" + why + ")";
        }
    }

    public static Plan decide(Situation s) {
        double left = s.deadlineMs - s.elapsedMs;

        if (s.held > 0) {
            Plan best = null;
            for (FieldMap.ShotSpot spot : candidateSpots(s)) {
                Router.Route there = Router.route(s.pose, spot.pose);
                double step = driveMs(there) + shotMs(s.held);
                double total = step + parkMs(spot.pose);
                boolean better = best == null || priority(s, spot) > priority(s, best.spot)
                        || (priority(s, spot) == priority(s, best.spot) && step < best.ms);
                if (total <= left && better) {
                    best = new Plan(Kind.SHOOT, spot, null, spot.pose, there, step,
                            spot.cell + " CELL " + (spot.cell == s.up ? "seen up"
                                    : spot.cell == s.likely ? "should be up" : "may be up")
                                    + String.format(", %.1fs of %.1fs", total / 1000, left / 1000));
                }
            }
            if (best != null) return best;
        }

        Plan best = null;
        Plan carry = null;
        double cheapestPickupMs = Double.POSITIVE_INFINITY;
        String parkReason = "nothing left to do in time";
        for (FieldMap.Pickup p : s.pickups) {
            if (s.held + p.expected > GameRules.MAX_POSSESSION) continue;   // possession limit
            // A half-percent scale error across the field consumes most of the
            // back-wall lane's side clearance. Use a flower from the scoring end.
            if (!p.flower && s.start != null && s.start.x() > FieldMap.FIELD_IN / 2) continue;
            Pose approach = p.approach();
            Router.Route there = Router.route(s.pose, approach);
            Pose exit = p.flower ? p.from : p.to;
            double step = driveMs(there) + collectMs(p);
            if (!p.flower) step += LINE_ALIGN_MS;
            // For a carry into TeleOp, consider only the quickest pickup. Don't detour to
            // a farther one just because it ends closer to park.
            if (step < cheapestPickupMs) {
                cheapestPickupMs = step;
                double withPark = step + parkMs(exit);
                // The roller is already running during the extra creep. If time is tight,
                // trim only the stationary wait, never the drive out or the park reserve.
                double flexible = p.flower ? Math.max(0, dwellMs(p) - Math.max(0, FLOWER_MIN_DWELL_MS)) : 0;
                double trim = Math.max(0, withPark - left);
                carry = trim <= flexible ? new Plan(Kind.COLLECT, null, p, approach, there, step - trim,
                        String.format("intake + park, %.1fs of %.1fs%s", (withPark - trim) / 1000,
                                left / 1000, trim > 0 ? ", short dwell" : "")) : null;
                parkReason = String.format("%s + park needs %.1fs, %.1fs left",
                        p.name, (withPark - flexible) / 1000, left / 1000);
            }

            double after = Double.POSITIVE_INFINITY;
            for (FieldMap.ShotSpot spot : candidateSpots(s)) {
                after = Math.min(after, driveMs(Router.route(exit, spot.pose))
                        + shotMs(s.held + p.expected) + parkMs(spot.pose));
            }
            if (step + after <= left && (best == null || step < best.ms)) {
                best = new Plan(Kind.COLLECT, null, p, approach, there, step,
                        String.format("room for %d, %.1fs of %.1fs", p.expected,
                                (step + after) / 1000, left / 1000));
            }
        }
        if (best != null) return best;
        if (carry != null) return carry;

        Pose park = FieldMap.park(s.pose.heading());
        Router.Route there = Router.route(s.pose, park);
        return new Plan(Kind.PARK, null, null, park, there, driveMs(there),
                s.held > 0 ? "no CELL to shoot in time" : parkReason);
    }

    /**
     * Spots worth trying: only the seen-up side's when it is known; otherwise any side not
     * found down since the last shot.
     */
    private static List<FieldMap.ShotSpot> candidateSpots(Situation s) {
        List<FieldMap.ShotSpot> out = new ArrayList<>();
        for (FieldMap.ShotSpot spot : FieldMap.shotSpots()) {
            if (s.up != null ? spot.cell == s.up : !s.notUp.contains(spot.cell)) out.add(spot);
        }
        return out;
    }

    /** A side seen up or likely up beats one that merely may be, whatever the distance. */
    private static int priority(Situation s, FieldMap.ShotSpot spot) {
        return spot.cell == s.up || spot.cell == s.likely ? 1 : 0;
    }

    /** The short approach from the audience shot has too little travel for a moving turn. */
    static boolean stageLineTurn(Pose from, FieldMap.Pickup pickup) {
        return !pickup.flower && from.distance(pickup.from) <= 2 * FieldMap.robotRadius();
    }

    static double driveMs(Router.Route r) {
        return r.lengthIn / DRIVE_IN_PER_S * 1000 + DRIVE_OVERHEAD_MS;
    }

    static double parkMs(Pose from) {
        return driveMs(Router.route(from, FieldMap.park(from.heading()))) + PARK_MARGIN_MS;
    }

    /**
     * A shot that happens. The decide window is left out: it is only spent in full when the
     * CELL is down, and then there is no feed, which is far longer.
     */
    static double shotMs(int held) {
        return AIM_ALLOWANCE_MS + ShootingRoutines.FIELD_SHOOT_SETTLE_MS + FEED_ESTIMATE_MS;
    }

    /** The preload's feed time for a preload-sized load, the field feed for more. */
    static double feedMs(int held) {
        return held <= GameRules.PRELOAD_COUNT
                ? ShootingRoutines.PRELOAD_FEED_MS : ShootingRoutines.FIELD_FEED_MS;
    }

    static double pickupLegMs(FieldMap.Pickup p) {
        double distance = p.from.distance(p.to) + (p.flower ? flowerExtraReach() : 0);
        return distance / p.speedInPerS * 1000;
    }

    static double collectMs(FieldMap.Pickup p) {
        double leg = pickupLegMs(p);
        if (p.flower) return FLOWER_DEPLOY_MS + 2 * leg + dwellMs(p) + DRIVE_OVERHEAD_MS;
        return leg + dwellMs(p) + DRIVE_OVERHEAD_MS;
    }

    /** How long the intake keeps running at the end of a pickup: a flower takes longer. */
    static double dwellMs(FieldMap.Pickup p) {
        return p.flower ? ShootingRoutines.FLOWER_COLLECT_DWELL_MS
                : ShootingRoutines.FIELD_COLLECT_DWELL_MS;
    }
}

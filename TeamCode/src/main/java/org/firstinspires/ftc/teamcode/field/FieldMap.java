package org.firstinspires.ftc.teamcode.field;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * The field, as a planner sees it: where things are, not routes between them.
 *
 * <p><b>The alliance frame.</b> One map serves both alliances, because the field is
 * rotationally symmetric: blue's HIVE, LOADING ZONE and starts are red's turned 180° about the
 * field centre (manual Fig. 9-2). So every position is given from the alliance's own point of
 * view, in inches and radians:
 * <ul>
 *   <li>x = distance from the <em>back wall</em> (red: the audience wall; blue: the rear wall);
 *   <li>y = 144 − distance from the <em>alliance wall</em>, so the alliance wall is at y = 144,
 *       on the left of a robot facing +x (heading 0, away from the back wall).
 * </ul>
 * The follower's pose is set in this frame at the start ({@link Start}), so a pose from the
 * Pinpoint, a sighting turned into field coordinates, and everything here compare directly.
 * {@link #at} converts the wall distances the manual's drawings give.
 *
 * <p>Fixed geometry is from the manual's drawings, as {@code AutoPaths} measured it (field 144 in
 * square, TILES 24 in); the places to go are presets, Panels-editable, read when the planner
 * decides. <b>Check both on a real field.</b>
 */
@Configurable
public final class FieldMap {

    private FieldMap() {}

    public static final double FIELD_IN = 144;

    // --- the robot ---

    /** The plated robot, front to back including the intake, inches (measured 2026-12-11). */
    public static double ROBOT_LENGTH_IN = 15.4;
    /** The plated robot, side to side, inches (measured 2026-12-11). */
    public static double ROBOT_WIDTH_IN = 14.25;

    /** Half the robot's diagonal: the most any corner reaches from its centre, at any heading. */
    public static double robotRadius() {
        return 0.5 * Math.hypot(ROBOT_LENGTH_IN, ROBOT_WIDTH_IN);
    }

    /** The robot's footprint at {@code p}, as its axis-aligned bounding box. */
    public static Box footprint(Pose p) {
        double c = Math.abs(Math.cos(p.heading())), s = Math.abs(Math.sin(p.heading()));
        double hx = 0.5 * (ROBOT_LENGTH_IN * c + ROBOT_WIDTH_IN * s);
        double hy = 0.5 * (ROBOT_LENGTH_IN * s + ROBOT_WIDTH_IN * c);
        return new Box(p.x() - hx, p.x() + hx, p.y() - hy, p.y() + hy);
    }

    // --- fixed field elements ---

    /**
     * Our HIVE: 52–97 in from the back wall, from 47 in off the alliance wall (Fig. 11-1). Its
     * far edge is not in the drawings; the field centre line (72) is the most it can be.
     */
    public static final Box OUR_HIVE = Box.fromWalls(52, 97, 47, 72);

    /** The opposing HIVE: ours turned 180° about the field centre. */
    public static final Box THEIR_HIVE = OUR_HIVE.rotated180();

    /**
     * The LOADING ZONE: 96–120 in from the back wall, 11 in out from the alliance wall
     * (Fig. 9-2, 9-3).
     */
    public static final Box LOADING_ZONE = Box.fromWalls(96, 120, 0, 11);

    /**
     * Fixed obstacles. The adjustable flower is read separately by Router.
     * Routes go around the HIVEs because a turning robot cannot pass underneath.
     */
    public static final List<Box> KEEP_OUT =
            Collections.unmodifiableList(Arrays.asList(OUR_HIVE, THEIR_HIVE));

    /** Clearance kept beyond {@link #robotRadius()} from keep-outs and walls, inches. */
    public static double CLEARANCE_IN = 2;

    // --- presets: where to start, shoot, collect and park ---

    /** Where a match can start, each with the robot squarely against the wall behind it. */
    public enum Start {
        /**
         * Fig. 11-1: back against the back wall, centred on the third TILE from the alliance
         * wall (60 in), facing the HIVE. The camera sees the near CELL from here.
         */
        AUDIENCE,
        /**
         * The far corner by our LOADING ZONE: front (shooter) against the far wall, side
         * {@link #SCORING_START_GAP_IN} off the alliance wall, back to the field. The camera
         * sees no CELL from here.
         */
        SCORING;

        public Pose pose() {
            double half = ROBOT_LENGTH_IN / 2;
            return this == AUDIENCE
                    ? at(half, AUDIENCE_START_FROM_ALLIANCE_WALL_IN, 0)
                    : at(FIELD_IN - half, ROBOT_WIDTH_IN / 2 + SCORING_START_GAP_IN, 0);
        }
    }

    /** {@link Start#AUDIENCE}: robot centre from the alliance wall, inches. */
    public static double AUDIENCE_START_FROM_ALLIANCE_WALL_IN = 60;
    /** {@link Start#SCORING}: gap between the robot's side and the alliance wall, inches. */
    public static double SCORING_START_GAP_IN = 0;

    /**
     * A place to shoot from: facing {@code cell}'s side of our HIVE, with it in the camera's
     * view. The shot itself ranges on vision from there.
     */
    public static final class ShotSpot {
        public final String name;
        public final Cell.Side cell;
        public final Pose pose;

        ShotSpot(String name, Cell.Side cell, Pose pose) {
            this.name = name;
            this.cell = cell;
            this.pose = pose;
        }

        @Override
        public String toString() {
            return name;
        }
    }

    /**
     * Shooting at the audience CELL: on the HIVE's centre line, just off the back wall, facing
     * it — the start, moved out a little for a robot coming back to it.
     */
    public static double AUDIENCE_SPOT_FROM_BACK_WALL_IN = 12;
    /**
     * Shooting at the far CELL: past the HIVE's far end, facing back at it. 124, as
     * {@code AutoPaths.PRELOAD_AND_FIELD_SHOOT_BACK_WALL_IN}: from 120 the shot hit the lip.
     */
    public static double FAR_SPOT_FROM_BACK_WALL_IN = 124;
    /** Both spots: in line with the HIVE, inches from the alliance wall. */
    public static double SPOT_FROM_ALLIANCE_WALL_IN = 60;

    public static List<ShotSpot> shotSpots() {
        return Arrays.asList(
                new ShotSpot("audience spot", Cell.Side.AUDIENCE,
                        at(AUDIENCE_SPOT_FROM_BACK_WALL_IN, SPOT_FROM_ALLIANCE_WALL_IN, 0)),
                new ShotSpot("far spot", Cell.Side.FAR,
                        at(FAR_SPOT_FROM_BACK_WALL_IN, SPOT_FROM_ALLIANCE_WALL_IN, Math.PI)));
    }

    /**
     * The physical {@link Cell} facing {@code spotSide} in {@code alliance}'s rotated field frame.
     * The alliance frame turns 180° for blue, so blue's back wall is the arena's far wall: red's
     * back-wall spot ({@link Cell.Side#AUDIENCE}) faces {@link Cell#RED_AUDIENCE}, while blue's
     * faces {@link Cell#BLUE_FAR}, and vice versa.
     */
    public static Cell cellForSpot(Alliance alliance, Cell.Side spotSide) {
        Cell.Side physical = alliance == Alliance.BLUE
                ? (spotSide == Cell.Side.AUDIENCE ? Cell.Side.FAR : Cell.Side.AUDIENCE)
                : spotSide;
        return Cell.of(alliance, physical);
    }

    /** Inverse of {@link #cellForSpot}: which alliance-frame spot side faces {@code cell}. */
    public static Cell.Side spotSideOf(Cell cell) {
        if (cell == null) return null;
        return cell.alliance == Alliance.BLUE
                ? (cell.side == Cell.Side.AUDIENCE ? Cell.Side.FAR : Cell.Side.AUDIENCE)
                : cell.side;
    }

    /**
     * A place where pieces lie at the start: drive to {@code from}, then slowly along a
     * straight line to {@code to} with the intake running, heading held at {@code from}'s.
     */
    public static final class Pickup {
        public final String name;
        public final Pose from, to;
        public final double speedInPerS;
        /** How many the robot should come away with; the planner cannot count them. */
        public final int expected;
        /** Collect with the ramp down, for a flower ({@code Intake.setFlower}). */
        public final boolean flower;

        /** Finish turning here before sliding squarely into the back-wall lane. */
        public Pose approach() {
            if (flower) return from;
            return new Pose(Math.max(from.x(), robotRadius() + CLEARANCE_IN), from.y(), from.heading());
        }

        Pickup(String name, Pose from, Pose to, double speedInPerS, int expected, boolean flower) {
            this.name = name;
            this.from = from;
            this.to = to;
            this.speedInPerS = speedInPerS;
            this.expected = expected;
            this.flower = flower;
        }

        @Override
        public String toString() {
            return name;
        }
    }

    // Join the lane beyond the audience CELL spill, then drive intake-first with the roller down.
    // Pollen centres are x = 2.71. At x = 8.0 the 9.1 in roller reaches the balls
    // and the measured chassis has 0.875 in of side clearance. Verify on the field.
    public static double LINE_FROM_BACK_WALL_IN = 8.0;
    public static double LINE_START_FROM_ALLIANCE_WALL_IN = 32;
    public static double LINE_END_FROM_BACK_WALL_IN = 8.0;
    // Allow for coasting and the crossbar swinging outward as the roller lifts.
    public static double LINE_END_FROM_ALLIANCE_WALL_IN = 12.3;
    public static double LINE_SPEED_IN_PER_S = 13;
    public static int LINE_EXPECTED = 4;

    // Approach square, ramp first. These reference poses are 18.35 in off the wall.
    // PlannedRoutine brakes before them and creeps up to Planner.FLOWER_EXTRA_REACH_IN
    // beyond them to knock the bottom Pollen out of the stack.
    public static double FLOWER_FROM_BACK_WALL_IN = 121;
    public static double FLOWER_FROM_ALLIANCE_WALL_IN = 48.6;
    public static double FLOWER_PICKUP_BACK_WALL_IN = 125.65;
    public static double FLOWER_PICKUP_ALLIANCE_WALL_IN = 48.6;
    public static double FLOWER_SPEED_IN_PER_S = 6;
    /**
     * How many pollen a flower holds: 4, every flower (the team's count). It was a guess of 3,
     * and that made the far flower look cheaper than the 4 along the back wall — a 3-pollen feed
     * is budgeted shorter than a 4-pollen one — so the planner drove across the field for it.
     */
    public static int FLOWER_EXPECTED = 4;

    // Alliance-wall flower, measured from Field CAD Layer B.
    public static double NEAR_FLOWER_BACK_WALL_IN = 48.6;

    public static Box nearFlower() {
        return Box.fromWalls(NEAR_FLOWER_BACK_WALL_IN - 3.04, NEAR_FLOWER_BACK_WALL_IN + 3.04,
                0, 6.47);
    }

    // Leave room for coasting before the deployed ramp reaches the base.
    public static double NEAR_FLOWER_PICKUP_ALLIANCE_WALL_IN = 18.35;
    public static double NEAR_FLOWER_FROM_ALLIANCE_WALL_IN = 25;
    public static double NEAR_FLOWER_SPEED_IN_PER_S = 6;

    public static List<Pickup> pickups() {
        double h = Math.PI / 2;    // facing the alliance wall
        return Arrays.asList(
                new Pickup("back-wall line",
                        at(LINE_FROM_BACK_WALL_IN, LINE_START_FROM_ALLIANCE_WALL_IN, h),
                        at(LINE_END_FROM_BACK_WALL_IN, LINE_END_FROM_ALLIANCE_WALL_IN, h),
                        LINE_SPEED_IN_PER_S, LINE_EXPECTED, false),
                new Pickup("near flower",
                        at(NEAR_FLOWER_BACK_WALL_IN, NEAR_FLOWER_FROM_ALLIANCE_WALL_IN, h),
                        at(NEAR_FLOWER_BACK_WALL_IN, NEAR_FLOWER_PICKUP_ALLIANCE_WALL_IN, h),
                        NEAR_FLOWER_SPEED_IN_PER_S, FLOWER_EXPECTED, true),
                new Pickup("far flower",
                        at(FLOWER_FROM_BACK_WALL_IN, FLOWER_FROM_ALLIANCE_WALL_IN, 0),
                        at(FLOWER_PICKUP_BACK_WALL_IN, FLOWER_PICKUP_ALLIANCE_WALL_IN, 0),
                        FLOWER_SPEED_IN_PER_S, FLOWER_EXPECTED, true));
    }

    /**
     * Where to park: the middle of the LOADING ZONE along the wall, the robot's side
     * {@code PARK_GAP_IN} off the alliance wall, square to it. With the plated robot that puts
     * 11 − 2 = 9 in of it over the zone.
     */
    public static double PARK_GAP_IN = 2;

    /** The park pose, at {@code heading} squared to the nearer of 0 and π. */
    public static Pose park(double heading) {
        double square = Math.cos(heading) >= 0 ? 0 : Math.PI;
        return at(LOADING_ZONE.xMin + LOADING_ZONE.width() / 2,
                PARK_GAP_IN + ROBOT_WIDTH_IN / 2, square);
    }

    /** The pose {@code fromBackWallIn} from the back wall and {@code fromAllianceWallIn} from
     *  the alliance wall, at {@code heading}. */
    public static Pose at(double fromBackWallIn, double fromAllianceWallIn, double heading) {
        return new Pose(fromBackWallIn, FIELD_IN - fromAllianceWallIn, heading);
    }

    /** Whether the robot at {@code p} (any heading) is inside the walls with the clearance. */
    public static boolean inField(Pose p) {
        double r = robotRadius();
        return p.x() >= r && p.x() <= FIELD_IN - r && p.y() >= r && p.y() <= FIELD_IN - r;
    }

    /**
     * The same field for the mirror camera's tracker and ball map ({@code Mirror.setFieldMap}):
     * the walls and both HIVES, in this alliance frame, which is the planner's pose frame.
     */
    public static org.firstinspires.ftc.teamcode.vision.FieldMap mirrorFieldMap() {
        org.firstinspires.ftc.teamcode.vision.FieldMap map =
                new org.firstinspires.ftc.teamcode.vision.FieldMap(0, 0, FIELD_IN, FIELD_IN);
        for (Box b : KEEP_OUT) map = map.withStructure(b.xMin, b.yMin, b.xMax, b.yMax);
        return map;
    }

    /**
     * Whether a floor ball at (x, y) could be collected: on the field, and not on or under a
     * HIVE or the alliance-wall flower's base.
     */
    public static boolean ballReachable(double x, double y) {
        if (!(x > 0 && x < FIELD_IN && y > 0 && y < FIELD_IN)) return false;   // NaN too
        for (Box b : KEEP_OUT) if (b.contains(x, y)) return false;
        return !nearFlower().contains(x, y);
    }

    /** Whether the robot's footprint at {@code p} overlaps a HIVE or the alliance-wall flower. */
    public static boolean hitsObstacle(Pose p) {
        Box f = footprint(p);
        for (Box b : KEEP_OUT) if (f.overlaps(b)) return true;
        return f.overlaps(nearFlower());
    }

    /** An axis-aligned box in the alliance frame. */
    public static final class Box {
        public final double xMin, xMax, yMin, yMax;

        public Box(double xMin, double xMax, double yMin, double yMax) {
            this.xMin = xMin;
            this.xMax = xMax;
            this.yMin = yMin;
            this.yMax = yMax;
        }

        /** From wall distances: back wall {@code backMin}–{@code backMax}, alliance wall
         *  {@code allianceMin}–{@code allianceMax}. */
        public static Box fromWalls(double backMin, double backMax,
                                    double allianceMin, double allianceMax) {
            return new Box(backMin, backMax, FIELD_IN - allianceMax, FIELD_IN - allianceMin);
        }

        public double width() {
            return xMax - xMin;
        }

        public Box grown(double by) {
            return new Box(xMin - by, xMax + by, yMin - by, yMax + by);
        }

        public Box rotated180() {
            return new Box(FIELD_IN - xMax, FIELD_IN - xMin, FIELD_IN - yMax, FIELD_IN - yMin);
        }

        public boolean overlaps(Box o) {
            return xMin < o.xMax && o.xMin < xMax && yMin < o.yMax && o.yMin < yMax;
        }

        public boolean contains(double x, double y) {
            return x > xMin && x < xMax && y > yMin && y < yMax;
        }

        /** Whether the segment from (ax, ay) to (bx, by) passes through the box's inside. */
        public boolean crosses(double ax, double ay, double bx, double by) {
            // Liang–Barsky clip: the segment's parameter range inside each slab.
            double t0 = 0, t1 = 1, dx = bx - ax, dy = by - ay;
            double[] p = {-dx, dx, -dy, dy};
            double[] q = {ax - xMin, xMax - ax, ay - yMin, yMax - ay};
            for (int i = 0; i < 4; i++) {
                if (Math.abs(p[i]) < 1e-12) {
                    if (q[i] <= 0) return false;        // parallel and outside (or on the edge)
                } else {
                    double t = q[i] / p[i];
                    if (p[i] < 0) t0 = Math.max(t0, t);
                    else t1 = Math.min(t1, t);
                }
            }
            return t1 - t0 > 1e-9;
        }
    }
}

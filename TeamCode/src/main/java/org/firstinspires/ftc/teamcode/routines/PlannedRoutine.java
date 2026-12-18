package org.firstinspires.ftc.teamcode.routines;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.utils.Angle;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.FieldMap;
import org.firstinspires.ftc.teamcode.field.GameRules;
import org.firstinspires.ftc.teamcode.field.Router;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.util.Timeouts;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Consumer;

/**
 * Carries out {@link Planner}'s decisions: one command that asks the planner what to do, runs
 * that step to its end, updates what it knows, and asks again, until it has parked.
 *
 * <p>Each step's path is built when the step is decided, from {@link Router}'s legs — a handful
 * of straight lines, so building one costs far less than a loop period. This is the one
 * exception to rule 6 (paths at init): paths are built at <em>decision points</em>, never per
 * loop.
 *
 * <p>What it knows between steps:
 * <ul>
 *   <li><b>The up CELL</b>: read from vision every cycle; whenever one is seen it is believed
 *       until the next shot, which may tip the HIVE.
 *   <li><b>What it holds</b>: the preload, plus each pickup's expected count, zero after a
 *       shot. Nothing on the robot counts pieces yet.
 * </ul>
 * Declares every mechanism as a requirement, so in TeleOp scheduling it would suspend driver
 * control, as any routine should.
 */
@Configurable
public final class PlannedRoutine {

    /**
     * A drive's timeout, as a multiple of its estimated time, plus {@link #DRIVE_SLACK_MS}.
     * Generous: a drive cut short is replanned from wherever it stopped.
     */
    public static double DRIVE_TIMEOUT_FACTOR = 1.5;
    public static double DRIVE_SLACK_MS = 1000;

    /** Limit sideways momentum before the roller enters the tape lane. */
    private static final double LINE_STRAFE_IN_PER_S = 8;

    /** Stop the back-wall sweep on first entry, without settling against the corner. */
    public static double LINE_STOP_TOLERANCE_IN = 0.65;

    /** Release the drive before the deployed lip reaches the flower base. */
    public static double FLOWER_STOP_TOLERANCE_IN = 0.25;

    /** Where along a drive the robot may start turning (fraction of its length): not at a wall. */
    public static double TURN_FROM = 0.15;
    /** ...and by when the turn is done, so it arrives already facing the goal. */
    public static double TURN_TO = 0.8;

    /** No more decisions than this, in case a step keeps ending without progress. */
    public static int MAX_STEPS = 12;

    private final Robot r;
    private final Alliance alliance;
    private final double deadlineMs;
    private final Consumer<Boolean> onDecided;
    private final Planner.Situation situation = new Planner.Situation();

    private long startNanos;
    private Planner.Plan plan;
    private Command step;
    private int steps;
    private boolean finished;
    /** Set by the shot's decision, read when the shot step ends. */
    private Boolean shot;
    private boolean missedPickup;
    private boolean retreatBlocked;
    private String pickupResult = "";

    private PlannedRoutine(Robot r, Alliance alliance, double deadlineMs,
                           Consumer<Boolean> onDecided) {
        this.r = r;
        this.alliance = alliance;
        this.deadlineMs = deadlineMs;
        this.onDecided = onDecided;
    }

    /**
     * The planner's routine for {@code alliance}, which must be done by {@code deadlineMs} after
     * it starts. The follower's pose must already be in the field's alliance frame
     * ({@link FieldMap.Start#pose()}).
     *
     * @param onDecided told at each shot whether it will shoot, as the fixed autos do
     * @param onPlan    told each decision, for the status line
     */
    public static Command build(Robot r, Alliance alliance, double deadlineMs,
                                Consumer<Boolean> onDecided, Consumer<String> onPlan) {
        PlannedRoutine p = new PlannedRoutine(r, alliance, deadlineMs, onDecided);
        return Command.build()
                .setStart(() -> {
                    p.startNanos = System.nanoTime();
                    p.situation.start = r.drive.pose();
                    p.next(onPlan);
                })
                .setExecute(() -> p.execute(onPlan))
                .setDone(() -> p.finished)
                .setEnd(end -> {
                    if (p.step != null) p.step.end(end);
                })
                .requiring(r.drive, r.intake, r.transfer, r.outtake, r.outGate);
    }

    private void execute(Consumer<String> onPlan) {
        see();
        if (finished) return;
        if (!step.done()) {
            step.execute();
            return;
        }
        step.end(EndCondition.NATURALLY);
        if (retreatBlocked) {
            // A turn toward park could drag the lowered ramp through the flower.
            onPlan.accept(pickupResult.trim());
            finished = true;
            return;
        }
        learn();
        if (plan.kind == Planner.Kind.PARK || ++steps >= MAX_STEPS) {
            finished = true;
            return;
        }
        next(onPlan);
    }

    /** Updates the situation with how the step just finished went. */
    private void learn() {
        switch (plan.kind) {
            case SHOOT:
                if (Boolean.TRUE.equals(shot)) {
                    situation.held = 0;
                    situation.up = null;                    // the shot may have tipped it
                    situation.likely = plan.spot.cell == Cell.Side.AUDIENCE
                            ? Cell.Side.FAR : Cell.Side.AUDIENCE;
                    situation.notUp.clear();
                } else {
                    situation.notUp.add(plan.spot.cell);
                    if (situation.up == plan.spot.cell) situation.up = null;
                }
                shot = null;
                break;
            case COLLECT:
                if (missedPickup) {
                    situation.pickups.clear(); // park without crediting a missed pickup
                    break;
                }
                situation.held = Math.min(GameRules.MAX_POSSESSION,
                        situation.held + plan.pickup.expected);
                situation.pickups.remove(plan.pickup);
                break;
            default:
                break;
        }
    }

    /** Believes whichever CELL vision sees up, until the next shot. */
    private void see() {
        Cell seen = r.vision.upCell(alliance);
        if (seen != null) situation.up = seen.side;
    }

    private void next(Consumer<String> onPlan) {
        see();
        situation.pose = r.drive.pose();
        situation.elapsedMs = (System.nanoTime() - startNanos) / 1e6;
        situation.deadlineMs = deadlineMs;
        plan = Planner.decide(situation);
        onPlan.accept(String.format("%.1fs: %s", situation.elapsedMs / 1000, plan) + pickupResult);
        step = commandFor(plan);
        step.start();
    }

    private Command commandFor(Planner.Plan p) {
        if (p.kind == Planner.Kind.COLLECT && !p.pickup.flower) {
            double budget = Planner.driveMs(p.route) + Planner.LINE_ALIGN_MS;
            return linePickup(r, p.route, p.pickup,
                    budget * DRIVE_TIMEOUT_FACTOR + DRIVE_SLACK_MS,
                    result -> pickupResult = "\n" + result, () -> missedPickup = true);
        }
        Command drive = Timeouts.limit(r.drive.follow(path(p.route)),
                Planner.driveMs(p.route) * DRIVE_TIMEOUT_FACTOR + DRIVE_SLACK_MS);
        switch (p.kind) {
            case SHOOT:
                return Groups.sequential(drive,
                        ShootingRoutines.shootIfUp(r, alliance, Cell.of(alliance, p.spot.cell),
                                ShootingRoutines.FIELD_SHOOT_SETTLE_MS,
                                Planner.feedMs(situation.held), will -> {
                                    shot = will;
                                    onDecided.accept(will);
                                }));
            case COLLECT:
                FieldMap.Pickup pickup = p.pickup;
                Command collect = collect(r, pickup, result -> pickupResult = "\n" + result,
                        () -> missedPickup = true, () -> retreatBlocked = true);
                return Groups.sequential(drive, Commands.conditional(
                        () -> aligned(r.drive.pose(), pickup.from), collect,
                        Commands.instant(() -> {
                            missedPickup = true;
                            pickupResult = "\n" + pickup.name + ": alignment missed, skipping pickup";
                        })));
            default:
                return drive;
        }
    }

    static Command linePickup(Robot r, Router.Route route, FieldMap.Pickup pickup, double timeoutMs,
                                Consumer<String> report, Runnable onMiss) {
        Pose from = route.points.get(0);
        // Finish the turn outside the swept corner radius. Only a square robot
        // may make the short, speed-limited strafe into roller range.
        Pose lane = pickup.from;
        Pose stage = route.points.get(route.points.size() - 1);
        Command turn = Planner.stageLineTurn(from, pickup)
                ? lineApproach(r, from, stage) : r.drive.follow(path(route));
        Command entry = Groups.deadline(Commands.waitUntil(() -> aligned(r.drive.pose(), stage)), turn);
        if (stage.distance(lane) > 0.01) {
            Path slide = Paths.line(stage, lane).constant(lane)
                    .with(Constants.foresightConfig.maxVelocityConstraint.at(LINE_STRAFE_IN_PER_S));
            // Limit pushing against a wall if the localizer overstates clearance.
            double slideMs = 1000 * stage.distance(lane) / LINE_STRAFE_IN_PER_S;
            entry = Groups.sequential(entry, Timeouts.limit(
                    r.drive.followUntilNear(slide, lane, 0, end -> {}), 2 * slideMs));
        }
        // Hand off on the first usable pose even if Foresight is still correcting.
        entry = Groups.race(Commands.waitUntil(() -> aligned(r.drive.pose(), lane)), entry);
        return Groups.sequential(
                Timeouts.limit(entry, timeoutMs),
                Commands.conditional(() -> aligned(r.drive.pose(), pickup.from),
                        collect(r, pickup, report, onMiss, () -> {}),
                        Commands.instant(() -> {
                            onMiss.run();
                            Pose pose = r.drive.pose();
                            report.accept(String.format("Back-wall line: alignment missed, skipping pickup"
                                            + " (dx %+.2f in, dy %+.2f in, heading %+.1f deg)",
                                    pose.x() - pickup.from.x(), pose.y() - pickup.from.y(),
                                    Math.toDegrees(Angle.normalizeSigned(pose.heading() - pickup.from.heading()))));
                        })));
    }

    /** Hold the shot heading until clear, turn in place, then strafe square to the lane. */
    static Command lineApproach(Robot r, Pose from, Pose lane) {
        double turnX = Math.max(lane.x(), FieldMap.robotRadius() + FieldMap.CLEARANCE_IN + 3);
        Pose turn = new Pose(turnX, lane.y(), lane.heading());
        return Groups.sequential(r.drive.hold(turn.withHeading(from.heading())),
                r.drive.hold(turn), r.drive.hold(lane));
    }

    private static boolean aligned(Pose pose, Pose lane) {
        return pose.distance(lane) <= 1.5
                && Math.abs(Angle.normalizeSigned(pose.heading() - lane.heading())) <= Math.toRadians(5);
    }

    /** Run the pickup leg and keep the intake running through the dwell. */
    static Command collect(Robot r, FieldMap.Pickup pickup, Consumer<String> report) {
        return collect(r, pickup, report, () -> {}, () -> {});
    }

    private static Command collect(Robot r, FieldMap.Pickup pickup, Consumer<String> report,
                                   Runnable onMiss, Runnable onBlocked) {
        Path along = Paths.line(pickup.from, pickup.to).constant(pickup.from)
                .with(Constants.foresightConfig.maxVelocityConstraint.at(pickup.speedInPerS));
        double tolerance = pickup.flower ? FLOWER_STOP_TOLERANCE_IN : LINE_STOP_TOLERANCE_IN;
        Command sweep = r.drive.followUntilNear(along, pickup.to, tolerance, end -> {
            double error = r.drive.pose().distance(pickup.to);
            String reason = end != EndCondition.NATURALLY ? "timeout"
                    : error <= tolerance ? "in range" : "follower ended";
            if (error > tolerance) onMiss.run();
            report.accept(String.format("%s: %s, %.1f in left", pickup.name, reason, error));
        });
        // Bound each flower leg separately. Never spend the dwell and retreat budget pushing in.
        double timeout = pickup.flower
                ? pickup.from.distance(pickup.to) / pickup.speedInPerS * 1000 + Planner.DRIVE_OVERHEAD_MS
                : Planner.collectMs(pickup) * DRIVE_TIMEOUT_FACTOR + DRIVE_SLACK_MS;
        Command intake = Groups.deadline(
                Groups.sequential(Timeouts.limit(sweep, timeout), Commands.waitMs(Planner.dwellMs(pickup))),
                r.intake.collect());
        if (!pickup.flower) return Groups.sequential(r.intake.rampUp(), r.intake.setForPollen(),
                intake, r.intake.setWall());

        // The lip swings farther out as it folds. Pull straight clear before lifting or turning.
        Path out = Paths.line(pickup.to, pickup.from).constant(pickup.from)
                .with(Constants.foresightConfig.maxVelocityConstraint.at(pickup.speedInPerS));
        return Groups.sequential(r.intake.setFlower(), Commands.waitMs(Planner.FLOWER_DEPLOY_MS),
                intake, Timeouts.limit(r.drive.followUntilNear(out, pickup.from, 1, end -> {}), timeout),
                Commands.conditional(() -> aligned(r.drive.pose(), pickup.from),
                        r.intake.setWall(), Commands.instant(() -> {
                            report.accept(pickup.name + ": retreat blocked, stopping with ramp down");
                            onBlocked.run();
                        })));
    }

    /**
     * One path along the route's legs. Never turns near a wall: if the start or goal is too
     * close to one for the robot to turn there (its corners reach {@link FieldMap#robotRadius()}),
     * the first leg backs straight out to where it can and the last arrives straight. Between,
     * the heading turns from the start's to the goal's over {@link #TURN_FROM}–{@link #TURN_TO}
     * of the length, so the robot arrives facing where it needs to.
     */
    static Path path(Router.Route route) {
        List<Pose> pts = new ArrayList<>(route.points);
        Pose from = pts.get(0), to = pts.get(pts.size() - 1);
        Pose out = inside(from), in = inside(to);
        if (out.distance(from) > 0.5) pts.add(1, out);
        if (in.distance(to) > 0.5) pts.add(pts.size() - 1, in);

        double total = 0;
        double[] at = new double[pts.size()];
        for (int i = 1; i < pts.size(); i++) at[i] = total += pts.get(i).distance(pts.get(i - 1));
        // The turn happens between these distances along the route, clear of both walls.
        double turnFrom = Math.max(TURN_FROM * total, out.distance(from) > 0.5 ? at[1] : 0);
        double turnTo = Math.min(TURN_TO * total,
                in.distance(to) > 0.5 ? at[pts.size() - 2] : total);
        if (turnTo < turnFrom) turnTo = turnFrom;
        double turn = Angle.normalizeSigned(to.heading() - from.heading());

        List<Path> legs = new ArrayList<>();
        for (int i = 1; i < pts.size(); i++) {
            double h0 = from.heading() + turn * fraction(at[i - 1], turnFrom, turnTo);
            double h1 = from.heading() + turn * fraction(at[i], turnFrom, turnTo);
            if (pts.get(i).distance(pts.get(i - 1)) < 1e-6) continue;
            legs.add(Paths.line(pts.get(i - 1), pts.get(i)).heading(Interpolator.linear(h0, h1)));
        }
        if (legs.isEmpty()) {
            // Already there: a zero-length path cannot be followed, so a tiny one holds it.
            Pose nudge = new Pose(to.x() + 0.01, to.y(), to.heading());
            legs.add(Paths.line(to, nudge).constant(to));
        }
        return legs.size() == 1 ? legs.get(0) : Paths.path(legs.toArray(new Path[0]));
    }

    private static double fraction(double d, double from, double to) {
        if (to - from < 1e-9) return d >= to ? 1 : 0;
        return Math.max(0, Math.min(1, (d - from) / (to - from)));
    }

    /** {@code p} moved straight in from any wall it is too close to turn at. */
    private static Pose inside(Pose p) {
        double m = FieldMap.robotRadius() + 0.5;
        double x = Math.max(m, Math.min(FieldMap.FIELD_IN - m, p.x()));
        double y = Math.max(m, Math.min(FieldMap.FIELD_IN - m, p.y()));
        return new Pose(x, y, p.heading());
    }
}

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
import org.firstinspires.ftc.teamcode.subsystems.Mirror;
import org.firstinspires.ftc.teamcode.util.Timeouts;
import org.firstinspires.ftc.teamcode.vision.BallMap;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.function.BooleanSupplier;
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
 *   <li><b>What it holds</b>: the preload, plus each pickup's expected count and each floor
 *       ball the chase saw collected, zero after a shot — raised, at each decision, to what the
 *       intake's encoder counts ({@link #fuseHeld}), never lowered by it. Pickups end their
 *       dwell, and a line sweep its drive, once the intake reads full.
 *   <li><b>Floor balls</b>: the mirror camera's mapped collectible balls, at each decision,
 *       while the pose and the camera are good. A ball whose chase came back empty is skipped
 *       until a ball is collected, so an unreachable one cannot be chosen over and over.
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

    /** The turn before the back-wall line is done once this close to its stage pose. */
    public static double STAGE_TOLERANCE_IN = 3;
    public static double STAGE_HEADING_DEG = 5;

    /** The strafe into the lane ends this close to it; the sweep corrects what is left. */
    public static double LINE_SLIDE_TOLERANCE_IN = 0.75;
    /** Strafe power into the lane: above what the chassis needs to start strafing. */
    public static double LINE_SLIDE_POWER = 0.35;
    /** The strafe gives up after this long: against the wall, the lane is as close as it gets. */
    public static double LINE_SLIDE_TIMEOUT_MS = 1200;
    /** Forward power along the line while collecting. <b>Tune on the robot</b> for the intake. */
    public static double LINE_SWEEP_POWER = 0.3;
    /** While sweeping: power per inch off the lane line, and its cap. */
    public static double LINE_CROSS_KP = 0.08;
    public static double LINE_CROSS_MAX = 0.2;
    /** While on direct power: turn power per radian of heading error, and its cap. */
    public static double LINE_HEADING_KP = 1.0;
    public static double LINE_TURN_MAX = 0.3;

    /** The sweep ends once it has gained less than this... */
    public static double LINE_STALL_IN = 0.3;
    /** ...in this long, ms: blocked, at the end of the lane or against something on it. */
    public static double LINE_STALL_MS = 400;

    /** {@link #reach}: close enough to move on. */
    public static double REACH_TOLERANCE_IN = 2;
    public static double REACH_HEADING_DEG = 4;
    public static double REACH_TIMEOUT_MS = 1500;

    /** Park is done this close to the park pose. */
    public static double PARK_TOLERANCE_IN = 2;

    /** The back-wall line is skipped only if the robot faces this far off it, degrees. */
    public static double LINE_HEADING_GATE_DEG = 20;

    /** Stop the back-wall sweep on first entry, without settling against the corner. */
    public static double LINE_STOP_TOLERANCE_IN = 0.65;

    /** Planner only. Lift the lip just above the low flower plate to reach the bottom ball. */
    public static double FLOWER_RAMP_POSITION = 0.02;

    /** Direct power for starting and backing away, easing off near the flower base. */
    public static double FLOWER_DRIVE_POWER = 0.22;
    public static double FLOWER_CREEP_POWER = 0.16;

    /** One bounded adjustment at the flower staging pose, with the ramp still up. */
    public static double FLOWER_ALIGN_MS = 700;
    public static double FLOWER_STRAFE_POWER = 0.26;

    /** Allow for braking travel before checking the final reach of the deployed lip. */
    public static double FLOWER_BRAKE_IN = 0.68;
    public static double FLOWER_BRAKE_MS = 200;
    public static double FLOWER_STOP_TOLERANCE_IN = 0.05;

    /** Where along a drive the robot may start turning (fraction of its length): not at a wall. */
    public static double TURN_FROM = 0.15;
    /** ...and by when the turn is done, so it arrives already facing the goal. */
    public static double TURN_TO = 0.8;

    /** No more decisions than this, in case a step keeps ending without progress. */
    public static int MAX_STEPS = 16;

    /** A floor ball farther than a direct chase: the path stops this far short of it, inches. */
    public static double BALL_APPROACH_IN = 20;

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
    /** Floor balls the last {@link Planner.Kind#COLLECT_BALL} step collected. */
    private int ballCollected;
    /** Ball IDs whose chase came back empty, left out until a ball is collected. */
    private final Set<Integer> skippedBalls = new HashSet<>();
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
            case COLLECT_BALL:
                if (ballCollected > 0) {
                    situation.held = Math.min(GameRules.MAX_POSSESSION,
                            situation.held + ballCollected);
                    skippedBalls.clear();
                } else {
                    skippedBalls.add(plan.ball.id);
                }
                break;
            default:
                break;
        }
    }

    /**
     * The held count to plan with: the bookkept one, raised to what the intake's encoder
     * counts. Only raised — the encoder starts at 0 with the preload aboard, and a missed dip
     * would undercount — and never past the possession limit. Erring high is the safe side: the
     * planner then shoots early rather than collecting a fifth piece.
     */
    static int fuseHeld(int bookkept, int sensed) {
        return Math.min(GameRules.MAX_POSSESSION, Math.max(bookkept, sensed));
    }

    /** Believes whichever CELL vision sees up, mapped into the alliance frame, until the next shot. */
    private void see() {
        Cell seen = r.vision.upCell(alliance);
        if (seen != null) situation.up = FieldMap.spotSideOf(seen);
    }

    /** The mirror's collectible balls, when the pose and the camera can be trusted. */
    private void mapBalls() {
        situation.balls.clear();
        if (!Constants.LOCALIZER_INSTALLED || r.drive.localizationLost()
                || r.mirror.status() != Mirror.Status.TRACKING) return;
        List<BallMap.Piece> pieces = r.mirror.balls();
        for (BallMap.Piece p : pieces) {
            if (skippedBalls.contains(p.id) || !BallMap.isCollectible(p, alliance, pieces)) continue;
            situation.balls.add(new Planner.FloorBall(p.id, p.type, p.x(), p.y()));
        }
    }

    private void next(Consumer<String> onPlan) {
        missedPickup = false;
        ballCollected = 0;
        see();
        mapBalls();
        situation.held = fuseHeld(situation.held, r.intake.sensedHeld());
        situation.pose = r.drive.pose();
        situation.elapsedMs = (System.nanoTime() - startNanos) / 1e6;
        situation.deadlineMs = deadlineMs;
        plan = Planner.decide(situation);
        onPlan.accept(String.format("%.1fs: %s", situation.elapsedMs / 1000, plan) + pickupResult);
        step = plan.kind == Planner.Kind.PARK ? commandFor(plan) : leaveForPark(commandFor(plan));
        step.start();
    }

    /**
     * {@code step}, cut short once only the time to park from its goal is left (plus
     * {@code Planner.PARK_MARGIN_MS}, inside {@code parkMs}). The planner budgets an expected
     * feed, not the worst case, so a slow shot or pickup must never cost the park.
     */
    private Command leaveForPark(Command step) {
        Pose end = plan.kind == Planner.Kind.COLLECT && !plan.pickup.flower
                ? plan.pickup.to : plan.goal;
        double parkMs = Planner.parkMs(end);          // once, at the decision: never per loop
        return Groups.race(step, Commands.waitUntil(() -> {
            boolean go = deadlineMs - (System.nanoTime() - startNanos) / 1e6 <= parkMs;
            if (go) pickupResult = "\n" + plan.kind + " cut short: time to park";
            return go;
        }));
    }

    private Command commandFor(Planner.Plan p) {
        if (p.kind == Planner.Kind.COLLECT_BALL) return ballPickup(p);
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
                        Commands.instant(() -> ShootingRoutines.lastFeed = ""),
                        ShootingRoutines.shootIfUp(r, alliance,
                                FieldMap.cellForSpot(alliance, p.spot.cell),
                                ShootingRoutines.FIELD_SHOOT_SETTLE_MS,
                                Planner.feedMs(situation.held), will -> {
                                    shot = will;
                                    onDecided.accept(will);
                                }),
                        Commands.instant(() -> {
                            if (!ShootingRoutines.lastFeed.isEmpty())
                                pickupResult = "\nshot: " + ShootingRoutines.lastFeed;
                        }));
            case COLLECT:
                // Use the actual clock at the flower. Keep the full dwell when we arrive early.
                double retreatMs = Planner.pickupLegMs(p.pickup) + Planner.DRIVE_OVERHEAD_MS;
                double retreatAt = deadlineMs - Planner.parkMs(p.pickup.from) - retreatMs;
                return Groups.sequential(drive, flowerPickup(r, p.pickup,
                        () -> (System.nanoTime() - startNanos) / 1e6 >= retreatAt,
                        result -> pickupResult = "\n" + result,
                        () -> missedPickup = true, () -> retreatBlocked = true));
            default:
                // Parked once in the zone and close: holding for the last inch made the robot
                // twitch at the end. The routine then stops the drive (AutoBase).
                return Timeouts.limit(r.drive.followUntilNear(path(p.route), p.goal,
                        PARK_TOLERANCE_IN, end -> {}),
                        Planner.driveMs(p.route) * DRIVE_TIMEOUT_FACTOR + DRIVE_SLACK_MS);
        }
    }

    /**
     * A mapped floor ball: chased directly when it is near and in a clear straight line,
     * otherwise a path along the planner's route that stops {@link #BALL_APPROACH_IN} short of
     * it, facing it, and then the chase ({@link CollectRoutines#collectBall}), which follows the
     * ball live as the map updates.
     */
    private Command ballPickup(Planner.Plan p) {
        boolean direct = Planner.directChase(p.route);
        Router.Route approach = direct ? null : approachRoute(p.route, BALL_APPROACH_IN);
        double chaseIn = direct ? p.route.lengthIn
                : approach.points.get(approach.points.size() - 1).distance(p.goal);
        double chaseMs = chaseIn / Planner.CHASE_IN_PER_S * 1000 + Planner.BALL_COLLECT_MS;
        Command chase = CollectRoutines.collectBall(r, alliance, p.ball.id,
                chaseMs * DRIVE_TIMEOUT_FACTOR + DRIVE_SLACK_MS,
                n -> ballCollected = n, result -> pickupResult = "\n" + result);
        if (direct) return chase;
        return Groups.sequential(Timeouts.limit(r.drive.follow(path(approach)),
                Planner.driveMs(approach) * DRIVE_TIMEOUT_FACTOR + DRIVE_SLACK_MS), chase);
    }

    /**
     * {@code route} cut {@code shortIn} before its end, on its last leg (so the rest is a clear
     * straight line to the ball), facing the end. Never shorter than the last waypoint, and
     * moved back along the leg while the robot there would touch a HIVE or the flower.
     */
    static Router.Route approachRoute(Router.Route route, double shortIn) {
        List<Pose> pts = new ArrayList<>(route.points);
        Pose end = pts.remove(pts.size() - 1);
        Pose before = pts.get(pts.size() - 1);
        double leg = before.distance(end);
        double heading = leg < 1e-6 ? end.heading()
                : Math.atan2(end.y() - before.y(), end.x() - before.x());
        double back = Math.min(shortIn, leg);
        Pose stop = along(end, before, back, heading);
        while (back < leg && FieldMap.hitsObstacle(stop)) {
            back = Math.min(leg, back + 2);
            stop = along(end, before, back, heading);
        }
        if (pts.size() > 1 && back >= leg) pts.remove(pts.size() - 1);   // the waypoint is the stop
        pts.add(stop);
        double length = 0;
        for (int i = 1; i < pts.size(); i++) length += pts.get(i).distance(pts.get(i - 1));
        return new Router.Route(pts, length);
    }

    /** The point {@code back} from {@code end} towards {@code toward}, at {@code heading}. */
    private static Pose along(Pose end, Pose toward, double back, double heading) {
        double d = end.distance(toward);
        double f = d < 1e-6 ? 0 : back / d;
        return new Pose(end.x() + (toward.x() - end.x()) * f,
                end.y() + (toward.y() - end.y()) * f, heading);
    }

    /**
     * The back-wall line: turn to face along it clear of the wall ({@code stage}), then, with
     * the intake already running, strafe slowly into the lane and sweep. Only a heading badly
     * off skips it ({@link #LINE_HEADING_GATE_DEG}): a lane missed by an inch or two is put
     * right by the sweep, which drives along the lane line. Gating on 1.5 in skipped the
     * pickup on the robot whenever the slow last strafe came in short.
     */
    static Command linePickup(Robot r, Router.Route route, FieldMap.Pickup pickup, double timeoutMs,
                                Consumer<String> report, Runnable onMiss) {
        Pose from = route.points.get(0);
        Pose lane = pickup.from;
        Pose stage = route.points.get(route.points.size() - 1);
        Command turn = Planner.stageLineTurn(from, pickup)
                ? lineApproach(r, from, stage) : r.drive.follow(path(route));
        Command entry = Timeouts.limit(Groups.deadline(
                Commands.waitUntil(() -> turned(r.drive.pose(), stage, lane)), turn), timeoutMs);
        Command run = lineSweep(r, pickup, report, onMiss);
        return Groups.sequential(entry,
                Commands.conditional(() -> near(r.drive.pose(), stage, Double.POSITIVE_INFINITY,
                                LINE_HEADING_GATE_DEG), run,
                        Commands.instant(() -> {
                            onMiss.run();
                            Pose pose = r.drive.pose();
                            report.accept(String.format("Back-wall line: not facing the lane, skipping"
                                            + " (dx %+.2f in, dy %+.2f in, heading %+.1f deg)",
                                    pose.x() - lane.x(), pose.y() - lane.y(),
                                    Math.toDegrees(Angle.normalizeSigned(pose.heading() - lane.heading()))));
                        })));
    }

    /**
     * The back-wall line on direct motor power, intake running: strafe into the lane, then
     * drive along it, holding the heading and the lane line. Not a Pedro path: the robot's
     * Foresight has no static-friction term, so a speed-capped path asks for less power than
     * the chassis needs to move (8 in/s is ~0.12) and it crept and twitched.
     */
    static Command lineSweep(Robot r, FieldMap.Pickup pickup, Consumer<String> report,
                             Runnable onMiss) {
        Pose lane = pickup.from, end = pickup.to;
        double len = lane.distance(end);
        double ax = (end.x() - lane.x()) / len, ay = (end.y() - lane.y()) / len;   // along
        // How far off the lane line, + to the left of the direction along it.
        java.util.function.DoubleSupplier cross = () -> {
            Pose p = r.drive.pose();
            return -(p.x() - lane.x()) * ay + (p.y() - lane.y()) * ax;
        };
        java.util.function.DoubleSupplier along = () -> {
            Pose p = r.drive.pose();
            return (p.x() - lane.x()) * ax + (p.y() - lane.y()) * ay;
        };
        // Field-frame (along, cross) powers into Pedro's robot frame (forward, left).
        Command slide = Groups.race(
                Commands.waitUntil(() -> Math.abs(cross.getAsDouble()) <= LINE_SLIDE_TOLERANCE_IN),
                Timeouts.command(LINE_SLIDE_TIMEOUT_MS),
                openLoop(r, () -> 0, () -> -Math.signum(cross.getAsDouble()) * LINE_SLIDE_POWER,
                        ax, ay, lane.heading()));
        // Progress check: the end of the lane is against the wall and the corner, and a sweep
        // stopped short of it pushed there until its timeout, 5 s and more on the robot.
        double[] best = {Double.NEGATIVE_INFINITY};
        long[] bestAt = {0};
        Command sweep = Groups.race(
                Commands.waitUntil(() -> len - along.getAsDouble() <= LINE_STOP_TOLERANCE_IN),
                Command.build().setStart(() -> {
                    best[0] = Double.NEGATIVE_INFINITY;
                    bestAt[0] = System.nanoTime();
                }).setDone(() -> {
                    double a = along.getAsDouble();
                    long now = System.nanoTime();
                    if (a > best[0] + LINE_STALL_IN) {
                        best[0] = a;
                        bestAt[0] = now;
                    }
                    return now - bestAt[0] >= LINE_STALL_MS * 1e6;
                }),
                Timeouts.command(Planner.collectMs(pickup) * DRIVE_TIMEOUT_FACTOR + DRIVE_SLACK_MS),
                Commands.waitUntil(r.intake::knownFull),
                openLoop(r, () -> LINE_SWEEP_POWER,
                        () -> clamp(-LINE_CROSS_KP * cross.getAsDouble(), LINE_CROSS_MAX),
                        ax, ay, lane.heading()));
        Command reportEnd = Commands.instant(() -> {
            double left = len - along.getAsDouble();
            boolean full = r.intake.knownFull();
            if (left > 0.5 * len && !full) onMiss.run();
            report.accept(String.format("%s: %s, %.1f in left, %.1f in off the lane", pickup.name,
                    full ? "full" : left <= LINE_STOP_TOLERANCE_IN ? "in range" : "stopped short", left,
                    cross.getAsDouble()));
        });
        return Groups.sequential(r.intake.rampUp(), r.intake.setForPollen(),
                Groups.deadline(Groups.sequential(slide, sweep, reportEnd,
                        Groups.race(Commands.waitMs(Planner.dwellMs(pickup)),
                                Commands.waitUntil(r.intake::knownFull))), r.intake.collect()),
                r.intake.setWall());
    }

    /**
     * Robot-centric power from field-frame components {@code alongPower} (along (ax, ay)) and
     * {@code crossPower} (90 deg left of it), turning to hold {@code heading}.
     */
    private static Command openLoop(Robot r, java.util.function.DoubleSupplier alongPower,
                                    java.util.function.DoubleSupplier crossPower,
                                    double ax, double ay, double heading) {
        return r.drive.teleopDrive(
                () -> toRobot(r, alongPower.getAsDouble(), crossPower.getAsDouble(), ax, ay)[0],
                () -> toRobot(r, alongPower.getAsDouble(), crossPower.getAsDouble(), ax, ay)[1],
                () -> clamp(LINE_HEADING_KP * Angle.normalizeSigned(heading - r.drive.pose().heading()),
                        LINE_TURN_MAX),
                true);
    }

    /** {forward, left} robot powers for field-frame along/cross powers. */
    private static double[] toRobot(Robot r, double alongP, double crossP, double ax, double ay) {
        double vx = alongP * ax - crossP * ay, vy = alongP * ay + crossP * ax;
        double h = r.drive.pose().heading();
        return new double[]{vx * Math.cos(h) + vy * Math.sin(h), -vx * Math.sin(h) + vy * Math.cos(h)};
    }

    private static double clamp(double v, double max) {
        return Math.max(-max, Math.min(max, v));
    }

    /** Hold the shot heading until clear, turn in place, then strafe square to the lane. */
    static Command lineApproach(Robot r, Pose from, Pose lane) {
        double turnX = Math.max(lane.x(), FieldMap.robotRadius() + FieldMap.CLEARANCE_IN + 3);
        Pose turn = new Pose(turnX, lane.y(), lane.heading());
        return Groups.sequential(reach(r, turn.withHeading(from.heading())),
                reach(r, turn), reach(r, lane));
    }

    /**
     * Drives to and holds {@code goal} until within {@link #REACH_TOLERANCE_IN} and
     * {@link #REACH_HEADING_DEG}, at most {@link #REACH_TIMEOUT_MS}. Not {@code Drive.hold}'s
     * 1 in and 2 deg: on the robot Foresight's small-error gains are weak, and settling that
     * far sat the robot still for seconds after the shot.
     */
    static Command reach(Robot r, Pose goal) {
        return Timeouts.limit(Groups.deadline(Commands.waitUntil(() -> near(r.drive.pose(), goal,
                REACH_TOLERANCE_IN, REACH_HEADING_DEG)), r.drive.hold(goal)), REACH_TIMEOUT_MS);
    }

    private static boolean aligned(Pose pose, Pose lane) {
        return near(pose, lane, 1.5, 5);
    }

    /**
     * The turn before the line is done: facing along it, within {@link #STAGE_TOLERANCE_IN} of
     * the stretch from {@code stage} to {@code lane}. Nearer the wall than the stage counts: the
     * robot is past the turn, not short of it.
     */
    private static boolean turned(Pose pose, Pose stage, Pose lane) {
        double dx = lane.x() - stage.x(), dy = lane.y() - stage.y(), len2 = dx * dx + dy * dy;
        double t = len2 < 1e-9 ? 0 : Math.max(0, Math.min(1,
                ((pose.x() - stage.x()) * dx + (pose.y() - stage.y()) * dy) / len2));
        Pose closest = new Pose(stage.x() + t * dx, stage.y() + t * dy, stage.heading());
        return near(pose, closest, STAGE_TOLERANCE_IN, STAGE_HEADING_DEG);
    }

    private static boolean near(Pose pose, Pose goal, double inches, double degrees) {
        return pose.distance(goal) <= inches && Math.abs(Angle.normalizeSigned(
                pose.heading() - goal.heading())) <= Math.toRadians(degrees);
    }

    /** A path can finish while the chassis is still crossing the staging pose. Brake
     * before checking it, then make at most one small correction with the ramp up. */
    static Command flowerPickup(Robot r, FieldMap.Pickup pickup, BooleanSupplier timeToRetreat,
                                Consumer<String> report,
                                Runnable onMiss, Runnable onBlocked) {
        Pose stage = pickup.from;
        double ax = Math.cos(stage.heading()), ay = Math.sin(stage.heading());
        Command adjust = openLoop(r,
                () -> stagePower(r.drive.pose(), stage, ax, ay, FLOWER_DRIVE_POWER),
                () -> stagePower(r.drive.pose(), stage, -ay, ax, FLOWER_STRAFE_POWER),
                ax, ay, stage.heading());
        Command correct = Groups.sequential(
                Groups.race(Commands.waitUntil(() -> near(r.drive.pose(), stage, 0.85, 3)
                                || !near(r.drive.pose(), stage, 4, 15)),
                        Timeouts.command(FLOWER_ALIGN_MS), adjust),
                Commands.waitMs(FLOWER_BRAKE_MS));
        return Groups.sequential(Commands.instant(r.drive::stop), Commands.waitMs(FLOWER_BRAKE_MS),
                Commands.conditional(() -> !aligned(r.drive.pose(), stage)
                                && near(r.drive.pose(), stage, 4, 15),
                        correct, Commands.instant(() -> {})),
                Commands.conditional(() -> !timeToRetreat.getAsBoolean() && aligned(r.drive.pose(), stage),
                        collect(r, pickup, timeToRetreat, report, onMiss, onBlocked),
                        Commands.instant(() -> {
                            onMiss.run();
                            if (timeToRetreat.getAsBoolean()) {
                                report.accept(pickup.name + ": no time to deploy and pull clear");
                                return;
                            }
                            Pose p = r.drive.pose();
                            report.accept(String.format("%s: alignment missed, skipping pickup "
                                            + "(dx %+.2f in, dy %+.2f in, heading %+.1f deg)",
                                    pickup.name, p.x() - stage.x(), p.y() - stage.y(),
                                    Math.toDegrees(Angle.normalizeSigned(p.heading() - stage.heading()))));
                        })));
    }

    private static double stagePower(Pose p, Pose stage, double ax, double ay, double power) {
        double error = (stage.x() - p.x()) * ax + (stage.y() - p.y()) * ay;
        return Math.abs(error) < 0.6 ? 0 : Math.copySign(power, error);
    }

    /** Run the pickup leg and keep the intake running through the dwell. */
    static Command collect(Robot r, FieldMap.Pickup pickup, Consumer<String> report) {
        return collect(r, pickup, () -> false, report, () -> {}, () -> {});
    }

    private static Command collect(Robot r, FieldMap.Pickup pickup, BooleanSupplier timeToRetreat,
                                   Consumer<String> report,
                                   Runnable onMiss, Runnable onBlocked) {
        if (!pickup.flower) return lineSweep(r, pickup, report, onMiss);

        // A 6 in/s Foresight cap asked for ~0.09 power, too little to break away.
        // Stop on progress along the approach axis. A lateral staging error must
        // never make us keep driving through the endpoint to chase a distance.
        Pose from = pickup.from;
        double length = from.distance(pickup.to);
        double ax = (pickup.to.x() - from.x()) / length;
        double ay = (pickup.to.y() - from.y()) / length;
        java.util.function.DoubleSupplier progress = () -> {
            Pose p = r.drive.pose();
            return (p.x() - from.x()) * ax + (p.y() - from.y()) * ay;
        };
        double extra = Planner.flowerExtraReach();
        java.util.function.DoubleSupplier left = () -> length - progress.getAsDouble();
        java.util.function.DoubleSupplier targetLeft = () -> length + extra - progress.getAsDouble();
        double timeout = Planner.pickupLegMs(pickup) + Planner.DRIVE_OVERHEAD_MS;
        // Stop promptly if the lip meets the base or the drive cannot break away.
        java.util.function.Supplier<Command> stallGuard = () -> {
            double[] last = new double[1];
            long[] movedAt = new long[1];
            return Command.build().setStart(() -> {
                last[0] = progress.getAsDouble();
                movedAt[0] = System.nanoTime();
            }).setDone(() -> {
                double now = progress.getAsDouble();
                if (now >= last[0] + 0.1) {
                    last[0] = now;
                    movedAt[0] = System.nanoTime();
                }
                return System.nanoTime() - movedAt[0] >= 250_000_000L;
            });
        };
        // Drive smoothly to the braking point short of the full reach, settle under BRAKE,
        // then finish any remaining gap at creep power without stalling from a dead stop
        // inches short of the flower.
        Command approach = Timeouts.limit(Groups.sequential(
                Groups.race(Commands.waitUntil(() -> targetLeft.getAsDouble() <= FLOWER_BRAKE_IN),
                        stallGuard.get(),
                        openLoop(r, () -> targetLeft.getAsDouble() > 2 ? FLOWER_DRIVE_POWER : FLOWER_CREEP_POWER,
                                () -> 0, ax, ay, from.heading())),
                Commands.waitMs(FLOWER_BRAKE_MS),
                Groups.race(Commands.waitUntil(() -> targetLeft.getAsDouble() <= FLOWER_STOP_TOLERANCE_IN),
                        stallGuard.get(),
                        openLoop(r, () -> FLOWER_CREEP_POWER, () -> 0, ax, ay, from.heading()))),
                timeout + FLOWER_BRAKE_MS + extra / pickup.speedInPerS * 1000);
        Command reportEnd = Commands.instant(() -> {
            double remaining = left.getAsDouble();
            double toTarget = targetLeft.getAsDouble();
            boolean missed = remaining > FLOWER_STOP_TOLERANCE_IN;
            if (missed) onMiss.run();
            String reason = missed ? "timeout or stalled"
                    : toTarget > FLOWER_STOP_TOLERANCE_IN ? "extra reach limited" : "in range";
            report.accept(String.format("%s: %s, %.2f in left", pickup.name, reason, toTarget));
        });
        // The lip swings farther out as it folds. Pull straight clear before lifting or turning.
        Command retreat = Groups.race(
                Commands.waitUntil(() -> progress.getAsDouble() <= 0.8),
                Timeouts.command(timeout),
                openLoop(r, () -> -FLOWER_DRIVE_POWER, () -> 0, ax, ay, from.heading()));
        return Groups.sequential(
                Groups.parallel(r.intake.intakeServoStart(), r.intake.setRamp(() -> FLOWER_RAMP_POSITION)),
                Commands.waitMs(Planner.FLOWER_DEPLOY_MS),
                Groups.deadline(Groups.sequential(
                        Groups.race(approach, Commands.waitUntil(timeToRetreat)), reportEnd,
                        Groups.race(Commands.waitMs(Planner.dwellMs(pickup)), Commands.waitUntil(timeToRetreat),
                                Commands.waitUntil(r.intake::knownFull))),
                        r.intake.collect()),
                retreat, Commands.conditional(() -> aligned(r.drive.pose(), from),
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

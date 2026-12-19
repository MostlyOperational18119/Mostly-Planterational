package org.firstinspires.ftc.teamcode.routines;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.util.RangeController;
import org.firstinspires.ftc.teamcode.util.Timeouts;

import java.util.function.Consumer;
import java.util.function.DoubleSupplier;

/**
 * Scoring from where the robot stands: pure trees, no hardware, no state (architecture doc
 * §8.2). Built at init; the timings are read when the routine is built, so set them in Panels
 * before pressing INIT.
 */
@Configurable
public final class ShootingRoutines {

    /**
     * How long to wait for the aim and the flywheel before feeding anyway. <b>Placeholder</b> —
     * tune once the aim gains are.
     */
    public static double AIM_TIMEOUT_MS = 2000;

    /**
     * How long the transfer feeds — must cover every preloaded pollen. <b>Placeholder</b>:
     * measure how long one takes to go through, times the preload count.
     */
    public static double FEED_MS = 1500;

    /**
     * Aimed enough to feed, degrees. Deliberately wider than {@code AimController.TOLERANCE},
     * the band where the aim stops correcting: with the two equal, the robot could come to rest
     * just outside it (too little turn power left to move it) or hunt across its edge, and
     * never feed until Y was pressed again. Shots score up to ±12 in sideways of the CELL,
     * so this can be loose; at 42 in, 3° is ~2 in at the target.
     */
    public static double SHOOT_AIM_TOLERANCE_DEG = 3;

    /**
     * How long {@link #shootIfUpThenPark} gives each step of squaring up after shooting: the
     * turn in place back to the start's heading, then the short drive back to where it shot
     * from.
     */
    public static double SQUARE_UP_TIMEOUT_MS = 1500;

    /**
     * How long {@link #shootIfUpThenPark} gives the drive from the shooting spot into the
     * LOADING ZONE, one path. Must cover the scoring side's, the longer: back under the HIVE
     * and down to the wall, about 160 in. Cut short under the HIVE, the robot stops there.
     */
    public static double PARK_TIMEOUT_MS = 8000;

    /** How long {@link #driveToHiveThenShootAndPark} gives the drive to the HIVE, ~160 in. */
    public static double TO_HIVE_TIMEOUT_MS = 8000;

    /**
     * How long {@link #shootIfUp} watches for its target CELL to read up before giving up on
     * the shot. Ends at once when it does; a down or unseen CELL costs all of it.
     */
    public static double DECIDE_TIMEOUT_MS = 1000;

    /**
     * How long the transfer and intake feed the preload — must cover all three pollen.
     * <b>Placeholder</b>: measure one going through, times three, plus margin. Raised from
     * 3000 to give the intake time to carry the pollen to the transfer.
     */
    public static double PRELOAD_FEED_MS = 5000;

    /**
     * An autonomous feed ends early once the HIVE has tipped (see {@link #hiveTipped}): the
     * CELL shot at must read down for this long, so one low frame does not stop the feed.
     */
    public static double TIP_CONFIRM_MS = 300;

    /** ...and never before this much of the feed, ms. */
    public static double FEED_MIN_MS = 800;

    /**
     * An autonomous feed also ends once the flywheel goes quiet (see {@link #shotsDone}): each
     * pollen through it pulls its speed this far below target, rpm. <b>Unmeasured</b>: watch
     * the outtake rpm on Panels during a shot; set it well inside the dip, well outside the
     * noise at speed (the at-speed tolerance is 100).
     */
    public static double SHOT_DIP_RPM = 150;

    /**
     * ...and it ends this long after the last dip recovered, ms. Longer than the gap between
     * two pollen in one feed, or it leaves with pollen still in the robot.
     */
    public static double SHOT_QUIET_MS = 700;

    /**
     * Why the last autonomous feed ended, and after how long, e.g.
     * {@code "HIVE tipped, 1.4 s, 3 dips"}, for the status line. Empty until one ends.
     */
    public static volatile String lastFeed = "";

    /**
     * How long {@link #rangeAndShoot} drives and aims before feeding anyway. Longer than
     * {@link #AIM_TIMEOUT_MS}, which only turns: this also closes the range from the start.
     */
    public static double RANGE_TIMEOUT_MS = 4000;

    /**
     * Intake power while an autonomous launch feeds ({@link #aimAndShoot},
     * {@link #rangeAndShoot}). Above {@code Intake.COLLECT_POWER}, which does not kick the
     * pollen up into the transfer there; TeleOp's launches keep the regular power.
     * <b>Placeholder</b> — raise it towards 1 if pollen still stalls.
     */
    public static double AUTO_INTAKE_POWER = 0.8;

    /** How long {@link #preloadThenFieldCycle} gives each turn, between shooting and collecting. */
    public static double FIELD_TURN_TIMEOUT_MS = 2000;

    /**
     * How long {@link #preloadThenFieldCycle} gives the drive from the end pose, along the
     * alliance wall and round to the HIVE's far end, to shoot the collected pollen: about 140 in.
     */
    public static double FIELD_TO_SHOT_TIMEOUT_MS = 6000;

    /**
     * How long {@link #preloadThenFieldCycle} gives the speed-limited drive to the end pose.
     * Must cover the leg at {@code AutoPaths.PRELOAD_AND_FIELD_COLLECT_SPEED_IN_PER_S}: about
     * 47 in, so raise it if that speed goes below about 10 in/s.
     */
    public static double FIELD_COLLECT_TIMEOUT_MS = 6000;

    /**
     * How long the intake keeps running once the robot reaches the end pose, for the last pollen
     * to come in. There is no sensor to count them. <b>Placeholder.</b>
     */
    public static double FIELD_COLLECT_DWELL_MS = 500;

    /**
     * How long the transfer and intake feed the collected pollen — must cover all four.
     * <b>Placeholder</b>: {@link #PRELOAD_FEED_MS} scaled from three pollen to four.
     */
    public static double FIELD_FEED_MS = 6500;

    /**
     * How long the collected pollen's shot waits once aimed, in range and spun up, before
     * feeding, for the robot to settle after driving back. The flywheel and aim keep running
     * through it. <b>Placeholder.</b>
     */
    public static double FIELD_SHOOT_SETTLE_MS = 750;

    /**
     * {@link #twoTipWithFlower}: how long the robot gets to square up at the second shooting
     * spot and turn to face the flower.
     */
    public static double FLOWER_TURN_TIMEOUT_MS = 2000;

    /**
     * {@link #twoTipWithFlower}: how long the speed-limited drive to the flower gets. About
     * 7 in at {@code AutoPaths.FLOWER_COLLECT_SPEED_IN_PER_S}; raise it if either grows.
     */
    public static double FLOWER_COLLECT_TIMEOUT_MS = 2500;

    /**
     * How long the intake keeps running at the flower, for its pollen to come in. Raised from
     * 750 by 500 ms: the flower's pollen were not all in. <b>Placeholder.</b>
     */
    public static double FLOWER_COLLECT_DWELL_MS = 1250;

    /** {@link #twoTipWithFlower}: backing off the flower, then turning to shoot; each step. */
    public static double FLOWER_RETURN_TIMEOUT_MS = 2000;

    /**
     * How long the flower's pollen is fed. <b>Placeholder</b>: how many the flower gives is not
     * recorded; this is {@link #FIELD_FEED_MS}'s time per pollen for about two.
     */
    public static double FLOWER_FEED_MS = 3500;

    /**
     * How long {@link #waitToShootThenPark} waits before it checks the CELL, shoots and parks.
     * What is left of the 30 s autonomous must cover the decision, the shot and the park: up
     * to 21 s with the timeouts above (1 + 4 + 5 + 1.5 + 1.5 + 8), so with all of them running
     * out the OpMode's deadline would cut the park short. Normally each step ends well early.
     */
    public static double WAIT_BEFORE_SHOOT_MS = 8000;

    /**
     * How long the flywheel must <em>stay</em> at speed before the transfer goes to feed speed
     * and the gate opens. The flywheel can pass through its at-speed band for an instant while
     * still speeding up; this waits for it to settle there. Any drop out of speed restarts it.
     * Raise it if shots still leave slow.
     */
    public static double GATE_SETTLE_MS = 500;

    private ShootingRoutines() {}

    /** {@link #feed(Robot, double)} at {@code Intake.COLLECT_POWER} as it starts: TeleOp's. */
    public static CommandBuilder feed(Robot r) {
        return feed(r, r.intake.collect());
    }

    /**
     * Feeds the flywheel, in order, to stop the pollen leaving with side spin:
     * <ol>
     *   <li>waits, transfer idling and gate closed, until the flywheel has been
     *       {@linkplain org.firstinspires.ftc.teamcode.subsystems.Outtake#readyToFeed() at
     *       speed} for {@link #GATE_SETTLE_MS} without a break;
     *   <li>then, <em>in the same cycle</em>, sets the transfer to
     *       {@code Transfer.FEED_POWER}, opens the {@code OutGate} and starts the intake at
     *       {@code intakePower} — all three reach the hardware in the same write phase.
     * </ol>
     * It holds that until the command ends: the gate stays open (it does not re-close as each
     * shot dips the flywheel), then closes, and the transfer drops back to its idle. The intake
     * has to run — pollen still in the intake only reaches the transfer while it does. Every
     * launch goes through this. The wait has no timeout of its own: every caller bounds the
     * whole feed — a timeout in autonomous, a held or toggled button in TeleOp — so a flywheel
     * that never reaches speed means no shot.
     *
     * <p>Takes the intake's requirement, and a group claims its members' requirements from its
     * start, so a TeleOp must not bind the intake while a launch is scheduled: a bumper would
     * interrupt the whole launch.
     */
    public static CommandBuilder feed(Robot r, double intakePower) {
        return feed(r, r.intake.run(intakePower));
    }

    private static CommandBuilder feed(Robot r, Command intake) {
        return Groups.sequential(
                flywheelSettled(r),
                Groups.parallel(r.transfer.feed(), r.outGate.open(), intake));
    }

    /**
     * Finishes once the flywheel has been ready to feed, unbroken, for {@link #GATE_SETTLE_MS};
     * any reading out of speed restarts the count, and so does each new start of the command.
     */
    private static Command flywheelSettled(Robot r) {
        long[] since = {-1};
        return Command.build()
                .setStart(() -> since[0] = -1)
                .setDone(() -> {
                    if (!r.outtake.readyToFeed()) {
                        since[0] = -1;
                        return false;
                    }
                    long now = System.nanoTime();
                    if (since[0] < 0) since[0] = now;
                    return now - since[0] >= GATE_SETTLE_MS * 1e6;
                });
    }

    /** Within {@link #SHOOT_AIM_TOLERANCE_DEG} of the target; false for NaN (no target). */
    public static boolean aimedToShoot(double aimError) {
        return Math.abs(aimError) < Math.toRadians(SHOOT_AIM_TOLERANCE_DEG);
    }

    /**
     * {@link #aimAndShoot(Robot, DoubleSupplier, DoubleSupplier)} at {@code alliance}'s up CELL,
     * launch speed by its distance.
     */
    public static Command aimAndShoot(Robot r, Alliance alliance) {
        return aimAndShoot(r, () -> r.aimError(alliance), () -> r.shotDistance(alliance));
    }

    /**
     * Turns onto the target, then feeds into the flywheel for {@link #FEED_MS}. The flywheel
     * runs at the speed for {@code distanceIn} ({@code Outtake.spinFor}), re-read every cycle.
     *
     * <p>The flywheel spins up and the aim holds for the <em>whole</em> routine — both are
     * {@code deadline} members — so spin-up overlaps aiming, and the robot keeps correcting
     * while it shoots. Feeding starts once the robot is on target and the flywheel is
     * {@linkplain org.firstinspires.ftc.teamcode.subsystems.Outtake#readyToFeed() ready}, or
     * after {@link #AIM_TIMEOUT_MS} regardless: an auto that never shoots scores nothing,
     * whereas a shot slightly off may still go in.
     *
     * <p>The inner {@code sequential} is deliberate (rule 5): feeding before the aim settles
     * throws pollen at the wrong place.
     *
     * @param aimError radians to turn, CCW positive, NaN with no target
     * @param distanceIn floor distance to the target, inches, NaN when unknown
     */
    public static Command aimAndShoot(Robot r, DoubleSupplier aimError, DoubleSupplier distanceIn) {
        return Groups.deadline(
                Groups.sequential(
                        Timeouts.limit(Commands.waitUntil(() ->
                                aimedToShoot(aimError.getAsDouble())
                                        && r.outtake.readyToFeed()), AIM_TIMEOUT_MS),
                        Timeouts.limit(feed(r, AUTO_INTAKE_POWER), FEED_MS)
                ),
                r.outtake.spinFor(distanceIn),
                r.drive.aimInPlace(aimError)
        );
    }

    /**
     * TeleOp's hold-to-shoot: while scheduled, turns onto {@code alliance}'s up CELL, drives to
     * {@link RangeController#SHOT_DISTANCE_IN} along the line to it, spins the flywheel, and
     * once aimed, in range and spun up, feeds — and keeps feeding, even if the robot is then
     * bumped off target, until it is cancelled. The driver keeps strafe; with the CELL out of
     * view, forward and turn fall back to the driver's sticks, and nothing feeds.
     *
     * <p>Never finishes: bind it level-triggered (scheduled exactly while the button is held).
     * The wait before feeding has no timeout, a deliberate exception to rule 4 — the button is
     * the bound, and in TeleOp a shot that is not lined up is better not taken.
     *
     * <p>Range is closed on the <em>live</em> vision distance, not {@link Robot#shotDistance}'s
     * held one: a held distance would drive the robot on a measurement that no longer changes.
     *
     * @param forward driver's forward, used while the CELL is out of view
     * @param strafe  driver's strafe, always
     * @param turn    driver's turn, used while the CELL is out of view
     */
    public static Command teleopShoot(Robot r, Alliance alliance, DoubleSupplier forward,
                                      DoubleSupplier strafe, DoubleSupplier turn) {
        DoubleSupplier aimError = () -> r.aimError(alliance);
        DoubleSupplier distance = () -> r.vision.targetDistance(alliance);
        return Groups.parallel(
                r.outtake.spinFor(() -> r.shotDistance(alliance)),
                r.drive.aimedTeleopDrive(() -> {
                    double f = RangeController.forward(distance.getAsDouble(),
                            aimError.getAsDouble());
                    return Double.isNaN(f) ? forward.getAsDouble() : f;
                }, strafe, turn, aimError),
                // Sequential, so feeding latches on: once started it is not re-gated.
                Groups.sequential(
                        Commands.waitUntil(() -> readyToShoot(r, alliance)),
                        feed(r))
        );
    }

    /**
     * The scoring-side preload auto: follows {@code toHive}, built at init, to where it can see {@code target} ({@code shootFrom}, where
     * {@code toHive} ends), then {@link #shootIfUpThenPark}.
     * Sequential on purpose (rule 5): it cannot read the CELL until it has arrived. If a leg
     * times out, the routine carries on from wherever the robot got to.
     *
     * @param onDecided see {@link #shootIfUp(Robot, Alliance, Cell, Consumer)}
     */
    public static Command driveToHiveThenShootAndPark(Robot r, Alliance alliance, Cell target,
                                                      Path toHive, Pose shootFrom, Path park,
                                                      Consumer<Boolean> onDecided) {
        return Groups.sequential(
                Timeouts.limit(r.drive.follow(toHive), TO_HIVE_TIMEOUT_MS),
                shootIfUpThenPark(r, alliance, target, shootFrom, park, onDecided)
        );
    }

    /**
     * {@link #driveToHiveThenShootAndPark} with a wait at the shooting spot: follows
     * {@code toHive} to {@code shootFrom}, waits there {@link #WAIT_BEFORE_SHOOT_MS}, and only then checks the
     * CELL, shoots if it is up, and parks. Through the wait the follower keeps holding the
     * path's end pose, as it does after any {@code follow}. Not {@code Drive.hold} for the
     * wait: that finishes as soon as the robot is in place.
     */
    public static Command driveToHiveThenWaitThenShoot(Robot r, Alliance alliance, Cell target,
                                                      Path toHive, Pose shootFrom, Path park,
                                                      Consumer<Boolean> onDecided) {
        return Groups.sequential(
                Timeouts.limit(r.drive.follow(toHive), TO_HIVE_TIMEOUT_MS),
                Commands.waitMs(WAIT_BEFORE_SHOOT_MS),
                shootIfUpThenPark(r, alliance, target, shootFrom, park, onDecided)
        );
    }

    /**
     * The preload auto: {@link #shootIfUp}, then park — whether it shot or not, since PARK
     * scores either way. See {@link #squareUpAndPark} for how it leaves.
     *
     * <p>Sequential on purpose (rule 5): the robot cannot leave while it is still aiming and
     * feeding. Each move is bounded; if one times out, the next runs from wherever the robot
     * got to.
     *
     * @param shootFrom where the robot shot from, at the heading to leave with
     * @param park      built at init, from {@code shootFrom} into the LOADING ZONE
     * @param onDecided see {@link #shootIfUp(Robot, Alliance, Cell, Consumer)}
     */
    public static Command shootIfUpThenPark(Robot r, Alliance alliance, Cell target,
                                            Pose shootFrom, Path park,
                                            Consumer<Boolean> onDecided) {
        return Groups.sequential(
                shootIfUp(r, alliance, target, onDecided),
                squareUpAndPark(r, shootFrom, park)
        );
    }

    /**
     * Leaves the shooting spot for the LOADING ZONE without turning near the HIVE. Aiming has
     * turned the robot and ranging has moved it, and a turned robot's corners swing wider than
     * a square one (an 18 in square spans 25 in at 45 degrees) — enough to hit the HIVE on a
     * route the square robot clears. So: turn in place back to {@code shootFrom}'s heading,
     * drive square back to {@code shootFrom}, and only then follow {@code park}, built at init
     * with that heading held.
     */
    private static Command squareUpAndPark(Robot r, Pose shootFrom, Path park) {
        return Groups.sequential(
                squareUp(r, shootFrom),
                Timeouts.limit(r.drive.follow(park), PARK_TIMEOUT_MS)
        );
    }

    /** Turns in place back to {@code shootFrom}'s heading, then drives square back to it. */
    private static Command squareUp(Robot r, Pose shootFrom) {
        return Groups.sequential(
                Timeouts.limit(r.drive.turnTo(shootFrom.heading()), SQUARE_UP_TIMEOUT_MS),
                Timeouts.limit(r.drive.hold(shootFrom), SQUARE_UP_TIMEOUT_MS)
        );
    }

    /**
     * The audience-side preload + field auto: {@link #shootIfUp} the preload into
     * {@code target}, collect four pollen, drive round to the HIVE's far end and shoot them into
     * the other CELL ({@code target.partner()}) if it is up, then park — whether it shot or not,
     * since PARK scores either way. Scoring the preload should flip the HIVE, putting that CELL
     * up. Sequential on purpose (rule 5): each step starts where the last one left the robot. A
     * leg that times out moves on from wherever the robot got to, and the OpMode's deadline
     * ends whatever is still running, parking included.
     *
     * <p>Shooting closes the range, so it does not leave the robot at the start: the turn uses
     * {@code Drive.hold}, which also drives back there before the path begins.
     *
     * @param collectFrom     the start, turned to collect
     * @param toEnd           built at init, from {@code collectFrom} to the end pose
     * @param toSecondShot    built at init, from the end pose to {@code secondShotFrom}
     * @param secondShotFrom  where the collected pollen is shot from, facing the HIVE
     * @param park            built at init, from {@code secondShotFrom} into the LOADING ZONE
     * @param onDecided       told at each shot, see {@link #shootIfUp(Robot, Alliance, Cell, Consumer)}
     */
    public static Command preloadThenFieldCycle(Robot r, Alliance alliance, Cell target,
                                                Pose collectFrom, Path toEnd,
                                                Path toSecondShot, Pose secondShotFrom,
                                                Path park, Consumer<Boolean> onDecided) {
        return Groups.sequential(
                preloadThenFieldShots(r, alliance, target, collectFrom, toEnd, toSecondShot,
                        onDecided),
                squareUpAndPark(r, secondShotFrom, park)
        );
    }

    /** {@link #preloadThenFieldCycle} up to and including the second shot, without the park. */
    private static Command preloadThenFieldShots(Robot r, Alliance alliance, Cell target,
                                                 Pose collectFrom, Path toEnd,
                                                 Path toSecondShot, Consumer<Boolean> onDecided) {
        return Groups.sequential(
                shootIfUp(r, alliance, target, 0, PRELOAD_FEED_MS, onDecided),
                Timeouts.limit(r.drive.hold(collectFrom), FIELD_TURN_TIMEOUT_MS),
                Groups.deadline(
                        Groups.sequential(
                                Timeouts.limit(r.drive.follow(toEnd), FIELD_COLLECT_TIMEOUT_MS),
                                Commands.waitMs(FIELD_COLLECT_DWELL_MS)),
                        r.intake.collect()),
                Timeouts.limit(r.drive.follow(toSecondShot), FIELD_TO_SHOT_TIMEOUT_MS),
                shootIfUp(r, alliance, target.partner(), FIELD_SHOOT_SETTLE_MS, FIELD_FEED_MS,
                        onDecided)
        );
    }

    /**
     * The two-tip audience-side auto: {@link #preloadThenFieldCycle}'s two shots (the preload
     * into {@code target}, which should tip the HIVE, then the four collected pollen into the
     * other CELL from past the HIVE's far end), then a third:
     * <ol>
     *   <li>square up at the second shooting spot and turn to face the far wall, dropping the
     *       ramp for the flower ({@code Intake.setFlower});
     *   <li>drive slowly to the flower with the intake running, and wait there briefly;
     *   <li>raise the ramp ({@code Intake.setWall}), back off to the spot still facing the far
     *       wall, and only then turn to face the HIVE — turning at the flower would swing the
     *       robot's corners into the far wall;
     *   <li>shoot into {@code target.partner()} again if it is still up. From this spot that is
     *       the only CELL in range: if the second shot tipped the HIVE back, the up CELL is at
     *       its far end, and ranging on it would drive the robot into the HIVE. So it skips the
     *       shot rather than chase it;
     *   <li>park, whether it shot or not, if the OpMode's deadline leaves time.
     * </ol>
     * Sequential on purpose, like {@link #preloadThenFieldCycle}: every step starts where the
     * last left the robot, and each leg has its own timeout.
     *
     * @param flowerTurned  {@code secondShotFrom}, facing the far wall
     * @param toFlower      built at init, from {@code flowerTurned} to the flower
     * @param fromFlower    built at init, from the flower back to {@code flowerTurned}
     */
    public static Command twoTipWithFlower(Robot r, Alliance alliance, Cell target,
                                           Pose collectFrom, Path toEnd, Path toSecondShot,
                                           Pose secondShotFrom, Pose flowerTurned,
                                           Path toFlower, Path fromFlower, Path park,
                                           Consumer<Boolean> onDecided) {
        return Groups.sequential(
                preloadThenFieldShots(r, alliance, target, collectFrom, toEnd, toSecondShot,
                        onDecided),
                squareUp(r, secondShotFrom),
                Groups.parallel(
                        Timeouts.limit(r.drive.hold(flowerTurned), FLOWER_TURN_TIMEOUT_MS),
                        r.intake.setFlower()),
                Groups.deadline(
                        Groups.sequential(
                                Timeouts.limit(r.drive.follow(toFlower), FLOWER_COLLECT_TIMEOUT_MS),
                                Commands.waitMs(FLOWER_COLLECT_DWELL_MS)),
                        r.intake.collect()),
                r.intake.setWall(),
                Timeouts.limit(r.drive.follow(fromFlower), FLOWER_RETURN_TIMEOUT_MS),
                Timeouts.limit(r.drive.hold(secondShotFrom), FLOWER_RETURN_TIMEOUT_MS),
                shootIfUp(r, alliance, target.partner(), FIELD_SHOOT_SETTLE_MS, FLOWER_FEED_MS,
                        onDecided),
                squareUpAndPark(r, secondShotFrom, park)
        );
    }

    /**
     * {@link #shootIfUpThenPark}, after first waiting {@link #WAIT_BEFORE_SHOOT_MS} where the
     * robot starts: the CELL is only checked once the wait is over, so it shoots at whichever
     * state the HIVE is in then.
     */
    public static Command waitToShootThenPark(Robot r, Alliance alliance, Cell target,
                                            Pose shootFrom, Path park,
                                            Consumer<Boolean> onDecided) {
        return Groups.sequential(
                Commands.waitMs(WAIT_BEFORE_SHOOT_MS),
                shootIfUp(r, alliance, target, onDecided),
                squareUpAndPark(r, shootFrom, park)
        );
    }

    /** {@link #shootIfUp(Robot, Alliance, Cell, Consumer)}, not reporting the decision. */
    public static Command shootIfUp(Robot r, Alliance alliance, Cell target) {
        return shootIfUp(r, alliance, target, shoot -> {});
    }

    /**
     * The autonomous preload: if {@code target} is {@code alliance}'s up CELL, shoots into it
     * ({@link #rangeAndShoot}); if it is down, or never seen, does nothing and finishes.
     *
     * <p>Shoots if {@code target} reads up on <em>any</em> cycle within
     * {@link #DECIDE_TIMEOUT_MS} — normally the first, since vision has been reading through
     * init. Acting on the first reading alone let one frame that fitted the CELL a little low
     * (it is told apart by height, with a few inches to spare) skip the shot. So a down CELL
     * costs the whole window before the routine moves on, and an up one costs nothing. A CELL
     * never seen is not shot at: firing blind at a HIVE that may be down scores nothing.
     *
     * @param onDecided told once, when the window closes: {@code true} if it will shoot
     */
    public static Command shootIfUp(Robot r, Alliance alliance, Cell target,
                                    Consumer<Boolean> onDecided) {
        return shootIfUp(r, alliance, target, 0, PRELOAD_FEED_MS, onDecided);
    }

    /**
     * {@link #shootIfUp(Robot, Alliance, Cell, Consumer)}, with the shot's timings: see
     * {@link #rangeAndShoot(Robot, Alliance, double, double)}.
     */
    public static Command shootIfUp(Robot r, Alliance alliance, Cell target, double settleMs,
                                    double feedMs, Consumer<Boolean> onDecided) {
        // Rewritten every cycle of the wait, so it holds the reading that ended it. Built for
        // one run, like every routine here.
        boolean[] up = {false};
        return Groups.sequential(
                Timeouts.limit(Commands.waitUntil(
                        () -> up[0] = r.vision.upCell(alliance) == target), DECIDE_TIMEOUT_MS),
                Commands.conditional(() -> {
                            onDecided.accept(up[0]);
                            return up[0];
                        },
                        rangeAndShoot(r, alliance, settleMs, feedMs),
                        Commands.instant(() -> {}))
        );
    }

    /**
     * {@link #teleopShoot} for autonomous: turns onto {@code alliance}'s up CELL and drives to
     * {@link RangeController#SHOT_DISTANCE_IN} on the live vision distance, then feeds for
     * {@code feedMs} once aimed, in range and spun up — or after {@link #RANGE_TIMEOUT_MS}
     * regardless. With the CELL out of view the robot sits still. Finishes when the feed does.
     *
     * <p>Unlike TeleOp, it never backs up: every autonomous shooting spot has a wall close
     * behind the robot (the audience start is against it; the scoring side's spot is ~3 in off
     * it), and backing up drove the robot into the wall, where it pushed through the whole shot.
     * So a robot closer than range counts as in range and shoots from where it is.
     */
    public static Command rangeAndShoot(Robot r, Alliance alliance, double feedMs) {
        return rangeAndShoot(r, alliance, 0, feedMs);
    }

    /**
     * {@link #rangeAndShoot(Robot, Alliance, double)}, waiting {@code settleMs} between being
     * ready and feeding, with the flywheel and aim still running.
     */
    public static Command rangeAndShoot(Robot r, Alliance alliance, double settleMs,
                                        double feedMs) {
        DoubleSupplier aimError = () -> r.aimError(alliance);
        return Groups.deadline(
                Groups.sequential(
                        Timeouts.limit(Commands.waitUntil(() -> autoReadyToShoot(r, alliance)),
                                RANGE_TIMEOUT_MS),
                        Commands.waitMs(settleMs),
                        feedUntilDone(r, alliance, feedMs)
                ),
                r.outtake.spinFor(() -> r.shotDistance(alliance)),
                r.drive.aimedTeleopDrive(() -> {
                    double f = RangeController.forward(r.vision.targetDistance(alliance),
                            aimError.getAsDouble());
                    return Double.isNaN(f) ? 0 : Math.max(0, f);   // forward only, never back
                }, () -> 0, () -> 0, aimError)
        );
    }

    /**
     * The autonomous feed: ends at {@code feedMs}, once the HIVE tips ({@link #hiveTipped}) or
     * once the flywheel has gone quiet after its shots ({@link #shotsDone}), whichever is
     * first, and records which in {@link #lastFeed}. The HIVE need not tip — a CELL can hold
     * the pollen without outweighing the other — so the flywheel is the end that does not
     * depend on it, or on vision.
     */
    static Command feedUntilDone(Robot r, Alliance alliance, double feedMs) {
        long[] start = {0};
        int[] dips = {0};
        String[] why = {null};
        return Groups.sequential(
                Commands.instant(() -> {
                    start[0] = System.nanoTime();
                    why[0] = null;
                    dips[0] = 0;
                }),
                Groups.race(
                        Timeouts.limit(feed(r, AUTO_INTAKE_POWER), feedMs),
                        Groups.sequential(hiveTipped(r, alliance),
                                Commands.instant(() -> why[0] = "HIVE tipped")),
                        Groups.sequential(shotsDone(r, dips),
                                Commands.instant(() -> why[0] = "flywheel quiet"))),
                Commands.instant(() -> lastFeed = String.format("%s, %.1f s, %d dips",
                        why[0] != null ? why[0] : "feed cap",
                        (System.nanoTime() - start[0]) / 1e9, dips[0])));
    }

    /**
     * Finishes {@link #SHOT_QUIET_MS} after the flywheel's last dip of {@link #SHOT_DIP_RPM}
     * below target has recovered (above half of that), once there has been one. Only counts
     * with the transfer feeding: before the gate opens, the flywheel is still settling. Never
     * finishes without a dip — open loop there is no target to dip below — so the feed's own
     * timeout ends it then. {@code dips[0]} counts them, for {@link #lastFeed}.
     */
    static Command shotsDone(Robot r, int[] dips) {
        boolean[] inDip = {false};
        long[] recovered = {-1};
        return Command.build()
                .setStart(() -> {
                    inDip[0] = false;
                    recovered[0] = -1;
                })
                .setDone(() -> {
                    double target = r.outtake.targetRpm();
                    if (!r.transfer.running() || !(target > 0)) return false;
                    long now = System.nanoTime();
                    double below = target - r.outtake.rpm();
                    if (!inDip[0] && below > SHOT_DIP_RPM) {
                        inDip[0] = true;
                        dips[0]++;
                    } else if (inDip[0] && below < SHOT_DIP_RPM / 2) {
                        inDip[0] = false;
                        recovered[0] = now;
                    }
                    return !inDip[0] && recovered[0] >= 0
                            && now - recovered[0] >= SHOT_QUIET_MS * 1e6;
                });
    }

    /**
     * Finishes once the CELL that was up when it started has read down (its partner up) and
     * not up again for {@link #TIP_CONFIRM_MS}, frames with no fix included, and at least {@link #FEED_MIN_MS} have passed.
     * Ends an autonomous feed early: once the HIVE has tipped, pollen still going in lands in
     * a CELL that no longer scores, and the full feed time sat the robot still for seconds.
     * Never finishes if no CELL was seen up at the start; the feed's own timeout ends it then.
     */
    static Command hiveTipped(Robot r, Alliance alliance) {
        Cell[] target = {null};
        long[] since = {-1}, start = {0};
        return Command.build()
                .setStart(() -> {
                    target[0] = r.vision.upCell(alliance);
                    since[0] = -1;
                    start[0] = System.nanoTime();
                })
                .setDone(() -> {
                    long now = System.nanoTime();
                    Cell up = r.vision.upCell(alliance);
                    // Only the target reading up again restarts the count. A frame with no fix
                    // does not: the HIVE moving, and the robot turning to follow the aim, both
                    // cost frames just as it tips.
                    if (target[0] == null || up == target[0]) {
                        since[0] = -1;
                        return false;
                    }
                    if (up == null && since[0] < 0) return false;   // no evidence yet
                    if (since[0] < 0) since[0] = now;
                    return now - since[0] >= TIP_CONFIRM_MS * 1e6
                            && now - start[0] >= FEED_MIN_MS * 1e6;
                });
    }

    /** {@link #readyToShoot} for {@link #rangeAndShoot}: closer than range also counts. */
    static boolean autoReadyToShoot(Robot r, Alliance alliance) {
        double distance = r.vision.targetDistance(alliance);
        return aimedToShoot(r.aimError(alliance))
                && (RangeController.inRange(distance)
                        || distance < RangeController.SHOT_DISTANCE_IN)   // false for NaN
                && r.outtake.readyToFeed();
    }

    /** Aimed, in range and the flywheel ready — what {@link #teleopShoot} waits for. */
    public static boolean readyToShoot(Robot r, Alliance alliance) {
        return aimedToShoot(r.aimError(alliance))
                && RangeController.inRange(r.vision.targetDistance(alliance))
                && r.outtake.readyToFeed();
    }
}

package org.firstinspires.ftc.teamcode.routines;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.math.Velocity;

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

    /**
     * How long the intake keeps running once the robot reaches the end of a field pickup, for
     * the last pollen to come in. There is no sensor to count them. <b>Placeholder.</b>
     */
    public static double FIELD_COLLECT_DWELL_MS = 500;

    /**
     * How long the transfer and intake feed the collected pollen — must cover all four.
     * <b>Placeholder</b>: {@link #PRELOAD_FEED_MS} scaled from three pollen to four.
     */
    public static double FIELD_FEED_MS = 6500;

    /**
     * How long a field shot waits once aimed, in range and spun up, before feeding, for the
     * robot to settle after driving. The flywheel and aim keep running through it.
     * <b>Placeholder.</b>
     */
    public static double FIELD_SHOOT_SETTLE_MS = 750;

    /**
     * How long the intake keeps running at a flower, for its pollen to come in. Raised from
     * 750 by 500 ms: the flower's pollen were not all in. <b>Placeholder.</b>
     */
    public static double FLOWER_COLLECT_DWELL_MS = 1250;

    /**
     * How long the flywheel must <em>stay</em> at speed before the transfer goes to feed speed
     * and the gate opens. The flywheel can pass through its at-speed band for an instant while
     * still speeding up; this waits for it to settle there. Tracked continuously by
     * {@link org.firstinspires.ftc.teamcode.subsystems.Outtake#settledFor(double)} so settling
     * overlaps with aiming and ranging. Raise it if shots still leave slow.
     */
    public static double GATE_SETTLE_MS = 300;

    /**
     * How long TeleOp hold-Y must stay aimed, in range and steady before latching the feed.
     * Prevents firing mid-swing or on a single noisy vision frame without re-adding a blind
     * half-second pause after aiming finishes.
     */
    public static double TELEOP_SETTLE_MS = 100;

    /** Maximum chassis linear speed (in/s) allowed when latching a TeleOp hold-Y shot. */
    public static double SHOOT_MAX_SPEED_IPS = 4.0;

    /** Maximum chassis turn rate (deg/s) allowed when latching a TeleOp hold-Y shot. */
    public static double SHOOT_MAX_OMEGA_DPS = 12.0;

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
     * Finishes once the flywheel has been ready to feed, unbroken, for {@link #GATE_SETTLE_MS}.
     * Because {@link org.firstinspires.ftc.teamcode.subsystems.Outtake#settledFor(double)} tracks
     * continuous readiness from the moment the flywheel enters speed, a flywheel that already
     * settled while the robot was aiming and ranging feeds immediately.
     */
    private static Command flywheelSettled(Robot r) {
        return Commands.waitUntil(() -> r.outtake.settledFor(GATE_SETTLE_MS));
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
                // Hold aim, range and a steady chassis for TELEOP_SETTLE_MS (while the flywheel
                // settles in parallel via Outtake.settledFor) so shots never leave mid-swing.
                Groups.sequential(
                        teleopShotSettled(r, alliance),
                        feed(r))
        );
    }

    /**
     * Finishes once {@link #readyToShoot} and {@link #chassisSteady} have held unbroken for
     * {@link #TELEOP_SETTLE_MS} and the flywheel has settled for {@link #GATE_SETTLE_MS}.
     */
    private static Command teleopShotSettled(Robot r, Alliance alliance) {
        long[] since = {-1};
        return Command.build()
                .setStart(() -> since[0] = -1)
                .setDone(() -> {
                    if (!readyToShoot(r, alliance) || !chassisSteady(r)) {
                        since[0] = -1;
                        return false;
                    }
                    long now = System.nanoTime();
                    if (since[0] < 0) since[0] = now;
                    return now - since[0] >= TELEOP_SETTLE_MS * 1e6
                            && r.outtake.settledFor(GATE_SETTLE_MS);
                });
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

    /**
     * Whether the chassis has slowed enough for an accurate shot. Missing/NaN velocity
     * (e.g. localizer offline) counts as steady so TeleOp can still fall back to vision alone.
     */
    public static boolean chassisSteady(Robot r) {
        Velocity v = r.drive.velocity();
        double speed = v.linSpeed();
        double omega = Math.abs(v.omega);
        return (Double.isNaN(speed) || speed <= SHOOT_MAX_SPEED_IPS)
                && (Double.isNaN(omega) || omega <= Math.toRadians(SHOOT_MAX_OMEGA_DPS));
    }
}

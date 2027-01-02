package org.firstinspires.ftc.teamcode.routines;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.FieldMap;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Mirror;
import org.firstinspires.ftc.teamcode.util.ChaseController;
import org.firstinspires.ftc.teamcode.util.ChaseTarget;
import org.firstinspires.ftc.teamcode.util.Timeouts;
import org.firstinspires.ftc.teamcode.vision.BallMap;
import org.firstinspires.ftc.teamcode.vision.MirrorFrame;

import java.util.List;
import java.util.function.Consumer;
import java.util.function.IntConsumer;

/**
 * Floor-ball collection from the mirror camera's {@link BallMap}, steered by
 * {@link ChaseController} on the follower's live pose, with the intake running.
 *
 * <p>Intake servos, as {@code PlannedRoutine}'s line sweep sets them: when a chase starts the
 * ramp goes up and {@code intakeServo} is set for the target's type (pollen or nectar, updated
 * if the target changes type); when a chase that ran ends, {@code setWall} lifts
 * {@code intakeServo} back to {@code INTAKE_UP} with the ramp still up.
 *
 * <p>A ball counts as collected when the map drops it after the robot came within
 * {@link BallMap#OUR_RADIUS_IN} of it (the map drops a piece the robot drives over). A ball
 * dropped out of reach does not count.
 *
 * <p>Every chase ends as soon as the intake's encoder reads full ({@code Intake.knownFull()}):
 * 4 is the possession limit, and the robot holds no more.
 */
@Configurable
public final class CollectRoutines {

    /** {@link #collectBall}: the chase gives up after making less progress than this... */
    public static double STALL_IN = 1.0;
    public static double STALL_DEG = 5;
    /** ...for this long, ms: pushing against something. */
    public static double STALL_MS = 800;
    /**
     * {@link #collectBall}: how far ahead of the robot the obstacle guard looks, inches. Covers
     * the stop from chase speed and the next path pulling away (4 in let the sim's robot touch
     * the HIVE as it turned for park). <b>Check on the robot.</b>
     */
    public static double LOOKAHEAD_IN = 8;

    private CollectRoutines() {}

    /**
     * Chases one collectible ball with the intake running. Finishes immediately if there is no
     * target, the mirror is not tracking, or there is no localizer (a fixed pose cannot close
     * the loop). Never times out by itself: bound it with {@link Timeouts#limit}.
     */
    public static CommandBuilder collectNearest(Robot r, Alliance alliance) {
        return chase(new Chase(r, alliance, 1, null, Chase.ANY, false, n -> {}, s -> {}));
    }

    /** Collects one ball under a timeout, ms. */
    public static CommandBuilder collectNearest(Robot r, Alliance alliance, double timeoutMs) {
        return collect(r, alliance, 1, timeoutMs);
    }

    /** Collects up to {@code count} balls under one overall timeout, ending early without a target. */
    public static CommandBuilder collect(Robot r, Alliance alliance, int count, double timeoutMs) {
        // The timer is polled inside the chase, so no Race adds a cycle on completion.
        return chase(new Chase(r, alliance, count, Timeouts.command(timeoutMs), Chase.ANY, false,
                n -> {}, s -> {}));
    }

    /**
     * The planner's chase: collects the mapped ball {@code id} and no other. Ends, without it,
     * if that ball leaves the map out of reach, stops being collectible, the next few inches
     * would put the robot's footprint on a HIVE or the flower ({@link FieldMap#hitsObstacle};
     * the pose must be in the field's alliance frame), the robot makes no progress for
     * {@link #STALL_MS}, or {@code timeoutMs} passes. Then the planner replans.
     *
     * @param onCollected told once, at the end, how many were collected (0 or 1)
     * @param report      told once, at the end, how it went, for the status line
     */
    public static CommandBuilder collectBall(Robot r, Alliance alliance, int id, double timeoutMs,
                                             IntConsumer onCollected, Consumer<String> report) {
        return chase(new Chase(r, alliance, 1, Timeouts.command(timeoutMs), id, true,
                onCollected, report));
    }

    private static CommandBuilder chase(Chase chase) {
        return Command.build()
                .setStart(chase::reset)
                .setExecute(chase::execute)
                .setDone(() -> chase.done)
                .setEnd(end -> chase.finish(end == EndCondition.NATURALLY ? null : "cut short", end))
                .requiring(chase.robot.drive, chase.robot.intake);
    }

    /**
     * Owns its child commands, so target selection, pickup counting and the next drive setpoint
     * all happen in the same cycle, including between consecutive balls.
     */
    private static final class Chase {
        static final int ANY = -1;

        final Robot robot;
        private final Alliance alliance;
        private final int count, lockedId;
        private final boolean guarded;
        private final IntConsumer onCollected;
        private final Consumer<String> report;
        private final Command drive, intake, timeout;
        private final Command rampUp, forPollen, forNectar, wall;
        private BallMap.Piece target;
        private MirrorFrame.BallType servoType;
        private ChaseController.Powers powers;
        private int collected;
        private boolean inPickupRange, running, done, reported;
        private Pose stallFrom;
        private long stallSince;

        Chase(Robot robot, Alliance alliance, int count, Command timeout, int lockedId,
              boolean guarded, IntConsumer onCollected, Consumer<String> report) {
            this.robot = robot;
            this.alliance = alliance;
            this.count = count;
            this.timeout = timeout;
            this.lockedId = lockedId;
            this.guarded = guarded;
            this.onCollected = onCollected;
            this.report = report;
            drive = robot.drive.robotCentric(() -> powers.forward, () -> powers.strafe,
                    () -> powers.turn);
            intake = robot.intake.collect();
            rampUp = robot.intake.rampUp();
            forPollen = robot.intake.setForPollen();
            forNectar = robot.intake.setForNectar();
            wall = robot.intake.setWall();
        }

        void reset() {
            target = null;
            servoType = null;
            collected = 0;
            inPickupRange = running = done = reported = false;
            stallFrom = null;
            if (timeout != null) timeout.start();
            if (count <= 0) finish("nothing to collect", EndCondition.NATURALLY);
            else if (!Constants.LOCALIZER_INSTALLED) finish("no localizer", EndCondition.NATURALLY);
        }

        void execute() {
            if (done) return;
            if (timeout != null && timeout.done()) {
                finish("timed out", EndCondition.INTERRUPTED);
                return;
            }
            String stop = updateTarget();
            if (stop != null) {
                // A caller's Timeouts.limit race sees done() on the next cycle. End the children
                // now so that extra cycle can never reuse the last drive vector.
                finish(stop, EndCondition.NATURALLY);
                return;
            }
            if (!running) {
                drive.start();
                intake.start();
                runNow(rampUp);
                running = true;
            }
            if (servoType != target.type) {
                runNow(target.type == MirrorFrame.BallType.POLLEN ? forPollen : forNectar);
                servoType = target.type;
            }
            drive.execute();
            intake.execute();
        }

        /** Picks this cycle's target and powers; returns why to stop, or null to keep going. */
        private String updateTarget() {
            if (robot.drive.localizationLost()) return "localization lost";
            if (robot.mirror.status() != Mirror.Status.TRACKING) return "mirror " + robot.mirror.status();

            Pose pose = robot.drive.pose();
            List<BallMap.Piece> pieces = robot.mirror.balls();
            // The map checks its radius at camera capture time. Keep proximity latched for this
            // ID so a later frame reporting the removal still confirms the pickup.
            if (target != null && ChaseTarget.find(pieces, target.id) == null) {
                if (inPickupRange || withinPickupRange(target, pose)) {
                    collected++;
                    if (collected >= count) return "collected";
                } else if (lockedId != ANY) {
                    return "ball " + lockedId + " gone out of reach";
                }
            }
            // Checked after counting, so the ball that filled it is credited.
            if (robot.intake.knownFull()) return "full";

            BallMap.Piece next;
            if (lockedId != ANY) {
                next = ChaseTarget.find(pieces, lockedId);
                if (next == null) return target == null ? "ball " + lockedId + " not mapped"
                        : "ball " + lockedId + " gone out of reach";
                if (!BallMap.isCollectible(next, alliance, pieces)) {
                    return "ball " + lockedId + " no longer collectible";
                }
            } else {
                BallMap.Piece nearest = robot.mirror.nearestCollectible(alliance, pose.x(), pose.y());
                next = ChaseTarget.select(target, pieces, nearest, alliance, pose.x(), pose.y());
                if (next == null) return collected > 0 ? "collected " + collected : "no target";
            }
            inPickupRange = (target != null && target.id == next.id && inPickupRange)
                    || withinPickupRange(next, pose);
            target = next;
            powers = ChaseController.powers(pose.x(), pose.y(), pose.heading(), target.x(), target.y());
            if (powers == null) return "no chase powers";

            if (guarded) {
                if (powers.forward > 0 && aheadHitsObstacle(pose)) return "obstacle ahead";
                if (stalled(pose)) return "stalled";
            }
            return null;
        }

        /** The footprint {@link #LOOKAHEAD_IN} along the intake's direction of travel. */
        private static boolean aheadHitsObstacle(Pose pose) {
            double h = pose.heading() + ChaseController.INTAKE_DIRECTION;
            Pose ahead = new Pose(pose.x() + LOOKAHEAD_IN * Math.cos(h),
                    pose.y() + LOOKAHEAD_IN * Math.sin(h), pose.heading());
            return FieldMap.hitsObstacle(ahead);
        }

        /** No translation or heading progress for {@link #STALL_MS}. */
        private boolean stalled(Pose pose) {
            long now = System.nanoTime();
            if (stallFrom == null || pose.distance(stallFrom) > STALL_IN
                    || Math.abs(Angle.normalizeSigned(pose.heading() - stallFrom.heading()))
                    > Math.toRadians(STALL_DEG)) {
                stallFrom = pose;
                stallSince = now;
                return false;
            }
            return now - stallSince >= STALL_MS * 1e6;
        }

        /** Ends the children (once) and reports how it went (once). Null reason: already done. */
        void finish(String reason, EndCondition condition) {
            done = true;
            if (running) {
                drive.end(condition);
                intake.end(condition);
                runNow(wall);
                running = false;
            }
            if (!reported && reason != null) {
                reported = true;
                onCollected.accept(collected);
                report.accept(String.format("collect%s: %s, %d collected",
                        lockedId == ANY ? "" : " ball " + lockedId, reason, collected));
            }
        }

        private static void runNow(Command instant) {
            instant.start();       // Commands.instant acts in start()
            instant.end(EndCondition.NATURALLY);
        }

        private static boolean withinPickupRange(BallMap.Piece target, Pose pose) {
            return target.distanceTo(pose.x(), pose.y()) <= BallMap.OUR_RADIUS_IN;
        }
    }
}

package org.firstinspires.ftc.teamcode.teleop;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.groups.Groups;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.routines.ShootingRoutines;
import org.firstinspires.ftc.teamcode.util.AimController;
import org.firstinspires.ftc.teamcode.util.ChaseController;
import org.firstinspires.ftc.teamcode.util.ChaseTarget;
import org.firstinspires.ftc.teamcode.util.RangeController;
import org.firstinspires.ftc.teamcode.util.Timeouts;
import org.firstinspires.ftc.teamcode.vision.BallMap;
import org.firstinspires.ftc.teamcode.vision.MirrorFrame;

/**
 * Driver control on the loop contract — and, for now, the loop-budget test fixture.
 *
 * <p>With only the drivetrain wired up, the number to watch is the one in telemetry: the loop
 * must hold <b>&le; 6 ms median</b> with nothing else running before any mechanism is added to
 * it (architecture doc §10, step 1). If it does not hold here, it will not hold later.
 *
 * <p>The A button demonstrates the part that matters architecturally: {@code turnTo} and
 * driver control both require {@link org.firstinspires.ftc.teamcode.subsystems.Drive}, so the
 * scheduler interrupts driver control for the duration of the snap and resumes it afterwards
 * — no mode flags, no state machine.
 *
 * <p>Intake: hold right bumper to collect, left bumper to eject (eject wins if both are held).
 * Both launches and the collect assist run the intake themselves, and the bumpers do nothing
 * meanwhile.
 *
 * <p>Collect assist: hold the <b>left trigger</b> to chase the nearest mapped collectible floor
 * ball (the mirror camera's {@link BallMap}) with the intake running. While it has a target it
 * raises the ramp and sets {@code intakeServo} for the ball's type; with no target (no mirror,
 * no localizer, nothing mapped) the sticks drive as normal and the servos stay where the
 * D-pad put them. With no alliance chosen it chases pollen only. A launch takes precedence.
 * Once the intake's encoder reads full (4 held, {@code Intake.knownFull()}) the assist stops
 * chasing and the sticks drive as normal.
 *
 * <p>The gamepad rumbles once when the intake reads full, and the status line shows the
 * encoder's held estimate.
 *
 * <p>During init, D-pad left selects Toggle (default) and right selects Direct.
 * In Toggle, up toggles the ramp and right toggles intake height. B + right selects nectar.
 * See {@link IntakeControls} for the bindings.
 *
 * <p>Shoot: <b>hold Y</b>. The robot turns onto your alliance's up CELL, drives forward or back
 * to the range the shot scores from ({@code RangeController.SHOT_DISTANCE_IN}), spins the
 * flywheel, and feeds once aimed, in range and spun up ({@link ShootingRoutines#teleopShoot}).
 * The left stick's sideways axis still strafes. Release Y to stop and take the robot back.
 * With the CELL out of view, the sticks drive as normal and nothing feeds.
 *
 * <p>Manual launch, for when vision cannot be used (no alliance chosen, Limelight down, CELL
 * hidden): X toggles the flywheel and the transfer together — no aiming, no range, no waiting.
 *
 * <p>Aim only: hold the right trigger to turn onto the up CELL while the left stick still
 * translates; with no target in view the right stick turns as normal.
 *
 * <p>Choose the alliance during init (X blue, B red); until one is chosen, Y and the right
 * trigger do nothing.
 */
@TeleOp(name = "Drive (Command)", group = "BIOBUZZ")
public class DriveTeleOp extends LinearOpMode {

    private static final double SNAP_TIMEOUT_MS = 1500;
    /** Rumble when the intake reads full, ms. */
    private static final int FULL_RUMBLE_MS = 400;

    private Alliance alliance;
    /** The collect assist's target, or null; updated by the assist each cycle. */
    private BallMap.Piece collectTarget;

    @Override
    public void runOpMode() {
        Scheduler.reset();                      // MANDATORY — the Scheduler's state is static

        Robot robot = Robot.fromHardwareMap(hardwareMap)
                .withTelemetry(PanelsTelemetry.INSTANCE.getTelemetry(), telemetry);
        IntakeControls intakeControls = new IntakeControls(robot.intake);
        robot.withStatus(() -> status(robot) + "\n" + intakeControls.guide(opModeInInit()));
        robot.follower.setPose(Pose.zero());

        // Built once, before the match: it reads the gamepad through suppliers each cycle.
        Command driverControl = robot.drive.teleopDrive(
                () -> -gamepad1.left_stick_y,
                () -> -gamepad1.left_stick_x,
                () -> -gamepad1.right_stick_x,
                true);
        Command collect = robot.intake.collect();
        Command eject = robot.intake.eject();
        // One command over all three requirements: toggling it starts and stops them together.
        Command manualLaunch = Groups.parallel(
                robot.outtake.spinFor(() -> shotDistance(robot)), ShootingRoutines.feed(robot));
        Command aim = robot.drive.aimedTeleopDrive(
                () -> -gamepad1.left_stick_y,
                () -> -gamepad1.left_stick_x,
                () -> -gamepad1.right_stick_x,
                () -> aimError(robot));
        Command collectAssist = Groups.parallel(
                robot.drive.teleopDrive(() -> collectAssistPowers(robot), true),
                robot.intake.collect());
        Command rampUp = robot.intake.rampUp();
        Command forPollen = robot.intake.setForPollen();
        Command forNectar = robot.intake.setForNectar();
        MirrorFrame.BallType servoType = null;
        boolean wasFull = false;

        while (opModeInInit()) {
            // xWasPressed, not x: it consumes the press, which would otherwise still be latched
            // when the loop's first xWasPressed() runs and start a manual launch at START.
            if (gamepad1.xWasPressed()) alliance = Alliance.BLUE;
            if (gamepad1.b) alliance = Alliance.RED;
            intakeControls.selectLayout(gamepad1);
            robot.initCycle();
        }

        // Built after init because it depends on the alliance; builds no paths, so it costs
        // nothing measurable.
        Command shoot = alliance == null ? null : ShootingRoutines.teleopShoot(robot, alliance,
                () -> -gamepad1.left_stick_y,
                () -> -gamepad1.left_stick_x,
                () -> -gamepad1.right_stick_x);

        robot.follower.update();
        driverControl.schedule();

        while (opModeIsActive()) {
            if (gamepad1.xWasPressed()) toggle(manualLaunch);
            // A launch runs the intake itself and holds its requirement throughout, so the
            // bumpers and the collect assist stand down meanwhile.
            boolean shooting = shoot != null && gamepad1.y;
            boolean launching = manualLaunch.isScheduled() || shooting;
            boolean assisting = gamepad1.left_trigger > 0.5 && !launching;
            boolean aiming = gamepad1.right_trigger > 0.5 && !shooting && !assisting;
            intakeControls.update(gamepad1);
            if (shoot != null && !shooting) whileHeld(shoot, false);
            // Every drive assist suspends driverControl. Release the one not wanted first, so
            // the other takes the drive without preempting it.
            if (assisting) {
                whileHeld(aim, false);
                whileHeld(collectAssist, true);
            } else {
                whileHeld(collectAssist, false);
                collectTarget = null;
                whileHeld(aim, aiming);
            }
            // The servos move only for a target, so a held trigger with nothing mapped never
            // undoes the driver's D-pad presets.
            BallMap.Piece target = collectTarget;
            if (target == null) {
                servoType = null;
            } else if (target.type != servoType) {
                if (servoType == null) rampUp.schedule();
                (target.type == MirrorFrame.BallType.POLLEN ? forPollen : forNectar).schedule();
                servoType = target.type;
            }
            // Eject first: on its release it cancels before collect reschedules, so letting go
            // of eject while still holding collect drops straight back into collecting.
            boolean bumpers = !launching && !assisting;
            whileHeld(eject, gamepad1.left_bumper && bumpers);
            whileHeld(collect, gamepad1.right_bumper && !gamepad1.left_bumper && bumpers);
            // Shoot also takes the flywheel and transfer from a manual launch.
            if (shooting) whileHeld(shoot, true);
            // Gamepad-triggered scheduling is the TeleOp equivalent of a routine (§8.3).
            // Needs Foresight to hold a heading, and yields to a held drive assist.
            if (gamepad1.aWasPressed() && !assisting && !aiming && !shooting
                    && Constants.canFollowPaths()) {
                Timeouts.limit(robot.drive.turnTo(0), SNAP_TIMEOUT_MS).schedule();
            }
            robot.cycle();
            boolean full = robot.intake.knownFull();
            if (full && !wasFull) gamepad1.rumble(FULL_RUMBLE_MS);
            wasFull = full;
        }

        Scheduler.reset();
        robot.stop();
    }

    private double aimError(Robot robot) {
        return alliance == null ? Double.NaN : robot.aimError(alliance);
    }

    private double shotDistance(Robot robot) {
        return alliance == null ? Double.NaN : robot.shotDistance(alliance);
    }

    /** The chase toward the assist's target, or the driver's sticks with no target. */
    private DrivePowers collectAssistPowers(Robot robot) {
        if (Constants.LOCALIZER_INSTALLED && !robot.drive.localizationLost()
                && !robot.intake.knownFull()) {
            Pose pose = robot.drive.pose();
            BallMap.Piece nearest = robot.mirror.nearestCollectible(alliance, pose.x(), pose.y());
            collectTarget = ChaseTarget.select(collectTarget, robot.mirror.balls(), nearest,
                    alliance, pose.x(), pose.y());
            if (collectTarget != null) {
                ChaseController.Powers p = ChaseController.powers(pose.x(), pose.y(),
                        pose.heading(), collectTarget.x(), collectTarget.y());
                if (p != null) return new DrivePowers(p.forward, p.strafe, p.turn);
            }
        }
        collectTarget = null;
        return new DrivePowers(-gamepad1.left_stick_y, -gamepad1.left_stick_x,
                -gamepad1.right_stick_x);
    }

    private String status(Robot robot) {
        return aimStatus(robot) + "\ncollect (left trigger): " + collectStatus(robot);
    }

    private String collectStatus(Robot robot) {
        String held = String.format("held ~%d (%s)  ", robot.intake.estimatedHeld(),
                robot.intake.load());
        if (robot.intake.knownFull()) return held + "FULL — not chasing";
        return held + chaseStatus(robot);
    }

    private String chaseStatus(Robot robot) {
        BallMap.Piece target = collectTarget;
        if (target != null) {
            Pose pose = robot.drive.pose();
            return String.format("%s %.1f in", target.type, target.distanceTo(pose.x(), pose.y()));
        }
        return "no target (mirror " + robot.mirror.status() + ", "
                + robot.mirror.balls().size() + " mapped)";
    }

    private String aimStatus(Robot robot) {
        if (alliance == null) return "alliance: NOT SET (X blue, B red) — aiming disabled";
        double error = aimError(robot);
        String aim = Double.isNaN(error) ? "no target"
                : AimController.onTarget(error) ? "ON TARGET"
                : String.format("turn %+.1f°", Math.toDegrees(error));
        double distance = robot.vision.targetDistance(alliance);
        String range = Double.isNaN(distance) ? "not seen"
                : String.format("%.1fin (shoot at %.0f±%.0f)%s", distance,
                        RangeController.SHOT_DISTANCE_IN, RangeController.TOLERANCE_IN,
                        RangeController.inRange(distance) ? " IN RANGE" : "");
        return "alliance: " + alliance + " | aim: " + aim + " | range: " + range
                + "\nshoot (Y): " + ShootStatus.of(shootBlockers(robot, error, distance),
                        robot.outGate.isOpen(), gamepad1.y);
    }

    /** What hold-Y is waiting on before it feeds — {@link ShootingRoutines#readyToShoot}'s
     *  three conditions, each named when it fails; empty when none is. */
    private static String shootBlockers(Robot robot, double aimError, double distance) {
        StringBuilder waiting = new StringBuilder();
        if (!ShootingRoutines.aimedToShoot(aimError)) {
            waiting.append(Double.isNaN(aimError) ? " aim (no target)" : String.format(
                    " aim (%.1f° off, need <%.1f°)", Math.abs(Math.toDegrees(aimError)),
                    ShootingRoutines.SHOOT_AIM_TOLERANCE_DEG));
        }
        if (!RangeController.inRange(distance)) {
            waiting.append(Double.isNaN(distance) ? " range (no target)" : String.format(
                    " range (%.1fin, need %.0f±%.0f)", distance,
                    RangeController.SHOT_DISTANCE_IN, RangeController.TOLERANCE_IN));
        }
        if (!robot.outtake.readyToFeed()) {
            waiting.append(robot.outtake.running() ? " flywheel (spinning up)" : " flywheel (off)");
        }
        if (!ShootingRoutines.chassisSteady(robot)) {
            waiting.append(" moving");
        }
        return waiting.toString();
    }

    /** Edge-triggered binding: each press flips {@code command} between scheduled and not. */
    private static void toggle(Command command) {
        if (command.isScheduled()) command.cancel();
        else command.schedule();
    }

    /** Level-triggered binding: {@code command} is scheduled exactly while {@code held}. */
    private static void whileHeld(Command command, boolean held) {
        if (held && !command.isScheduled()) command.schedule();
        else if (!held && command.isScheduled()) command.cancel();
    }
}

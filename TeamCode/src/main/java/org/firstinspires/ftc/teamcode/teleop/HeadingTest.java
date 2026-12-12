package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/**
 * Checks that the localizer's heading and the drivetrain's turn command agree in sign — the
 * thing every heading controller (the Foresight Tuner's braking steps, Foresight itself,
 * {@code turnTo}) assumes. If they disagree, a heading correction pushes the robot further off
 * and it spins in circles.
 *
 * <p>Uses the same localizer and drivetrain as AutoTune ({@link Constants#createLocalizer},
 * {@link Constants#createDrivetrain}). Three checks, in this order:
 *
 * <ol>
 *   <li><b>By hand</b> (no buttons): turn the robot LEFT (counter-clockwise from above) a
 *       quarter turn. Heading must read about <b>+90°</b>. If it reads −90°, the Pinpoint's
 *       heading is inverted — usually the Pinpoint is mounted upside down.</li>
 *   <li><b>Hold A</b>: the drivetrain is commanded to turn with a <em>positive</em> turn power
 *       (Pedro's convention: positive = left). On release the screen says whether heading went
 *       up or down. Read it with which way the robot actually turned:
 *       <ul>
 *         <li>turned left, heading up — both right;</li>
 *         <li>turned left, heading down — the heading is inverted (check 1 fails too);</li>
 *         <li>turned right, heading down — the turn command is reversed: motor directions in
 *             {@code drivetrainConfig} (re-run the Mecanum Tuner);</li>
 *         <li>turned right, heading up — both are reversed.</li>
 *       </ul></li>
 *   <li><b>Hold B</b>: drives straight forward, open loop, with no heading correction, the way
 *       TeleOp does. On release it shows how far heading and sideways position drifted —
 *       negative heading / negative y means it pulled right. A pull here is mechanical
 *       (a dragging motor or gearbox, a wheel on the wrong corner, uneven weight).</li>
 * </ol>
 *
 * <p>X re-zeroes the pose. A diagnostic, deliberately outside the {@code Robot} loop contract,
 * like {@link DriveMotorTest}: it drives the drivetrain directly and nothing else runs.
 */
@TeleOp(name = "Test: Heading", group = "BIOBUZZ Test")
public class HeadingTest extends LinearOpMode {

    private static final double TURN_POWER = 0.25;
    private static final double FORWARD_POWER = 0.4;
    /** Smallest heading change, in degrees, the turn check treats as a real result. */
    private static final double MIN_CHANGE_DEG = 5.0;

    /** Heading since the last zero, unwrapped (Pose headings wrap to [0, 2π)). */
    private double totalHeading;
    private double previousHeading;

    @Override
    public void runOpMode() {
        telemetry.addLine("Building the localizer: keep the robot still.");
        telemetry.update();
        Localizer localizer = Constants.createLocalizer(hardwareMap);
        Drivetrain drivetrain = Constants.createDrivetrain(hardwareMap);

        telemetry.addLine("1. Turn the robot LEFT a quarter turn by hand: heading should read +90.");
        telemetry.addLine("2. Hold A: robot turns (should be LEFT); release for the verdict.");
        telemetry.addLine("3. Hold B: drives straight forward; release for the drift.");
        telemetry.addLine("X re-zeroes. Clear space around the robot.");
        telemetry.update();
        waitForStart();
        zero(localizer);

        boolean wasTurning = false;
        boolean wasDriving = false;
        double startHeading = 0;
        Pose startPose = Pose.zero();
        String turnResult = "not run yet (hold A)";
        String driveResult = "not run yet (hold B)";

        while (opModeIsActive()) {
            localizer.update();
            Pose pose = localizer.pose();
            double heading = pose.heading();
            totalHeading += Angle.normalizeSigned(heading - previousHeading);
            previousHeading = heading;

            boolean turning = gamepad1.a;
            boolean driving = gamepad1.b && !turning;

            if (gamepad1.x && !turning && !driving) {
                zero(localizer);
                pose = Pose.zero();
            }

            if (turning && !wasTurning) startHeading = totalHeading;
            if (!turning && wasTurning) turnResult = turnVerdict(totalHeading - startHeading);

            if (driving && !wasDriving) {
                startHeading = totalHeading;
                startPose = pose;
            }
            if (!driving && wasDriving) {
                driveResult = driveVerdict(startPose, pose, totalHeading - startHeading);
            }

            if (turning) {
                drivetrain.drive(new DrivePowers(0.0, 0.0, TURN_POWER), false);
            } else if (driving) {
                drivetrain.drive(new DrivePowers(FORWARD_POWER, 0.0, 0.0), false);
            } else {
                drivetrain.stop();
            }
            wasTurning = turning;
            wasDriving = driving;

            telemetry.addData("heading", "%+.1f°  (left = up)", Math.toDegrees(totalHeading));
            telemetry.addData("x / y", "%+.1f / %+.1f in  (forward / left)", pose.x(), pose.y());
            telemetry.addData("turn rate", "%+.1f °/s", Math.toDegrees(localizer.velocity().omega));
            telemetry.addLine();
            telemetry.addData("A turn check", turnResult);
            telemetry.addData("B drive check", driveResult);
            if (turning) telemetry.addLine(">> turning with +turn power: which way is it going?");
            if (driving) telemetry.addLine(">> driving forward, no correction");
            telemetry.update();
        }
        drivetrain.stop();
    }

    private void zero(Localizer localizer) {
        localizer.setPose(Pose.zero());
        localizer.update();
        totalHeading = 0;
        previousHeading = localizer.pose().heading();
    }

    private static String turnVerdict(double change) {
        double deg = Math.toDegrees(change);
        if (Math.abs(deg) < MIN_CHANGE_DEG) {
            return String.format("heading moved only %+.1f° — hold A longer", deg);
        }
        if (deg > 0) {
            return String.format("+turn → heading UP (%+.0f°). Robot went LEFT? all good. "
                    + "Went RIGHT? both reversed", deg);
        }
        return String.format("+turn → heading DOWN (%+.0f°): MISMATCH, heading control will "
                + "spin. Went LEFT? heading inverted. Went RIGHT? motor dirs", deg);
    }

    private static String driveVerdict(Pose start, Pose end, double headingChange) {
        double dx = end.x() - start.x();
        double dy = end.y() - start.y();
        double deg = Math.toDegrees(headingChange);
        String pull = Math.abs(deg) < 2 && Math.abs(dy) < 1 ? "straight"
                : (deg < 0 || dy < 0) ? "pulls RIGHT" : "pulls LEFT";
        return String.format("%.1f in forward, %+.1f in sideways, %+.1f° — %s",
                dx, dy, deg, pull);
    }
}

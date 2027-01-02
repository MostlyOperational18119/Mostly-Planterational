package org.firstinspires.ftc.teamcode.teleop;

import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ReadWriteFile;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.util.Timeouts;

import java.io.File;
import java.util.Locale;

/**
 * "Intake Test": driving and the intake only, no shooting, for trying out the intake and its
 * two servos. Nothing here runs the flywheel or the transfer.
 *
 * <p>Drive: left stick translates, right stick turns. A snaps the heading back to 0
 * ({@code Drive.turnTo}); it needs Pedro tuned ({@code Constants.canFollowPaths()}), and
 * driver control resumes when the snap ends.
 *
 * <p>Intake motor: hold right bumper to collect, left bumper to eject (eject wins if both are
 * held).
 *
 * <p>During init, D-pad left selects Toggle (default) and right selects Direct.
 * In Toggle, up toggles the ramp and right toggles intake height. B + right selects nectar.
 * See {@link IntakeControls} for the bindings.
 *
 * <p><b>Measuring pickups:</b> every cycle's intake and transfer encoder speeds are recorded, to
 * choose {@code PickupDetector}'s thresholds from, and to see whether a pollen waiting at the
 * gate slows the idling transfer. Press X as each ball goes in, to mark it. STOP writes {@code intake-<time>.csv} to {@code /sdcard/FIRST/intake/}; fetch
 * with {@code adb pull /sdcard/FIRST/intake}. Record collecting nothing (standing still, driving,
 * on the floor, against a flower) as well as balls.
 *
 * <p>It still builds the whole robot ({@code Robot.fromHardwareMap}), so the robot
 * configuration must name every device, {@code "transfer"} and {@code "outtake"} included,
 * even though this OpMode never uses them; a missing one stops it at INIT.
 */
@TeleOp(name = "Intake Test", group = "BIOBUZZ")
public class NoShootTeleOp extends LinearOpMode {

    private static final double SNAP_TIMEOUT_MS = 1500;

    /** About 5 minutes; past it, recording stops rather than fill the memory. */
    private static final int MAX_LOG_CHARS = 4_000_000;

    // Built in memory and written at STOP: a file write would stall the loop.
    private final StringBuilder log =
            new StringBuilder(
                    "ms,intake_power,intake_ticks_per_s,norm_12v,baseline,pickups,held,load,"
                            + "transfer_power,transfer_ticks_per_s,volts,marks\n");
    private int marks;

    @Override
    public void runOpMode() {
        Scheduler.reset();                      // MANDATORY — the Scheduler's state is static

        Robot robot = Robot.fromHardwareMap(hardwareMap)
                .withTelemetry(PanelsTelemetry.INSTANCE.getTelemetry(), telemetry);
        IntakeControls intakeControls = new IntakeControls(robot.intake);
        // First, so it is on the Driver Station's screen without scrolling.
        robot.withStatus(() -> "ROBOT HOLDS: " + robot.intake.estimatedHeld() + "  ("
                + robot.intake.pickups() + " counted in, " + robot.intake.load() + ")"
                + "\nYOU MARKED: " + marks + "  (X as each ball goes in)\n"
                + intakeControls.guide(opModeInInit()));
        robot.follower.setPose(Pose.zero());

        // Built once, before the match: it reads the gamepad through suppliers each cycle.
        Command driverControl = robot.drive.teleopDrive(
                () -> -gamepad1.left_stick_y,
                () -> -gamepad1.left_stick_x,
                () -> -gamepad1.right_stick_x,
                true);
        Command collect = robot.intake.collect();
        Command eject = robot.intake.eject();

        while (opModeInInit()) {
            intakeControls.selectLayout(gamepad1);
            robot.initCycle();
        }

        robot.follower.update();
        driverControl.schedule();

        while (opModeIsActive()) {
            // Gamepad-triggered scheduling is the TeleOp equivalent of a routine (§8.3).
            // Needs Foresight to hold a heading; before AutoTune the snap would just freeze the
            // drive for SNAP_TIMEOUT_MS.
            if (gamepad1.aWasPressed() && Constants.canFollowPaths()) {
                Timeouts.limit(robot.drive.turnTo(0), SNAP_TIMEOUT_MS).schedule();
            }
            intakeControls.update(gamepad1);
            // Eject first: on its release it cancels before collect reschedules, so letting go
            // of eject while still holding collect drops straight back into collecting.
            whileHeld(eject, gamepad1.left_bumper);
            whileHeld(collect, gamepad1.right_bumper && !gamepad1.left_bumper);
            if (gamepad1.xWasPressed()) marks++;
            robot.cycle();
            record(robot);
        }

        Scheduler.reset();
        robot.stop();
        saveLog();
    }

    private void record(Robot robot) {
        if (log.length() > MAX_LOG_CHARS) return;
        // Appended piecewise: String.format every cycle would feed the garbage collector.
        log.append(System.nanoTime() / 1_000_000).append(',')
                .append(robot.intake.power()).append(',')
                .append(Math.round(robot.intake.velocity())).append(',')
                .append(Math.round(robot.intake.normalizedSpeed())).append(',')
                .append(Math.round(robot.intake.baseline())).append(',')   // NaN → 0
                .append(robot.intake.pickups()).append(',')
                .append(robot.intake.estimatedHeld()).append(',')
                .append(robot.intake.load()).append(',')
                .append(robot.transfer.power()).append(',')
                .append(Math.round(robot.transfer.velocity())).append(',')
                .append(Math.round(robot.battery.volts() * 100) / 100.0).append(',')
                .append(marks).append('\n');
    }

    private void saveLog() {
        if (log.indexOf("\n") == log.length() - 1) return;     // only the header
        File dir = new File(AppUtil.FIRST_FOLDER, "intake");
        AppUtil.getInstance().ensureDirectoryExists(dir);
        File file = new File(dir, String.format(Locale.US, "intake-%1$tm%1$td-%1$tH%1$tM%1$tS.csv",
                System.currentTimeMillis()));
        ReadWriteFile.writeFile(file, log.toString());
        RobotLog.ii("INTAKE_LOG", "wrote %s", file);
    }

    /** Level-triggered binding: {@code command} is scheduled exactly while {@code held}. */
    private static void whileHeld(Command command, boolean held) {
        if (held && !command.isScheduled()) command.schedule();
        else if (!held && command.isScheduled()) command.cancel();
    }
}

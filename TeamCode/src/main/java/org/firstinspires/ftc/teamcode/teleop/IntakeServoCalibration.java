package org.firstinspires.ftc.teamcode.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

import java.util.Locale;

/**
 * Calibrates the intake and ramp servo presets on the robot. Drives like {@link DriveTeleOp}.
 *
 * <ul>
 *   <li>Use dpad up/down to select and apply a preset. Hold the right trigger to collect and
 *       drive onto a game element. Step the preset with dpad left/right (fine) or the bumpers
 *       (coarse) until pickup works. Hold the left trigger to eject between attempts.
 *       Eject takes priority when both triggers are held.</li>
 *   <li>Press X to check the flower position and B to check the wall position. Press A to
 *       reapply the selected preset.</li>
 *   <li>Paste the printed declarations into {@link Intake}. Telemetry marks presets changed
 *       since init with an asterisk. Press Y to log all five declarations
 *       ({@code adb logcat | grep INTAKE_SERVO_PRESET}).</li>
 * </ul>
 *
 * <p>Edits stay in memory after the OpMode exits. Paste the declarations into {@link Intake}
 * to keep them after a restart.
 */
@Configurable
@TeleOp(name = "Calibrate: Intake Servos", group = "BIOBUZZ Test")
public class IntakeServoCalibration extends LinearOpMode {

    public static double FINE_STEP = 0.005;
    public static double COARSE_STEP = 0.05;

    private static final String LOG_TAG = "INTAKE_SERVO_PRESET";
    private static final IntakeServoPreset[] PRESETS = IntakeServoPreset.values();

    private final double[] initialPositions = new double[PRESETS.length];
    private int selected;

    @Override
    public void runOpMode() {
        Scheduler.reset();

        selected = 0;
        for (IntakeServoPreset preset : PRESETS) {
            initialPositions[preset.ordinal()] = preset.position();
        }

        Robot robot = Robot.fromHardwareMap(hardwareMap)
                .withTelemetry(PanelsTelemetry.INSTANCE.getTelemetry(), telemetry);
        Intake intake = robot.intake;
        robot.withStatus(() -> status(intake));
        robot.follower.setPose(Pose.zero());

        Command driverControl = robot.drive.teleopDrive(
                () -> -gamepad1.left_stick_y,
                () -> -gamepad1.left_stick_x,
                () -> -gamepad1.right_stick_x,
                true);
        Command collect = intake.collect();
        Command eject = intake.eject();
        Command flower = intake.setFlower();
        Command wall = intake.setWall();

        try {
            while (opModeInInit()) {
                robot.initCycle();
            }
            if (isStopRequested()) return;

            robot.follower.update();
            driverControl.schedule();

            while (opModeIsActive()) {
                if (gamepad1.xWasPressed()) flower.schedule();
                if (gamepad1.bWasPressed()) wall.schedule();
                updatePreset(intake);
                if (gamepad1.yWasPressed()) logPresets();

                boolean ejectHeld = gamepad1.left_trigger > 0.5;
                whileHeld(eject, ejectHeld);
                whileHeld(collect, gamepad1.right_trigger > 0.5 && !ejectHeld);
                robot.cycle();
            }
        } finally {
            Scheduler.reset();
            robot.stop();
        }
    }

    private void updatePreset(Intake intake) {
        int direction = (gamepad1.dpadDownWasPressed() ? 1 : 0)
                - (gamepad1.dpadUpWasPressed() ? 1 : 0);
        selected = Math.floorMod(selected + direction, PRESETS.length);
        IntakeServoPreset preset = PRESETS[selected];

        int fine = (gamepad1.dpadRightWasPressed() ? 1 : 0)
                - (gamepad1.dpadLeftWasPressed() ? 1 : 0);
        int coarse = (gamepad1.rightBumperWasPressed() ? 1 : 0)
                - (gamepad1.leftBumperWasPressed() ? 1 : 0);
        boolean nudged = fine != 0 || coarse != 0;
        if (nudged) preset.nudge(fine * FINE_STEP + coarse * COARSE_STEP);
        if (gamepad1.aWasPressed() || direction != 0 || nudged) preset.command(intake).schedule();
    }

    private String status(Intake intake) {
        StringBuilder status = new StringBuilder();
        StringBuilder declarations = new StringBuilder();
        for (IntakeServoPreset preset : PRESETS) {
            double position = preset.position();
            boolean changed = Double.compare(position, initialPositions[preset.ordinal()]) != 0;
            status.append(String.format(Locale.US, "%s%s = %.3f%s\n",
                    preset.ordinal() == selected ? "> " : "  ", preset.name(), position,
                    changed ? " *" : ""));
            if (changed) declarations.append('\n').append(preset.declaration(position));
        }
        status.append(String.format(Locale.US, "Commanded intake %.3f | ramp %.3f | power %.2f\n",
                intake.intakeServoPosition(), intake.rampPosition(), intake.power()));
        status.append("Dpad ↑↓ select ←→ fine | LB/RB coarse\n"
                + "LT eject | RT collect | X flower | B wall | A apply | Y log");
        return status.append(declarations).toString();
    }

    private static void logPresets() {
        for (IntakeServoPreset preset : PRESETS) {
            RobotLog.ii(LOG_TAG, preset.declaration(preset.position()));
        }
    }

    /** Level-triggered binding: keep the command scheduled while the trigger is held. */
    private static void whileHeld(Command command, boolean held) {
        if (held && !command.isScheduled()) command.schedule();
        else if (!held && command.isScheduled()) command.cancel();
    }
}

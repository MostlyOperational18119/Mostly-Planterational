package org.firstinspires.ftc.teamcode.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.vision.LimelightSource;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.TreeSet;

/**
 * Inventories the active configuration at init and exercises one actuator at a time on a
 * new robot. Run with the drive wheels off the ground and the mechanisms clear.
 *
 * <p>Gamepad 1: D-pad up/down selects a device. Left stick Y powers a motor or CR servo,
 * A reverses it for this run, and B zeros all motors and CR servos. Center the relevant
 * stick after START, a selection change, A, or B to resume stick control.
 *
 * <p>For a positional servo, right stick Y nudges at up to 0.3 position units per second,
 * LB/RB step −/+0.01, and X commands 0.5. Selecting a servo leaves it untouched. The first
 * nudge starts from the SDK's last commanded position (0.5 if unavailable). Displayed servo
 * position is the command sent by this OpMode; there is no physical position feedback.
 *
 * <p>Press Y to zero the Pinpoint and recalibrate its IMU with the robot still. Watch its
 * raw counts while pushing the robot by hand. The Limelight reports tags from its active
 * pipeline. This diagnostic talks directly to the devices so any configuration can run it.
 */
@Configurable
@TeleOp(name = "Bringup: Hardware Check", group = "Bringup")
public class HardwareCheck extends LinearOpMode {

    public static volatile double MAX_POWER = 0.5;

    private static final double STICK_DEADBAND = 0.05;
    private static final double SERVO_RATE = 0.3;
    private static final double SERVO_STEP = 0.01;
    private static final int TELEMETRY_INTERVAL_MS = 100;

    @Override
    public void runOpMode() {
        List<HardwareDevice> actuators = new ArrayList<>();
        actuators.addAll(hardwareMap.getAll(DcMotorEx.class));
        actuators.addAll(hardwareMap.getAll(CRServo.class));
        actuators.addAll(hardwareMap.getAll(Servo.class));

        List<HardwareDevice> inventory = new ArrayList<>();
        Map<HardwareDevice, String> names = new HashMap<>();
        Set<String> configuredNames = new HashSet<>();
        // The SDK's default iterator initializes every I2C driver. Inventory only needs
        // metadata, so use its non-initializing iterator and look up the test sensors below.
        for (HardwareDevice device : hardwareMap.unsafeIterable()) {
            Set<String> aliases = hardwareMap.getNamesOf(device);
            inventory.add(device);
            names.put(device, String.join(", ", new TreeSet<>(aliases)));
            configuredNames.addAll(aliases);
            if (device instanceof DcMotor && !(device instanceof DcMotorEx)) {
                actuators.add(device);
            }
        }
        Comparator<HardwareDevice> byName = Comparator.comparing(names::get);
        inventory.sort(byName);
        actuators.sort(byName);

        Limelight3A limelight = null;
        boolean startedLimelight = false;
        try {
            stopPoweredDevices(actuators);
            for (HardwareDevice device : actuators) {
                if (device instanceof DcMotor) {
                    // Open-loop power lets the motor run even if its encoder is unplugged.
                    ((DcMotor) device).setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                }
            }
            Map<String, String> hubNames = new HashMap<>();
            for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
                hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
                hubNames.put(hub.getConnectionInfo(), names.get(hub) + " #" + hub.getModuleAddress());
            }

            GoBildaPinpointDriver pinpoint = findDevice(GoBildaPinpointDriver.class,
                    Constants.localizerConfig.name.get(), byName);
            limelight = findDevice(Limelight3A.class, LimelightSource.NAME, byName);
            if (limelight != null && !limelight.isRunning()) {
                limelight.start();
                startedLimelight = true;
            }

            telemetry.setMsTransmissionInterval(TELEMETRY_INTERVAL_MS);
            showInventory(inventory, names, hubNames, configuredNames);
            waitForStart();
            // Drain init presses without resetting the SDK's held-button state.
            gamepad1.dpadUpWasPressed();
            gamepad1.dpadDownWasPressed();
            gamepad1.aWasPressed();
            gamepad1.bWasPressed();
            gamepad1.xWasPressed();
            gamepad1.yWasPressed();
            gamepad1.leftBumperWasPressed();
            gamepad1.rightBumperWasPressed();
            checkHardware(actuators, names, pinpoint, limelight);
        } finally {
            // The SDK interrupts this thread on STOP. Allow the zero writes to reach the hubs.
            boolean interrupted = Thread.interrupted();
            try {
                stopPoweredDevices(actuators);
            } finally {
                if (startedLimelight) limelight.stop();
                if (interrupted) Thread.currentThread().interrupt();
            }
        }
    }

    private <T extends HardwareDevice> T findDevice(Class<T> type, String preferredName,
                                                    Comparator<HardwareDevice> byName) {
        T named = hardwareMap.tryGet(type, preferredName);
        if (named != null) return named;
        return hardwareMap.getAll(type).stream().min(byName).orElse(null);
    }

    private void showInventory(List<HardwareDevice> inventory, Map<HardwareDevice, String> names,
                               Map<String, String> hubNames, Set<String> configuredNames) {
        MecanumConfig drive = Constants.drivetrainConfig;
        List<String> missing = new ArrayList<>(Arrays.asList(
                drive.frontLeftName.get(), drive.frontRightName.get(),
                drive.backLeftName.get(), drive.backRightName.get(),
                "intake", "intakeServo", "ramp", // Intake.fromHardwareMap
                "transfer", "outtake", "outGate", // Transfer/Outtake/OutGate.fromHardwareMap
                Constants.localizerConfig.name.get(), LimelightSource.NAME));
        missing.removeAll(configuredNames);

        telemetry.addLine("Configured hardware");
        telemetry.addData("Missing team names", missing.isEmpty() ? "none" : String.join(", ", missing));
        double voltage = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double reading = sensor.getVoltage();
            if (reading > 0) voltage = Math.min(voltage, reading);
        }
        if (Double.isFinite(voltage)) telemetry.addData("Battery", "%.2f V", voltage);
        else telemetry.addData("Battery", "unavailable");

        for (HardwareDevice device : inventory) {
            telemetry.addData(names.get(device), "%s | %s", device.getClass().getSimpleName(),
                    location(device, hubNames));
        }
        telemetry.update();
    }

    private static String location(HardwareDevice device, Map<String, String> hubNames) {
        if (device instanceof LynxModule) {
            LynxModule hub = (LynxModule) device;
            String role = hub.isParent() ? "parent" : "child";
            if (hub.isParent() && hub.getSerialNumber().isEmbedded()) role += ", Control Hub";
            return "#" + hub.getModuleAddress() + " " + role;
        }
        if (device instanceof DcMotor) {
            DcMotor motor = (DcMotor) device;
            return port(motor.getController(), motor.getPortNumber(), hubNames);
        }
        if (device instanceof CRServo) {
            CRServo servo = (CRServo) device;
            return port(servo.getController(), servo.getPortNumber(), hubNames);
        }
        if (device instanceof Servo) {
            Servo servo = (Servo) device;
            return port(servo.getController(), servo.getPortNumber(), hubNames);
        }
        return device.getConnectionInfo();
    }

    private static String port(HardwareDevice controller, int port, Map<String, String> hubNames) {
        // Lynx controllers report the same connection string as their module.
        String connection = controller.getConnectionInfo();
        return hubNames.getOrDefault(connection, connection) + " port " + port;
    }

    private void checkHardware(List<HardwareDevice> actuators, Map<HardwareDevice, String> names,
                               GoBildaPinpointDriver pinpoint, Limelight3A limelight) {
        Map<Servo, Double> servoCommands = new HashMap<>();
        int index = 0;
        HardwareDevice selected = actuators.isEmpty() ? null : actuators.get(index);
        boolean stickReady = false;
        long lastLoop = System.nanoTime();
        long nextTelemetry = lastLoop;
        while (opModeIsActive()) {
            long now = System.nanoTime();
            // A slow I2C read or paused loop should never produce a large servo step.
            double dt = Math.min((now - lastLoop) * 1e-9, 0.05);
            lastLoop = now;
            int step = (gamepad1.dpadDownWasPressed() ? 1 : 0) - (gamepad1.dpadUpWasPressed() ? 1 : 0);
            boolean stopPressed = gamepad1.bWasPressed();
            boolean reverse = gamepad1.aWasPressed();
            boolean center = gamepad1.xWasPressed();
            int servoStep = (gamepad1.rightBumperWasPressed() ? 1 : 0)
                    - (gamepad1.leftBumperWasPressed() ? 1 : 0);

            double power = 0;
            if (stopPressed || gamepad1.b) {
                stopPoweredDevices(actuators);
                stickReady = false;
            } else if (step != 0 && actuators.size() > 1) {
                if (selected instanceof DcMotorSimple) ((DcMotorSimple) selected).setPower(0);
                index = Math.floorMod(index + step, actuators.size());
                selected = actuators.get(index);
                stickReady = false;
            } else if (selected instanceof DcMotorSimple) {
                DcMotorSimple motor = (DcMotorSimple) selected;
                double stick = stickInput(-gamepad1.left_stick_y);
                if (reverse) {
                    motor.setPower(0);
                    motor.setDirection(motor.getDirection().inverted());
                    stickReady = false;
                }
                stickReady |= stick == 0;
                double maxPower = MAX_POWER;
                if (stickReady && Double.isFinite(maxPower)) {
                    power = stick * Range.clip(maxPower, 0, 1);
                }
                motor.setPower(power);
            } else if (selected instanceof Servo) {
                double stick = stickInput(-gamepad1.right_stick_y);
                stickReady |= stick == 0;
                double nudge = (stickReady ? stick * SERVO_RATE * dt : 0) + servoStep * SERVO_STEP;
                moveServo((Servo) selected, servoCommands, center, nudge);
            }

            boolean resetPinpoint = gamepad1.yWasPressed();
            if (pinpoint != null) {
                if (resetPinpoint) pinpoint.resetPosAndIMU();
                pinpoint.update(); // An I2C read each loop is acceptable for this bring-up tool.
            }
            if (now >= nextTelemetry) {
                showRunTelemetry(actuators, names, selected, power, servoCommands, pinpoint, limelight);
                nextTelemetry = now + TELEMETRY_INTERVAL_MS * 1_000_000L;
            }
        }
    }

    private static double stickInput(double stick) {
        return Math.abs(stick) > STICK_DEADBAND ? Range.clip(stick, -1, 1) : 0;
    }

    private static void moveServo(Servo servo, Map<Servo, Double> commands, boolean center,
                                  double nudge) {
        if (!center && nudge == 0) return;
        Double previous = commands.get(servo);
        double position = 0.5;
        if (!center) {
            double base = previous != null ? previous : servo.getPosition();
            if (Double.isFinite(base)) position = base;
            position = Range.clip(position + nudge, 0, 1);
        }
        if (previous == null || position != previous) {
            servo.setPosition(position);
            commands.put(servo, position);
        }
    }

    private void showRunTelemetry(List<HardwareDevice> actuators, Map<HardwareDevice, String> names,
                                  HardwareDevice selected, double power, Map<Servo, Double> servoCommands,
                                  GoBildaPinpointDriver pinpoint, Limelight3A limelight) {
        if (selected == null) {
            telemetry.addLine("No motors or servos configured");
        } else {
            String type = selected instanceof DcMotor ? "motor"
                    : selected instanceof CRServo ? "CR servo" : "servo";
            telemetry.addData("Selected", "%s (%s)", names.get(selected), type);
        }
        if (selected instanceof DcMotorSimple) {
            telemetry.addData("Power", "%+.2f | %s", power, ((DcMotorSimple) selected).getDirection());
        }
        if (selected instanceof DcMotorEx) {
            DcMotorEx motor = (DcMotorEx) selected;
            telemetry.addData("Encoder", "%d ticks | %.0f ticks/s | %.2f A",
                    motor.getCurrentPosition(), motor.getVelocity(), motor.getCurrent(CurrentUnit.AMPS));
        } else if (selected instanceof DcMotor) {
            telemetry.addData("Encoder", "%d ticks", ((DcMotor) selected).getCurrentPosition());
        } else if (selected instanceof Servo) {
            Double position = servoCommands.get(selected);
            if (position == null) telemetry.addData("Commanded", "waiting for input");
            else telemetry.addData("Commanded", "%.3f", position);
        }

        List<String> options = new ArrayList<>();
        for (HardwareDevice device : actuators) {
            String name = names.get(device);
            options.add(device == selected ? "[" + name + "]" : name);
        }
        if (!options.isEmpty()) telemetry.addData("Devices", String.join(" · ", options));

        if (pinpoint == null) {
            telemetry.addData("Pinpoint", "not configured");
        } else {
            telemetry.addData("Pinpoint", "%s | X %d Y %d ticks | %.1f°",
                    pinpoint.getDeviceStatus(), pinpoint.getEncoderX(), pinpoint.getEncoderY(),
                    pinpoint.getHeading(AngleUnit.DEGREES));
        }
        showLimelight(limelight);
        telemetry.addLine("↑/↓ select | L stick power | A reverse | B stop");
        telemetry.addLine("R stick servo | LB− RB+ | X center | Y reset (still)");
        telemetry.update();
    }

    private void showLimelight(Limelight3A limelight) {
        if (limelight == null) {
            telemetry.addData("Limelight", "not configured");
            return;
        }
        boolean connected = limelight.isConnected();
        LLResult result = limelight.getLatestResult();
        boolean valid = result != null && result.isValid();
        List<Integer> tags = new ArrayList<>();
        if (valid) {
            for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                tags.add(tag.getFiducialId());
            }
        }
        telemetry.addData("Limelight", "%s | last frame %s | tags %s",
                connected ? "connected" : "offline", valid ? "valid" : "invalid", tags);
    }

    private static void stopPoweredDevices(List<HardwareDevice> actuators) {
        for (HardwareDevice device : actuators) {
            if (device instanceof DcMotorSimple) ((DcMotorSimple) device).setPower(0);
        }
    }
}

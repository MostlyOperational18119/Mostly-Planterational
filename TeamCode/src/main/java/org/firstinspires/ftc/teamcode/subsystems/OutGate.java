package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.util.Subsystem;
import org.firstinspires.ftc.teamcode.util.WriteGate;

/**
 * The out gate: one servo, {@code "outGate"} in the hardware configuration (Control Hub servo
 * port 5), turning a 3D-printed blocker between {@link #CLOSED_POSITION} and
 * {@link #OPEN_POSITION}. Closed, it stops the pollen that the idling {@link Transfer} carries
 * up from overflowing out through the flywheel. It opens only to shoot:
 * {@code ShootingRoutines.feed} opens it once the flywheel and the transfer are both up to
 * speed.
 *
 * <p>Like {@link Intake}'s servos, the constructor sends it to {@link #CLOSED_POSITION} at
 * once, so it closes during init rather than sitting limp until the first loop. After that,
 * commands set the setpoint and {@link #write()} flushes it, gated, in phase 5.
 *
 * <p>{@link #open()} holds the gate open for as long as it is scheduled and closes it when it
 * ends, however it ends, so outside TeleOp it sits under a {@code deadline}, a {@code race} or
 * {@link org.firstinspires.ftc.teamcode.util.Timeouts#limit} (rule 4).
 */
@Configurable
public class OutGate implements Subsystem {

    // Panels-editable; read when a command starts, so an edit applies on the next shot.
    // Replacement gate servo calibrated with Calibrate: Outtake Gate.
    public static double CLOSED_POSITION = 0.74;
    public static double OPEN_POSITION = 0.9;

    private final Servo servo;
    private final WriteGate positionGate = new WriteGate(WriteGate.SERVO_POSITION);

    // --- setpoint, mutated by commands in phase 4 ---
    private boolean open;
    private double position;

    /** The competition path: the lookup, at init. */
    public static OutGate fromHardwareMap(HardwareMap hardwareMap) {
        return new OutGate(hardwareMap.get(Servo.class, "outGate"));
    }

    /** Closes the gate at once — construction is at init. */
    public OutGate(Servo servo) {
        this.servo = servo;
        set(false);
        if (positionGate.changed(position)) servo.setPosition(position);
    }

    @Override
    public void read() {
        // A servo reports nothing back.
    }

    @Override
    public void write() {
        if (positionGate.changed(position)) servo.setPosition(position);
    }

    @Override
    public void telemetry(TelemetryManager t) {
        t.addLine(String.format("outGate: %s (%.3f)", open ? "OPEN" : "closed", position));
    }

    @Override
    public void stop() {
        // Safe state is closed, so an open gate does not outlast the OpMode.
        set(false);
        positionGate.invalidate();
        servo.setPosition(position);
    }

    // --- queries: safe in phase 4 ---

    public boolean isOpen() {
        return open;
    }

    public double position() {
        return position;
    }

    // --- commands ---

    /** Holds the gate open while scheduled; closes it on any end. */
    public CommandBuilder open() {
        return Command.build()
                .setStart(() -> set(true))
                .setDone(() -> false)
                .setEnd(endCondition -> set(false))
                .requiring(this);
    }

    /** Closes the gate and, by taking the requirement, ends whatever held it open. */
    public CommandBuilder close() {
        return Commands.instant(() -> set(false)).requiring(this);
    }

    private void set(boolean open) {
        this.open = open;
        position = open ? OPEN_POSITION : CLOSED_POSITION;
    }
}

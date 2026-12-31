package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.util.Subsystem;
import org.firstinspires.ftc.teamcode.util.WriteGate;

import java.util.function.DoubleSupplier;

/**
 * The transfer: one open-loop motor, {@code "transfer"} in the hardware configuration, that
 * carries pollen up from the intake and feeds it into the {@link Outtake} flywheel from
 * underneath.
 *
 * <p>Same shape as {@link Intake} — a power setpoint that commands set and {@link #write()}
 * flushes, gated, in phase 5 — except that with no command running it does not stop: it
 * <b>idles at {@link #IDLE_POWER}</b>, carrying pollen up against the closed {@link OutGate}
 * so it is queued for the next shot. The idle starts on the first write after START (the init
 * loop writes nothing) and ends only at {@link #stop()}.
 *
 * <p>{@link #feed()} and {@link #reverse()} run for as long as they are scheduled and drop back
 * to the idle when they end, so outside TeleOp they sit under a {@code deadline}, a
 * {@code race} or {@link org.firstinspires.ftc.teamcode.util.Timeouts#limit} (rule 4).
 *
 * <p>{@code ShootingRoutines.feed} starts {@link #feed()} in the same cycle as it opens the
 * {@link OutGate}, once the flywheel is at speed.
 */
@Configurable
public class Transfer implements Subsystem {

    /**
     * REVERSE so that {@link #feed()} is a positive power. Flip this, not the power signs, if
     * the transfer runs backwards.
     */
    private static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.FORWARD;

    // Panels-editable; a command reads them when it starts, so an edit applies on the next press.
    public static double FEED_POWER = 0.65;
    /** Always running, with no command: holds pollen against the closed gate. */
    public static double IDLE_POWER = 0.1;
    public static double REVERSE_POWER = -0.6;

    private final DcMotorEx motor;
    private final WriteGate powerGate = new WriteGate(WriteGate.MOTOR_POWER);

    // --- state, refreshed in read() ---
    private double velocity;

    // --- setpoint, mutated by commands in phase 4 ---
    /** Whether a command is driving the motor; otherwise it idles at {@link #IDLE_POWER}. */
    private boolean commanded;
    private double power;

    /** The competition path: the lookup and one-time motor configuration, at init. */
    public static Transfer fromHardwareMap(HardwareMap hardwareMap) {
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, "transfer");
        motor.setDirection(DIRECTION);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        return new Transfer(motor);
    }

    public Transfer(DcMotorEx motor) {
        this.motor = motor;
    }

    @Override
    public void read() {
        // Open loop; recorded by "Intake Test" to see whether a waiting pollen shows as a slower
        // idle. Nothing acts on it yet.
        velocity = motor.getVelocity();     // ticks/s, bulk-cached
    }

    @Override
    public void write() {
        double p = power();
        if (powerGate.changed(p)) motor.setPower(p);
    }

    @Override
    public void telemetry(TelemetryManager t) {
        t.addLine(String.format("transfer: power %.2f%s  %.0f ticks/s", power(),
                commanded ? "" : " (idle)", velocity));
    }

    @Override
    public void stop() {
        commanded = true;       // holds the zero below, not the idle
        power = 0;
        powerGate.invalidate();
        motor.setPower(0);
    }

    // --- queries: safe in phase 4 ---

    /** Motor encoder speed, ticks/s; 0 with no encoder cable. */
    public double velocity() {
        return velocity;
    }

    /** The power the motor is set to: the command's, or {@link #IDLE_POWER} with none. */
    public double power() {
        return commanded ? power : IDLE_POWER;
    }

    /** A command is driving it — feeding, reversing, any {@code run} — not idling. */
    public boolean running() {
        return commanded && power != 0;
    }

    // --- commands ---

    /** Carries pollen up into the flywheel until the command ends. */
    public CommandBuilder feed() {
        return run(() -> FEED_POWER);
    }

    /** Runs the transfer back down towards the intake until the command ends. */
    public CommandBuilder reverse() {
        return run(() -> REVERSE_POWER);
    }

    /** Holds {@code power} while scheduled; back to the idle on any end. */
    public CommandBuilder run(double power) {
        return run(() -> power);
    }

    /** {@link #run(double)} with the power read each time the command starts. */
    public CommandBuilder run(DoubleSupplier power) {
        return Command.build()
                .setStart(() -> command(power.getAsDouble()))
                .setDone(() -> false)
                .setEnd(endCondition -> idle())
                .requiring(this);
    }

    private void command(double power) {
        commanded = true;
        this.power = power;
    }

    private void idle() {
        commanded = false;
    }

    /**
     * Back to the idle and, by taking the requirement, ends whatever was running it. Not
     * named {@code stop()}: that is {@link Subsystem#stop()}, the OpMode-exit safe state.
     */
    public CommandBuilder off() {
        return Commands.instant(this::idle).requiring(this);
    }
}

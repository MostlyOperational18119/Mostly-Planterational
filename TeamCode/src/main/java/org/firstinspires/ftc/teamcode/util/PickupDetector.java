package org.firstinspires.ftc.teamcode.util;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Counts balls going through the intake from the dips they make in its motor's speed, as
 * {@code ShootingRoutines.shotsDone} does with the flywheel.
 *
 * <p>The intake runs open loop, so there is no target speed to dip below: its free speed moves
 * with the battery. The reference is instead a <b>baseline</b>, a running average of the speed
 * outside dips. A dip starts {@link #DIP_FRACTION} below it and ends at half that; it counts as
 * a pickup when it <em>ends</em>, so a jam (which does not end) never counts. After
 * {@link #MAX_DIP_MS} the baseline starts over from the current speed.
 *
 * <p>Known limits: the one motor drives two tubing rollers and then two rows of wheels, so one
 * ball may dip the speed at each and count several times; a ball taken in during {@link #SPIN_UP_MS} is missed, two balls close
 * enough to make one dip count once, and anything else that loads the rollers (the floor, a
 * flower, the battery sagging as the drive accelerates) can look like a ball.
 *
 * <p><b>The thresholds are guesses</b> until traces from the "Intake Test" OpMode are in.
 *
 * <p>Time is passed in and there are no SDK imports, so it is unit-testable as-is.
 */
@Configurable
public final class PickupDetector {

    /** After the motor's power changes, its speed is ignored for this long. */
    public static double SPIN_UP_MS = 400;
    /** A dip starts this fraction below the baseline, and ends at half of it. */
    public static double DIP_FRACTION = 0.15;
    /** A shorter dip is noise. */
    public static double MIN_DIP_MS = 20;
    /** A longer dip is a jam or a lasting change of load, not a ball. */
    public static double MAX_DIP_MS = 800;
    /** Time constant of the baseline's average. */
    public static double BASELINE_MS = 500;
    /** Ticks/s; slower than this once spun up means no encoder signal (or a stalled motor). */
    public static double MIN_SPEED = 100;

    private double power;
    private long powerSince;
    private long lastNanos;
    private double baseline = Double.NaN;
    private double dip;
    private boolean inDip;
    private long dipSince;
    private boolean noSignal;
    private int pickups;

    /**
     * Call once per cycle.
     *
     * @param power    what the motor is running at; only collecting (positive) power counts
     * @param velocity encoder ticks/s, either sign
     */
    public void update(long nowNanos, double power, double velocity) {
        double elapsedMs = (nowNanos - lastNanos) / 1e6;
        lastNanos = nowNanos;
        if (power != this.power) {
            this.power = power;
            powerSince = nowNanos;
            restart();
            noSignal = false;
        }
        if (power <= 0 || nowNanos - powerSince < SPIN_UP_MS * 1e6) return;

        double speed = Math.abs(velocity);
        if (Double.isNaN(baseline)) {
            noSignal = speed < MIN_SPEED;
            if (!noSignal) baseline = speed;
            return;
        }
        dip = 1 - speed / baseline;
        if (inDip) {
            double dipMs = (nowNanos - dipSince) / 1e6;
            if (dipMs > MAX_DIP_MS) {
                restart();
            } else if (dip < DIP_FRACTION / 2) {
                inDip = false;
                if (dipMs >= MIN_DIP_MS) pickups++;
            }
        } else if (dip > DIP_FRACTION) {
            inDip = true;
            dipSince = nowNanos;
        } else {
            baseline += (speed - baseline) * (1 - Math.exp(-elapsedMs / BASELINE_MS));
        }
    }

    private void restart() {
        baseline = Double.NaN;
        dip = 0;
        inDip = false;
    }

    /** Pickups since construction; never reset, so compare two readings to count over a time. */
    public int pickups() {
        return pickups;
    }

    /** The free speed dips are measured from, ticks/s; NaN when not running or spinning up. */
    public double baseline() {
        return baseline;
    }

    /** How far below the baseline the speed is now, as a fraction; negative above it. */
    public double dip() {
        return dip;
    }

    /** Running and spun up, but the encoder reads nothing: unplugged, or the motor is stalled. */
    public boolean noSignal() {
        return noSignal;
    }
}

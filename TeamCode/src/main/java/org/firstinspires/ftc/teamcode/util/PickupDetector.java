package org.firstinspires.ftc.teamcode.util;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Tracks pollen entering the intake from its motor encoder speed, calibrated against real robot
 * traces (2026-12-31).
 *
 * <p>Because the intake runs open loop, speed shifts with battery voltage; every sample is first
 * normalized to 12 V and {@code COLLECT_POWER = 0.8}. On the robot, the signal has two parts:
 * <ul>
 *   <li><b>Transient dips:</b> Ball 1 passes cleanly into the transfer tube (~13% dip for ~320 ms,
 *       then recovers near free speed) and Ball 3 dips ~13% off the loaded plateau.</li>
 *   <li><b>Sustained load steps:</b> Once 2+ balls queue behind the closed gate, they press
 *       continuously against the intake-driven compliant wheels, dropping normalized speed ~42%
 *       ({@link Load#LOADED}, ~1050 ticks/s) and ~49–57% when full ({@link Load#FULL},
 *       785–925 ticks/s), compared to a flat ~1825 ticks/s when empty.</li>
 * </ul>
 *
 * <p>Combining dip/step counting with the fixed 12 V load bands handles both slow one-by-one
 * pickups (counting 1 → 2 → 3 → 4) and fast multi-ball bursts or restarts with balls already
 * inside (immediately reporting {@link Load#LOADED} / {@link Load#FULL}). Feeding (launching) and
 * ejecting are excluded and clear the held estimate.
 *
 * <p>Time and voltage are passed in with no SDK imports, so this class is unit-testable as-is.
 */
@Configurable
public final class PickupDetector {

    /** Sustained mechanical load on the intake rollers relative to {@link #FREE_SPEED_12V}. */
    public enum Load { EMPTY, LOADED, FULL }

    /** Reference power that {@link #FREE_SPEED_12V} was measured at. */
    private static final double REF_POWER = 0.8;
    private static final double NOMINAL_VOLTS = 12.0;
    private static final double LOAD_HYSTERESIS = 0.07;
    private static final double FULL_HYSTERESIS = 0.035;

    /** After the motor's power changes, its speed is ignored for this long. */
    public static double SPIN_UP_MS = 320;
    /** Measured empty intake speed at 12 V and 0.8 power, ticks/s (Runs 1–2: 1805–1845). */
    public static double FREE_SPEED_12V = 1825;
    /**
     * A transient dip starts this fraction below the running baseline, and ends at half of it.
     * Balls read as little as 7.8% here; with none entering, 750 ms averages move at most 1.7%.
     * This, {@link #STEP_FRACTION} and {@link #MAX_DIP_MS} sit mid-way in the range that counts
     * every recorded run right (4.5–7.5%, 6–7%, 750–800 ms; 2026-12-31 and 2027-01-02 logs).
     */
    public static double DIP_FRACTION = 0.06;
    /**
     * A sustained drop of at least this fraction (without stalling) counts as a load step. Judged
     * on the dip's <em>average</em>, not its last sample (the plateau jitters ±3%), against the
     * speed <em>before</em> the ball arrived, not the baseline when the dip opened: a ball that
     * eases in drags the baseline down with it first. On 2027-01-02 a fourth ball's 10.5% step
     * read 7.8% that way and was lost.
     */
    public static double STEP_FRACTION = 0.07;
    /** A shorter transient dip is noise. */
    public static double MIN_DIP_MS = 80;
    /** Past this duration, a non-stalled dip resolves as a permanent load step and re-baselines. */
    public static double MAX_DIP_MS = 775;
    /** Minimum time between consecutive counted pickups, preventing multi-stage double-counts. */
    public static double COOLDOWN_MS = 250;
    /** Time constant of the running baseline's EMA outside dips. */
    public static double BASELINE_MS = 500;
    /** Raw ticks/s; slower than this once spun up means no encoder signal (or a dead stall). */
    public static double MIN_SPEED = 100;
    /** Normalized speed fraction below which 2+ balls are continuously loading the intake. */
    public static double LOADED_FRACTION = 0.77;
    /** Normalized speed fraction below which the robot is full (4 balls). */
    public static double FULL_FRACTION = 0.525;
    /** Time speed must remain below {@link #LOADED_FRACTION} before latching {@link Load#LOADED}. */
    public static double LOAD_HOLD_MS = 120;
    /** Time speed must remain below {@link #FULL_FRACTION} before latching {@link Load#FULL}. */
    public static double FULL_HOLD_MS = 200;

    private double power;
    private long powerSince;
    private long lastNanos;
    private double normalizedSpeed;
    private double baseline = Double.NaN;
    /** The baseline when the speed was last at or above it: the plateau before a ball slows it. */
    private double plateau = Double.NaN;
    private double dip;
    private boolean inDip;
    private long dipSince;
    /** Normalized speeds over the current dip, all of it and its second half. */
    private double dipSum, dipLateSum;
    private int dipCount, dipLateCount;
    private long lastCountNanos = Long.MIN_VALUE;
    private boolean noSignal;
    private boolean loaded;
    private boolean full;
    private long loadedSince = -1;
    private long fullSince = -1;
    private int pickups;
    private int heldSinceClear;

    /** Convenience overload at nominal 12 V, not feeding. */
    public void update(long nowNanos, double power, double velocity) {
        update(nowNanos, power, velocity, NOMINAL_VOLTS, false);
    }

    /**
     * Call once per cycle.
     *
     * @param nowNanos monotonic timestamp, nanoseconds
     * @param power    commanded intake power; only positive (collecting) power counts
     * @param velocity encoder ticks/s, either sign
     * @param volts    battery voltage (falls back to 12 V if out of range)
     * @param feeding  true while launching/feeding a shot (excluded from counting; clears held)
     */
    public void update(long nowNanos, double power, double velocity, double volts, boolean feeding) {
        double elapsedMs = lastNanos == 0 ? 0 : Math.max(0, (nowNanos - lastNanos) / 1e6);
        lastNanos = nowNanos;

        if (feeding) {
            clearHeld();
            restartDip();
            normalizedSpeed = 0;
            return;
        }
        if (power < 0) {
            clearHeld();
        }
        if (power != this.power) {
            this.power = power;
            powerSince = nowNanos;
            restartDip();
            noSignal = false;
            loadedSince = -1;
            fullSince = -1;
        }
        if (power <= 0 || nowNanos - powerSince < SPIN_UP_MS * 1e6) {
            normalizedSpeed = 0;
            return;
        }

        double speed = Math.abs(velocity);
        if (speed < MIN_SPEED) {
            noSignal = true;
            normalizedSpeed = 0;
            restartDip();
            loadedSince = -1;
            fullSince = -1;
            return;
        }
        noSignal = false;

        double v = (volts > 6.0 && volts < 18.0) ? volts : NOMINAL_VOLTS;
        double norm = speed * (NOMINAL_VOLTS / v) * (REF_POWER / power);
        normalizedSpeed = norm;

        updateLoadState(nowNanos, norm);

        if (Double.isNaN(baseline)) {
            baseline = norm;
            plateau = norm;
            return;
        }

        dip = 1 - norm / baseline;
        if (inDip) {
            double dipMs = (nowNanos - dipSince) / 1e6;
            dipSum += norm;
            dipCount++;
            if (dipMs >= MAX_DIP_MS / 2) {
                dipLateSum += norm;
                dipLateCount++;
            }
            if (dipMs > MAX_DIP_MS) {
                double before = Math.max(baseline, plateau);
                if (1 - (dipSum / dipCount) / before >= STEP_FRACTION) countPickup(nowNanos);
                if (full) heldSinceClear = 4;
                // The new plateau: the dip's second half, past the plunge into it.
                baseline = dipLateCount > 0 ? dipLateSum / dipLateCount : norm;
                plateau = baseline;
                dip = 1 - norm / baseline;
                inDip = false;
            } else if (dip < DIP_FRACTION / 2) {
                inDip = false;
                if (dipMs >= MIN_DIP_MS) countPickup(nowNanos);
            }
        } else if (dip > DIP_FRACTION) {
            inDip = true;
            dipSince = nowNanos;
            dipSum = norm;
            dipCount = 1;
            dipLateSum = 0;
            dipLateCount = 0;
        } else {
            baseline += (norm - baseline) * (1 - Math.exp(-elapsedMs / BASELINE_MS));
            if (norm >= baseline) plateau = baseline;
            // Settled in the full band, not passing through it in a third ball's dip: remember
            // the four when they shift and FULL releases. None can leave without a feed or an
            // eject, and two that arrived together were counted as one.
            if (full && norm < FREE_SPEED_12V * FULL_FRACTION) heldSinceClear = 4;
        }
    }

    private void updateLoadState(long nowNanos, double norm) {
        if (!loaded) {
            if (norm < FREE_SPEED_12V * LOADED_FRACTION) {
                if (loadedSince < 0) loadedSince = nowNanos;
                if (nowNanos - loadedSince >= LOAD_HOLD_MS * 1e6) {
                    loaded = true;
                }
            } else {
                loadedSince = -1;
            }
        } else if (norm > FREE_SPEED_12V * (LOADED_FRACTION + LOAD_HYSTERESIS)) {
            loaded = false;
            loadedSince = -1;
        }

        if (!full) {
            if (norm < FREE_SPEED_12V * FULL_FRACTION) {
                if (fullSince < 0) fullSince = nowNanos;
                if (nowNanos - fullSince >= FULL_HOLD_MS * 1e6) {
                    full = true;
                }
            } else {
                fullSince = -1;
            }
        } else if (norm > FREE_SPEED_12V * (FULL_FRACTION + FULL_HYSTERESIS)) {
            full = false;
            fullSince = -1;
        }
    }

    private void countPickup(long nowNanos) {
        if (lastCountNanos != Long.MIN_VALUE
                && nowNanos - lastCountNanos < COOLDOWN_MS * 1e6) {
            return;
        }
        lastCountNanos = nowNanos;
        pickups++;
        if (heldSinceClear < 4) heldSinceClear++;
    }

    private void restartDip() {
        baseline = Double.NaN;
        plateau = Double.NaN;
        dip = 0;
        inDip = false;
    }

    /** Clears the held/load estimate (called automatically on eject or shot feed). */
    public void clearHeld() {
        heldSinceClear = 0;
        loaded = false;
        full = false;
        loadedSince = -1;
        fullSince = -1;
    }

    /** Pickups counted since construction; monotonic, so compare two readings over a window. */
    public int pickups() {
        return pickups;
    }

    /** Live estimate of balls currently held (0–4), fusing dips, load steps, and full state. */
    public int estimatedHeld() {
        if (full) return 4;
        return Math.min(4, loaded ? Math.max(heldSinceClear, 2) : heldSinceClear);
    }

    /** Current sustained intake load band. */
    public Load load() {
        return full ? Load.FULL : loaded ? Load.LOADED : Load.EMPTY;
    }

    /** True when normalized intake speed shows 2+ balls continuously pressing on the wheels. */
    public boolean isLoaded() {
        return loaded || full;
    }

    /** True when normalized intake speed shows a full robot (4 balls). */
    public boolean isFull() {
        return full;
    }

    /** Last speed normalized to 12 V and 0.8 power, ticks/s; 0 when idle or spinning up. */
    public double normalizedSpeed() {
        return normalizedSpeed;
    }

    /** Running baseline (12 V-normalized ticks/s); NaN when not running or spinning up. */
    public double baseline() {
        return baseline;
    }

    /** How far below the baseline the normalized speed is now, as a fraction; negative above it. */
    public double dip() {
        return dip;
    }

    /** Running and spun up, but the encoder reads nothing: unplugged, or the motor is stalled. */
    public boolean noSignal() {
        return noSignal;
    }
}

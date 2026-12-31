package org.firstinspires.ftc.teamcode.util;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class PickupDetectorTest {

    private static final double FREE = 2000;

    private final PickupDetector detector = new PickupDetector();
    private long now = 1_000_000_000L;

    /** Runs for {@code ms} in 5 ms cycles at a constant power and speed. */
    private void run(double ms, double power, double velocity) {
        for (double t = 0; t < ms; t += 5) {
            now += 5_000_000L;
            detector.update(now, power, velocity);
        }
    }

    private void spinUp() {
        run(PickupDetector.SPIN_UP_MS / 2, 0.8, FREE / 4);
        run(PickupDetector.SPIN_UP_MS, 0.8, FREE);
    }

    @Test
    public void spinningUpIsNotAPickup() {
        spinUp();
        assertEquals(0, detector.pickups());
        assertEquals(FREE, detector.baseline(), 1);
    }

    @Test
    public void eachDipCountsOnceWhenItEnds() {
        spinUp();
        for (int i = 1; i <= 4; i++) {
            run(100, 0.8, FREE * 0.7);
            assertEquals(i - 1, detector.pickups());
            run(150, 0.8, FREE);
            assertEquals(i, detector.pickups());
        }
    }

    @Test
    public void aReversedEncoderCountsTheSame() {
        run(PickupDetector.SPIN_UP_MS + 50, 0.8, -FREE);
        run(100, 0.8, -FREE * 0.7);
        run(100, 0.8, -FREE);
        assertEquals(1, detector.pickups());
    }

    @Test
    public void hoveringBetweenTheThresholdsCountsOnce() {
        spinUp();
        for (int i = 0; i < 5; i++) {
            run(20, 0.8, FREE * (1 - PickupDetector.DIP_FRACTION * 1.2));
            run(20, 0.8, FREE * (1 - PickupDetector.DIP_FRACTION * 0.7));
        }
        run(100, 0.8, FREE);
        assertEquals(1, detector.pickups());
    }

    @Test
    public void aOneCycleGlitchIsNotAPickup() {
        spinUp();
        run(5, 0.8, 0);
        run(100, 0.8, FREE);
        assertEquals(0, detector.pickups());
    }

    @Test
    public void slowBatterySagMovesTheBaselineNotTheCount() {
        spinUp();
        for (double speed = FREE; speed > FREE * 0.7; speed -= 1) run(5, 0.8, speed);
        assertEquals(0, detector.pickups());
    }

    @Test
    public void aJamIsNotAPickupAndCountingResumesAfterIt() {
        spinUp();
        run(PickupDetector.MAX_DIP_MS + 200, 0.8, 0);
        assertTrue(detector.noSignal());
        run(200, 0.8, FREE);
        assertEquals(0, detector.pickups());
        run(100, 0.8, FREE * 0.7);
        run(100, 0.8, FREE);
        assertEquals(1, detector.pickups());
    }

    @Test
    public void ejectingAndStoppingNeverCount() {
        spinUp();
        run(1000, -0.6, -FREE);
        run(100, -0.6, -FREE * 0.6);
        run(500, -0.6, -FREE);
        run(500, 0, 0);
        assertEquals(0, detector.pickups());
    }

    @Test
    public void anUnpluggedEncoderIsReportedAndNeverCounts() {
        run(PickupDetector.SPIN_UP_MS / 2, 0.8, 0);
        assertFalse(detector.noSignal());
        run(2000, 0.8, 0);
        assertTrue(detector.noSignal());
        assertEquals(0, detector.pickups());
    }
}

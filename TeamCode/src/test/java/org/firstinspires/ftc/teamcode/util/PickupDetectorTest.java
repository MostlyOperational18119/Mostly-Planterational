package org.firstinspires.ftc.teamcode.util;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;

public class PickupDetectorTest {

    private static final double FREE = PickupDetector.FREE_SPEED_12V;

    private final PickupDetector detector = new PickupDetector();
    private long now = 1_000_000_000L;

    /** Runs for {@code ms} in 5 ms cycles at constant power, velocity, voltage and feeding state. */
    private void run(double ms, double power, double velocity, double volts, boolean feeding) {
        for (double t = 0; t < ms; t += 5) {
            now += 5_000_000L;
            detector.update(now, power, velocity, volts, feeding);
        }
    }

    private void run(double ms, double power, double velocity) {
        run(ms, power, velocity, 12.0, false);
    }

    private void spinUp() {
        run(PickupDetector.SPIN_UP_MS / 2, 0.8, FREE / 4);
        run(PickupDetector.SPIN_UP_MS, 0.8, FREE);
    }

    @Test
    public void spinningUpIsNotAPickup() {
        spinUp();
        assertEquals(0, detector.pickups());
        assertEquals(0, detector.estimatedHeld());
        assertEquals(PickupDetector.Load.EMPTY, detector.load());
        assertEquals(FREE, detector.baseline(), 1);
    }

    @Test
    public void eachDipCountsOnceWhenItEnds() {
        spinUp();
        for (int i = 1; i <= 4; i++) {
            run(120, 0.8, FREE * 0.85);
            assertEquals(i - 1, detector.pickups());
            run(PickupDetector.COOLDOWN_MS + 50, 0.8, FREE);
            assertEquals(i, detector.pickups());
        }
        assertEquals(4, detector.estimatedHeld());
    }

    @Test
    public void aReversedEncoderCountsTheSame() {
        run(PickupDetector.SPIN_UP_MS + 50, 0.8, -FREE);
        run(120, 0.8, -FREE * 0.85);
        run(150, 0.8, -FREE);
        assertEquals(1, detector.pickups());
    }

    @Test
    public void hoveringBetweenTheThresholdsCountsOnce() {
        spinUp();
        for (int i = 0; i < 6; i++) {
            run(20, 0.8, FREE * (1 - PickupDetector.DIP_FRACTION * 1.3));
            run(20, 0.8, FREE * (1 - PickupDetector.DIP_FRACTION * 0.7));
        }
        run(150, 0.8, FREE);
        assertEquals(1, detector.pickups());
    }

    @Test
    public void aShortGlitchIsNotAPickup() {
        spinUp();
        run(20, 0.8, FREE * 0.5);
        run(150, 0.8, FREE);
        assertEquals(0, detector.pickups());
    }

    @Test
    public void cooldownPreventsMultiStageDoubleCount() {
        spinUp();
        run(100, 0.8, FREE * 0.85);
        run(50, 0.8, FREE);             // counts #1
        run(100, 0.8, FREE * 0.85);
        run(50, 0.8, FREE);             // within COOLDOWN_MS of #1: ignored
        assertEquals(1, detector.pickups());
    }

    @Test
    public void drivingVoltageSagIsCompensatedAndNeverCounts() {
        // Reproduces Run 4's battery sag to 10.62 V during hard driving.
        run(PickupDetector.SPIN_UP_MS + 200, 0.8, FREE * (12.4 / 12.0), 12.4, false);
        run(400, 0.8, FREE * (10.62 / 12.0), 10.62, false);
        run(400, 0.8, FREE * (12.2 / 12.0), 12.2, false);
        assertEquals(0, detector.pickups());
        assertEquals(PickupDetector.Load.EMPTY, detector.load());
    }

    @Test
    public void recordedRun2StaircaseCountsAllFourBallsAndDetectsFull() {
        // Reproduces the 2026-12-31 Run 2 trace (intake-1231-124327.csv):
        // Empty ~1845 -> Ball 1 dip (-13%) -> Ball 2 permanent step (~1065, LOADED)
        // -> Ball 3 dip (~930 -> ~1045) -> Ball 4 step (~905, FULL).
        run(PickupDetector.SPIN_UP_MS + 1000, 0.8, 1860, 12.10, false);
        assertEquals(0, detector.pickups());
        assertEquals(PickupDetector.Load.EMPTY, detector.load());

        // Ball 1: ~250 ms dip to 1600, recovers to 1800
        run(260, 0.8, 1600, 12.02, false);
        run(1500, 0.8, 1800, 12.07, false);
        assertEquals(1, detector.pickups());
        assertEquals(1, detector.estimatedHeld());
        assertEquals(PickupDetector.Load.EMPTY, detector.load());

        // Ball 2: plunges permanently to ~1040 (never recovers)
        run(1200, 0.8, 1040, 11.72, false);
        assertEquals(2, detector.pickups());
        assertEquals(2, detector.estimatedHeld());
        assertEquals(PickupDetector.Load.LOADED, detector.load());

        // Ball 3: dips ~500 ms to ~920, recovers to ~1020
        run(500, 0.8, 920, 11.66, false);
        run(1000, 0.8, 1020, 11.69, false);
        assertEquals(3, detector.pickups());
        assertEquals(3, detector.estimatedHeld());
        assertEquals(PickupDetector.Load.LOADED, detector.load());

        // Ball 4: drops permanently to ~900 (FULL)
        run(1000, 0.8, 900, 11.65, false);
        assertEquals(4, detector.pickups());
        assertEquals(4, detector.estimatedHeld());
        assertEquals(PickupDetector.Load.FULL, detector.load());
        assertTrue(detector.isFull());
    }

    @Test
    public void fastBurstAndFullRestartReportFullImmediately() {
        // Reproduces Run 3 (intake-1231-124404.csv): all 4 balls sucked in ~0.7 s,
        // followed by stopping and restarting the intake while already full.
        run(PickupDetector.SPIN_UP_MS, 0.8, 1280, 11.80, false);
        run(250, 0.8, 1200, 11.75, false);
        assertEquals(PickupDetector.Load.LOADED, detector.load());
        assertEquals(2, detector.estimatedHeld());

        run(300, 0.8, 780, 11.60, false);
        assertEquals(PickupDetector.Load.FULL, detector.load());
        assertEquals(4, detector.estimatedHeld());

        // Stop and restart while still full: remains FULL.
        run(500, 0, 0, 12.34, false);
        run(PickupDetector.SPIN_UP_MS + 200, 0.8, 750, 11.60, false);
        assertEquals(PickupDetector.Load.FULL, detector.load());
        assertEquals(4, detector.estimatedHeld());
    }

    @Test
    public void feedingExcludesLaunchDipsAndClearsHeldState() {
        spinUp();
        run(1200, 0.8, 880, 11.70, false);
        assertTrue(detector.isFull());
        int beforeFeed = detector.pickups();

        // Launching runs the intake while feeding: must not count and must clear held.
        run(500, 0.8, 1200, 11.80, true);
        run(500, 0.8, 1800, 12.00, true);
        assertEquals(beforeFeed, detector.pickups());
        assertEquals(0, detector.estimatedHeld());
        assertEquals(PickupDetector.Load.EMPTY, detector.load());
    }

    @Test
    public void aDeadStallIsNotAPickupAndCountingResumesAfterIt() {
        spinUp();
        run(PickupDetector.MAX_DIP_MS + 200, 0.8, 0);
        assertTrue(detector.noSignal());
        assertEquals(PickupDetector.Load.EMPTY, detector.load());
        assertEquals(0, detector.pickups());

        run(200, 0.8, FREE);
        assertFalse(detector.noSignal());
        run(120, 0.8, FREE * 0.85);
        run(150, 0.8, FREE);
        assertEquals(1, detector.pickups());
    }

    @Test
    public void ejectingClearsHeldAndNeverCounts() {
        spinUp();
        run(120, 0.8, FREE * 0.85);
        run(150, 0.8, FREE);
        assertEquals(1, detector.estimatedHeld());

        run(500, -0.6, -FREE);
        run(500, 0, 0);
        assertEquals(1, detector.pickups());
        assertEquals(0, detector.estimatedHeld());
        assertEquals(PickupDetector.Load.EMPTY, detector.load());
    }

    @Test
    public void anUnpluggedEncoderIsReportedAndNeverCountsOrFlagsFull() {
        run(PickupDetector.SPIN_UP_MS / 2, 0.8, 0);
        assertFalse(detector.noSignal());
        run(2000, 0.8, 0);
        assertTrue(detector.noSignal());
        assertEquals(0, detector.pickups());
        assertEquals(0, detector.estimatedHeld());
        assertEquals(PickupDetector.Load.EMPTY, detector.load());
    }

    /**
     * Replays a recorded trace (resources/intake/: ms, intake power, ticks/s, transfer power,
     * volts), one update per logged cycle, as the robot ran it.
     */
    private void replay(String resource) throws IOException {
        InputStream in = getClass().getResourceAsStream("/intake/" + resource);
        if (in == null) throw new IOException("missing test resource " + resource);
        try (BufferedReader r = new BufferedReader(new InputStreamReader(in, StandardCharsets.UTF_8))) {
            r.readLine();                                            // header
            for (String line; (line = r.readLine()) != null; ) {
                String[] c = line.split(",");
                now = Long.parseLong(c[0]) * 1_000_000L + 1_000_000_000L;
                detector.update(now,
                        Double.parseDouble(c[1]), Double.parseDouble(c[2]),
                        Double.parseDouble(c[4]), Math.abs(Double.parseDouble(c[3])) > 0.1);
            }
        }
    }

    @Test
    public void recordedThirdBallStepOnAJitteryPlateauCounts() throws IOException {
        // 2027-01-02, intake-0102-095747.csv: three balls one by one — a dip (1765 -> 1606),
        // a step to ~1170 (LOADED), then a ~11% step to ~1020. The last step's sample at
        // MAX_DIP_MS read 8.8% (the plateau jitters ±3%), under STEP_FRACTION, so the robot
        // counted 2. Then a stop and a restart with the three still held.
        replay("intake-0102-095747-three-balls.csv");
        assertEquals(3, detector.pickups());
        assertEquals(3, detector.estimatedHeld());
        assertEquals(PickupDetector.Load.LOADED, detector.load());
        assertFalse(detector.isFull());
    }

    @Test
    public void recordedFourBallsOneByOneCountFour() throws IOException {
        // 2027-01-02, intake-0102-101026.csv, X pressed as each ball went in: a dip, a step to
        // ~1170 (LOADED), a step to ~1050, a step to ~915 (FULL) that relaxes to ~1030. The
        // robot, judging steps on one sample, missed the fourth and fell to 3 as FULL released.
        replay("intake-0102-101026-four-balls.csv");
        assertEquals(4, detector.pickups());
        assertEquals(4, detector.estimatedHeld());
    }

    @Test
    public void recordedFourthBallEasingInCountsAgainstTheSpeedBeforeIt() throws IOException {
        // 2027-01-02, intake-0102-101553.csv, X pressed for each of four balls. The fourth eases
        // the speed from ~1128 to ~1008 and never reaches the FULL band (958). The baseline sank
        // from 1123 to 1090 before the dip opened, so the step read 7.8% and the robot counted 3.
        replay("intake-0102-101553-four-balls-gradual.csv");
        assertEquals(4, detector.pickups());
        assertEquals(4, detector.estimatedHeld());
    }

    @Test
    public void fullStaysFourHeldWhenTheBallsSettleAndTheSpeedRecovers() throws IOException {
        // 2027-01-02, intake-0102-100936.csv: four balls, the first two together, so only three
        // slowdowns are counted and FULL alone knows about the fourth.
        replay("intake-0102-100936-four-balls-two-merged.csv");
        assertEquals(3, detector.pickups());
        assertTrue(detector.isFull());
        assertEquals(4, detector.estimatedHeld());

        // Then they settle to ~1035, as four did in intake-0102-101026.csv: FULL releases, but no
        // ball can have left without a feed or an eject.
        run(1000, 0.8, 1035);
        assertEquals(PickupDetector.Load.LOADED, detector.load());
        assertEquals(4, detector.estimatedHeld());

        run(100, -0.6, 900);
        assertEquals(0, detector.estimatedHeld());
    }

    @Test
    public void recordedShallowFirstBallAndOverlappingFourthCount() throws IOException {
        // 2027-01-02, intake-0102-103621.csv, X pressed for each of four balls. The first read
        // only 7.8% below the baseline, and the fourth landed inside the third's dip, leaving 8%.
        // With an 8.5% threshold the robot counted 2.
        replay("intake-0102-103621-four-balls-shallow.csv");
        assertEquals(4, detector.pickups());
        assertEquals(4, detector.estimatedHeld());
    }
}

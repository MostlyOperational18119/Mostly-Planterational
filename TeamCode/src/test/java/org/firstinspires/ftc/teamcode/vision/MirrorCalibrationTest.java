package org.firstinspires.ftc.teamcode.vision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class MirrorCalibrationTest {

    /** A dome that squeezes far floor into the rim: 20 px buys 20 in near, 60 in far. */
    private final MirrorCalibration cal = new MirrorCalibration(
            new double[][] {{150, 12}, {300, 36}, {420, 72}, {440, 132}}, Math.PI / 2, false, 3, -1);

    @Test
    public void interpolatesBetweenMeasuredPoints() {
        assertEquals(12, cal.floorDistance(150), 1e-9);
        assertEquals(24, cal.floorDistance(225), 1e-9);
        assertEquals(102, cal.floorDistance(430), 1e-9);
    }

    @Test
    public void refusesToGuessOutsideTheTable() {
        assertTrue(Double.isNaN(cal.floorDistance(149)));
        assertTrue(Double.isNaN(cal.floorDistance(441)));
        assertTrue(Double.isNaN(cal.floorDistance(Double.NaN)));
        assertTrue(Double.isNaN(cal.radiusFor(200)));
    }

    @Test
    public void radiusForIsTheInverse() {
        for (double r = 150; r <= 440; r += 7) {
            assertEquals(r, cal.radiusFor(cal.floorDistance(r)), 1e-9);
        }
    }

    @Test
    public void forwardIsBearingZeroAndLeftIsPositive() {
        assertEquals(0, cal.bearing(Math.PI / 2), 1e-12);
        assertEquals(Math.PI / 2, cal.bearing(Math.PI), 1e-12);
        assertEquals(-Math.PI / 2, cal.bearing(0), 1e-12);
    }

    @Test
    public void mirroredFlipsLeftAndRight() {
        MirrorCalibration m = new MirrorCalibration(new double[][] {{1, 1}, {2, 2}},
                Math.PI / 2, true, 0, 0);
        assertEquals(-Math.PI / 2, m.bearing(Math.PI), 1e-12);
        for (double b = -3; b <= 3; b += 0.25) {
            assertEquals(b, m.bearing(m.imageAngle(b)), 1e-12);
        }
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsATableThatDoesNotIncrease() {
        new MirrorCalibration(new double[][] {{150, 12}, {300, 10}}, 0, false, 0, 0);
    }
}

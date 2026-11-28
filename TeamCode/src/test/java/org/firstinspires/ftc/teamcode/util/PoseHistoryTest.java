package org.firstinspires.ftc.teamcode.util;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.junit.Test;

public class PoseHistoryTest {

    private static final double EPS = 1e-9;

    @Test
    public void emptyKnowsNothing() {
        assertTrue(Double.isNaN(new PoseHistory().headingAt(1000)));
    }

    @Test
    public void interpolatesBetweenRecords() {
        PoseHistory h = new PoseHistory();
        h.record(1000, 0, 0, 0.0);
        h.record(1010, 0, 0, 0.1);
        h.record(1020, 0, 0, 0.3);
        assertEquals(0.0, h.headingAt(1000), EPS);
        assertEquals(0.05, h.headingAt(1005), EPS);
        assertEquals(0.2, h.headingAt(1015), EPS);
        assertEquals("after the newest: the newest", 0.3, h.headingAt(5000), EPS);
    }

    @Test
    public void tooOldIsNaNRatherThanAGuess() {
        PoseHistory h = new PoseHistory();
        h.record(1000, 0, 0, 0.0);
        h.record(1010, 0, 0, 0.1);
        assertTrue(Double.isNaN(h.headingAt(999)));
    }

    @Test
    public void interpolatesTheShortWayAcrossPi() {
        PoseHistory h = new PoseHistory();
        h.record(0, 0, 0, Math.PI - 0.1);
        h.record(10, 0, 0, -Math.PI + 0.1);       // turned 0.2 rad CCW through ±π
        assertEquals(Math.PI, Math.abs(PoseHistory.wrap(h.headingAt(5))), EPS);
    }

    @Test
    public void wrapsAroundItsCapacity() {
        PoseHistory h = new PoseHistory();
        for (int i = 0; i < 1000; i++) h.record(i, 0, 0, i * 0.001);
        assertEquals(0.9, h.headingAt(900), EPS);
        assertTrue("fell off the end", Double.isNaN(h.headingAt(100)));
    }

    @Test
    public void poseAtInterpolatesPositionAndHeading() {
        PoseHistory h = new PoseHistory();
        assertNull(h.poseAt(0));
        h.record(1000, 10, 20, 0.0);
        h.record(1040, 14, 18, 0.4);
        Pose p = h.poseAt(1010);
        assertEquals(11, p.x(), EPS);
        assertEquals(19.5, p.y(), EPS);
        assertEquals(0.1, p.heading(), EPS);
        assertEquals("after the newest: the newest", 14, h.poseAt(9999).x(), EPS);
        assertNull("too old", h.poseAt(999));
    }
}

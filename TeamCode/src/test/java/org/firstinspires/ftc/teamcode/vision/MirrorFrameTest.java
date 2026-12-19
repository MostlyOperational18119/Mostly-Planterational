package org.firstinspires.ftc.teamcode.vision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.vision.MirrorFrame.Ball;
import org.firstinspires.ftc.teamcode.vision.MirrorFrame.BallType;
import org.firstinspires.ftc.teamcode.vision.MirrorFrame.Patch;
import org.junit.Test;

public class MirrorFrameTest {

    /**
     * The camera script's output for its standard test scene, from
     * {@code python limelight/test_mirror_pipeline.py golden}. On the floor: red nectar at 200°
     * r 250 px, pollen at 30° r 300, red nectar at 92° r 320, blue nectar at 300° r 420. Another
     * robot: a block from r 350 across 84–100°, carrying a blue sign (87–97°, r 380–430) and a
     * pollen (85.5°, r 455). Regenerate it if the wire format changes.
     */
    private static final double[] GOLDEN = {
            11600640, 10863591, 42, 262145, 614870, 9326502, 1397445, 4297734, 13982279, 0, 0, 0,
            0, 4297931, 0, 0, 0, 2722968, 10264383, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1048576,
    };

    private static double deg(double rad) {
        return Math.toDegrees(rad);
    }

    @Test
    public void decodesTheCameraScriptsOutput() {
        MirrorFrame f = MirrorFrame.decode(GOLDEN);
        assertNotNull(f);
        assertEquals(42, f.frame);
        assertEquals(4, f.ballsSeen);
        assertEquals(1, f.patchesSeen);
        assertFalse(f.truncated);
        assertFalse(f.hopperCounted);
        assertFalse(f.geometryOverridden);
        assertEquals(150, f.innerRadiusPx);
        assertEquals(470, f.outerRadiusPx);
    }

    @Test
    public void ballsNearestFirstWithTheirTypes() {
        MirrorFrame f = MirrorFrame.decode(GOLDEN);
        assertEquals(4, f.balls.size());
        BallType[] types = {BallType.RED_NECTAR, BallType.POLLEN, BallType.RED_NECTAR,
                BallType.BLUE_NECTAR};
        double[][] where = {{200, 250}, {30, 300}, {92, 320}, {300, 420}};
        for (int i = 0; i < 4; i++) {
            Ball b = f.balls.get(i);
            assertEquals(types[i], b.type);
            assertEquals(where[i][0], deg(b.imageAngle), 0.6);   // 1024 steps per turn: ±0.18°
            assertEquals(where[i][1], b.radiusPx, 0.75);
        }
    }

    @Test
    public void theSignOnTheOtherRobotIsABluePatch() {
        MirrorFrame f = MirrorFrame.decode(GOLDEN);
        assertEquals(1, f.patches.size());
        assertFalse(f.patchesTruncated);
        Patch p = f.patches.get(0);
        assertEquals(Alliance.BLUE, p.colour);
        assertEquals(92, deg(p.imageAngle), 1);
        assertEquals(10, deg(p.angularWidth), 1);
        assertEquals(405, p.radiusPx, 6);
        // It stands on the robot: further out than where the robot meets the floor.
        assertTrue(p.radiusPx > f.obstacleAt(p.imageAngle).nearRadiusPx);
    }

    @Test
    public void redPatchBitDecodes() {
        double[] out = GOLDEN.clone();
        out[13] = 100 << 14 | 20 << 8 | 0 << 1 | 0;
        Patch p = MirrorFrame.decode(out).patches.get(0);
        assertEquals(Alliance.RED, p.colour);
        assertEquals(10, deg(p.angularWidth), 1e-9);
        assertEquals(150, p.radiusPx, 1e-9);
    }

    @Test
    public void theOtherRobotIsOneObstacleWithItsEdgesToADegree() {
        MirrorFrame f = MirrorFrame.decode(GOLDEN);
        assertEquals(1, f.obstaclesSeen);
        assertFalse(f.obstaclesTruncated);
        assertEquals(1, f.obstacles.size());
        MirrorFrame.Obstacle o = f.obstacles.get(0);
        // Each edge to within a degree (rows are 0.5°, plus pixel rounding at the corners).
        assertEquals(84, deg(o.startAngle), 1);
        assertEquals(16, deg(o.span), 2);
        // Its inner edge is a chord: 350 px at the corners, 350 cos 8° = 346.6 in the middle.
        assertEquals(346.6, o.nearRadiusPx, 2);
        assertEquals(92, deg(o.nearAngle), 1.5);
        assertEquals(350, o.startRadiusPx, 3);
        assertEquals(350, o.endRadiusPx, 3);
        assertTrue(o.byColour);
        // Everywhere else is clear.
        assertTrue(o.covers(Math.toRadians(92)));
        assertNull(f.obstacleAt(Math.toRadians(30)));
        assertNull(f.obstacleAt(Math.toRadians(200)));
    }

    @Test
    public void obstacleFieldsDecode() {
        double[] out = GOLDEN.clone();
        // Rows 710 to 9 (across zero: 20 rows, 10°), nearest 15/15 of the way (row 9), radii at
        // the inner edge, the rim and halfway; found by edges only.
        out[17] = 710 << 14 | 9 << 4 | 15;
        out[18] = 0 << 16 | 127 << 9 | 64 << 2 | 2;
        MirrorFrame.Obstacle o = MirrorFrame.decode(out).obstacles.get(0);
        assertEquals(355, deg(o.startAngle), 1e-9);
        assertEquals(10, deg(o.span), 1e-9);
        assertEquals(4.75, deg(o.nearAngle), 1e-9);
        assertEquals(355.25, deg(o.firstRowAngle()), 1e-9);
        assertEquals(4.75, deg(o.lastRowAngle()), 1e-9);
        assertEquals(150, o.nearRadiusPx, 1e-9);
        assertEquals(470, o.startRadiusPx, 1e-9);
        assertEquals(150 + 64 / 127.0 * 320, o.endRadiusPx, 1e-9);
        assertFalse(o.byColour);
        assertTrue(o.byEdge);
        assertTrue(o.covers(0));
        assertFalse(o.covers(Math.toRadians(5.01)));
    }

    @Test
    public void anObstacleAllTheWayRound() {
        double[] out = GOLDEN.clone();
        out[17] = 100 << 14 | 99 << 4;
        out[18] = 200 << 16 | 1;
        MirrorFrame.Obstacle o = MirrorFrame.decode(out).obstacles.get(0);
        assertEquals(360, deg(o.span), 1e-9);
        assertTrue(o.covers(0) && o.covers(Math.PI) && o.covers(Math.toRadians(49.9)));
    }

    @Test
    public void flagsAndHopperCounts() {
        double[] out = GOLDEN.clone();
        out[0] = 0xB1 << 16 | 3 << 8 | 63;
        out[3] = 20 << 16 | 2 << 12 | 1 << 8 | 3 << 4 | 6;
        out[31] = 9 << 20 | 530 << 10 | 550;
        MirrorFrame f = MirrorFrame.decode(out);
        assertTrue(f.obstaclesTruncated);
        assertEquals(9, f.obstaclesSeen);
        assertTrue(f.hasMask);
        assertEquals(265, deg(f.maskStartAngle), 1e-9);
        assertEquals(275, deg(f.maskEndAngle), 1e-9);
        assertTrue(f.truncated);
        assertTrue(f.patchesTruncated);
        assertEquals(6, f.patchesSeen);
        assertTrue(f.hopperCounted);
        assertTrue(f.geometryOverridden);
        assertEquals(20, f.ballsSeen);
        assertEquals(2, f.hopperPollen);
        assertEquals(1, f.hopperRed);
        assertEquals(3, f.hopperBlue);
    }

    @Test
    public void anotherPipelinesZerosAreNotAFrame() {
        assertNull(MirrorFrame.decode(new double[32]));
        assertNull(MirrorFrame.decode(null));
        assertNull(MirrorFrame.decode(new double[8]));
    }

    @Test
    public void aCheckWordAlteredInTransitRejectsTheFrame() {
        double[] out = GOLDEN.clone();
        out[1] = 1.08636e7;      // what a 6-significant-digit JSON writer would make of it
        assertNull(MirrorFrame.decode(out));
    }

    @Test
    public void wrongVersionOrNonIntegerSlotsAreRejected() {
        double[] out = GOLDEN.clone();
        out[0] = 0xB1 << 16 | 2 << 8;     // version 2: the old layout
        assertNull(MirrorFrame.decode(out));
        out = GOLDEN.clone();
        out[7] += 0.5;
        assertNull(MirrorFrame.decode(out));
        out = GOLDEN.clone();
        out[9] = -1;
        assertNull(MirrorFrame.decode(out));
    }
}

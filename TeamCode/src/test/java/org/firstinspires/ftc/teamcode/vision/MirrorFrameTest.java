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
            11600384, 10863591, 42, 262145, 614870, 9326502, 1397445, 4297734, 13982279, 0, 0, 0,
            0, 4297931, 0, 0, 0, 16777215, 16777215, 16777215, 16752028, 10420223, 16777215,
            16777215, 16777215, 16777215, 16777215, 16777215, 16777215, 16777215, 16777215,
            16777215,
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
        // It stands on the robot: further out than the robot's edge in its sector.
        assertTrue(p.radiusPx > f.sectorRadiusPx((int) (p.imageAngle / MirrorFrame.SECTOR_RAD)));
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
    public void freeSpaceShowsTheBlockAndNothingElse() {
        MirrorFrame f = MirrorFrame.decode(GOLDEN);
        for (int s = 0; s < MirrorFrame.SECTORS; s++) {
            double r = f.sectorRadiusPx(s);
            if (s >= 10 && s <= 12) assertEquals("sector " + s, 348, r, 3);
            else assertEquals("sector " + s, Double.POSITIVE_INFINITY, r, 0);
        }
        assertEquals(92, deg(MirrorFrame.sectorAngle(11)), 1e-9);
    }

    @Test
    public void scanBytesDecodeToTheirRadii() {
        double[] out = GOLDEN.clone();
        // Sector 0 masked (0), sector 1 at the inner edge (1), sector 2 just inside the rim (254).
        out[17] = 0 << 16 | 1 << 8 | 254;
        MirrorFrame f = MirrorFrame.decode(out);
        assertTrue(Double.isNaN(f.sectorRadiusPx(0)));
        assertEquals(150, f.sectorRadiusPx(1), 1e-9);
        assertEquals(470, f.sectorRadiusPx(2), 1e-9);
    }

    @Test
    public void flagsAndHopperCounts() {
        double[] out = GOLDEN.clone();
        out[0] = 0xB1 << 16 | 2 << 8 | 15;
        out[3] = 20 << 16 | 2 << 12 | 1 << 8 | 3 << 4 | 6;
        MirrorFrame f = MirrorFrame.decode(out);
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
        out[0] = 0xB1 << 16 | 1 << 8;     // version 1: the old layout
        assertNull(MirrorFrame.decode(out));
        out = GOLDEN.clone();
        out[7] += 0.5;
        assertNull(MirrorFrame.decode(out));
        out = GOLDEN.clone();
        out[9] = -1;
        assertNull(MirrorFrame.decode(out));
    }
}

package org.firstinspires.ftc.teamcode.vision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.vision.MirrorFrame.BallType;
import org.junit.Test;

import java.util.List;

/** {@link BallMap} on {@link MirrorWorld}'s frames: balls placed, kept out of view, dropped when gone. */
public class BallMapTest {

    private static final FieldMap FIELD = new FieldMap(0, 0, 144, 144);

    private MirrorWorld world = new MirrorWorld();
    private BallMap map = new BallMap(MirrorWorld.CAL, FIELD);
    private Pose us = new Pose(20, 72, 0);
    private long t = 1_000;

    private void frames(int n) {
        for (int i = 0; i < n; i++) {
            t += 40;
            map.update(world.frame(us), t, us);
        }
    }

    private BallMap.Piece only() {
        List<BallMap.Piece> p = map.pieces();
        assertEquals(1, p.size());
        return p.get(0);
    }

    @Test
    public void placesEachBallWithItsType() {
        world.ball(BallType.POLLEN, 60, 72).ball(BallType.RED_NECTAR, 40, 40)
                .ball(BallType.BLUE_NECTAR, 90, 110);
        frames(1);
        assertTrue("one sighting isn't trusted", map.pieces().isEmpty());
        frames(1);
        List<BallMap.Piece> pieces = map.pieces();
        assertEquals(3, pieces.size());
        for (BallMap.Piece p : pieces) {
            double[] truth = p.type == BallType.POLLEN ? new double[] {60, 72}
                    : p.type == BallType.RED_NECTAR ? new double[] {40, 40} : new double[] {90, 110};
            assertEquals(p.type + " x", truth[0], p.x(), 0.6);
            assertEquals(p.type + " y", truth[1], p.y(), 0.6);
        }
    }

    @Test
    public void ballsArePlacedWithTheCaptureTimePoseIncludingHeading() {
        world.ball(BallType.POLLEN, 72, 100);
        us = new Pose(30, 50, 1.0);
        frames(2);
        assertEquals(72, only().x(), 0.6);
        assertEquals(100, only().y(), 0.6);
    }

    @Test
    public void aBallsCentreAboveTheFloorIsCorrectedWithTheDomeHeight() {
        MirrorCalibration high = new MirrorCalibration(new double[][] {{150, 10}, {470, 138}},
                Math.PI / 2, false, 0, 0, 17);
        world = new MirrorWorld(high);
        world.ball(BallType.RED_NECTAR, 60, 72);                  // 40 in away

        map = new BallMap(high, FIELD);
        frames(2);
        assertEquals(60, only().x(), 0.6);

        // The same frames read without the correction land beyond the ball, ~3.6 in at 40 in.
        map = new BallMap(MirrorWorld.CAL, FIELD);
        frames(2);
        assertTrue("uncorrected x " + only().x(), only().x() > 63);
    }

    @Test
    public void aBallHiddenBehindARobotIsKept() {
        world.ball(BallType.POLLEN, 90, 72);
        frames(2);
        int id = only().id;
        world.robot(55, 72);                                        // between us and the ball
        frames(50);
        assertEquals(id, only().id);
        assertEquals(90, only().x(), 0.6);
    }

    @Test
    public void aBallGoneFromPlainViewIsDroppedAfterThreeMisses() {
        world.ball(BallType.POLLEN, 60, 72);
        frames(3);
        world.balls.clear();
        frames(BallMap.MISSES_TO_DROP - 1);
        assertEquals(1, map.pieces().size());
        frames(1);
        assertTrue(map.pieces().isEmpty());
    }

    @Test
    public void aSingleUnconfirmedSightingGoesOnItsFirstMiss() {
        world.ball(BallType.POLLEN, 60, 72);
        frames(1);
        world.balls.clear();
        frames(1);
        assertTrue(map.allPieces().isEmpty());
    }

    @Test
    public void aBallInTheBlindRingIsKeptAndOneWeDriveOverIsGone() {
        world.ball(BallType.POLLEN, 60, 72);
        frames(2);
        // 9.5 in away: nearer than the camera's 10 in, not yet under us.
        us = new Pose(50.5, 72, 0);
        frames(10);
        assertEquals(1, map.pieces().size());
        us = new Pose(55, 72, 0);                                   // on it: collected
        frames(1);
        assertTrue(map.allPieces().isEmpty());
    }

    @Test
    public void aBallInTheMaskedSectorIsKept() {
        world.ball(BallType.POLLEN, 60, 72);                       // straight ahead: image up
        frames(2);
        world.balls.clear();
        world.mask = new int[] {170, 190};                          // rows 85°–95°
        frames(10);
        assertEquals(1, map.pieces().size());
    }

    @Test
    public void aFarBallNotSentBecauseEightNearerWereIsKept() {
        world.ball(BallType.POLLEN, 120, 72);
        frames(2);
        int id = only().id;
        for (int i = 0; i < MirrorFrame.MAX_BALLS; i++) world.ball(BallType.POLLEN, 40, 30 + 12 * i);
        frames(10);
        boolean kept = false;
        for (BallMap.Piece p : map.pieces()) kept |= p.id == id;
        assertTrue("the far ball was dropped", kept);
        assertEquals(MirrorFrame.MAX_BALLS + 1, map.pieces().size());
    }

    @Test
    public void aBallOffTheFieldIsIgnored() {
        world.ball(BallType.RED_NECTAR, 20, -20);                   // beyond the wall at y = 0
        frames(3);
        assertTrue(map.allPieces().isEmpty());
    }

    @Test
    public void aRollingBallKeepsItsPiece() {
        world.ball(BallType.POLLEN, 60, 40);
        frames(2);
        int id = only().id;
        for (int i = 0; i < 20; i++) {
            world.balls.get(0)[1] += 3;                              // 75 in/s
            frames(1);
        }
        assertEquals(id, only().id);
        assertEquals(100, only().y(), 4);                          // smoothing lags a little
    }

    @Test
    public void aHiddenBallIsForgottenInTime() {
        world.ball(BallType.POLLEN, 90, 72);
        frames(2);
        world.robot(55, 72);
        world.balls.clear();
        frames((int) (BallMap.FORGET_AFTER_MS / 40) - 2);
        assertEquals(1, map.pieces().size());
        frames(3);
        assertTrue(map.pieces().isEmpty());
    }

    @Test
    public void collectsPollenAndOurNectarButNothingBesideTheirs() {
        world.ball(BallType.POLLEN, 40, 72)                         // nearest, but blue beside it
                .ball(BallType.BLUE_NECTAR, 40, 76)
                .ball(BallType.RED_NECTAR, 50, 100)
                .ball(BallType.POLLEN, 80, 40);
        frames(2);

        BallMap.Piece red = map.nearestCollectible(Alliance.RED, 20, 72);
        assertNotNull(red);
        assertSame(BallType.RED_NECTAR, red.type);

        BallMap.Piece blue = map.nearestCollectible(Alliance.BLUE, 20, 72);
        assertSame(BallType.POLLEN, blue.type);                     // its own nectar is beside it
        assertEquals(40, blue.x(), 1);

        BallMap.Piece none = map.nearestCollectible(null, 20, 72);  // pollen only, and clear
        assertSame(BallType.POLLEN, none.type);
        assertEquals(80, none.x(), 1);

        map.reset();
        assertNull(map.nearestCollectible(Alliance.RED, 20, 72));
    }
}

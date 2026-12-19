package org.firstinspires.ftc.teamcode.field;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.junit.Test;

/** Tier 1: the field map's presets against the field and the rules. */
public class FieldMapTest {

    private static boolean clearOfKeepOut(Pose p) {
        FieldMap.Box robot = new FieldMap.Box(p.x(), p.x(), p.y(), p.y())
                .grown(FieldMap.robotRadius());
        for (FieldMap.Box b : FieldMap.KEEP_OUT) if (robot.overlaps(b)) return false;
        return true;
    }

    @Test
    public void theAllianceWallIsOnTheLeftOfARobotFacingAway() {
        Pose nearWall = FieldMap.at(10, 10, 0), farFromIt = FieldMap.at(10, 100, 0);
        assertTrue(nearWall.y() > farFromIt.y());
        assertEquals(10, nearWall.x(), 1e-9);
    }

    @Test
    public void theOpposingHiveIsOursTurnedAboutTheCentre() {
        assertEquals(FieldMap.FIELD_IN - FieldMap.OUR_HIVE.xMax, FieldMap.THEIR_HIVE.xMin, 1e-9);
        assertEquals(FieldMap.FIELD_IN - FieldMap.OUR_HIVE.yMin, FieldMap.THEIR_HIVE.yMax, 1e-9);
    }

    @Test
    public void parkingCountsUnderTheRules() {
        for (double h : new double[]{0, Math.PI / 2, Math.PI, 2}) {
            Pose park = FieldMap.park(h);
            assertTrue("park at heading " + h, GameRules.parked(FieldMap.footprint(park)));
            FieldMap.Box robot = FieldMap.footprint(park);
            assertTrue("park pushes into the alliance wall", robot.yMax <= FieldMap.FIELD_IN);
            assertTrue(clearOfKeepOut(park));
        }
    }

    @Test
    public void startsAreAgainstTheWallsAndInside() {
        for (FieldMap.Start s : FieldMap.Start.values()) {
            FieldMap.Box robot = FieldMap.footprint(s.pose());
            assertTrue(s + " outside the field", robot.xMin >= -1e-9
                    && robot.xMax <= FieldMap.FIELD_IN + 1e-9 && robot.yMin >= 0
                    && robot.yMax <= FieldMap.FIELD_IN + 1e-9);
            assertFalse(s + " on a HIVE", robot.overlaps(FieldMap.OUR_HIVE)
                    || robot.overlaps(FieldMap.THEIR_HIVE));
        }
        assertEquals(0, FieldMap.footprint(FieldMap.Start.AUDIENCE.pose()).xMin, 1e-9);
        assertEquals(FieldMap.FIELD_IN,
                FieldMap.footprint(FieldMap.Start.SCORING.pose()).xMax, 1e-9);
    }

    @Test
    public void everyPlaceToGoIsReachableAndCanBeTurnedAt() {
        for (FieldMap.ShotSpot spot : FieldMap.shotSpots()) {
            assertTrue(spot + " too close to a wall to turn", FieldMap.inField(spot.pose));
            assertTrue(spot + " too close to a HIVE", clearOfKeepOut(spot.pose));
        }
        for (FieldMap.Pickup p : FieldMap.pickups()) {
            assertTrue(p + " start too close to a HIVE", clearOfKeepOut(p.from));
            assertTrue(p + " end too close to a HIVE", clearOfKeepOut(p.to));
            FieldMap.Box end = FieldMap.footprint(p.to);
            assertTrue(p + " ends through a wall", end.xMin >= 0 && end.yMin >= 0
                    && end.xMax <= FieldMap.FIELD_IN && end.yMax <= FieldMap.FIELD_IN);
        }
    }

    @Test
    public void spotsFaceTheirCell() {
        for (FieldMap.ShotSpot spot : FieldMap.shotSpots()) {
            double toHive = FieldMap.OUR_HIVE.xMin + FieldMap.OUR_HIVE.width() / 2 - spot.pose.x();
            assertTrue(spot + " faces away from the HIVE",
                    Math.cos(spot.pose.heading()) * toHive > 0);
        }
    }

    @Test
    public void theMirrorsMapHasTheWallsAndBothHives() {
        org.firstinspires.ftc.teamcode.vision.FieldMap m = FieldMap.mirrorFieldMap();
        assertTrue("beyond a wall", m.isStructure(-1, 72, 0));
        assertTrue("beyond a wall", m.isStructure(72, 145, 0));
        assertTrue("our HIVE", m.isStructure(70, 85, 0));
        assertTrue("their HIVE", m.isStructure(74, 59, 0));
        assertFalse("open floor", m.isStructure(30, 24, 0));
        assertFalse("open floor", m.isStructure(120, 120, 0));
    }

    @Test
    public void ballsUnderAHiveTheFlowerOrOffTheFieldAreNotReachable() {
        assertTrue(FieldMap.ballReachable(30, 24));
        assertTrue(FieldMap.ballReachable(110, 100));
        assertFalse("under our HIVE", FieldMap.ballReachable(70, 85));
        assertFalse("under their HIVE", FieldMap.ballReachable(74, 59));
        FieldMap.Box flower = FieldMap.nearFlower();
        assertFalse("on the flower's base", FieldMap.ballReachable(
                flower.xMin + flower.width() / 2, (flower.yMin + flower.yMax) / 2));
        assertFalse("off the field", FieldMap.ballReachable(-2, 72));
        assertFalse("off the field", FieldMap.ballReachable(72, 150));
        assertFalse(FieldMap.ballReachable(Double.NaN, 72));
    }

    @Test
    public void theFootprintHitsAHiveOrTheFlowerOnlyWhenItOverlapsOne() {
        assertFalse(FieldMap.hitsObstacle(new Pose(30, 24, 0)));
        assertFalse(FieldMap.hitsObstacle(FieldMap.Start.AUDIENCE.pose()));
        double half = FieldMap.ROBOT_LENGTH_IN / 2;
        assertFalse("just short of our HIVE", FieldMap.hitsObstacle(
                new Pose(FieldMap.OUR_HIVE.xMin - half - 0.1, 85, 0)));
        assertTrue("nose on our HIVE", FieldMap.hitsObstacle(
                new Pose(FieldMap.OUR_HIVE.xMin - half + 0.5, 85, 0)));
        assertTrue("on their HIVE", FieldMap.hitsObstacle(new Pose(74, 59, 1)));
        FieldMap.Box flower = FieldMap.nearFlower();
        assertTrue("against the flower", FieldMap.hitsObstacle(new Pose(
                flower.xMin + flower.width() / 2, flower.yMin - FieldMap.ROBOT_LENGTH_IN / 2 + 0.5,
                Math.PI / 2)));
    }

    @Test
    public void blueAllianceFrameSwapsPhysicalCellSides() {
        assertEquals(Cell.RED_AUDIENCE, FieldMap.cellForSpot(Alliance.RED, Cell.Side.AUDIENCE));
        assertEquals(Cell.RED_FAR, FieldMap.cellForSpot(Alliance.RED, Cell.Side.FAR));
        assertEquals(Cell.BLUE_FAR, FieldMap.cellForSpot(Alliance.BLUE, Cell.Side.AUDIENCE));
        assertEquals(Cell.BLUE_AUDIENCE, FieldMap.cellForSpot(Alliance.BLUE, Cell.Side.FAR));
        for (Cell c : Cell.values()) {
            assertEquals(c, FieldMap.cellForSpot(c.alliance, FieldMap.spotSideOf(c)));
        }
        assertEquals(null, FieldMap.spotSideOf(null));
    }
}

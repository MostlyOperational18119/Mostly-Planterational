package org.firstinspires.ftc.teamcode.field;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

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
}

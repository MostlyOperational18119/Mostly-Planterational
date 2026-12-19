package org.firstinspires.ftc.teamcode.field;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.junit.Test;

import java.util.List;

/** Tier 1: routes keep a turning robot clear of both HIVES. */
public class RouterTest {

    /** Whether any leg brings a robot of any heading within its radius of a HIVE. */
    private static boolean hitsAHive(List<Pose> pts) {
        double r = FieldMap.robotRadius();
        for (int i = 1; i < pts.size(); i++) {
            for (FieldMap.Box hive : FieldMap.KEEP_OUT) {
                if (hive.grown(r).crosses(pts.get(i - 1).x(), pts.get(i - 1).y(),
                        pts.get(i).x(), pts.get(i).y())) return true;
            }
        }
        return false;
    }

    @Test
    public void aClearLineIsDrivenStraight() {
        Pose a = FieldMap.at(12, 60, 0), b = FieldMap.at(12, 20, 0);
        Router.Route route = Router.route(a, b);
        assertEquals(2, route.points.size());
        assertEquals(40, route.lengthIn, 1e-9);
    }

    @Test
    public void endToEndOfTheHiveGoesRoundIt() {
        Pose audience = FieldMap.shotSpots().get(0).pose, far = FieldMap.shotSpots().get(1).pose;
        Router.Route route = Router.route(audience, far);
        assertTrue("straight through the HIVE", route.points.size() > 2);
        assertFalse(hitsAHive(route.points));
        assertTrue(route.lengthIn > audience.distance(far));
        for (Pose p : route.points) assertTrue(p + " outside the field", FieldMap.inField(p)
                || p == route.points.get(0) || p == route.points.get(route.points.size() - 1));
    }

    @Test
    public void everyPairOfPlacesIsRoutedClear() {
        java.util.List<Pose> places = new java.util.ArrayList<>();
        for (FieldMap.ShotSpot s : FieldMap.shotSpots()) places.add(s.pose);
        for (FieldMap.Pickup p : FieldMap.pickups()) {
            places.add(p.from);
            places.add(p.to);
        }
        for (FieldMap.Start s : FieldMap.Start.values()) places.add(s.pose());
        places.add(FieldMap.park(0));
        for (Pose a : places) {
            for (Pose b : places) {
                assertFalse(a + " to " + b, hitsAHive(Router.route(a, b).points));
            }
        }
    }

    @Test
    public void aRobotTooCloseToAHiveCanStillLeave() {
        Pose close = new Pose(FieldMap.OUR_HIVE.xMin - 5, FieldMap.OUR_HIVE.yMax - 5, 0);
        Router.Route route = Router.route(close, FieldMap.park(0));
        assertTrue(Double.isFinite(route.lengthIn));
        assertEquals(close, route.points.get(0));
    }

    @Test
    public void aRobotStoppedBesideAHiveNeverRoutesOutAcrossIt() {
        // Just off our HIVE's audience end, inside its grown box (as after a floor-ball chase
        // stopped short of it): the straight line to park crosses the HIVE.
        Pose beside = new Pose(FieldMap.OUR_HIVE.xMin - 12, 85, 0);
        Pose park = FieldMap.park(0);
        assertTrue(FieldMap.OUR_HIVE.crosses(beside.x(), beside.y(), park.x(), park.y()));
        Router.Route route = Router.route(beside, park);
        for (int i = 1; i < route.points.size(); i++) {
            Pose a = route.points.get(i - 1), b = route.points.get(i);
            for (FieldMap.Box hive : FieldMap.KEEP_OUT) {
                assertFalse("leg " + i + " crosses a HIVE", hive.crosses(a.x(), a.y(), b.x(), b.y()));
            }
        }
    }
}

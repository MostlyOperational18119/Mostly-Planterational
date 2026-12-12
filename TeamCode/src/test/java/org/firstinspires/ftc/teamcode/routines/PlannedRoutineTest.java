package org.firstinspires.ftc.teamcode.routines;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.FieldMap;
import org.firstinspires.ftc.teamcode.field.GameRules;
import org.firstinspires.ftc.teamcode.field.Router;
import org.firstinspires.ftc.teamcode.sim.SimRobot;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

/** Tier 2: the planner's routine on the simulated robot, real Pedro and Ivy. */
public class PlannedRoutineTest {

    private static boolean onAHive(Pose p) {
        FieldMap.Box robot = FieldMap.footprint(p);
        return robot.overlaps(FieldMap.OUR_HIVE) || robot.overlaps(FieldMap.THEIR_HIVE);
    }

    @Test
    public void aBuiltPathArrivesFacingTheGoal() {
        Pose start = FieldMap.Start.SCORING.pose(), spot = FieldMap.shotSpots().get(1).pose;
        SimRobot sim = new SimRobot(start);
        Command follow = sim.robot.drive.follow(PlannedRoutine.path(Router.route(start, spot)));
        follow.schedule();
        assertTrue("never arrived", sim.cycleUntil(() -> !follow.isScheduled(), 8000));
        assertEquals(0, sim.pose().distance(spot), 2);
        // Foresight ends the path a little short of the heading in the sim; aiming takes the
        // rest before any shot.
        assertEquals(0, Angle.normalizeSigned(sim.pose().heading() - spot.heading()),
                Math.toRadians(15));
    }

    @Test
    public void withNoCameraItTriesTheNearCellThenParksClearOfTheHives() {
        SimRobot sim = new SimRobot(FieldMap.Start.AUDIENCE.pose());
        List<String> plans = new ArrayList<>();
        Command routine = PlannedRoutine.build(sim.robot, Alliance.RED, 20_000,
                shoot -> {}, plans::add);
        routine.schedule();

        boolean[] hit = {false};
        assertTrue("never finished", sim.cycleUntil(() -> {
            hit[0] |= onAHive(sim.pose());
            return !routine.isScheduled();
        }, 25_000));
        assertFalse("drove onto a HIVE", hit[0]);
        assertTrue(plans.toString(), plans.get(0).contains("SHOOT at audience spot"));
        assertTrue(plans.toString(), plans.get(plans.size() - 1).contains("PARK"));
        assertTrue("not parked at " + sim.pose(),
                GameRules.parked(FieldMap.footprint(sim.pose())));
    }
}

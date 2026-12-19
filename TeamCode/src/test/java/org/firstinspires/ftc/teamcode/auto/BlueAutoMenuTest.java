package org.firstinspires.ftc.teamcode.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.routines.PlannedRoutine;
import org.firstinspires.ftc.teamcode.routines.ShootingRoutines;
import org.firstinspires.ftc.teamcode.sim.SimRobot;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** Every menu option on the simulated robot, and moving through the menu. */
public class BlueAutoMenuTest {

    private double toHive, decide, park;
    private double fieldTurn, fieldCollect, fieldDwell, fieldLeg, fieldSettle, waitBefore;
    private double flowerTurn, flowerCollect, flowerDwell, flowerReturn, squareUp;
    private double plannedFactor, plannedSlack;

    @Before
    public void shortenTheLegs() {
        // The sim runs in real time. Termination is what is asserted, so the legs need not
        // arrive; the timeouts end them.
        toHive = ShootingRoutines.TO_HIVE_TIMEOUT_MS;
        decide = ShootingRoutines.DECIDE_TIMEOUT_MS;
        park = ShootingRoutines.PARK_TIMEOUT_MS;
        ShootingRoutines.TO_HIVE_TIMEOUT_MS = 100;
        ShootingRoutines.DECIDE_TIMEOUT_MS = 100;
        ShootingRoutines.PARK_TIMEOUT_MS = 100;
        fieldTurn = ShootingRoutines.FIELD_TURN_TIMEOUT_MS;
        fieldCollect = ShootingRoutines.FIELD_COLLECT_TIMEOUT_MS;
        fieldDwell = ShootingRoutines.FIELD_COLLECT_DWELL_MS;
        fieldLeg = ShootingRoutines.FIELD_TO_SHOT_TIMEOUT_MS;
        fieldSettle = ShootingRoutines.FIELD_SHOOT_SETTLE_MS;
        ShootingRoutines.FIELD_TURN_TIMEOUT_MS = 100;
        ShootingRoutines.FIELD_COLLECT_TIMEOUT_MS = 100;
        ShootingRoutines.FIELD_COLLECT_DWELL_MS = 100;
        ShootingRoutines.FIELD_TO_SHOT_TIMEOUT_MS = 100;
        ShootingRoutines.FIELD_SHOOT_SETTLE_MS = 100;
        waitBefore = ShootingRoutines.WAIT_BEFORE_SHOOT_MS;
        ShootingRoutines.WAIT_BEFORE_SHOOT_MS = 100;
        flowerTurn = ShootingRoutines.FLOWER_TURN_TIMEOUT_MS;
        flowerCollect = ShootingRoutines.FLOWER_COLLECT_TIMEOUT_MS;
        flowerDwell = ShootingRoutines.FLOWER_COLLECT_DWELL_MS;
        flowerReturn = ShootingRoutines.FLOWER_RETURN_TIMEOUT_MS;
        ShootingRoutines.FLOWER_TURN_TIMEOUT_MS = 100;
        ShootingRoutines.FLOWER_COLLECT_TIMEOUT_MS = 100;
        ShootingRoutines.FLOWER_COLLECT_DWELL_MS = 100;
        ShootingRoutines.FLOWER_RETURN_TIMEOUT_MS = 100;
        squareUp = ShootingRoutines.SQUARE_UP_TIMEOUT_MS;
        ShootingRoutines.SQUARE_UP_TIMEOUT_MS = 100;
        plannedFactor = PlannedRoutine.DRIVE_TIMEOUT_FACTOR;
        plannedSlack = PlannedRoutine.DRIVE_SLACK_MS;
        PlannedRoutine.DRIVE_TIMEOUT_FACTOR = 0;
        PlannedRoutine.DRIVE_SLACK_MS = 100;
    }

    @After
    public void restoreTheLegs() {
        ShootingRoutines.TO_HIVE_TIMEOUT_MS = toHive;
        ShootingRoutines.DECIDE_TIMEOUT_MS = decide;
        ShootingRoutines.PARK_TIMEOUT_MS = park;
        ShootingRoutines.FIELD_TURN_TIMEOUT_MS = fieldTurn;
        ShootingRoutines.FIELD_COLLECT_TIMEOUT_MS = fieldCollect;
        ShootingRoutines.FIELD_COLLECT_DWELL_MS = fieldDwell;
        ShootingRoutines.FIELD_TO_SHOT_TIMEOUT_MS = fieldLeg;
        ShootingRoutines.FIELD_SHOOT_SETTLE_MS = fieldSettle;
        ShootingRoutines.WAIT_BEFORE_SHOOT_MS = waitBefore;
        ShootingRoutines.FLOWER_TURN_TIMEOUT_MS = flowerTurn;
        ShootingRoutines.FLOWER_COLLECT_TIMEOUT_MS = flowerCollect;
        ShootingRoutines.FLOWER_COLLECT_DWELL_MS = flowerDwell;
        ShootingRoutines.FLOWER_RETURN_TIMEOUT_MS = flowerReturn;
        ShootingRoutines.SQUARE_UP_TIMEOUT_MS = squareUp;
        PlannedRoutine.DRIVE_TIMEOUT_FACTOR = plannedFactor;
        PlannedRoutine.DRIVE_SLACK_MS = plannedSlack;
    }

    @Test
    public void everyOptionBuildsFromItsOwnSidesPathsAndFinishes() {
        for (AutoOption option : AutoMenus.BLUE) {
            SimRobot sim = new SimRobot(option.startPose());
            boolean[] decided = {false};
            String[] plan = {null};
            // The planner gets no time, so it only parks; PlannedRoutineTest drives it properly.
            Command routine = option.build(sim.robot, Alliance.BLUE, Cell.BLUE_FAR,
                    option.side == null ? null : new AutoPaths(option.side), 0,
                    shoot -> decided[0] = true, p -> plan[0] = p);
            routine.schedule();

            assertTrue(option + " never finished",
                    sim.cycleUntil(() -> !routine.isScheduled(), 3000));
            if (option.start == null) {
                assertTrue(option + " never decided whether to shoot", decided[0]);
            } else {
                assertTrue(option + " never planned", plan[0] != null && plan[0].contains("PARK"));
            }
        }
    }

    @Test
    public void theMenuWrapsAtBothEnds() {
        int size = AutoMenus.BLUE.size();
        assertEquals(size - 1, AutoMenus.step(0, -1, size));
        assertEquals(0, AutoMenus.step(size - 1, 1, size));
    }
}

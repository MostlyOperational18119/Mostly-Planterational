package org.firstinspires.ftc.teamcode.routines;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;

import org.firstinspires.ftc.teamcode.field.FieldMap;
import org.firstinspires.ftc.teamcode.sim.SimRobot;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

/** Tier 2: flower pickup staging, reach, stall and retreat tests for {@link PlannedRoutine}. */
public class PlannedRoutineFlowerTest {

    @Test
    public void flowerCorrectsSmallStagingMissBeforeDeploying() {
        for (FieldMap.Pickup flower : FieldMap.pickups()) {
            if (!flower.flower) continue;
            Pose stage = flower.from;
            SimRobot sim = new SimRobot(new Pose(stage.x() - 2, stage.y() - 1,
                    stage.heading() + Math.toRadians(7)));
            sim.drivetrain.staticForward = 0.1;
            sim.drivetrain.staticStrafe = 0.2;
            List<String> reports = new ArrayList<>();
            Command pickup = PlannedRoutine.flowerPickup(sim.robot, flower, () -> false, reports::add,
                    () -> { throw new AssertionError("skipped"); },
                    () -> { throw new AssertionError("blocked"); });
            pickup.schedule();
            assertTrue(sim.cycleUntil(() -> {
                if (sim.rampServo.position() == PlannedRoutine.FLOWER_RAMP_POSITION) {
                    assertTrue(sim.pose().distance(stage) <= 1.5);
                    assertTrue(Math.abs(Angle.normalizeSigned(sim.pose().heading()
                            - stage.heading())) <= Math.toRadians(5));
                }
                return sim.intakeMotor.power() > 0;
            }, 2200));
            assertEquals(PlannedRoutine.FLOWER_RAMP_POSITION, sim.rampServo.position(), 0);
            pickup.cancel();
        }
    }

    @Test
    public void flowerRejectsLargeOrUncorrectableErrorsWithRampUp() {
        FieldMap.Pickup flower = FieldMap.pickups().get(1);
        Pose stage = flower.from;
        for (double offset : new double[]{2, 6}) {
            SimRobot sim = new SimRobot(new Pose(stage.x() + offset, stage.y(), stage.heading()));
            sim.drivetrain.staticStrafe = 0.5;
            List<String> reports = new ArrayList<>();
            boolean[] missed = {false};
            Command pickup = PlannedRoutine.flowerPickup(sim.robot, flower, () -> false, reports::add,
                    () -> missed[0] = true, () -> { throw new AssertionError("blocked"); });
            pickup.schedule();
            assertTrue(sim.cycleUntil(() -> {
                assertEquals(0, sim.intakeMotor.power(), 0);
                assertFalse(sim.rampServo.position() == PlannedRoutine.FLOWER_RAMP_POSITION);
                if (offset > 4) assertFalse(sim.drivetrain.isCommandingMotion());
                return !pickup.isScheduled();
            }, 1600));
            assertTrue(missed[0]);
            assertTrue(reports.toString(), reports.get(0).contains("alignment missed"));
            assertTrue(reports.toString(), reports.get(0).contains("heading"));
            assertFalse(sim.drivetrain.isCommandingMotion());
        }
    }

    @Test
    public void flowersStopWithFrontRampInReachThenPullClearBeforeFolding() {
        for (FieldMap.Pickup flower : FieldMap.pickups()) {
            if (!flower.flower) continue;
            SimRobot sim = new SimRobot(flower.from);
            sim.drivetrain.staticForward = 0.1;
            List<String> reports = new ArrayList<>();
            Command pickup = PlannedRoutine.collect(sim.robot, flower, reports::add);
            pickup.schedule();
            assertTrue(sim.cycleUntil(() -> !reports.isEmpty(), 3600));
            assertTrue(reports.toString(), reports.get(0).contains("in range"));
            sim.cycles(4);
            assertFalse(sim.drivetrain.isCommandingMotion());
            assertEquals(PlannedRoutine.FLOWER_RAMP_POSITION, sim.rampServo.position(), 0);
            assertEquals(Intake.INTAKE_UP, sim.intakeServo.position(), 0);
            // Front lip projects toward the stack, with clearance for the base.
            Pose p = sim.pose();
            // CAD ramp pivot, lip centre, half extents and provisional servo travel
            // from the MuJoCo model. Rotate the bottom ball into the lip's frame.
            double angle = 2.1 - 2.335 * (sim.rampServo.position() - Intake.RAMP_UP)
                    / (Intake.RAMP_DOWN - Intake.RAMP_UP);
            double c = Math.cos(angle), s = Math.sin(angle);
            double along = Math.max(p.x(), p.y());
            double lip = along + 6.02 + 5.48 * c + 3.12 * s;
            double height = 4.84 + 5.48 * s - 3.12 * c;
            double dx = 140.04 - lip, dz = 1.4 - height;
            double gap = Math.hypot(Math.max(0, Math.abs(c * dx + s * dz) - 0.69),
                    Math.max(0, Math.abs(c * dz - s * dx) - 0.245));
            assertTrue("short of bottom Pollen at " + p, gap <= 1.4);
            assertTrue("lip catches front plate", height - 0.69 * Math.abs(s) - 0.245 * c > 0.4);
            assertTrue("lip reaches rear support", lip + 0.74 < 141.22);
            assertTrue("chassis reaches base", along + 7.7 < 137.53);
            assertEquals(48.6, p.x() > p.y() ? 144 - p.y() : p.x(), 1);
            assertTrue(sim.cycleUntil(() -> !pickup.isScheduled(), 3500));
            sim.cycles(3);
            assertEquals(0, sim.pose().distance(flower.from), 1.5);
            assertEquals(Intake.RAMP_UP, sim.rampServo.position(), 0);
            assertEquals(Intake.INTAKE_UP, sim.intakeServo.position(), 0);
        }
    }

    @Test
    public void flowerStopsAtTheApproachPlaneEvenWithLateralError() {
        FieldMap.Pickup flower = FieldMap.pickups().get(1);
        SimRobot sim = new SimRobot(new Pose(flower.from.x() + 1, flower.from.y(),
                flower.from.heading()));
        List<String> reports = new ArrayList<>();
        Command pickup = PlannedRoutine.collect(sim.robot, flower, reports::add);
        pickup.schedule();
        assertTrue(sim.cycleUntil(() -> !reports.isEmpty(), 3000));
        sim.cycles(3);
        assertTrue(reports.toString(), reports.get(0).contains("in range"));
        assertFalse(sim.drivetrain.isCommandingMotion());
        assertEquals(flower.to.y() + Planner.FLOWER_EXTRA_REACH_IN, sim.pose().y(), 0.15);
        pickup.cancel();
    }

    @Test
    public void flowerReachIsBoundedAndStopsIfBlocked() {
        double saved = Planner.FLOWER_EXTRA_REACH_IN;
        try {
            FieldMap.Pickup flower = FieldMap.pickups().get(2);
            Planner.FLOWER_EXTRA_REACH_IN = 4;
            for (boolean blocked : new boolean[]{false, true}) {
                SimRobot sim = new SimRobot(flower.from);
                List<String> reports = new ArrayList<>();
                Command pickup = PlannedRoutine.collect(sim.robot, flower, reports::add);
                pickup.schedule();
                assertTrue(sim.cycleUntil(() -> {
                    if (blocked && sim.pose().x() >= flower.to.x() + 0.3) {
                        sim.drivetrain.staticForward = 0.5;
                    }
                    return !reports.isEmpty();
                }, 2500));
                sim.cycles(3);
                assertFalse(sim.drivetrain.isCommandingMotion());
                if (blocked) {
                    assertTrue(reports.toString(), reports.get(0).contains("extra reach limited"));
                    assertEquals(flower.to.x() + 0.3, sim.pose().x(), 0.15);
                } else {
                    assertTrue(reports.toString(), reports.get(0).contains("in range"));
                    assertEquals(flower.to.x() + 3.5, sim.pose().x(), 0.15);
                }
                pickup.cancel();
            }
        } finally {
            Planner.FLOWER_EXTRA_REACH_IN = saved;
        }
    }

    @Test
    public void lateFlowerCutsTheWaitAndBacksOutBeforeFolding() {
        FieldMap.Pickup flower = FieldMap.pickups().get(2);
        SimRobot sim = new SimRobot(flower.from);
        List<String> reports = new ArrayList<>();
        boolean[] retreat = {false};
        Command pickup = PlannedRoutine.flowerPickup(sim.robot, flower, () -> retreat[0],
                reports::add, () -> { throw new AssertionError("missed"); },
                () -> { throw new AssertionError("blocked"); });
        pickup.schedule();
        assertTrue(sim.cycleUntil(() -> !reports.isEmpty(), 3000));
        retreat[0] = true;
        assertTrue(sim.cycleUntil(() -> sim.drivetrain.vx() < 0, 300));
        assertEquals(PlannedRoutine.FLOWER_RAMP_POSITION, sim.rampServo.position(), 0);
        assertTrue(sim.cycleUntil(() -> !pickup.isScheduled(), 2000));
        sim.cycles(3);
        assertEquals(Intake.RAMP_UP, sim.rampServo.position(), 0);
        assertTrue(sim.pose().distance(flower.from) <= 1.5);
    }

    @Test
    public void stalledFlowerApproachTimesOutAndReleasesTheDrive() {
        FieldMap.Pickup flower = FieldMap.pickups().get(2);
        SimRobot sim = new SimRobot(flower.from);
        sim.drivetrain.staticForward = 0.5;  // Both flower powers are below breakaway.
        List<String> reports = new ArrayList<>();
        Command pickup = PlannedRoutine.collect(sim.robot, flower, reports::add);
        pickup.schedule();
        // Deployment and the full 2.5 in creep allowance put the timeout at ~3.01 s.
        assertTrue(sim.cycleUntil(() -> !reports.isEmpty(), 3300));
        sim.cycles(3);
        assertTrue(reports.toString(), reports.get(0).contains("timeout"));
        assertFalse(sim.drivetrain.isCommandingMotion());
        assertTrue(sim.cycleUntil(() -> !pickup.isScheduled(), 2000));
        sim.cycles(3);
        assertEquals(Intake.RAMP_UP, sim.rampServo.position(), 0);
    }

    @Test
    public void blockedFlowerRetreatStopsWithoutFoldingIntoTheBase() {
        FieldMap.Pickup flower = FieldMap.pickups().get(1);
        SimRobot sim = new SimRobot(flower.from);
        List<String> reports = new ArrayList<>();
        Command pickup = PlannedRoutine.collect(sim.robot, flower, reports::add);
        pickup.schedule();
        assertTrue(sim.cycleUntil(() -> !reports.isEmpty(), 3000));
        assertTrue(reports.get(0).contains("in range"));

        // The drivetrain stalls at the stack even though the follower requests a retreat.
        sim.localizer.setPose(flower.to);
        assertTrue(sim.cycleUntil(() -> {
            if (!pickup.isScheduled()) return true;
            sim.drivetrain.stop();
            return false;
        }, 4000));
        sim.cycles(3);
        assertFalse(sim.drivetrain.isCommandingMotion());
        assertEquals(0, sim.intakeMotor.power(), 0);
        assertEquals(PlannedRoutine.FLOWER_RAMP_POSITION, sim.rampServo.position(), 0);
        assertTrue(reports.toString(), reports.get(reports.size() - 1).contains("retreat blocked"));
    }
}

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
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Mirror;
import org.firstinspires.ftc.teamcode.vision.MirrorFrame;
import org.firstinspires.ftc.teamcode.vision.MirrorWorld;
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
    public void parkFromBackWallLineClearsTheAllianceWallFlower() {
        checkParkPastFlower(FieldMap.pickups().get(0).to);
        // A deeper corner finish, just past 90 degrees, selects the opposite park heading.
        checkParkPastFlower(FieldMap.at(8, 8, Math.toRadians(91)));
    }

    private static void checkParkPastFlower(Pose start) {
        SimRobot sim = new SimRobot(start);
        Router.Route route = Router.route(start, FieldMap.park(start.heading()));
        Command drive = sim.robot.drive.follow(PlannedRoutine.path(route));
        FieldMap.Box flower = FieldMap.nearFlower();
        drive.schedule();
        assertTrue(sim.cycleUntil(() -> {
            FieldMap.Box robot = FieldMap.footprint(sim.pose());
            assertFalse("clipped flower at " + sim.pose(), robot.overlaps(flower));
            assertFalse(onAHive(sim.pose()));
            return !drive.isScheduled();
        }, 8000));
        assertTrue(GameRules.parked(FieldMap.footprint(sim.pose())));
    }

    @Test
    public void missedTurnSkipsTheSweepInsteadOfDrivingIntoTheWall() {
        FieldMap.Pickup line = FieldMap.pickups().get(0);
        Pose shot = FieldMap.shotSpots().get(0).pose;
        SimRobot sim = new SimRobot(shot);
        boolean[] missed = {false};
        List<String> reports = new ArrayList<>();
        Command pickup = PlannedRoutine.linePickup(sim.robot, Router.route(shot, line.approach()), line, 50,
                reports::add, () -> missed[0] = true);
        pickup.schedule();
        assertTrue(sim.cycleUntil(() -> {
            assertEquals(0, sim.intakeMotor.power(), 0);
            return !pickup.isScheduled();
        }, 1000));
        assertTrue(missed[0]);
        assertTrue(reports.get(0).contains("not facing the lane"));
        assertTrue(reports.get(0).contains("heading"));
        sim.cycles(2);
        assertFalse(sim.drivetrain.isCommandingMotion());
    }

    @Test
    public void tapeSweepDoesNotWaitForPerfectHold() {
        FieldMap.Pickup line = FieldMap.pickups().get(0);
        Pose from = new Pose(16, line.from.y(), line.from.heading());
        SimRobot sim = new SimRobot(from);
        Command pickup = PlannedRoutine.linePickup(sim.robot, Router.route(from, line.approach()), line,
                3600, result -> {}, () -> {});
        pickup.schedule();
        // Simulate a chassis that cannot settle the final 1.2 inches of the strafe.
        // This is inside the pickup envelope but outside the drive hold's 1-inch tolerance.
        Pose stopped = new Pose(line.from.x() + 1.2, line.from.y(), line.from.heading());
        assertTrue(sim.cycleUntil(() -> {
            sim.localizer.setPose(stopped);
            sim.drivetrain.stop();
            return sim.intakeMotor.power() > 0;
        }, 500));
        pickup.cancel();
    }

    @Test
    public void aPinnedSweepGivesUpQuicklyInsteadOfPushing() {
        // On the robot a sweep stopped short of the lane's end pushed there until its timeout
        // (5 s and more) before the planner moved on. Pinned at the stage, the robot now runs
        // the intake through the strafe and the sweep, then stops once it makes no progress.
        FieldMap.Pickup line = FieldMap.pickups().get(0);
        Pose shot = FieldMap.shotSpots().get(0).pose;
        SimRobot sim = new SimRobot(shot);
        boolean[] missed = {false};
        List<String> reports = new ArrayList<>();
        Command pickup = PlannedRoutine.linePickup(sim.robot, Router.route(shot, line.approach()), line,
                4000, reports::add, () -> missed[0] = true);
        pickup.schedule();
        boolean[] intakeRan = {false};
        long[] pinnedAt = {0};
        assertTrue(sim.cycleUntil(() -> {
            sim.localizer.setPose(line.approach());
            sim.drivetrain.stop();
            if (sim.intakeMotor.power() > 0) {
                intakeRan[0] = true;
                if (pinnedAt[0] == 0) pinnedAt[0] = System.nanoTime();
            }
            return !pickup.isScheduled();
        }, 8000));
        assertTrue(intakeRan[0]);
        double ms = (System.nanoTime() - pinnedAt[0]) / 1e6;
        assertTrue("took " + ms + " ms", ms < PlannedRoutine.LINE_SLIDE_TIMEOUT_MS
                + PlannedRoutine.LINE_STALL_MS + 1500);
        assertTrue(reports.toString(), reports.get(0).contains("stopped short"));
        assertTrue("nothing was swept, so nothing is counted", missed[0]);
    }

    @Test
    public void audienceShotToTapeArrivesIntakeFirst() {
        Pose shot = FieldMap.shotSpots().get(0).pose;
        FieldMap.Pickup line = FieldMap.pickups().get(0);
        SimRobot sim = new SimRobot(shot);
        List<String> reports = new ArrayList<>();
        Command pickup = PlannedRoutine.linePickup(sim.robot, Router.route(shot, line.approach()), line,
                3600, reports::add, () -> {});
        pickup.schedule();
        assertTrue(line.approach().x() >= FieldMap.robotRadius() + FieldMap.CLEARANCE_IN);
        assertTrue(sim.cycleUntil(() -> {
            if (sim.pose().x() < FieldMap.robotRadius()) {
                assertEquals(Math.PI / 2, sim.pose().heading(), Math.toRadians(5));
            }
            return sim.intakeMotor.power() > 0 || !pickup.isScheduled();
        }, 4500));
        assertTrue(reports.toString(), sim.intakeMotor.power() > 0);
        // The intake starts at the end of the turn, before the strafe into the lane.
        assertTrue(sim.pose().x() <= line.approach().x() + PlannedRoutine.STAGE_TOLERANCE_IN);
        assertEquals(Math.PI / 2, sim.pose().heading(), Math.toRadians(5));
        assertTrue(sim.cycleUntil(() -> sim.pose().y() > line.from.y() + 5, 3000));
        assertTrue(sim.intakeMotor.power() > 0);
        pickup.cancel();
    }

    @Test
    public void theTapeSweepMovesAChassisWithStaticFriction() {
        // On the robot the speed-capped Pedro strafe and sweep asked for less power than the
        // chassis needs to start moving, and it crept and twitched short of the pollen.
        FieldMap.Pickup line = FieldMap.pickups().get(0);
        SimRobot sim = new SimRobot(line.approach());
        sim.drivetrain.staticForward = 0.1;
        sim.drivetrain.staticStrafe = 0.2;
        List<String> reports = new ArrayList<>();
        boolean[] missed = {false};
        Command sweep = PlannedRoutine.lineSweep(sim.robot, line, reports::add, () -> missed[0] = true);
        sweep.schedule();
        assertTrue(sim.cycleUntil(() -> !reports.isEmpty(), 6000));
        assertTrue(reports.toString(), reports.get(0).contains("in range"));
        assertFalse(missed[0]);
        assertTrue("never reached the lane at " + sim.pose(),
                Math.abs(sim.pose().x() - line.from.x()) < 1.5);
        sweep.cancel();
    }

    @Test
    public void lineApproachTurnsClearOfTheWallBeforeMovingIntoTheLane() {
        FieldMap.Pickup line = FieldMap.pickups().get(0);
        Pose shot = FieldMap.shotSpots().get(0).pose;
        SimRobot sim = new SimRobot(shot);
        Command approach = PlannedRoutine.lineApproach(sim.robot, shot, line.from);
        approach.schedule();
        assertTrue(sim.cycleUntil(() -> {
            Pose pose = sim.pose();
            double angle = Math.abs(Angle.normalizeSigned(pose.heading()));
            if (angle > Math.toRadians(5) && angle < Math.toRadians(85)) {
                assertTrue("turning too close at " + pose,
                        pose.x() >= FieldMap.robotRadius() + FieldMap.CLEARANCE_IN);
            }
            return !approach.isScheduled();
        }, 4000));
        assertEquals(0, sim.pose().distance(line.from), PlannedRoutine.REACH_TOLERANCE_IN + 0.1);
        assertEquals(Math.PI / 2, sim.pose().heading(), Math.toRadians(PlannedRoutine.REACH_HEADING_DEG));
    }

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
            assertTrue(reports.get(0).contains("heading"));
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
            // Front lip projects toward the stack, with clearance for the base.
            Pose p = sim.pose();
            // CAD ramp pivot, lip centre, half extents and provisional servo travel
            // from the MuJoCo model. Rotate the bottom ball into the lip's frame.
            double angle = 2.1 - 2.335 * (sim.rampServo.position() - 0.08) / 0.67;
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
        assertEquals(flower.to.y() + 2.5, sim.pose().y(), 0.1);
        pickup.cancel();
    }

    @Test
    public void flowerReachIsBoundedAndStopsIfBlocked() {
        double saved = Planner.FLOWER_EXTRA_REACH_IN;
        try {
            FieldMap.Pickup flower = FieldMap.pickups().get(2);
            Planner.FLOWER_EXTRA_REACH_IN = 3;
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
                    assertEquals(flower.to.x() + 2.5, sim.pose().x(), 0.1);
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

    @Test
    public void backWallSweepStopsInsideToleranceAndStaysStoppedDuringIntakeDwell() {
        FieldMap.Pickup line = FieldMap.pickups().get(0);
        assertEquals(line.from.x(), line.to.x(), 1e-6);
        assertTrue(FieldMap.footprint(line.to).xMin >= 0.75);
        assertEquals(Math.PI / 2, line.from.heading(), 1e-6);
        assertEquals(Math.PI / 2, line.to.heading(), 1e-6);
        assertTrue(line.to.y() > line.from.y());
        SimRobot sim = new SimRobot(line.from);
        List<String> reports = new ArrayList<>();
        Command collect = PlannedRoutine.collect(sim.robot, line, reports::add);
        collect.schedule();
        assertTrue(sim.cycleUntil(() -> !reports.isEmpty(), 8000));
        assertTrue(reports.toString(), reports.get(0).contains("in range"));
        assertTrue(sim.pose().distance(line.to) <= PlannedRoutine.LINE_STOP_TOLERANCE_IN);
        sim.cycles(3);  // apply the stop, then disturb the pose to expose any active hold
        assertFalse(sim.drivetrain.isCommandingMotion());
        assertTrue(collect.isScheduled());
        assertTrue(sim.intakeMotor.power() != 0);
        assertEquals(Intake.INTAKE_POLLEN, sim.intakeServo.position(), 0);
        assertEquals(Intake.RAMP_UP, sim.rampServo.position(), 0);
        sim.follower.setPose(new Pose(line.to.x(), line.to.y() - 3, line.to.heading()));
        sim.cycles(10);
        assertFalse(sim.drivetrain.isCommandingMotion());
        assertTrue(sim.cycleUntil(() -> !collect.isScheduled(), 1500));
        sim.cycles(2);
        assertEquals(0, sim.intakeMotor.power(), 0);
        assertEquals(Intake.INTAKE_UP, sim.intakeServo.position(), 0);
    }

    @Test
    public void aTimedOutSweepAlsoStopsAndReportsTheMiss() {
        FieldMap.Pickup line = FieldMap.pickups().get(0);
        SimRobot sim = new SimRobot(line.from);
        List<String> reports = new ArrayList<>();
        double factor = PlannedRoutine.DRIVE_TIMEOUT_FACTOR;
        double slack = PlannedRoutine.DRIVE_SLACK_MS;
        Command collect;
        try {
            PlannedRoutine.DRIVE_TIMEOUT_FACTOR = 0;
            PlannedRoutine.DRIVE_SLACK_MS = 100;
            collect = PlannedRoutine.collect(sim.robot, line, reports::add);
        } finally {
            PlannedRoutine.DRIVE_TIMEOUT_FACTOR = factor;
            PlannedRoutine.DRIVE_SLACK_MS = slack;
        }
        collect.schedule();
        assertTrue(sim.cycleUntil(() -> !reports.isEmpty(), 1500));
        assertTrue(reports.toString(), reports.get(0).contains("stopped short"));
        sim.cycles(3);
        assertFalse(sim.drivetrain.isCommandingMotion());
        assertTrue(sim.cycleUntil(() -> !collect.isScheduled(), 1500));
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

    /**
     * From the audience start with too little time for a shot, the preload is carried and a
     * floor ball is the only thing worth doing: the planner routes round our HIVE's corner to
     * it, the chase collects it, and the robot parks, never on a HIVE.
     */
    @Test
    public void itRoutesRoundAHiveToAMappedFloorBallThenParks() {
        MirrorWorld world = new MirrorWorld().ball(MirrorFrame.BallType.POLLEN, 75, 112);
        List<String> plans = runWithMirror(world, 9_000);
        assertTrue(plans.toString(), plans.get(0).contains("COLLECT_BALL"));
        assertTrue(plans.toString(), plans.get(1).contains("1 collected"));
        assertTrue(plans.toString(), plans.get(plans.size() - 1).contains("PARK"));
        assertTrue("the ball is still on the field", world.balls.isEmpty());
    }

    /**
     * A ball the chase cannot reach (just off a HIVE's end, so the guard stops it) is skipped
     * after one try instead of being chosen again and again.
     */
    @Test
    public void aBallTheChaseCannotReachIsSkippedNotRetried() {
        MirrorWorld world = new MirrorWorld().ball(MirrorFrame.BallType.POLLEN, 51, 85);
        List<String> plans = runWithMirror(world, 9_000);
        int chases = 0;
        for (String p : plans) if (p.contains("COLLECT_BALL")) chases++;
        assertEquals(plans.toString(), 1, chases);
        assertTrue(plans.toString(), plans.get(1).contains("0 collected"));
        assertTrue(plans.toString(), plans.get(plans.size() - 1).contains("PARK"));
        assertEquals(1, world.balls.size());
    }

    /** Runs the planner from the audience start with a mirror camera; returns its decisions. */
    private static List<String> runWithMirror(MirrorWorld world, double deadlineMs) {
        SimRobot sim = new SimRobot(FieldMap.Start.AUDIENCE.pose(), world);
        sim.robot.mirror.setFieldMap(FieldMap.mirrorFieldMap());
        assertTrue("mirror did not map the ball", sim.cycleUntil(() ->
                sim.robot.mirror.status() == Mirror.Status.TRACKING
                        && sim.robot.mirror.balls().size() == world.balls.size(), 1000));
        List<String> plans = new ArrayList<>();
        Command routine = PlannedRoutine.build(sim.robot, Alliance.RED, deadlineMs,
                shoot -> {}, plans::add);
        routine.schedule();
        Pose[] hit = {null};
        assertTrue("never finished", sim.cycleUntil(() -> {
            if (hit[0] == null && onAHive(sim.pose())) hit[0] = sim.pose();
            return !routine.isScheduled();
        }, (long) deadlineMs + 5000));
        assertTrue("drove onto a HIVE at " + hit[0] + ": " + plans, hit[0] == null);
        assertTrue("not parked at " + sim.pose() + " " + plans,
                GameRules.parked(FieldMap.footprint(sim.pose())));
        return plans;
    }
}

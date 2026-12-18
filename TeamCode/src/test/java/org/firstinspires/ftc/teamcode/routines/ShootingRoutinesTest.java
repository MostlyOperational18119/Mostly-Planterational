package org.firstinspires.ftc.teamcode.routines;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.groups.Groups;

import org.firstinspires.ftc.teamcode.auto.AutoPaths;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.sim.FakeVisionSource;
import org.firstinspires.ftc.teamcode.sim.OuttakeTuning;
import org.firstinspires.ftc.teamcode.sim.SimRobot;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;
import org.firstinspires.ftc.teamcode.subsystems.OutGate;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.util.AimController;
import org.firstinspires.ftc.teamcode.util.RangeController;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** The aim-and-shoot routine on the simulated robot, with a perfect camera. */
public class ShootingRoutinesTest {

    private SimRobot sim;
    private OuttakeTuning tuning;

    @Before
    public void setUp() {
        tuning = OuttakeTuning.pinForTests();
        // Most tests here give a shot only a few hundred ms to feed: no settle wait, so the
        // transfer starts the moment the flywheel is ready. The gate test sets its own.
        ShootingRoutines.GATE_SETTLE_MS = 0;
        sim = new SimRobot(new Pose(0, 0, 0));
    }

    @After
    public void restoreTuning() {
        ShootingRoutines.AIM_TIMEOUT_MS = 2000;
        ShootingRoutines.FEED_MS = 1500;
        ShootingRoutines.SHOOT_AIM_TOLERANCE_DEG = 3;
        ShootingRoutines.SQUARE_UP_TIMEOUT_MS = 1500;
        ShootingRoutines.PARK_TIMEOUT_MS = 8000;
        ShootingRoutines.DECIDE_TIMEOUT_MS = 1000;
        ShootingRoutines.PRELOAD_FEED_MS = 5000;
        ShootingRoutines.RANGE_TIMEOUT_MS = 4000;
        ShootingRoutines.AUTO_INTAKE_POWER = 0.8;
        ShootingRoutines.GATE_SETTLE_MS = 500;
        tuning.restore();
    }

    /** The error to a fixed field point, from the simulated pose. */
    private double aimErrorTo(double targetX, double targetY) {
        Pose p = sim.pose();
        double dx = targetX - p.x(), dy = targetY - p.y();
        double h = p.heading();
        double x = dx * Math.cos(h) + dy * Math.sin(h);     // into the robot frame
        double y = -dx * Math.sin(h) + dy * Math.cos(h);
        return AimController.error(x, y);
    }

    private boolean fed() {
        return sim.transferMotor.writes().contains(Transfer.FEED_POWER);
    }

    @Test
    public void aimsThenFeedsThenReleasesEverything() {
        ShootingRoutines.AIM_TIMEOUT_MS = 4000;
        ShootingRoutines.FEED_MS = 300;
        Command routine = ShootingRoutines.aimAndShoot(sim.robot, () -> aimErrorTo(60, 40), () -> Double.NaN);
        routine.schedule();

        assertTrue("never started feeding", sim.cycleUntil(sim.robot.transfer::running, 4000));
        assertTrue("fed before it was aimed", ShootingRoutines.aimedToShoot(aimErrorTo(60, 40)));
        assertTrue("flywheel not spinning while feeding", sim.robot.outtake.running());
        sim.cycle();
        assertEquals("an auto launch runs the intake at its own, higher power",
                ShootingRoutines.AUTO_INTAKE_POWER, sim.intakeMotor.power(), 0.0);

        assertTrue("never finished", sim.cycleUntil(() -> !routine.isScheduled(), 2000));
        sim.cycle();
        assertEquals("the transfer drops back to its idle",
                Transfer.IDLE_POWER, sim.transferMotor.power(), 0.0);
        assertEquals(OutGate.CLOSED_POSITION, sim.outGateServo.position(), 0.0);
        assertEquals(0.0, sim.intakeMotor.power(), 0.0);
        assertEquals("back to the idle", Outtake.IDLE_POWER, sim.outtakeMotor.power(), 0.0);
        double heading = sim.pose().heading();
        sim.cycles(20);
        assertEquals("drive must stop turning once released", heading, sim.pose().heading(), 1e-3);
    }

    @Test
    public void withNoTargetItStillShootsAfterTheAimTimeout() {
        ShootingRoutines.AIM_TIMEOUT_MS = 300;
        ShootingRoutines.FEED_MS = 200;
        // The flywheel is ready at once; only the aim is missing. (A flywheel not yet at speed
        // holds the transfer and the gate back for the whole feed: no shot.)
        Outtake.SPIN_UP_MS = 0;
        Command routine = ShootingRoutines.aimAndShoot(sim.robot, () -> Double.NaN, () -> Double.NaN);
        routine.schedule();
        long start = System.nanoTime();

        assertTrue("never finished", sim.cycleUntil(() -> !routine.isScheduled(), 3000));
        double ms = (System.nanoTime() - start) / 1e6;
        assertTrue("finished before the aim timeout: " + ms, ms >= 300);
        assertTrue(fed());
        assertEquals("nothing to aim at, so no turning", 0, sim.pose().heading(), 1e-3);
    }

    @Test
    public void underVelocityControlItWaitsForTheFlywheel() {
        Outtake.TARGET_RPM = 3000;
        ShootingRoutines.AIM_TIMEOUT_MS = 5000;
        Command routine = ShootingRoutines.aimAndShoot(sim.robot, () -> 0.0, () -> Double.NaN);
        routine.schedule();

        sim.cycles(20);
        assertFalse("fed into a flywheel at 0 rpm", fed());

        sim.outtakeMotor.setVelocity(3000 / 60.0 * Outtake.TICKS_PER_REV);
        assertTrue("never fed once at speed", sim.cycleUntil(this::fed, 200));
    }

    /** A camera that sees red's up CELL at field point (tx, ty), from wherever the sim is. */
    private void see(double tx, double ty) {
        Pose p = sim.pose();
        double dx = tx - p.x(), dy = ty - p.y(), h = p.heading();
        sim.camera.sample = new FakeVisionSource.Frame(System.currentTimeMillis(), 0)
                .cluster(Cell.RED_FAR, dx * Math.cos(h) + dy * Math.sin(h),
                        -dx * Math.sin(h) + dy * Math.cos(h), 49)
                .build();
    }

    /** Cycles until {@code routine} ends, showing the camera red's FAR CELL at {@code height}. */
    private boolean runSeeingRedFarAt(Command routine, double height, long timeoutMs) {
        return runSeeing(Cell.RED_FAR, routine, height, timeoutMs);
    }

    /** Cycles until {@code routine} ends, showing the camera {@code cell} at {@code height},
     *  50 in ahead of the start. */
    private boolean runSeeing(Cell cell, Command routine, double height, long timeoutMs) {
        double tx = 50, ty = 0;
        long deadline = System.nanoTime() + timeoutMs * 1_000_000L;
        while (routine.isScheduled() && System.nanoTime() < deadline) {
            Pose p = sim.pose();
            double dx = tx - p.x(), dy = ty - p.y(), h = p.heading();
            sim.camera.sample = new FakeVisionSource.Frame(System.currentTimeMillis(), 0)
                    .cluster(cell, dx * Math.cos(h) + dy * Math.sin(h),
                            -dx * Math.sin(h) + dy * Math.cos(h), height)
                    .build();
            sim.cycle();
        }
        return !routine.isScheduled();
    }

    @Test
    public void shootIfUpShootsWhenTheTargetCellIsUp() {
        Outtake.SPIN_UP_MS = 0;
        ShootingRoutines.PRELOAD_FEED_MS = 200;
        sim.camera.online = true;
        Command routine = ShootingRoutines.shootIfUp(sim.robot, Alliance.RED, Cell.RED_FAR);
        routine.schedule();

        assertTrue("never finished", runSeeingRedFarAt(routine, 49, 6000));
        assertTrue("did not shoot at an up CELL", fed());
    }

    @Test
    public void shootIfUpStopsWhenTheTargetCellIsDown() {
        ShootingRoutines.DECIDE_TIMEOUT_MS = 200;
        sim.camera.online = true;
        Command routine = ShootingRoutines.shootIfUp(sim.robot, Alliance.RED, Cell.RED_FAR);
        routine.schedule();

        assertTrue("never finished", runSeeingRedFarAt(routine, 34, 1000));
        assertFalse("shot at a down CELL", fed());
        assertFalse(sim.robot.outtake.running());
    }

    @Test
    public void aDownMisreadAtStartDoesNotSkipTheShot() {
        // On the robot: the CELL was up, but the first reading fitted it just under the
        // up/down height, and the robot went straight to park. Any up reading inside the
        // decision window must count.
        Outtake.SPIN_UP_MS = 0;
        ShootingRoutines.PRELOAD_FEED_MS = 200;
        sim.camera.online = true;
        Boolean[] decided = {null};
        Command routine = ShootingRoutines.shootIfUp(sim.robot, Alliance.RED, Cell.RED_FAR,
                shoot -> decided[0] = shoot);
        routine.schedule();

        long deadline = System.nanoTime() + 6_000_000_000L;
        for (int cycle = 0; routine.isScheduled() && System.nanoTime() < deadline; cycle++) {
            // The first five frames read it 40 in high (down); after that, 45.5 (up).
            double height = cycle < 5 ? 40 : 45.5;
            Pose p = sim.pose();
            double dx = 50 - p.x(), dy = -p.y(), h = p.heading();
            sim.camera.sample = new FakeVisionSource.Frame(System.currentTimeMillis(), 0)
                    .cluster(Cell.RED_FAR, dx * Math.cos(h) + dy * Math.sin(h),
                            -dx * Math.sin(h) + dy * Math.cos(h), height)
                    .build();
            sim.cycle();
        }
        assertFalse("never finished", routine.isScheduled());
        assertEquals("decided not to shoot", Boolean.TRUE, decided[0]);
        assertTrue("did not shoot at an up CELL", fed());
    }

    @Test
    public void blueShootsWhenItsFarCellIsUp() {
        // What the blue auto runs: blue's tags (42–45) must go all the way to a launch.
        Outtake.SPIN_UP_MS = 0;
        ShootingRoutines.PRELOAD_FEED_MS = 200;
        sim.camera.online = true;
        Command routine = ShootingRoutines.shootIfUp(sim.robot, Alliance.BLUE, Cell.BLUE_FAR);
        routine.schedule();

        assertTrue("never finished", runSeeing(Cell.BLUE_FAR, routine, 49, 6000));
        assertTrue("did not shoot at blue's up CELL", fed());
    }

    @Test
    public void blueStopsWhenItsFarCellIsDown() {
        ShootingRoutines.DECIDE_TIMEOUT_MS = 200;
        sim.camera.online = true;
        Command routine = ShootingRoutines.shootIfUp(sim.robot, Alliance.BLUE, Cell.BLUE_FAR);
        routine.schedule();

        assertTrue("never finished", runSeeing(Cell.BLUE_FAR, routine, 34, 1000));
        assertFalse("shot at a down CELL", fed());
    }

    @Test
    public void blueIgnoresTheRedHive() {
        // Red's CELL up and in view is "not seen" for blue: it must not shoot at it.
        ShootingRoutines.DECIDE_TIMEOUT_MS = 200;
        sim.camera.online = true;
        Command routine = ShootingRoutines.shootIfUp(sim.robot, Alliance.BLUE, Cell.BLUE_FAR);
        routine.schedule();

        assertTrue("never finished", runSeeing(Cell.RED_AUDIENCE, routine, 49, 1000));
        assertFalse("shot at the other alliance's HIVE", fed());
    }

    @Test
    public void shootIfUpStopsWhenItNeverSeesTheHive() {
        ShootingRoutines.DECIDE_TIMEOUT_MS = 200;
        Command routine = ShootingRoutines.shootIfUp(sim.robot, Alliance.RED, Cell.RED_FAR);
        routine.schedule();

        assertTrue("never finished", sim.cycleUntil(() -> !routine.isScheduled(), 1000));
        assertFalse("shot blind", fed());
    }

    /** Within 2 in of {@code paths.park}, where the auto parks. */
    private void assertParked(AutoPaths paths) {
        Pose p = sim.pose();
        assertEquals("not parked: x", paths.park.x(), p.x(), 2);
        assertEquals("not parked: y", paths.park.y(), p.y(), 2);
    }

    @Test
    public void shootsThenParksWhenTheTargetCellIsUp() {
        Outtake.SPIN_UP_MS = 0;
        ShootingRoutines.PRELOAD_FEED_MS = 200;
        sim.camera.online = true;
        AutoPaths paths = new AutoPaths(AutoPaths.Side.AUDIENCE);
        Command routine = ShootingRoutines.shootIfUpThenPark(sim.robot, Alliance.RED,
                Cell.RED_FAR, paths.shootFrom, paths.toPark, shoot -> {});
        routine.schedule();

        assertTrue("never finished", runSeeingRedFarAt(routine, 49, 15000));
        assertTrue("did not shoot at an up CELL", fed());
        assertParked(paths);
    }

    @Test
    public void theScoringRoutineDecidesOnlyOnceItHasDrivenToTheHive() {
        Outtake.SPIN_UP_MS = 0;
        ShootingRoutines.PRELOAD_FEED_MS = 200;
        sim.camera.online = true;
        // Short stand-ins for the field's legs: the sim runs in real time.
        Pose approachHive = new Pose(0, 12, 0), hive = new Pose(12, 12, 0);
        Pose approachPark = new Pose(12, 0, 0), park = new Pose(0, 0, 0);
        Pose[] atDecision = new Pose[1];
        Command routine = ShootingRoutines.driveToHiveThenShootAndPark(sim.robot, Alliance.RED,
                Cell.RED_FAR,
                AutoPaths.rounded(AutoPaths.START, approachHive, hive, 6, 6),
                hive,
                AutoPaths.rounded(hive, approachPark, park, 6, 6),
                shoot -> atDecision[0] = sim.pose());
        routine.schedule();

        assertTrue("never finished", runSeeingRedFarAt(routine, 49, 20000));
        assertTrue("did not shoot at an up CELL", fed());
        assertEquals("decided before arriving: x", hive.x(), atDecision[0].x(), 3);
        assertEquals("decided before arriving: y", hive.y(), atDecision[0].y(), 3);
        assertEquals("not parked: x", park.x(), sim.pose().x(), 2);
        assertEquals("not parked: y", park.y(), sim.pose().y(), 2);
    }

    @Test
    public void afterAnAimedShotTheRobotSquaresUpBeforeItLeaves() {
        // The scoring side crosses back under the HIVE after shooting, where only a square
        // robot fits: aiming must be undone before it moves off, not on the way.
        Outtake.SPIN_UP_MS = 0;
        ShootingRoutines.PRELOAD_FEED_MS = 200;
        sim.camera.online = true;
        Pose approachHive = new Pose(0, 12, 0), hive = new Pose(12, 12, 0);
        Pose approachPark = new Pose(12, -12, 0), park = new Pose(0, -12, 0);
        boolean[] decided = {false};
        Command routine = ShootingRoutines.driveToHiveThenShootAndPark(sim.robot, Alliance.RED,
                Cell.RED_FAR,
                AutoPaths.rounded(AutoPaths.START, approachHive, hive, 6, 6),
                hive,
                AutoPaths.rounded(hive, approachPark, park, 6, 6),
                shoot -> decided[0] = true);
        routine.schedule();

        // The CELL is off to the right of the hive pose (about −17°), so aiming turns.
        double tx = 50, ty = 0, maxAimTurn = 0, worstAwayFromHive = 0;
        long deadline = System.nanoTime() + 25_000_000_000L;
        while (routine.isScheduled() && System.nanoTime() < deadline) {
            Pose p = sim.pose();
            double dx = tx - p.x(), dy = ty - p.y(), h = p.heading();
            sim.camera.sample = new FakeVisionSource.Frame(System.currentTimeMillis(), 0)
                    .cluster(Cell.RED_FAR, dx * Math.cos(h) + dy * Math.sin(h),
                            -dx * Math.sin(h) + dy * Math.cos(h), 49)
                    .build();
            sim.cycle();
            if (!decided[0]) continue;
            double turned = Math.abs(Math.atan2(Math.sin(p.heading()), Math.cos(p.heading())));
            maxAimTurn = Math.max(maxAimTurn, turned);
            if (p.distance(hive) > 4) worstAwayFromHive = Math.max(worstAwayFromHive, turned);
        }

        assertFalse("never finished", routine.isScheduled());
        assertTrue("did not shoot at an up CELL", fed());
        assertTrue("never turned to aim, so this proves nothing",
                maxAimTurn > Math.toRadians(10));
        assertTrue(String.format("left the shooting spot turned %.1f°",
                        Math.toDegrees(worstAwayFromHive)),
                worstAwayFromHive < Math.toRadians(4));
        assertEquals("not parked: x", park.x(), sim.pose().x(), 2);
        assertEquals("not parked: y", park.y(), sim.pose().y(), 2);
    }

    @Test
    public void thePreloadAndFieldRoutineShootsTwiceCollectsOnceAndParks() {
        Outtake.SPIN_UP_MS = 0;
        ShootingRoutines.PRELOAD_FEED_MS = 200;
        double fieldFeedMs = ShootingRoutines.FIELD_FEED_MS;
        double dwellMs = ShootingRoutines.FIELD_COLLECT_DWELL_MS;
        ShootingRoutines.FIELD_FEED_MS = 200;
        ShootingRoutines.FIELD_COLLECT_DWELL_MS = 100;
        try {
            sim.camera.online = true;
            // A short stand-in for the field's leg: the sim runs in real time.
            Pose turned = AutoPaths.START.withHeading(Math.PI / 2);
            Pose end = new Pose(0, 12, Math.PI / 2);
            // The second shot faces back at the HIVE's other CELL, 42 in behind the start.
            Pose secondShot = new Pose(12, 0, Math.PI), park = new Pose(12, 12, Math.PI);
            boolean[] collectedAtTheEnd = {false};
            Command routine = ShootingRoutines.preloadThenFieldCycle(sim.robot, Alliance.RED,
                    Cell.RED_AUDIENCE, turned,
                    Paths.line(turned, end).constant(turned),
                    Paths.line(end, secondShot).linear(end, secondShot),
                    secondShot,
                    Paths.line(secondShot, park).constant(secondShot),
                    shoot -> {});
            routine.schedule();

            long deadline = System.nanoTime() + 40_000_000_000L;
            int feeds = 0, collects = 0;
            boolean feeding = false, collecting = false, reachedEnd = false;
            int outboundCycles = 0;
            while (routine.isScheduled() && System.nanoTime() < deadline) {
                Pose p = sim.pose();
                // The preload's shot flips the HIVE: from then on only its other CELL is up.
                Cell up = feeds == 0 ? Cell.RED_AUDIENCE : Cell.RED_FAR;
                double tx = up == Cell.RED_AUDIENCE ? 50 : -30;
                double dx = tx - p.x(), dy = -p.y(), h = p.heading();
                sim.camera.sample = new FakeVisionSource.Frame(System.currentTimeMillis(), 0)
                        .cluster(up, dx * Math.cos(h) + dy * Math.sin(h),
                                -dx * Math.sin(h) + dy * Math.cos(h), 49)
                        .build();
                sim.cycle();

                // The motor itself, not the setpoint, along the whole drive out.
                if (Math.hypot(end.x() - sim.pose().x(), end.y() - sim.pose().y()) < 2) {
                    reachedEnd = true;
                }
                if (feeds == 1 && !reachedEnd && sim.pose().y() > 2) {
                    outboundCycles++;
                    assertEquals("intake motor off on the drive out at y=" + sim.pose().y(),
                            Intake.COLLECT_POWER, sim.intakeMotor.power(), 0.0);
                }

                boolean feedingNow = sim.robot.transfer.running();
                boolean collectingNow = sim.robot.intake.running() && !feedingNow;
                if (feedingNow && !feeding) feeds++;
                if (collectingNow && !collecting) collects++;
                if (collectingNow && Math.hypot(end.x() - sim.pose().x(),
                        end.y() - sim.pose().y()) < 2) {
                    collectedAtTheEnd[0] = true;
                }
                feeding = feedingNow;
                collecting = collectingNow;
            }

            assertFalse("never finished", routine.isScheduled());
            assertEquals("the preload and one collection", 2, feeds);
            assertEquals("one trip to the end pose", 1, collects);
            assertTrue("the intake was off at the end pose", collectedAtTheEnd[0]);
            assertTrue("never saw the drive out", outboundCycles > 0);
            assertEquals("not parked: x", park.x(), sim.pose().x(), 2);
            assertEquals("not parked: y", park.y(), sim.pose().y(), 2);
            sim.cycle();
            assertEquals("the intake is left running", 0.0, sim.intakeMotor.power(), 0.0);
        } finally {
            ShootingRoutines.FIELD_FEED_MS = fieldFeedMs;
            ShootingRoutines.FIELD_COLLECT_DWELL_MS = dwellMs;
        }
    }

    /** Seconds to follow {@code path} to its end, from wherever the sim is. */
    private double secondsToFollow(com.pedropathing.paths.Path path) {
        Command follow = sim.robot.drive.follow(path);
        follow.schedule();
        long start = System.nanoTime();
        assertTrue("never finished", sim.cycleUntil(() -> !follow.isScheduled(), 8000));
        return (System.nanoTime() - start) / 1e9;
    }

    @Test
    public void aPathSpeedLimitSlowsThatPathAndNoOther() {
        Pose out = new Pose(24, 0, 0);
        com.pedropathing.config.Modifier limit = sim.foresight.maxVelocityConstraint.at(12.0);
        double unlimited = sim.foresight.maxVelocityConstraint.get();

        double slow = secondsToFollow(
                Paths.line(AutoPaths.START, out).constant(AutoPaths.START).with(limit));
        assertTrue("24 in at 12 in/s took only " + slow + " s", slow >= 1.8);

        double fast = secondsToFollow(Paths.line(out, AutoPaths.START).constant(AutoPaths.START));
        assertTrue("the limit leaked into the next path: " + fast + " s", fast < slow * 0.7);
        assertEquals(unlimited, sim.foresight.maxVelocityConstraint.get(), 0.0);
    }

    @Test
    public void aSpeedLimitCutShortByItsTimeoutDoesNotLeak() {
        double unlimited = sim.foresight.maxVelocityConstraint.get();
        Command cut = com.pedropathing.ivy.groups.Groups.race(
                sim.robot.drive.follow(Paths.line(AutoPaths.START, new Pose(24, 0, 0))
                        .constant(AutoPaths.START)
                        .with(sim.foresight.maxVelocityConstraint.at(12.0))),
                com.pedropathing.ivy.commands.Commands.waitMs(300));
        cut.schedule();
        assertTrue("never finished", sim.cycleUntil(() -> !cut.isScheduled(), 2000));
        sim.cycle();
        assertEquals("still limited after the timeout",
                unlimited, sim.foresight.maxVelocityConstraint.get(), 0.0);
    }

    @Test
    public void theSettleWaitDelaysTheFeedWithTheFlywheelStillRunning() {
        Outtake.SPIN_UP_MS = 0;
        sim.camera.online = true;
        // Already at range and straight ahead, so it is ready almost at once.
        Command routine = ShootingRoutines.rangeAndShoot(sim.robot, Alliance.RED, 300, 100);
        see(RangeController.SHOT_DISTANCE_IN, 0);
        sim.cycle();
        routine.schedule();

        long readyAt = 0, deadline = System.nanoTime() + 3_000_000_000L;
        while (!sim.robot.transfer.running() && System.nanoTime() < deadline) {
            see(RangeController.SHOT_DISTANCE_IN, 0);
            sim.cycle();
            if (readyAt == 0 && ShootingRoutines.readyToShoot(sim.robot, Alliance.RED)) {
                readyAt = System.nanoTime();
            }
            if (readyAt != 0) {
                assertTrue("flywheel stopped during the wait", sim.robot.outtake.running());
            }
        }
        assertTrue("never fed", sim.robot.transfer.running());
        assertTrue("never ready", readyAt != 0);
        double waitedMs = (System.nanoTime() - readyAt) / 1e6;
        assertTrue("fed after only " + waitedMs + " ms", waitedMs >= 290);
    }

    @Test
    public void anAutoFeedEndsOnceTheHiveTips() {
        // On the robot the full 5 s preload feed sat the robot still long after the HIVE had
        // tipped. The feed now ends once the CELL shot at reads down.
        Outtake.SPIN_UP_MS = 0;
        sim.camera.online = true;
        double d = RangeController.SHOT_DISTANCE_IN;
        Command routine = ShootingRoutines.rangeAndShoot(sim.robot, Alliance.RED, 5000);
        see(d, 0);
        sim.cycle();
        routine.schedule();

        long fedAt = 0, deadline = System.nanoTime() + 6_000_000_000L;
        while (routine.isScheduled() && System.nanoTime() < deadline) {
            boolean tipped = fedAt != 0
                    && System.nanoTime() - fedAt > ShootingRoutines.FEED_MIN_MS * 1e6 / 2;
            sim.camera.sample = new FakeVisionSource.Frame(System.currentTimeMillis(), 0)
                    .cluster(Cell.RED_FAR, d, 0, tipped ? 30 : 49).build();
            sim.cycle();
            if (fedAt == 0 && sim.robot.transfer.running()) fedAt = System.nanoTime();
        }
        assertTrue("never fed", fedAt != 0);
        assertFalse("feed ran its full time", routine.isScheduled());
        double fedMs = (System.nanoTime() - fedAt) / 1e6;
        assertTrue("fed " + fedMs + " ms", fedMs >= ShootingRoutines.FEED_MIN_MS - 50
                && fedMs < ShootingRoutines.FEED_MIN_MS + ShootingRoutines.TIP_CONFIRM_MS + 700);
    }

    @Test
    public void anAutoFeedEndsOnceTheFlywheelGoesQuietWithoutATip() {
        // On the robot the robot sat ~3 s after each launch: the HIVE did not tip (or vision
        // missed it), so the feed ran its cap. Three dips, then quiet, with the CELL still up.
        Outtake.TARGET_RPM = 3000;
        sim.camera.online = true;
        double d = RangeController.SHOT_DISTANCE_IN;
        Command routine = ShootingRoutines.rangeAndShoot(sim.robot, Alliance.RED, 5000);
        setRpm(3000);
        see(d, 0);
        sim.cycle();
        routine.schedule();

        long fedAt = 0, lastShot = 0, deadline = System.nanoTime() + 6_000_000_000L;
        while (routine.isScheduled() && System.nanoTime() < deadline) {
            see(d, 0);
            long now = System.nanoTime();
            if (fedAt == 0 && sim.robot.transfer.running()) fedAt = now;
            double t = fedAt == 0 ? -1 : (now - fedAt) / 1e6;
            boolean dip = t >= 0 && t < 1200 && t % 400 < 150;    // 3 shots, 400 ms apart
            setRpm(dip ? 2700 : 3000);
            if (dip) lastShot = now;
            sim.cycle();
        }
        assertTrue("never fed", fedAt != 0);
        assertFalse("feed ran its full time", routine.isScheduled());
        double afterMs = (System.nanoTime() - lastShot) / 1e6;
        assertTrue("ended " + afterMs + " ms after the last shot",
                afterMs >= ShootingRoutines.SHOT_QUIET_MS - 50
                        && afterMs < ShootingRoutines.SHOT_QUIET_MS + 400);
        assertTrue(ShootingRoutines.lastFeed, ShootingRoutines.lastFeed.startsWith("flywheel quiet"));
        assertTrue(ShootingRoutines.lastFeed, ShootingRoutines.lastFeed.endsWith("3 dips"));
    }

    private void setRpm(double rpm) {
        sim.outtakeMotor.setVelocity(rpm / 60.0 * Outtake.TICKS_PER_REV);
    }

    @Test
    public void afterAutoTheMechanismsStayStopped() {
        sim.cycles(3);
        assertTrue(sim.outtakeMotor.power() > 0);       // the idles, before
        sim.robot.stopMechanisms();
        sim.cycles(5);
        assertEquals(0, sim.outtakeMotor.power(), 0);
        assertEquals(0, sim.transferMotor.power(), 0);
        assertEquals(0, sim.intakeMotor.power(), 0);
    }

    @Test
    public void tooCloseInAutoItShootsFromWhereItIsWithoutBackingUp() {
        Outtake.SPIN_UP_MS = 0;
        sim.camera.online = true;
        // 12 in inside range, straight ahead: TeleOp would back up; autonomous must not, since
        // a wall is behind the robot at every autonomous shooting spot.
        double tx = RangeController.SHOT_DISTANCE_IN - 12;
        Command routine = ShootingRoutines.rangeAndShoot(sim.robot, Alliance.RED, 100);
        see(tx, 0);
        sim.cycle();
        routine.schedule();

        long start = System.nanoTime(), deadline = start + 3_000_000_000L;
        while (!sim.robot.transfer.running() && System.nanoTime() < deadline) {
            see(tx, 0);
            sim.cycle();
            assertTrue("backed up to " + sim.pose().x(), sim.pose().x() > -0.5);
        }
        assertTrue("never fed", sim.robot.transfer.running());
        double waitedMs = (System.nanoTime() - start) / 1e6;
        assertTrue("waited out the range timeout (" + waitedMs + " ms)",
                waitedMs < ShootingRoutines.RANGE_TIMEOUT_MS / 2);
    }

    @Test
    public void parksWithoutShootingWhenTheTargetCellIsDown() {
        ShootingRoutines.DECIDE_TIMEOUT_MS = 200;
        sim.camera.online = true;
        AutoPaths paths = new AutoPaths(AutoPaths.Side.AUDIENCE);
        Command routine = ShootingRoutines.shootIfUpThenPark(sim.robot, Alliance.RED,
                Cell.RED_FAR, paths.shootFrom, paths.toPark, shoot -> {});
        routine.schedule();

        assertTrue("never finished", runSeeingRedFarAt(routine, 34, 15000));
        assertFalse("shot at a down CELL", fed());
        assertParked(paths);
    }

    @Test
    public void teleopShootTurnsDrivesToRangeThenFeeds() {
        Outtake.SPIN_UP_MS = 100;
        sim.camera.online = true;
        // Target 70 in away and 20 in to the left: has to turn and close 20 in.
        double tx = 70 * Math.cos(0.28), ty = 70 * Math.sin(0.28);
        Command shoot = ShootingRoutines.teleopShoot(sim.robot, Alliance.RED,
                () -> 0, () -> 0, () -> 0);
        see(tx, ty);
        sim.cycle();
        shoot.schedule();

        long deadline = System.nanoTime() + 5_000_000_000L;
        while (!sim.robot.transfer.running() && System.nanoTime() < deadline) {
            see(tx, ty);
            sim.cycle();
        }
        assertTrue("never fed", sim.robot.transfer.running());
        double distance = Math.hypot(tx - sim.pose().x(), ty - sim.pose().y());
        assertEquals("fed out of range", RangeController.SHOT_DISTANCE_IN, distance,
                RangeController.TOLERANCE_IN);
        assertTrue("fed before aimed", ShootingRoutines.aimedToShoot(sim.robot.aimError(Alliance.RED)));
        assertTrue(sim.robot.outtake.running());
        assertEquals("hold-Y keeps the regular intake power",
                Intake.COLLECT_POWER, sim.robot.intake.power(), 0.0);

        shoot.cancel();
        sim.cycle();
        assertEquals("releasing drops the transfer to its idle",
                Transfer.IDLE_POWER, sim.transferMotor.power(), 0.0);
        assertFalse("releasing closes the gate", sim.robot.outGate.isOpen());
        assertEquals("releasing stops the intake", 0.0, sim.intakeMotor.power(), 0.0);
        assertEquals("back to the idle", Outtake.IDLE_POWER, sim.outtakeMotor.power(), 0.0);
    }

    @Test
    public void teleopShootWithNoTargetNeverFeedsAndLeavesTheSticksLive() {
        Outtake.SPIN_UP_MS = 0;
        Command shoot = ShootingRoutines.teleopShoot(sim.robot, Alliance.RED,
                () -> 0.5, () -> 0, () -> 0);
        shoot.schedule();
        sim.cycles(100);
        assertFalse("fed blind", fed());
        assertTrue("driver's forward ignored", sim.pose().x() > 1);
    }

    @Test
    public void aRobotStalledJustOutsideTheAimDeadbandStillFeeds() {
        // The aim controller stops correcting inside AimController.TOLERANCE (1.5°); a robot
        // that comes to rest at 2° off — too little turn power left to move it — must still
        // count as aimed, or hold-Y would never feed until pressed again.
        Outtake.SPIN_UP_MS = 0;
        double stalled = Math.toRadians(2);
        assertFalse("premise: outside the controller's deadband", AimController.onTarget(stalled));
        assertTrue(ShootingRoutines.aimedToShoot(stalled));
        assertFalse(ShootingRoutines.aimedToShoot(Math.toRadians(5)));
        assertFalse(ShootingRoutines.aimedToShoot(Double.NaN));
    }

    @Test
    public void transferAndGateWaitForTheFlywheelThenStartTogether() {
        Outtake.SPIN_UP_MS = 100;
        ShootingRoutines.GATE_SETTLE_MS = 500;
        assertEquals("closed from construction",
                OutGate.CLOSED_POSITION, sim.outGateServo.position(), 0.0);
        // Feed straight away, with the flywheel still at rest.
        Command launch = Groups.parallel(sim.robot.outtake.spinFor(() -> Double.NaN),
                ShootingRoutines.feed(sim.robot));
        launch.schedule();
        sim.cycle();
        assertEquals("the transfer idles while the flywheel spins up",
                Transfer.IDLE_POWER, sim.transferMotor.power(), 0.0);
        assertFalse(sim.robot.outGate.isOpen());

        assertTrue("flywheel never ready", sim.cycleUntil(sim.robot.outtake::readyToFeed, 3000));
        long readyAt = System.nanoTime();
        // Every cycle until the transfer goes to feed speed, the gate must still be shut; the
        // cycle it does, the gate must open with it.
        long deadline = readyAt + 3_000_000_000L;
        while (sim.transferMotor.power() != Transfer.FEED_POWER && System.nanoTime() < deadline) {
            assertFalse("gate opened before the transfer went to feed speed",
                    sim.robot.outGate.isOpen());
            assertEquals(OutGate.CLOSED_POSITION, sim.outGateServo.position(), 0.0);
            sim.cycle();
        }
        assertEquals("transfer never went to feed speed",
                Transfer.FEED_POWER, sim.transferMotor.power(), 0.0);
        assertEquals("the gate opens in the same write as the transfer",
                OutGate.OPEN_POSITION, sim.outGateServo.position(), 0.0);
        assertTrue("went before the flywheel had settled",
                System.nanoTime() - readyAt >= (ShootingRoutines.GATE_SETTLE_MS - 20) * 1e6);

        launch.cancel();
        sim.cycle();
        assertEquals(OutGate.CLOSED_POSITION, sim.outGateServo.position(), 0.0);
        assertEquals(Transfer.IDLE_POWER, sim.transferMotor.power(), 0.0);
    }
}

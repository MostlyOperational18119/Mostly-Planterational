package org.firstinspires.ftc.teamcode.routines;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.behaviors.ConflictBehavior;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.sim.SimRobot;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Mirror;
import org.firstinspires.ftc.teamcode.util.ChaseController;
import org.firstinspires.ftc.teamcode.util.Timeouts;
import org.firstinspires.ftc.teamcode.vision.BallMap;
import org.firstinspires.ftc.teamcode.vision.MirrorFrame.BallType;
import org.firstinspires.ftc.teamcode.vision.MirrorWorld;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

public class CollectRoutinesTest {

    private MirrorWorld world;
    private SimRobot sim;

    @Before
    public void setUp() {
        world = new MirrorWorld();
        sim = new SimRobot(new Pose(48, 72, 0), world);
    }

    private final double maxSpeed = ChaseController.MAX_SPEED;
    private final double maxTurn = ChaseController.MAX_TURN;
    private final double stallMs = CollectRoutines.STALL_MS;
    private int collected = -1;
    private String report;

    @After
    public void stop() {
        ChaseController.MAX_SPEED = maxSpeed;
        ChaseController.MAX_TURN = maxTurn;
        CollectRoutines.STALL_MS = stallMs;
        Scheduler.reset();
        sim.robot.stop();
    }

    @Test
    public void collectsABallAheadAndReleasesDriveAndIntake() {
        world.ball(BallType.POLLEN, 72, 72);
        confirmBalls(1);
        Command collect = Timeouts.limit(CollectRoutines.collectNearest(sim.robot, Alliance.RED), 2000);
        collect.schedule();
        sim.cycle();
        assertEquals(Intake.COLLECT_POWER, sim.intakeMotor.power(), 0);
        assertFalse("chase must own the drive", canClaim(sim.robot.drive));
        assertFalse("chase must own the intake", canClaim(sim.robot.intake));
        assertTrue(sim.cycleUntil(() -> sim.robot.mirror.balls().isEmpty(), 1800));
        assertTrue(world.balls.isEmpty());
        assertEquals(0, sim.intakeMotor.power(), 0);
        sim.cycle();    // Timeouts.limit reports the finished child on the next cycle.
        assertFalse(collect.isScheduled());
        assertReleased();
    }

    @Test
    public void turnsAndCollectsABallToTheSideAndBehind() {
        world.ball(BallType.POLLEN, 34, 88);
        confirmBalls(1);
        Command collect = CollectRoutines.collectNearest(sim.robot, Alliance.RED, 2500);
        collect.schedule();
        assertTrue(sim.cycleUntil(() -> !collect.isScheduled(), 3000));
        assertTrue(world.balls.isEmpty());
        assertReleased();
    }

    @Test
    public void collectsTwoBallsUnderOneTimeout() {
        world.ball(BallType.POLLEN, 70, 72).ball(BallType.RED_NECTAR, 81, 84)
                .ball(BallType.POLLEN, 106, 72);
        confirmBalls(3);
        Command collect = CollectRoutines.collect(sim.robot, Alliance.RED, 2, 3000);
        collect.schedule();
        assertTrue(sim.cycleUntil(() -> !collect.isScheduled(), 3500));
        assertEquals(1, world.balls.size());
        assertEquals(106, world.balls.get(0)[0], 0);
        assertReleased();
    }

    @Test
    public void aBallRemovedOutOfReachDoesNotCountAsCollected() {
        world.ball(BallType.POLLEN, 76, 72).ball(BallType.POLLEN, 84, 82);
        confirmBalls(2);
        Command collect = CollectRoutines.collectNearest(sim.robot, Alliance.RED, 2500);
        collect.schedule();
        sim.cycle();
        world.balls.remove(0);
        assertTrue(sim.cycleUntil(() -> !collect.isScheduled(), 3000));
        assertTrue(world.balls.isEmpty());
        assertReleased();
    }

    @Test
    public void emptyMapFinishesOnTheFirstCycle() {
        confirmBalls(0);
        assertFinishesImmediately();
    }

    @Test
    public void offlineMirrorFinishesOnTheFirstCycle() {
        world.ball(BallType.POLLEN, 72, 72);
        confirmBalls(1);
        sim.mirrorCamera.online = false;
        assertFinishesImmediately();
    }

    @Test
    public void opponentNectarIsLeftAlone() {
        world.ball(BallType.BLUE_NECTAR, 72, 72);
        confirmBalls(1);
        assertFinishesImmediately();
        assertEquals(1, world.balls.size());
    }

    @Test
    public void timeoutReleasesBothRequirements() {
        world.ball(BallType.POLLEN, 86, 72);
        confirmBalls(1);
        Command collect = CollectRoutines.collect(sim.robot, Alliance.RED, 2, 150);
        collect.schedule();
        sim.cycle();
        assertEquals(Intake.COLLECT_POWER, sim.intakeMotor.power(), 0);
        assertTrue(sim.cycleUntil(() -> !collect.isScheduled(), 500));
        assertEquals(1, world.balls.size());
        assertReleased();
    }

    @Test
    public void cancelReleasesBothRequirements() {
        world.ball(BallType.POLLEN, 86, 72);
        confirmBalls(1);
        Command collect = CollectRoutines.collectNearest(sim.robot, Alliance.RED, 2000);
        collect.schedule();
        sim.cycles(3);
        assertTrue(sim.drivetrain.isCommandingMotion());
        collect.cancel();
        assertReleased();
    }

    @Test
    public void pollenSetsTheIntakeForPollenAndEndsAtTheWall() {
        world.ball(BallType.POLLEN, 72, 72);
        confirmBalls(1);
        Command collect = CollectRoutines.collectNearest(sim.robot, Alliance.RED, 2000);
        collect.schedule();
        sim.cycle();
        assertEquals(Intake.RAMP_UP, sim.robot.intake.rampPosition(), 0);
        assertEquals(Intake.INTAKE_POLLEN, sim.robot.intake.intakeServoPosition(), 0);
        assertTrue(sim.cycleUntil(() -> !collect.isScheduled(), 2500));
        assertEquals(Intake.RAMP_UP, sim.robot.intake.rampPosition(), 0);
        assertEquals(Intake.INTAKE_UP, sim.robot.intake.intakeServoPosition(), 0);
    }

    @Test
    public void ownNectarSetsTheIntakeForNectar() {
        world.ball(BallType.RED_NECTAR, 72, 72);
        confirmBalls(1);
        Command collect = CollectRoutines.collectNearest(sim.robot, Alliance.RED, 2000);
        collect.schedule();
        sim.cycle();
        assertEquals(Intake.INTAKE_NECTAR, sim.robot.intake.intakeServoPosition(), 0);
        collect.cancel();
        assertEquals(Intake.INTAKE_UP, sim.robot.intake.intakeServoPosition(), 0);
        assertReleased();
    }

    @Test
    public void aChaseThatNeverStartedLeavesTheServosAlone() {
        confirmBalls(0);
        sim.robot.intake.setForNectar().schedule();
        sim.cycle();
        assertFinishesImmediately();
        assertEquals(Intake.INTAKE_NECTAR, sim.robot.intake.intakeServoPosition(), 0);
    }

    @Test
    public void collectBallCollectsTheLockedBallNotTheNearer() {
        clearOfTheHives();
        world.ball(BallType.POLLEN, 30, 44).ball(BallType.POLLEN, 66, 36);
        confirmBalls(2);
        int far = idNear(66, 36);
        Command collect = collectBall(far, 3000);
        collect.schedule();
        assertTrue(sim.cycleUntil(() -> !collect.isScheduled(), 3500));
        assertEquals(report, 1, collected);
        assertTrue(report, report.contains("collected"));
        assertEquals(1, world.balls.size());
        assertEquals(44, world.balls.get(0)[1], 0);
        assertReleased();
    }

    @Test
    public void collectBallEndsWhenItsBallGoesOutOfReach() {
        clearOfTheHives();
        world.ball(BallType.POLLEN, 82, 24).ball(BallType.POLLEN, 52, 40);
        confirmBalls(2);
        int far = idNear(82, 24);
        Command collect = collectBall(far, 3000);
        collect.schedule();
        sim.cycle();
        world.balls.removeIf(b -> b[0] == 82);       // another robot took it
        assertTrue(sim.cycleUntil(() -> !collect.isScheduled(), 1500));
        assertEquals(0, collected);
        assertTrue(report, report.contains("out of reach"));
        assertEquals("the other ball is left for the planner", 1, world.balls.size());
        assertReleased();
    }

    @Test
    public void collectBallGivesUpWhenStalled() {
        clearOfTheHives();
        world.ball(BallType.POLLEN, 62, 24);
        confirmBalls(1);
        ChaseController.MAX_SPEED = 0;           // pushing against something: no progress
        ChaseController.MAX_TURN = 0;
        Command collect = collectBall(idNear(62, 24), 5000);
        collect.schedule();
        long t0 = System.nanoTime();
        assertTrue(sim.cycleUntil(() -> !collect.isScheduled(), 2000));
        assertTrue((System.nanoTime() - t0) / 1e6 >= CollectRoutines.STALL_MS);
        assertEquals(0, collected);
        assertTrue(report, report.contains("stalled"));
        assertEquals(Intake.INTAKE_UP, sim.robot.intake.intakeServoPosition(), 0);
        assertReleased();
    }

    @Test
    public void aChaseEndsWhenTheIntakeReadsFull() {
        clearOfTheHives();
        world.ball(BallType.POLLEN, 62, 24);
        confirmBalls(1);
        ChaseController.MAX_SPEED = 0;           // never reaches the ball: only "full" ends it
        ChaseController.MAX_TURN = 0;
        CollectRoutines.STALL_MS = 10_000;       // and not the stall guard
        sim.intakeMotor.setVelocity(700);        // in the full band once the intake runs
        Command collect = collectBall(idNear(62, 24), 5000);
        collect.schedule();
        assertTrue(sim.cycleUntil(() -> !collect.isScheduled(), 3000));
        assertEquals(0, collected);
        assertTrue(report, report.contains("full"));
        assertEquals(0, sim.intakeMotor.power(), 0);
        assertReleased();
    }

    @Test
    public void collectBallStopsBeforeItsFootprintReachesAHive() {
        // Our HIVE starts at x = 52 (y 72-97). The ball just off its end is closer to the HIVE
        // than the front of the robot is long, so the guard ends the chase first.
        sim.follower.setPose(new Pose(25, 85, 0));
        sim.cycle();
        world.ball(BallType.POLLEN, 51, 85);
        confirmBalls(1);
        Command collect = collectBall(idNear(51, 85), 3000);
        collect.schedule();
        assertTrue(sim.cycleUntil(() -> !collect.isScheduled(), 3000));
        assertTrue(report, report.contains("obstacle ahead"));
        assertEquals(0, collected);
        assertFalse(org.firstinspires.ftc.teamcode.field.FieldMap.hitsObstacle(sim.pose()));
        assertReleased();
    }

    /** collectBall's guard works in the field frame: start where no HIVE is near. */
    private void clearOfTheHives() {
        sim.follower.setPose(new Pose(30, 24, 0));
        sim.cycle();
    }

    private Command collectBall(int id, double timeoutMs) {
        return CollectRoutines.collectBall(sim.robot, Alliance.RED, id, timeoutMs,
                n -> collected = n, s -> report = s);
    }

    private int idNear(double x, double y) {
        for (BallMap.Piece p : sim.robot.mirror.balls()) if (p.distanceTo(x, y) < 3) return p.id;
        throw new AssertionError("no mapped ball near " + x + ", " + y);
    }

    private void confirmBalls(int count) {
        assertTrue("mirror did not map the test field", sim.cycleUntil(() ->
                sim.robot.mirror.status() == Mirror.Status.TRACKING
                        && sim.robot.mirror.balls().size() == count, 500));
    }

    private void assertFinishesImmediately() {
        Command collect = CollectRoutines.collect(sim.robot, Alliance.RED, 2, 2000);
        collect.schedule();
        sim.cycle();
        assertFalse(collect.isScheduled());
        assertEquals(0, sim.intakeMotor.power(), 0);
        assertFalse(sim.drivetrain.isCommandingMotion());
        assertReleased();
    }

    private void assertReleased() {
        sim.cycles(2);   // Let the follower apply Drive.write()'s stop.
        assertEquals(0, sim.intakeMotor.power(), 0);
        assertFalse(sim.drivetrain.isCommandingMotion());
        assertTrue("drive requirement not released", canClaim(sim.robot.drive));
        assertTrue("intake requirement not released", canClaim(sim.robot.intake));
    }

    private static boolean canClaim(Object requirement) {
        Command probe = Command.build().requiring(requirement)
                .setConflictBehavior(ConflictBehavior.CANCEL);
        probe.schedule();
        boolean claimed = Scheduler.isRunning(probe);
        if (claimed) probe.cancel();
        return claimed;
    }
}

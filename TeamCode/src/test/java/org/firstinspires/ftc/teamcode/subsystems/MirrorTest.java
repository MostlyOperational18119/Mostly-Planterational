package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.sim.FakeMirrorSource;
import org.firstinspires.ftc.teamcode.util.PoseHistory;
import org.firstinspires.ftc.teamcode.vision.BallMap;
import org.firstinspires.ftc.teamcode.vision.FieldMap;
import org.firstinspires.ftc.teamcode.vision.MirrorFrame;
import org.firstinspires.ftc.teamcode.vision.MirrorSample;
import org.firstinspires.ftc.teamcode.vision.MirrorWorld;
import org.firstinspires.ftc.teamcode.vision.RobotTracker;
import org.junit.Test;

public class MirrorTest {

    private static final long FRAME_MS = 40;
    private static final double LATENCY_MS = 30;

    private final FakeMirrorSource camera = new FakeMirrorSource();
    private final MirrorWorld world = new MirrorWorld();
    private final PoseHistory poses = new PoseHistory();
    private long now = 10_000;
    private final Mirror mirror = new Mirror(camera, MirrorWorld.CAL, () -> now);

    /** Records our pose each ms from {@code now} for {@code ms}, moving at (vx, 0) in/s from x. */
    private double drive(double x, double vx, long ms) {
        for (int i = 0; i < ms; i++) {
            now++;
            x += vx / 1000;
            poses.record(now, x, 72, 0);
        }
        return x;
    }

    private void cycle() {
        mirror.read();
        mirror.track(poses);
    }

    @Test
    public void offlineUntilTheCameraAnswers() {
        cycle();
        assertEquals(Mirror.Status.OFFLINE, mirror.status());
        camera.online = true;
        cycle();
        assertEquals(Mirror.Status.WAITING, mirror.status());
    }

    @Test
    public void anotherPipelinesOutputIsNotAMirrorFrame() {
        camera.online = true;
        camera.sample = new MirrorSample(new double[32], now, LATENCY_MS);   // AprilTags: zeros
        drive(0, 0, 50);
        cycle();
        assertEquals(Mirror.Status.NOT_MIRROR, mirror.status());
        assertTrue(mirror.robots().isEmpty());
    }

    @Test
    public void placesARobotWithThePoseAtCaptureNotNow() {
        // We drive at 60 in/s toward a still robot at x = 110. Each frame shows the world as it
        // was LATENCY_MS earlier; placing it with today's pose would put the robot ~2 in short.
        world.robot(110, 72);
        camera.online = true;
        double x = drive(40, 60, 100);
        for (int i = 0; i < 5; i++) {
            Pose atCapture = poses.poseAt(now - (long) LATENCY_MS);
            camera.sample = new MirrorSample(world.output(atCapture), now, LATENCY_MS);
            cycle();
            x = drive(x, 60, FRAME_MS);
        }
        assertEquals(Mirror.Status.TRACKING, mirror.status());
        assertEquals(1, mirror.robots().size());
        RobotTracker.Track t = mirror.robots().get(0);
        assertEquals(110, t.x(), 1.5);
        assertEquals(72, t.y(), 1.5);
    }

    @Test
    public void aFrameTooOldIsNotUsedAndNothingIsReported() {
        world.robot(110, 72);
        camera.online = true;
        drive(40, 0, 100);
        for (int i = 0; i < 4; i++) {
            camera.sample = new MirrorSample(world.output(poses.poseAt(now)), now, LATENCY_MS);
            cycle();
            drive(40, 0, FRAME_MS);
        }
        assertEquals(1, mirror.robots().size());
        drive(40, 0, 200);                                  // the camera stops sending
        cycle();
        assertEquals(Mirror.Status.STALE, mirror.status());
        assertTrue(mirror.robots().isEmpty());
    }

    @Test
    public void noPoseHistoryYetMeansNoTracking() {
        world.robot(110, 72);
        camera.online = true;
        camera.sample = new MirrorSample(world.output(new Pose(40, 72, 0)), now, LATENCY_MS);
        cycle();
        assertEquals(Mirror.Status.NO_POSE, mirror.status());
    }

    @Test
    public void aFieldMapTakesTheWallsOut() {
        world.walls = new double[] {0, 0, 144, 144};
        world.boxes.add(new double[] {90, 60, 115, 85});
        mirror.setFieldMap(new FieldMap(0, 0, 144, 144).withStructure(90, 60, 115, 85));
        camera.online = true;
        drive(40, 0, 100);
        for (int i = 0; i < 5; i++) {
            camera.sample = new MirrorSample(world.output(poses.poseAt(now)), now, LATENCY_MS);
            cycle();
            drive(40, 0, FRAME_MS);
        }
        assertEquals(Mirror.Status.TRACKING, mirror.status());
        assertTrue(mirror.robots().isEmpty());
    }

    @Test
    public void placesBallsWithThePoseAtCaptureAndHidesThemWhenStale() {
        world.ball(MirrorFrame.BallType.POLLEN, 100, 60);
        camera.online = true;
        double x = drive(40, 60, 100);
        for (int i = 0; i < 4; i++) {
            Pose atCapture = poses.poseAt(now - (long) LATENCY_MS);
            camera.sample = new MirrorSample(world.output(atCapture), now, LATENCY_MS);
            cycle();
            x = drive(x, 60, FRAME_MS);
        }
        assertEquals(1, mirror.balls().size());
        BallMap.Piece p = mirror.balls().get(0);
        assertEquals(100, p.x(), 0.8);
        assertEquals(60, p.y(), 0.8);
        assertEquals(p, mirror.nearestCollectible(null, x, 72));

        drive(x, 0, 200);                                   // the camera stops sending
        cycle();
        assertTrue(mirror.balls().isEmpty());
        assertNull(mirror.nearestCollectible(null, x, 72));
    }

    @Test
    public void stopClosesTheCamera() {
        mirror.stop();
        assertTrue(camera.closed);
    }
}

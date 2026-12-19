package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;

import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.FieldMap;
import org.firstinspires.ftc.teamcode.subsystems.Vision;
import org.firstinspires.ftc.teamcode.subsystems.Mirror;
import org.firstinspires.ftc.teamcode.vision.MirrorFrame;
import org.junit.Test;

public class SimPlannerTest {
    // First native loose-lane capture, including the nearer opponent nectar.
    static final int[] MIRROR = {
            11600688, 10863591, 1, 458752, 614870, 6671187, 4197349, 10538205,
            10358069, 10210709, 10079737, 4198542, 0, 0, 0, 0, 0, 4350239,
            1848889, 9022048, 1842405, 641483, 2847997, 2740367, 4971669,
            11135772, 6909153, 11305568, 11053489, 2624109, 13685157, 8931878
    };

    @Test public void nativeMirrorKeepsCaptureTimeAcrossOverlappingFrames() {
        SimPlanner auto = new SimPlanner(Alliance.RED, FieldMap.Start.AUDIENCE, 10, 0, 40, true);
        SimRobot sim = new SimRobot(auto.start, SimForesight.config(), true);
        double[] v = new double[49];
        for (int i = 0; i < MIRROR.length; i++) v[17 + i] = MIRROR[i];
        auto.deliverMirror(sim, v, 100);
        v[19]++;
        auto.deliverMirror(sim, v, 125);
        assertNull(sim.mirrorCamera.sample);
        auto.deliverMirror(sim, new double[17], 141);
        assertEquals(100, sim.mirrorCamera.sample.captureTimeMs());
        MirrorFrame f = MirrorFrame.decode(sim.mirrorCamera.sample.pythonOutput);
        assertEquals(1, f.frame);
        assertEquals(7, f.obstacles.size());
        assertEquals(265, Math.toDegrees(f.maskStartAngle), 0.001);
        assertEquals(MirrorFrame.BallType.BLUE_NECTAR, f.balls.get(0).type);
        assertEquals(MirrorFrame.BallType.POLLEN, f.balls.get(1).type);
        assertEquals(24, Mirror.calibration().ballDistance(f.balls.get(1).radiusPx, 1.4), 0.06);
        assertEquals(MirrorFrame.BallType.RED_NECTAR, f.balls.get(6).type);
        auto.deliverMirror(sim, new double[17], 165);
        assertEquals(125, sim.mirrorCamera.sample.captureTimeMs());
        assertEquals(2, MirrorFrame.decode(sim.mirrorCamera.sample.pythonOutput).frame);
    }

    @Test public void cameraDeliversTheCapturedPoseAfterProcessingAndHoldsItBetweenFrames() {
        SimPlanner auto = new SimPlanner(Alliance.RED, FieldMap.Start.AUDIENCE, 10, 15);
        SimRobot sim = new SimRobot(auto.start);
        Pose away = new Pose(124, 84.75, 0);
        double tip = Math.toRadians(-30);
        auto.capture(sim, new Pose(124, 84.75, Math.PI), tip, 100);
        auto.capture(sim, away, tip, 105);
        auto.capture(sim, away, tip, 110);
        assertNull(sim.camera.sample);
        auto.capture(sim, away, tip, 116);
        assertEquals(4, sim.camera.sample.tagCount());
        assertEquals(100, sim.camera.sample.captureTimeMs());
        auto.capture(sim, away, tip, 124);
        assertEquals(100, sim.camera.sample.captureTimeMs());
        auto.capture(sim, away, tip, 125);
        assertEquals(0, sim.camera.sample.tagCount());
        assertEquals(110, sim.camera.sample.captureTimeMs());
    }

    @Test public void mirroredStartsSeeTheSameRelativeCellAndTrackTheTip() {
        for (Alliance alliance : Alliance.values()) {
            int sign = alliance == Alliance.RED ? 1 : -1;
            SimPlanner auto = new SimPlanner(alliance, FieldMap.Start.AUDIENCE);
            SimRobot sim = new SimRobot(auto.start);
            Pose p = auto.rotate(auto.start);
            double[] frame = new double[16];
            frame[2] = frame[14] = p.heading();
            frame[12] = p.x();
            frame[13] = p.y();
            frame[15] = sign * Math.toRadians(30);
            auto.observe(sim, frame);
            Vision vision = sim.robot.vision;
            vision.read();
            // Alliance back wall faces RED_AUDIENCE on red and BLUE_FAR on blue (180° symmetry).
            Cell expectedNear = alliance == Alliance.RED ? Cell.RED_AUDIENCE : Cell.BLUE_FAR;
            Cell expectedFar = alliance == Alliance.RED ? Cell.RED_FAR : Cell.BLUE_AUDIENCE;
            assertEquals(expectedNear, vision.upCell(alliance));
            assertEquals(Cell.Side.AUDIENCE, FieldMap.spotSideOf(vision.upCell(alliance)));
            assertEquals(49.4, vision.targetDistance(alliance), 0.1);
            frame[15] *= -1;
            frame[0] = sign * 5;
            auto.observe(sim, frame);
            vision.read();
            assertEquals(expectedFar, vision.upCell(alliance));
            assertEquals(Cell.Side.FAR, FieldMap.spotSideOf(vision.upCell(alliance)));
            assertNull(vision.sighting(vision.upCell(alliance)));
            sim.follower.update();
            assertEquals(auto.start.x() + 5, sim.pose().x(), 1e-6);
        }
    }

    @Test public void farTagsRequireFacingTheHiveAndBeingInsideThePitchedView() {
        SimPlanner auto = new SimPlanner(Alliance.RED, FieldMap.Start.AUDIENCE);
        double tip = Math.toRadians(-30);
        assertEquals(4, auto.frame(new Pose(124, 84.75, Math.PI), tip).build().tagCount());
        assertEquals(0, auto.frame(new Pose(124, 84.75, 0), tip).build().tagCount());
        // Directly beneath the high row, it is above the top edge of the image.
        assertEquals(0, auto.frame(new Pose(86, 84.75, Math.PI), tip).build().tagCount());
    }

    @Test public void scoringStartFacesAwayFromTags() {
        SimPlanner auto = new SimPlanner(Alliance.RED, FieldMap.Start.SCORING);
        assertEquals(0, auto.frame(auto.start, Math.toRadians(30)).build().tagCount());
    }
}

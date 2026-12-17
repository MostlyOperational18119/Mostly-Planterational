package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;

import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.FieldMap;
import org.firstinspires.ftc.teamcode.subsystems.Vision;
import org.junit.Test;

public class SimPlannerTest {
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
            assertEquals(Cell.of(alliance, Cell.Side.AUDIENCE), vision.upCell(alliance));
            assertEquals(49.4, vision.targetDistance(alliance), 0.1);
            frame[15] *= -1;
            frame[0] = sign * 5;
            auto.observe(sim, frame);
            vision.read();
            assertEquals(Cell.of(alliance, Cell.Side.FAR), vision.upCell(alliance));
            assertNull(vision.sighting(vision.upCell(alliance)));
            sim.follower.update();
            assertEquals(auto.start.x() + 5, sim.pose().x(), 1e-6);
        }
    }

    @Test public void scoringStartFacesAwayFromTags() {
        SimPlanner auto = new SimPlanner(Alliance.RED, FieldMap.Start.SCORING);
        assertEquals(0, auto.frame(auto.start, Math.toRadians(30)).build().tagCount());
    }
}

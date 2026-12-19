package org.firstinspires.ftc.teamcode.vision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.vision.RobotTracker.Track;
import org.junit.Test;

import java.util.List;

public class RobotTrackerTest {

    private static final long FRAME_MS = 40;              // 25 fps
    private static final FieldMap FIELD = new FieldMap(0, 0, 144, 144);

    private final MirrorWorld world = new MirrorWorld();
    private RobotTracker tracker = new RobotTracker(MirrorWorld.CAL, FIELD);
    private long now = 1_000;

    private void step(Pose us) {
        now += FRAME_MS;
        assertTrue(tracker.update(world.frame(us), now, us));
    }

    private void steps(Pose us, int n) {
        for (int i = 0; i < n; i++) step(us);
    }

    private Track only() {
        List<Track> c = tracker.confirmed();
        assertEquals("confirmed tracks", 1, c.size());
        return c.get(0);
    }

    // ------------------------------------------------------------ finding robots

    @Test
    public void aRobotAheadIsFoundAtItsCentreOnceConfirmed() {
        world.robot(110, 72);
        Pose us = new Pose(72, 72, 0);
        step(us);
        assertTrue(tracker.confirmed().isEmpty());        // one sighting is not enough
        steps(us, 2);
        Track t = only();
        assertEquals(110, t.x(), 3);
        assertEquals(72, t.y(), 3);
        assertEquals(0, Math.hypot(t.vx(), t.vy()), 1e-9);
        // Its near face, not its centre, is what we'd hit.
        assertEquals(101, t.nearX(), 3);
    }

    @Test
    public void itsBearingAndPositionFollowOurHeading() {
        // Robot to our left (+y) while we face +x; then we face +y and it is dead ahead. Either
        // way it is at the same field position.
        world.robot(72, 110);
        steps(new Pose(72, 72, 0), 3);
        assertEquals(72, only().x(), 3);
        assertEquals(110, only().y(), 3);
        tracker = new RobotTracker(MirrorWorld.CAL, FIELD);
        steps(new Pose(72, 72, Math.PI / 2), 3);
        assertEquals(72, only().x(), 3);
        assertEquals(110, only().y(), 3);
    }

    @Test
    public void wallsAreNotRobots() {
        world.walls = new double[] {0, 0, 144, 144};
        steps(new Pose(30, 72, 0), 5);
        assertTrue(tracker.tracks().isEmpty());
        // Without a map, too: a wall seen from inside the field is far wider than a robot.
        tracker = new RobotTracker(MirrorWorld.CAL, FieldMap.NONE);
        steps(new Pose(30, 72, 0), 5);
        assertTrue(tracker.tracks().isEmpty());
    }

    @Test
    public void aStructureOnTheMapIsNotARobotButOneInFrontOfItIs() {
        world.walls = new double[] {0, 0, 144, 144};
        world.boxes.add(new double[] {90, 60, 115, 85});  // a HIVE-sized block ahead
        // Without the map, its 25 in face is robot-sized, and would be tracked.
        steps(new Pose(40, 72, 0), 3);
        assertEquals(1, tracker.confirmed().size());
        tracker = new RobotTracker(MirrorWorld.CAL, FIELD.withStructure(90, 60, 115, 85));
        steps(new Pose(40, 72, 0), 4);
        assertTrue(tracker.tracks().isEmpty());

        world.robot(70, 72);                               // a robot between us and it
        steps(new Pose(40, 72, 0), 3);
        assertEquals(70, only().x(), 3);                   // face at 61, centre 9 in behind
    }

    @Test
    public void twoRobotsOneBehindTheOtherAreSplitByTheJumpInDistance() {
        // The far one is partly hidden behind the near one; the sectors where they meet jump
        // from ~24 in to ~54 in.
        world.robot(100, 72).robot(130, 95);
        steps(new Pose(72, 72, 0), 3);
        assertEquals(2, tracker.confirmed().size());
    }

    @Test
    public void aRobotSeenOnlyByItsCornersIsOneTrack() {
        // A floor-coloured robot: the camera finds only its vertical corners, as separate
        // obstacles with clear floor between them. They are close across and at one distance.
        for (double y = 63; y <= 81; y += 9) world.robots.add(new double[] {101, y, 1});
        steps(new Pose(72, 72, 0), 3);
        Track t = only();
        assertEquals(110, t.x(), 3);                       // face at 100, centre 9 in behind
        assertEquals(72, t.y(), 2);
    }

    @Test
    public void threeRobotsAllRoundAreThreeTracks() {
        world.robot(110, 72).robot(40, 100).robot(60, 30);
        steps(new Pose(72, 72, 0.7), 3);
        assertEquals(3, tracker.confirmed().size());
    }

    // ------------------------------------------------------------ over time

    @Test
    public void aRobotDrivingAtUsGivesClosingSpeedAndTimeToContact() {
        Pose us = new Pose(40, 72, 0);
        double x = 130;
        world.robot(x, 72);
        for (int i = 0; i < 25; i++) {                     // 1 s at 40 in/s
            x -= 40 * FRAME_MS / 1000.0;
            world.robots.set(0, new double[] {x, 72, 9});
            step(us);
        }
        Track t = only();
        // Range (along the line of sight) is measured to about half an inch: speed is close.
        assertEquals(-40, t.vx(), 5);
        assertEquals(40, t.closingSpeed(now, us.x(), us.y(), 0, 0), 5);
        // Sideways to about a degree (format v3; v2's 8° sectors wandered ±4 in and showed
        // sideways speed transients up to 15 in/s).
        assertEquals(72, t.y(), 1);
        assertEquals(0, t.vy(), 3);
        double gap = x - us.x() - 18;                      // centres 18 in apart is contact
        assertEquals(gap / 40, t.timeToContact(now, us.x(), us.y(), 0, 0, 18), 0.25);
    }

    @Test
    public void ourOwnTurningDoesNotMakeAStillRobotMove() {
        world.robot(110, 80);
        double h = 0;
        for (int i = 0; i < 25; i++) {                     // 90°/s for 1 s
            h += Math.PI / 2 * FRAME_MS / 1000.0;
            step(new Pose(72, 72, h));
        }
        Track t = only();
        assertEquals(110, t.x(), 3);
        assertEquals(80, t.y(), 3);
        assertTrue("speed " + Math.hypot(t.vx(), t.vy()), Math.hypot(t.vx(), t.vy()) < 6);
    }

    @Test
    public void aRobotThatLeavesViewIsCoastedThenDropped() {
        world.robot(110, 72);
        Pose us = new Pose(72, 72, 0);
        steps(us, 3);
        world.robots.clear();
        steps(us, 5);                                      // 200 ms unseen: still tracked
        assertEquals(1, tracker.tracks().size());
        steps(us, 12);                                     // 680 ms unseen: gone
        assertTrue(tracker.tracks().isEmpty());
    }

    @Test
    public void aOneFrameFlickerNeverBecomesATrack() {
        Pose us = new Pose(72, 72, 0);
        world.robot(110, 72);
        step(us);
        world.robots.clear();
        step(us);
        assertTrue(tracker.tracks().isEmpty());
    }

    @Test
    public void aRepeatedFrameIsIgnored() {
        world.robot(110, 72);
        Pose us = new Pose(72, 72, 0);
        MirrorFrame f = world.frame(us);
        assertTrue(tracker.update(f, now += FRAME_MS, us));
        assertFalse(tracker.update(f, now += FRAME_MS, us));
        assertEquals(1, tracker.tracks().get(0).hits());
    }

    // ------------------------------------------------------------ alliance from signs

    @Test
    public void aSignOnTheRobotGivesItsAllianceAndItKeepsItWhenTheSignTurnsAway() {
        world.robot(110, 72);
        Pose us = new Pose(72, 72, 0);
        world.patch(Alliance.BLUE, 0, 7, 29);              // a 7 in blue sign on its face
        steps(us, 3);
        assertEquals(Alliance.BLUE, only().alliance());
        world.clearPatches();                              // it turns: the sign is out of view
        steps(us, 10);
        assertEquals(Alliance.BLUE, only().alliance());
    }

    @Test
    public void oneSightingIsNotEnough() {
        world.robot(110, 72);
        Pose us = new Pose(72, 72, 0);
        world.patch(Alliance.RED, 0, 7, 29);
        step(us);
        world.clearPatches();
        steps(us, 3);
        assertNull(only().alliance());
    }

    @Test
    public void aBallSizedPatchIsHeldNectarNotASign() {
        world.robot(110, 72);
        world.patch(Alliance.RED, 0, 3.6, 29);
        steps(new Pose(72, 72, 0), 5);
        assertNull(only().alliance());
    }

    @Test
    public void aSignWithNoRobotUnderItVotesForNothing() {
        world.robot(110, 72);
        world.patch(Alliance.RED, Math.PI / 2, 7, 40);     // off to the left, where nothing stands
        steps(new Pose(72, 72, 0), 5);
        assertNull(only().alliance());
    }
}

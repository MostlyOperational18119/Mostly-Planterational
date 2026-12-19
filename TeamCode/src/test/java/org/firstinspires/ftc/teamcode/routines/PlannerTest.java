package org.firstinspires.ftc.teamcode.routines;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.FieldMap;
import org.firstinspires.ftc.teamcode.field.GameRules;
import org.firstinspires.ftc.teamcode.vision.MirrorFrame;
import org.junit.Test;

/** Tier 1: the planner's decisions, one situation at a time. */
public class PlannerTest {

    private static Planner.Situation at(FieldMap.Start start) {
        Planner.Situation s = new Planner.Situation();
        s.start = start.pose();
        s.pose = s.start;
        s.deadlineMs = 28_000;
        return s;
    }

    @Test
    public void theAudienceStartShootsThePreloadWhereItIs() {
        Planner.Situation s = at(FieldMap.Start.AUDIENCE);
        s.up = Cell.Side.AUDIENCE;
        Planner.Plan p = Planner.decide(s);
        assertEquals(Planner.Kind.SHOOT, p.kind);
        assertEquals(Cell.Side.AUDIENCE, p.spot.cell);
    }

    @Test
    public void aFarCellSeenUpIsShotFromTheFarSpot() {
        Planner.Situation s = at(FieldMap.Start.AUDIENCE);
        s.up = Cell.Side.FAR;
        Planner.Plan p = Planner.decide(s);
        assertEquals(Planner.Kind.SHOOT, p.kind);
        assertEquals(Cell.Side.FAR, p.spot.cell);
    }

    @Test
    public void emptyItCollectsTheNearestPickup() {
        Planner.Situation s = at(FieldMap.Start.AUDIENCE);
        s.held = 0;
        s.elapsedMs = 4000;
        Planner.Plan p = Planner.decide(s);
        assertEquals(Planner.Kind.COLLECT, p.kind);
        assertEquals("back-wall line", p.pickup.name);
    }

    /** Just after the preload's shot from the audience start: empty, the far CELL likely up. */
    private static Planner.Situation afterThePreload(double elapsedMs) {
        Planner.Situation s = at(FieldMap.Start.AUDIENCE);
        s.pose = FieldMap.shotSpots().get(0).pose;
        s.held = 0;
        s.likely = Cell.Side.FAR;
        s.elapsedMs = elapsedMs;
        return s;
    }

    @Test
    public void audiencePreloadLeavesTimeToIntakeEvenWhenAnotherFullShotDoesNotFit() {
        Planner.Situation s = afterThePreload(10_000);
        Planner.Plan pickup = Planner.decide(s);
        assertEquals(Planner.Kind.COLLECT, pickup.kind);
        assertEquals("back-wall line", pickup.pickup.name);

        // After intake, use the actual clock. A late finish still leaves time to park.
        s.pose = pickup.pickup.to;
        s.held = pickup.pickup.expected;
        s.pickups.remove(pickup.pickup);
        s.elapsedMs = 16_000;
        assertEquals(Planner.Kind.PARK, Planner.decide(s).kind);
    }

    @Test
    public void emptyItParksWhenIntakeWouldSpendTheParkReserve() {
        assertEquals(Planner.Kind.PARK, Planner.decide(afterThePreload(22_000)).kind);
    }

    @Test
    public void afterThePreloadItNeverCrossesTheFieldForTheFarFlower() {
        // On the robot it did: a 3-pollen far flower was budgeted a shorter feed than the
        // 4 along the back wall, so for a moment only the far flower "fitted".
        for (double t = 0; t <= 20_000; t += 100) {
            Planner.Plan p = Planner.decide(afterThePreload(t));
            if (p.kind == Planner.Kind.COLLECT) {
                assertEquals("at " + t + " ms", "back-wall line", p.pickup.name);
            }
        }
    }

    @Test
    public void scoringStartAvoidsTheTightLaneEvenAfterReachingTheAudienceSpot() {
        Planner.Situation s = afterThePreload(12_600);
        assertEquals("back-wall line", Planner.decide(s).pickup.name);
        s.start = FieldMap.Start.SCORING.pose();
        assertEquals("near flower", Planner.decide(s).pickup.name);

        s.pickups.removeIf(p -> p.flower);
        assertEquals(Planner.Kind.PARK, Planner.decide(s).kind);
    }

    @Test
    public void farFlowerMustLeaveTimeToPullClearAndPark() {
        Planner.Situation s = afterThePreload(20_860);
        s.pose = FieldMap.shotSpots().get(1).pose;
        s.pickups.remove(0); // line already swept
        assertEquals(Planner.Kind.PARK, Planner.decide(s).kind);

        s.elapsedMs -= 1500;
        Planner.Plan pickup = Planner.decide(s);
        assertEquals(Planner.Kind.COLLECT, pickup.kind);
        assertEquals("far flower", pickup.pickup.name);
        assertTrue(pickup.why.contains("short dwell"));
        assertEquals(s.deadlineMs - s.elapsedMs,
                pickup.ms + Planner.parkMs(pickup.pickup.from), 0.01);

        s.elapsedMs -= 1000;
        assertFalse(Planner.decide(s).why.contains("short dwell"));
    }

    @Test
    public void withTheLineTakenTheNearFlowerBeatsTheFarOne() {
        Planner.Situation s = afterThePreload(0);
        s.pickups.remove(0);                            // the back-wall line
        Planner.Plan p = Planner.decide(s);
        assertEquals(Planner.Kind.COLLECT, p.kind);
        assertEquals("near flower", p.pickup.name);
    }

    @Test
    public void afterCollectingItShootsWhereTheLastShotShouldHaveTippedIt() {
        Planner.Situation s = at(FieldMap.Start.AUDIENCE);
        s.pose = FieldMap.pickups().get(0).to;
        s.held = 4;
        s.likely = Cell.Side.FAR;
        s.elapsedMs = 10_000;
        Planner.Plan p = Planner.decide(s);
        assertEquals(Planner.Kind.SHOOT, p.kind);
        assertEquals(Cell.Side.FAR, p.spot.cell);
    }

    @Test
    public void neverCollectsPastThePossessionLimit() {
        Planner.Situation s = at(FieldMap.Start.AUDIENCE);
        s.held = GameRules.PRELOAD_COUNT;
        s.notUp.add(Cell.Side.AUDIENCE);
        s.notUp.add(Cell.Side.FAR);          // nothing to shoot at
        Planner.Plan p = Planner.decide(s);
        // 3 held: neither the line (4) nor the flower (3) fits under 4, so it parks.
        assertEquals(Planner.Kind.PARK, p.kind);
    }

    @Test
    public void runningOutOfTimeItParks() {
        Planner.Situation s = at(FieldMap.Start.AUDIENCE);
        s.up = Cell.Side.FAR;
        s.elapsedMs = 22_000;
        assertEquals(Planner.Kind.PARK, Planner.decide(s).kind);
    }

    @Test
    public void aCellFoundDownSendsItToTheOtherOne() {
        Planner.Situation s = at(FieldMap.Start.AUDIENCE);
        s.pose = FieldMap.shotSpots().get(0).pose;
        s.notUp.add(Cell.Side.AUDIENCE);
        Planner.Plan p = Planner.decide(s);
        assertEquals(Planner.Kind.SHOOT, p.kind);
        assertEquals(Cell.Side.FAR, p.spot.cell);
    }

    @Test
    public void theScoringCornerTriesTheNearerSpotWhenNothingIsSeen() {
        Planner.Plan p = Planner.decide(at(FieldMap.Start.SCORING));
        assertEquals(Planner.Kind.SHOOT, p.kind);
        assertEquals(Cell.Side.FAR, p.spot.cell);
    }

    @Test
    public void withTheTapeCollectedAndTimeLeftItGoesToShoot() {
        // On the robot it parked here with 4 pollen held: the plan budgeted the feed's 6.5 s
        // cap, though the feed ends once the HIVE tips.
        Planner.Situation s = at(FieldMap.Start.AUDIENCE);
        FieldMap.Pickup line = FieldMap.pickups().get(0);
        s.start = s.pose;
        s.pose = line.to;
        s.held = 4;
        s.likely = Cell.Side.FAR;
        s.pickups.remove(line);
        s.elapsedMs = 14_000;
        Planner.Plan p = Planner.decide(s);
        assertEquals(p.toString(), Planner.Kind.SHOOT, p.kind);
        assertEquals(Cell.Side.FAR, p.spot.cell);
    }

    // --- floor balls from the mirror camera ---

    private static Planner.FloorBall pollen(int id, double x, double y) {
        return new Planner.FloorBall(id, MirrorFrame.BallType.POLLEN, x, y);
    }

    @Test
    public void shortOfThePreloadItTopsUpFromANearbyBallFirst() {
        Planner.Situation s = at(FieldMap.Start.AUDIENCE);
        s.up = Cell.Side.AUDIENCE;
        s.held = 2;
        s.balls.add(pollen(7, 30, 84));
        Planner.Plan p = Planner.decide(s);
        assertEquals(Planner.Kind.COLLECT_BALL, p.kind);
        assertEquals(7, p.ball.id);
        assertTrue(p.why, p.why.startsWith("top up"));
        assertTrue("a near, clear ball is chased directly", Planner.directChase(p.route));
    }

    @Test
    public void aFarBallIsNoTopUp() {
        Planner.Situation s = at(FieldMap.Start.AUDIENCE);
        s.up = Cell.Side.AUDIENCE;
        s.held = 2;
        s.balls.add(pollen(7, 120, 20));
        assertEquals(Planner.Kind.SHOOT, Planner.decide(s).kind);
    }

    @Test
    public void thePreloadOrAFullLoadIsShotFirst() {
        for (int held : new int[]{GameRules.PRELOAD_COUNT, GameRules.MAX_POSSESSION}) {
            Planner.Situation s = at(FieldMap.Start.AUDIENCE);
            s.up = Cell.Side.AUDIENCE;
            s.held = held;
            s.balls.add(pollen(7, 30, 84));
            assertEquals("holding " + held, Planner.Kind.SHOOT, Planner.decide(s).kind);
        }
    }

    @Test
    public void aPresetPickupBeatsALooseBall() {
        Planner.Situation s = at(FieldMap.Start.AUDIENCE);
        s.held = 0;
        s.elapsedMs = 4000;
        s.balls.add(pollen(7, 30, 84));
        Planner.Plan p = Planner.decide(s);
        assertEquals(Planner.Kind.COLLECT, p.kind);
        assertEquals("back-wall line", p.pickup.name);
    }

    @Test
    public void withThePickupsGoneItCollectsTheCheapestFloorBall() {
        Planner.Situation s = afterThePreload(6000);
        s.pickups.clear();
        s.balls.add(pollen(1, 40, 110));
        s.balls.add(pollen(2, 26, 96));
        Planner.Plan p = Planner.decide(s);
        assertEquals(Planner.Kind.COLLECT_BALL, p.kind);
        assertEquals(2, p.ball.id);
        assertTrue(p.why, p.why.startsWith("room for 1"));
    }

    @Test
    public void aBallBeyondAHiveIsRoutedRound() {
        Planner.Situation s = afterThePreload(6000);
        s.pickups.clear();
        s.balls.add(pollen(3, 110, 84));        // past our HIVE's far end, in line with it
        Planner.Plan p = Planner.decide(s);
        assertEquals(Planner.Kind.COLLECT_BALL, p.kind);
        assertTrue("goes round the HIVE", p.route.points.size() > 2);
        assertFalse(Planner.directChase(p.route));
        assertEquals(Planner.driveMs(p.route) + Planner.BALL_COLLECT_MS, p.ms, 1e-9);
    }

    @Test
    public void withNoShotLeftItCarriesAFloorBallIntoTeleOp() {
        Planner.Situation s = afterThePreload(20_000);
        s.pickups.clear();
        s.balls.add(pollen(4, 24, 100));
        Planner.Plan p = Planner.decide(s);
        assertEquals(Planner.Kind.COLLECT_BALL, p.kind);
        assertTrue(p.why, p.why.startsWith("intake + park"));
        assertTrue(p.ms + Planner.parkMs(p.goal) <= s.deadlineMs - s.elapsedMs);
    }

    @Test
    public void withNoCellToShootAPresetCarryBeatsAFloorBallCarry() {
        Planner.Situation s = afterThePreload(10_000);
        s.likely = null;
        s.notUp.add(Cell.Side.AUDIENCE);
        s.notUp.add(Cell.Side.FAR);
        s.balls.add(pollen(4, 24, 100));
        Planner.Plan p = Planner.decide(s);
        assertEquals(Planner.Kind.COLLECT, p.kind);
    }

    @Test
    public void withNoCellToShootAndNoPickupsItCarriesAFloorBall() {
        Planner.Situation s = afterThePreload(10_000);
        s.likely = null;
        s.notUp.add(Cell.Side.AUDIENCE);
        s.notUp.add(Cell.Side.FAR);
        s.pickups.clear();
        s.balls.add(pollen(4, 24, 100));
        Planner.Plan p = Planner.decide(s);
        assertEquals(Planner.Kind.COLLECT_BALL, p.kind);
        assertTrue(p.why, p.why.startsWith("intake + park"));
    }

    @Test
    public void unreachableBallsAreNeverChosen() {
        Planner.Situation s = afterThePreload(6000);
        s.pickups.clear();
        s.balls.add(pollen(5, 70, 85));         // under our HIVE
        s.balls.add(pollen(6, -3, 60));         // off the field
        assertEquals(Planner.Kind.PARK, Planner.decide(s).kind);
    }

    @Test
    public void aFullRobotLeavesFloorBallsAlone() {
        Planner.Situation s = afterThePreload(6000);
        s.pickups.clear();
        s.held = GameRules.MAX_POSSESSION;
        s.notUp.add(Cell.Side.AUDIENCE);
        s.notUp.add(Cell.Side.FAR);
        s.balls.add(pollen(2, 26, 96));
        assertEquals(Planner.Kind.PARK, Planner.decide(s).kind);
    }
}

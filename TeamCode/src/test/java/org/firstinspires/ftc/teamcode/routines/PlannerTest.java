package org.firstinspires.ftc.teamcode.routines;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.FieldMap;
import org.firstinspires.ftc.teamcode.field.GameRules;
import org.junit.Test;

/** Tier 1: the planner's decisions, one situation at a time. */
public class PlannerTest {

    private static Planner.Situation at(FieldMap.Start start) {
        Planner.Situation s = new Planner.Situation();
        s.pose = start.pose();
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
}

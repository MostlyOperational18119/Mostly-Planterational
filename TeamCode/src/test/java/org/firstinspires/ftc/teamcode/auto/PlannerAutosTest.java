package org.firstinspires.ftc.teamcode.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotEquals;

import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.FieldMap;
import org.firstinspires.ftc.teamcode.routines.Planner;
import org.junit.Test;

/** The planner autos' init preview: the first decision changes with what vision sees. */
public class PlannerAutosTest {

    @Test
    public void withNothingSeenItTriesTheNearCellFromTheAudienceStart() {
        Planner.Plan p = PlannerAutos.firstPlan(FieldMap.Start.AUDIENCE, null, 28_000);
        assertEquals(Planner.Kind.SHOOT, p.kind);
        assertEquals(Cell.Side.AUDIENCE, p.spot.cell);
    }

    @Test
    public void whenTheFarCellIsSeenUpItGoesThereInstead() {
        Planner.Plan p = PlannerAutos.firstPlan(FieldMap.Start.AUDIENCE, Cell.Side.FAR, 28_000);
        assertEquals(Planner.Kind.SHOOT, p.kind);
        assertEquals(Cell.Side.FAR, p.spot.cell);
    }

    @Test
    public void startLabelsSayHowToPlaceTheRobot() {
        assertEquals("AUDIENCE (back on wall, 3rd TILE)",
                PlannerAutos.startLabel(FieldMap.Start.AUDIENCE));
        assertEquals("SCORING (shooter to far wall)",
                PlannerAutos.startLabel(FieldMap.Start.SCORING));
    }

    @Test
    public void bothStartsGetAPlan() {
        for (FieldMap.Start start : FieldMap.Start.values()) {
            assertNotEquals(start + " parks at once", Planner.Kind.PARK,
                    PlannerAutos.firstPlan(start, null, 28_000).kind);
        }
    }

    @Test
    public void withNoTimeItOnlyParks() {
        assertEquals(Planner.Kind.PARK,
                PlannerAutos.firstPlan(FieldMap.Start.AUDIENCE, null, 0).kind);
    }
}

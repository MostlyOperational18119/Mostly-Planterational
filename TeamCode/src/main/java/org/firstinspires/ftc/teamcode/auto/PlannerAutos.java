package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.FieldMap;
import org.firstinspires.ftc.teamcode.routines.Planner;

/**
 * The planner autos' pure parts, kept out of the OpModes because touching an OpMode class loads
 * {@code LinearOpMode}, which a JVM test cannot.
 */
final class PlannerAutos {

    private PlannerAutos() {}

    /** The start with how to place the robot for it — init's "Start" line. */
    static String startLabel(FieldMap.Start start) {
        return start == FieldMap.Start.AUDIENCE ? "AUDIENCE (back on wall, 3rd TILE)"
                : "SCORING (shooter to far wall)";
    }

    /**
     * What the planner would do first from {@code start} at the start of the match, with
     * {@code up} the side vision sees up (null if none seen) — {@link PlannerAutoBase}'s preview.
     */
    static Planner.Plan firstPlan(FieldMap.Start start, Cell.Side up, double deadlineMs) {
        Planner.Situation s = new Planner.Situation();
        s.pose = start.pose();
        s.elapsedMs = 0;
        s.deadlineMs = deadlineMs;
        s.up = up;
        return Planner.decide(s);
    }
}

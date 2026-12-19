package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.FieldMap;
import org.firstinspires.ftc.teamcode.routines.Planner;
import org.firstinspires.ftc.teamcode.routines.PlannedRoutine;

import java.util.function.Consumer;

/**
 * The dynamic auto as its own OpMode: instead of a fixed script, {@link PlannedRoutine} asks
 * {@link Planner} what to do at every decision point — shoot at whichever CELL is up, collect
 * at a pickup while there is room and time, or park — and replans from wherever each step
 * ended. The same robot can therefore take a different route every match, depending on which
 * CELL vision sees up, whether a shot went in, and how much time is left.
 *
 * <p>During init, <b>dpad left/right</b> on gamepad 1 picks the start ({@link FieldMap.Start}:
 * AUDIENCE, the default, or SCORING), and the status line previews the planner's first
 * decision from that start with what the camera sees right now, so the drive team can check
 * it before START. The follower's pose is set to the chosen start, in the field's alliance
 * frame, at START.
 *
 * <p>A subclass names only its alliance. Not yet driven on a field: see
 * {@code docs/dynamic-auto-handoff.md} for what to measure first.
 */
public abstract class PlannerAutoBase extends AutoBase {

    private FieldMap.Start start = FieldMap.Start.AUDIENCE;
    private Robot robot;
    /** What the preview was computed for, so it is recomputed only when either changes. */
    private FieldMap.Start previewStart;
    private Cell.Side previewUp;
    private boolean previewed;
    private String preview;
    /** The planner's latest decision during the match, or null. */
    private String plan;

    /**
     * The physical CELL facing the robot at the start: the back-wall CELL ({@code RED_AUDIENCE}
     * / {@code BLUE_FAR}) from {@code Start.AUDIENCE}, and the far-end CELL ({@code RED_FAR} /
     * {@code BLUE_AUDIENCE}) from {@code Start.SCORING}.
     */
    @Override
    protected Cell target() {
        return FieldMap.cellForSpot(alliance(), start == FieldMap.Start.AUDIENCE
                ? Cell.Side.AUDIENCE : Cell.Side.FAR);
    }

    @Override
    protected void onInit(Robot robot) {
        // Nothing to build: the planner builds each step's path when it decides it (the one
        // exception to rule 6, see PlannedRoutine).
        this.robot = robot;
    }

    @Override
    protected void onInitCycle() {
        // Each WasPressed() resets when read, so once per loop.
        if (gamepad1.dpadLeftWasPressed() || gamepad1.dpadRightWasPressed()) {
            start = start == FieldMap.Start.AUDIENCE
                    ? FieldMap.Start.SCORING : FieldMap.Start.AUDIENCE;
        }
        Cell up = robot.vision.upCell(alliance());
        Cell.Side upSide = FieldMap.spotSideOf(up);
        if (!previewed || start != previewStart || upSide != previewUp) {
            preview = PlannerAutos.firstPlan(start, upSide, AUTO_DEADLINE_MS).toString();
            previewStart = start;
            previewUp = upSide;
            previewed = true;
        }
    }

    @Override
    protected Command buildRoutine(Robot robot, Consumer<Boolean> onDecided) {
        robot.follower.setPose(start.pose());   // the planner works in the field's frame
        return PlannedRoutine.build(robot, alliance(), AUTO_DEADLINE_MS, onDecided,
                p -> plan = p);
    }

    /** The planner's pose is in the field's alliance frame, so the mirror's map is too. */
    @Override
    protected org.firstinspires.ftc.teamcode.vision.FieldMap mirrorFieldMap() {
        return FieldMap.mirrorFieldMap();
    }

    @Override
    protected String header() {
        if (started()) return "planner from " + start + (plan == null ? "" : "\nplan: " + plan);
        return "Start (dpad left/right): " + PlannerAutos.startLabel(start)
                + (preview == null ? "" : "\nfirst decision now: " + preview);
    }
}

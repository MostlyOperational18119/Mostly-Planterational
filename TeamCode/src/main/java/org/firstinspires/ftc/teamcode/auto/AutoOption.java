package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.FieldMap;
import org.firstinspires.ftc.teamcode.routines.PlannedRoutine;

import java.util.function.Consumer;

/**
 * One entry of an auto menu: a label, and either a fixed routine with the side whose
 * {@link AutoPaths} it needs (the other side's are null), or {@linkplain #planned the planner}
 * from a start on the {@link FieldMap}.
 *
 * <p>Alliance and target are arguments to the builder, not read from an OpMode: touching one
 * would load {@code LinearOpMode}, which a JVM test cannot.
 */
final class AutoOption {

    /** Builds an option's routine, once, at START. */
    interface RoutineBuilder {
        Command build(Robot r, Alliance alliance, Cell target, AutoPaths p,
                      Consumer<Boolean> onDecided);
    }

    final String label;
    /** The fixed routine's paths, or null for the planner. */
    final AutoPaths.Side side;
    final RoutineBuilder routine;
    /** The planner's start, or null for a fixed routine. */
    final FieldMap.Start start;

    AutoOption(String label, AutoPaths.Side side, RoutineBuilder routine) {
        this(label, side, routine, null);
    }

    private AutoOption(String label, AutoPaths.Side side, RoutineBuilder routine,
                       FieldMap.Start start) {
        this.label = label;
        this.side = side;
        this.routine = routine;
        this.start = start;
    }

    /** {@link PlannedRoutine} from {@code start}. */
    static AutoOption planned(String label, FieldMap.Start start) {
        return new AutoOption(label, null, null, start);
    }

    /**
     * Where the follower's pose starts: the planner works in the field's alliance frame, a
     * fixed routine in its start's frame ({@link AutoPaths#START}).
     */
    Pose startPose() {
        return start != null ? start.pose() : AutoPaths.START;
    }

    /** Builds the routine; {@code paths} is ignored by the planner. */
    Command build(Robot r, Alliance alliance, Cell target, AutoPaths paths, double deadlineMs,
                  Consumer<Boolean> onDecided, Consumer<String> onPlan) {
        return start != null
                ? PlannedRoutine.build(r, alliance, deadlineMs, onDecided, onPlan)
                : routine.build(r, alliance, target, paths, onDecided);
    }

    @Override
    public String toString() {
        return label;
    }
}

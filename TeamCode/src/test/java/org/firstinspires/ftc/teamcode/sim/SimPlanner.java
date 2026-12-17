package org.firstinspires.ftc.teamcode.sim;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.FieldMap;
import org.firstinspires.ftc.teamcode.field.GameRules;
import org.firstinspires.ftc.teamcode.routines.PlannedRoutine;
import org.firstinspires.ftc.teamcode.util.Timeouts;

/** Desktop equivalent of PlannerAutoBase. The world uses red coordinates throughout. */
final class SimPlanner {
    private static final long DEADLINE_MS = 28_000;
    private final Alliance alliance;
    final Pose start;
    private final int sign;
    private String events = "";
    private boolean parked;
    private String result = "running";

    SimPlanner(Alliance alliance, FieldMap.Start placement) {
        this.alliance = alliance;
        sign = alliance == Alliance.RED ? 1 : -1;
        start = placement.pose();
    }

    // A half turn is its own inverse. Always preserve robot-relative motor commands.
    Pose rotate(Pose p) {
        return sign == 1 ? p : new Pose(FieldMap.FIELD_IN - p.x(), FieldMap.FIELD_IN - p.y(),
                p.heading() + Math.PI);
    }

    String setup() {
        Pose p = rotate(start);
        FieldMap.Box zone = sign == 1 ? FieldMap.LOADING_ZONE : FieldMap.LOADING_ZONE.rotated180();
        return p.x() + " " + p.y() + " " + p.heading() + " " + GameRules.PRELOAD_COUNT
                + " " + zone.xMin + " " + zone.xMax + " " + zone.yMin + " " + zone.yMax;
    }

    Command routine(SimRobot sim) {
        Command plan = PlannedRoutine.build(sim.robot, alliance, DEADLINE_MS,
                shoot -> record(shoot ? "Feed approved" : "Skipping shot"), this::record);
        return Groups.race(plan,
                Groups.sequential(Timeouts.command(DEADLINE_MS),
                        Commands.instant(() -> result = "deadline")),
                Groups.sequential(Commands.waitUntil(sim.robot.drive::localizationLost),
                        Commands.instant(() -> result = "localization lost")));
    }

    void observe(SimRobot sim, double[] v) {
        // Delayed odometry is relative to the start. Vision and parking use independent truth.
        sim.localizer.observe(new Pose(start.x() + sign * v[0], start.y() + sign * v[1],
                v[2] - (sign == 1 ? 0 : Math.PI)), sign * v[3], sign * v[4], v[5]);
        Pose truth = rotate(new Pose(v[12], v[13], v[14]));
        parked = GameRules.parked(FieldMap.footprint(truth));
        sim.camera.online = true;
        sim.camera.sample = frame(truth, sign * v[15]).build();
    }

    FakeVisionSource.Frame frame(Pose pose, double angle) {
        FakeVisionSource.Frame frame = new FakeVisionSource.Frame(System.currentTimeMillis(), 0);
        // Only the near end is visible. Approximate tag row centres 15.5 in along
        // the beam and 3 in below it. Feed individual tag positions to Vision.
        int side = pose.x() < 72 ? -1 : 1;
        double dx = 72 + side * 15.5 * Math.cos(angle) - 3 * Math.sin(angle) - pose.x();
        double dy = 84.75 - pose.y();
        double z = 43.95 - side * 15.5 * Math.sin(angle) - 3 * Math.cos(angle);
        double c = Math.cos(pose.heading()), s = Math.sin(pose.heading());
        Cell cell = Cell.of(alliance, side < 0 ? Cell.Side.AUDIENCE : Cell.Side.FAR);
        for (int i = 0; i < 4; i++) {
            double lateral = dy - side * Cell.tagOffset(i);
            double x = c * dx + s * lateral, y = c * lateral - s * dx;
            if (Math.abs(y) < x * Math.tan(Math.toRadians(35))) {
                frame.tag(cell.firstTagId + i, x, y, z);
            }
        }
        return frame;
    }

    private void record(String message) {
        events += (events.isEmpty() ? "" : " | ") + message.replace('\n', ' ');
    }

    String report(boolean active) {
        if (!active && result.equals("running")) result = "finished";
        String summary = "\t" + (parked ? "1" : "0") + "\t" + result + "\t" + events;
        events = "";
        return summary;
    }
}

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
import org.firstinspires.ftc.teamcode.vision.VisionSample;

import java.util.ArrayDeque;

/** Desktop equivalent of PlannerAutoBase. The world uses red coordinates throughout. */
final class SimPlanner {
    private static final long DEADLINE_MS = 28_000;
    // Approximate lens by the CAD camera centre, in robot inches. It looks
    // over the hood toward the intake. FOV estimates await pipeline calibration.
    private static final double CAMERA_X = -5.73, CAMERA_Z = 11.94;
    private static final double PITCH = Math.toRadians(45);
    private static final double HALF_WIDTH = Math.tan(Math.toRadians(35));
    private static final double HALF_HEIGHT = Math.tan(Math.toRadians(27.5));
    private final Alliance alliance;
    final Pose start;
    private final int sign;
    private String events = "";
    private boolean parked;
    private String result = "running";

    private final int cameraMs, latencyMs;
    private final ArrayDeque<VisionSample> pending = new ArrayDeque<>();
    private long nextCapture;

    SimPlanner(Alliance alliance, FieldMap.Start placement) {
        this(alliance, placement, 0, 0);
    }

    SimPlanner(Alliance alliance, FieldMap.Start placement, int cameraMs, int latencyMs) {
        this.cameraMs = cameraMs;
        this.latencyMs = latencyMs;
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
        capture(sim, truth, sign * v[15], System.currentTimeMillis());
    }

    // Keep the last delivered sample between polls. Vision's stale-frame and
    // heading compensation logic must see its original capture timestamp.
    void capture(SimRobot sim, Pose truth, double angle, long now) {
        if (now >= nextCapture) {
            pending.add(frame(truth, angle, now + latencyMs, latencyMs).build());
            nextCapture = now + cameraMs;
        }
        while (!pending.isEmpty() && pending.peek().parsedAtMs <= now) {
            sim.camera.sample = pending.remove();
        }
    }

    FakeVisionSource.Frame frame(Pose pose, double angle) {
        return frame(pose, angle, System.currentTimeMillis(), 0);
    }

    private FakeVisionSource.Frame frame(Pose pose, double angle, long parsedAt, int latency) {
        FakeVisionSource.Frame frame = new FakeVisionSource.Frame(parsedAt, latency);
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
            double forward = x - CAMERA_X, up = z - CAMERA_Z;
            double depth = forward * Math.cos(PITCH) + up * Math.sin(PITCH);
            double vertical = up * Math.cos(PITCH) - forward * Math.sin(PITCH);
            // Clip in optical coordinates. The real Limelight reports robot coordinates.
            if (depth > 0 && Math.abs(y) < depth * HALF_WIDTH
                    && Math.abs(vertical) < depth * HALF_HEIGHT) {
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

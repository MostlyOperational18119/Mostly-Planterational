package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Battery;
import org.firstinspires.ftc.teamcode.subsystems.Drive;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Mirror;
import org.firstinspires.ftc.teamcode.subsystems.OutGate;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Vision;
import org.firstinspires.ftc.teamcode.util.HubManager;
import org.firstinspires.ftc.teamcode.util.LoopTimer;
import org.firstinspires.ftc.teamcode.util.LynxHubs;
import org.firstinspires.ftc.teamcode.util.PoseHistory;
import org.firstinspires.ftc.teamcode.util.Subsystem;

import java.util.Arrays;
import java.util.List;
import java.util.function.Supplier;

/**
 * The subsystem registry and the owner of the loop contract.
 *
 * <p>The phases are strictly ordered so that a command reading a sensor value in phase 4 sees
 * data captured in phase 2 of the same iteration, and an actuator written in phase 5 reflects
 * a decision made microseconds earlier. <b>Sensor-to-actuator latency is one loop period,
 * bounded and known</b> — the property last season's code lacked (architecture doc §4.1).
 *
 * <pre>
 *   1. startCycle()        clearBulkCache() on every hub      ~0.3 ms
 *   2. read()              all sensor reads (cache hits)      ~0.0 ms
 *   3. follower.update()   localization + drivetrain PIDF     ~0.5 ms
 *      mirror.track()      other robots, on a new mirror frame  ~0.1 ms
 *   4. Scheduler.execute() ALL decision logic, no I/O         ~0.1 ms
 *   5. write()             gated actuator writes              0–4 ms
 *   6. telemetry()         throttled to ~10 Hz                ~0.0 ms amortised
 * </pre>
 *
 * <p>{@link #cycle()} runs all six in that order, which is why OpModes call it instead of
 * spelling the phases out: the ordering <em>is</em> the design, and it should not be possible
 * to get it wrong in a new OpMode at 2 a.m. the night before a competition. It also means the
 * loop can be stepped by something that is not a {@code LinearOpMode} — see the Testing
 * section of CLAUDE.md.
 *
 * <p>{@code follower.update()} sits before {@code Scheduler.execute()} deliberately: an aim
 * solution computed from the pose in phase 4 uses a pose refreshed this cycle, not last cycle,
 * and Pedro's path callbacks fire before the scheduler, so a command scheduled by a callback
 * starts on the same iteration.
 *
 * <p>Right after {@code follower.update()} the pose is recorded in a {@link PoseHistory}. That
 * is what lets {@link #aimError(Alliance)} correct a vision measurement for the robot's turn
 * since the frame was captured, and what {@link Mirror} places the other robots with (phase 3b,
 * {@link Mirror#track}: the pose at its frame's capture, which is already in the history).
 */
@Configurable
public class Robot {

    private static final long TELEMETRY_PERIOD_NANOS = 100_000_000L;   // 10 Hz
    private static final Alliance[] ALLIANCES = Alliance.values();

    /**
     * Adds a per-phase timing line (median / max of read, update, execute, write) to telemetry,
     * so a regression in {@code max} is attributable in one run (architecture doc §9). The
     * timing itself is always taken — a few {@code nanoTime()} calls — only the line is gated.
     */
    public static boolean DEBUG_TIMING = false;

    /**
     * Whether {@link #aimError} corrects vision for the turn since the frame's capture. Live
     * since the Pinpoint went in, never checked on the robot. A Panels switch so it can be
     * ruled in or out: if aiming hunts with it on and settles with it off, the correction is
     * wrong (a capture time off, or the heading's sign), not the gains.
     */
    public static boolean LATENCY_CORRECTION = true;

    public final Follower follower;
    public final Drive drive;
    public final Battery battery;
    public final Intake intake;
    public final Transfer transfer;
    public final Outtake outtake;
    public final OutGate outGate;
    public final Vision vision;
    public final Mirror mirror;

    private final HubManager hubs;
    private final List<Subsystem> subsystems;
    private final LoopTimer loopTimer = new LoopTimer();
    private final LoopTimer readTimer = new LoopTimer();
    private final LoopTimer updateTimer = new LoopTimer();
    private final LoopTimer executeTimer = new LoopTimer();
    private final LoopTimer writeTimer = new LoopTimer();
    private final PoseHistory poses = new PoseHistory();
    private final double[] lastShotDistance = {Double.NaN, Double.NaN};    // by Alliance ordinal

    private TelemetryManager telemetry;
    private Telemetry driverStation;
    private Supplier<String> status;
    private long lastTelemetryNanos;

    /** The competition path: builds the Follower and puts every hub in MANUAL bulk caching. */
    public static Robot fromHardwareMap(HardwareMap hardwareMap) {
        Battery battery = Battery.fromHardwareMap(hardwareMap);
        Transfer transfer = Transfer.fromHardwareMap(hardwareMap);
        OutGate outGate = OutGate.fromHardwareMap(hardwareMap);
        return new Robot(new LynxHubs(hardwareMap), Constants.createFollower(hardwareMap),
                battery,
                Intake.fromHardwareMap(hardwareMap, battery::volts,
                        () -> outGate.isOpen() || transfer.running()),
                transfer,
                Outtake.fromHardwareMap(hardwareMap, battery::volts),
                outGate, Vision.fromHardwareMap(hardwareMap),
                Mirror.fromHardwareMap(hardwareMap));
    }

    /**
     * Hardware-free constructor. Subsystems are handed their collaborators; nothing below this
     * line ever sees a {@code HardwareMap}. That is what keeps the stack constructible off the
     * robot — {@code new Robot(HubManager.NONE, follower, battery, new Intake(m1, s1, s2),
     * new Transfer(m2), new Outtake(m3, battery::volts), new OutGate(s3),
     * new Vision(VisionSource.NONE))}. No mirror camera ({@link Mirror} on
     * {@code MirrorSource.NONE}).
     */
    public Robot(HubManager hubs, Follower follower, Battery battery, Intake intake,
                 Transfer transfer, Outtake outtake, OutGate outGate, Vision vision) {
        this(hubs, follower, battery, intake, transfer, outtake, outGate, vision, Mirror.none());
    }

    /** As above, with a mirror camera. */
    public Robot(HubManager hubs, Follower follower, Battery battery, Intake intake,
                 Transfer transfer, Outtake outtake, OutGate outGate, Vision vision, Mirror mirror) {
        this.hubs = hubs;
        this.follower = follower;
        this.drive = new Drive(follower);
        this.battery = battery;
        this.intake = intake;
        this.transfer = transfer;
        this.outtake = outtake;
        this.outGate = outGate;
        this.vision = vision;
        this.mirror = mirror;
        this.subsystems = Arrays.<Subsystem>asList(battery, drive, intake, transfer, outtake, outGate, vision, mirror);   // add new subsystems here
    }

    /** Telemetry to Panels only. */
    public Robot withTelemetry(TelemetryManager telemetry) {
        return withTelemetry(telemetry, null);
    }

    /**
     * Telemetry to Panels and, unless {@code driverStation} is null, the Driver Station too
     * (an OpMode's {@code telemetry}): Panels' plain {@code update()} never reaches the DS.
     */
    public Robot withTelemetry(TelemetryManager telemetry, Telemetry driverStation) {
        this.telemetry = telemetry;
        this.driverStation = driverStation;
        return this;
    }

    /** OpMode-level lines (routine state, timings), shown inside the 10 Hz throttle; split on
     *  {@code \n}. */
    public Robot withStatus(Supplier<String> status) {
        this.status = status;
        return this;
    }

    // --- phases ---

    public void startCycle() {
        hubs.startCycle();
    }

    public void read() {
        // Indexed loops rather than enhanced-for: no Iterator allocation per phase per loop.
        for (int i = 0; i < subsystems.size(); i++) subsystems.get(i).read();
        for (Alliance a : ALLIANCES) {
            double d = vision.targetDistance(a);
            if (!Double.isNaN(d)) lastShotDistance[a.ordinal()] = d;
        }
    }

    public void write() {
        for (int i = 0; i < subsystems.size(); i++) subsystems.get(i).write();
    }

    /** Phase 6, self-throttled to 10 Hz. Keep the SDK's own telemetry off the critical path. */
    public void telemetry() {
        if (telemetry == null) return;
        long now = System.nanoTime();
        if (now - lastTelemetryNanos < TELEMETRY_PERIOD_NANOS) return;
        lastTelemetryNanos = now;

        telemetry.addLine(loopTimer.summary());
        if (DEBUG_TIMING) telemetry.addLine(phaseSummary());
        if (status != null) {
            for (String line : status.get().split("\n")) telemetry.addLine(line);
        }
        for (int i = 0; i < subsystems.size(); i++) subsystems.get(i).telemetry(telemetry);
        if (driverStation != null) telemetry.update(driverStation);
        else telemetry.update();
    }

    // --- the loop ---

    /** One full iteration. The only thing an OpMode's main loop should need to call. */
    public void cycle() {
        loopTimer.tick();
        long t0 = System.nanoTime();
        startCycle();
        read();
        long t1 = System.nanoTime();
        follower.update();
        Pose pose = follower.pose();
        poses.record(System.currentTimeMillis(), pose.x(), pose.y(), pose.heading());
        mirror.track(poses);
        long t2 = System.nanoTime();
        Scheduler.execute();
        long t3 = System.nanoTime();
        write();
        long t4 = System.nanoTime();
        readTimer.record(t1 - t0);
        updateTimer.record(t2 - t1);
        executeTimer.record(t3 - t2);
        writeTimer.record(t4 - t3);
        telemetry();
    }

    /**
     * One init-loop iteration: sensors and telemetry live, no commands and no actuator writes.
     * Keeping the loop shape identical to {@link #cycle()} means the loop period reported
     * during init is a real prediction of the match.
     */
    public void initCycle() {
        loopTimer.tick();
        startCycle();
        read();
        telemetry();
    }

    /** Safe state. Call after the loop exits, alongside {@code Scheduler.reset()}. */
    public void stop() {
        for (int i = 0; i < subsystems.size(); i++) subsystems.get(i).stop();
    }

    /**
     * Stops the flywheel, transfer and intake, idles included, and holds them stopped; the
     * drive is left alone. For the end of an autonomous routine: the idles exist to keep
     * pollen queued for the next shot, and with no next shot they only drain the battery.
     * Between cycles only, like {@link #stop()}.
     */
    public void stopMechanisms() {
        outtake.stop();
        transfer.stop();
        intake.stop();
    }

    public LoopTimer loopTimer() {
        return loopTimer;
    }

    /** {@code phases med/max ms: read 0.3/0.5 update 0.6/1.1 execute 0.1/0.2 write 0.4/2.1} */
    public String phaseSummary() {
        return String.format("phases med/max ms: read %.1f/%.1f update %.1f/%.1f "
                        + "execute %.1f/%.1f write %.1f/%.1f",
                readTimer.medianMs(), readTimer.maxMs(), updateTimer.medianMs(), updateTimer.maxMs(),
                executeTimer.medianMs(), executeTimer.maxMs(), writeTimer.medianMs(), writeTimer.maxMs());
    }

    // --- cross-subsystem queries: safe in phase 4 ---

    /**
     * Floor distance to {@code alliance}'s up CELL, inches, for choosing the launch speed: this
     * cycle's {@link Vision#targetDistance} when the CELL is in view, otherwise the last one
     * seen — so the flywheel holds its speed while the tags drop out of view mid-turn. NaN
     * until the CELL has been seen at all.
     *
     * <p>Limelight only for now. The held value goes stale if the robot drives a long way
     * without seeing the CELL; the planned fix is to fall back to the Pinpoint pose and the
     * HIVE's field position, once this season's coordinates are in.
     */
    public double shotDistance(Alliance alliance) {
        return lastShotDistance[alliance.ordinal()];
    }

    /**
     * {@link Vision#aimError(Alliance)}, brought forward from when the frame was captured to
     * now: minus however far the robot has turned since (architecture doc §7.4). Radians, CCW
     * positive; NaN with no target.
     *
     * <p>Here rather than in {@code Vision} because it needs the follower's heading, and
     * subsystems do not know about each other. On {@code StubLocalizer} the heading never
     * changes, so this equals the raw measurement until the Pinpoint is in.
     */
    public double aimError(Alliance alliance) {
        double measured = vision.aimError(alliance);
        if (Double.isNaN(measured) || !LATENCY_CORRECTION) return measured;
        double atCapture = poses.headingAt(vision.captureTimeMs());
        if (Double.isNaN(atCapture)) return measured;
        double turnedSince = PoseHistory.wrap(follower.pose().heading() - atCapture);
        return PoseHistory.wrap(measured - turnedSince);
    }
}

package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.util.PoseHistory;
import org.firstinspires.ftc.teamcode.util.Subsystem;
import org.firstinspires.ftc.teamcode.vision.BallMap;
import org.firstinspires.ftc.teamcode.vision.FieldMap;
import org.firstinspires.ftc.teamcode.vision.LimelightMirrorSource;
import org.firstinspires.ftc.teamcode.vision.MirrorCalibration;
import org.firstinspires.ftc.teamcode.vision.MirrorFrame;
import org.firstinspires.ftc.teamcode.vision.MirrorSample;
import org.firstinspires.ftc.teamcode.vision.MirrorSource;
import org.firstinspires.ftc.teamcode.vision.RobotTracker;

import java.util.Collections;
import java.util.List;
import java.util.function.LongSupplier;

/**
 * What the mirror camera sees around us, in the pose's frame (inches, the follower's pose): the
 * other robots ({@link RobotTracker}'s tracks) and the balls on the floor ({@link BallMap}).
 *
 * <p>Two steps a cycle, because placing what the camera saw needs our pose <em>at the frame's
 * capture</em>, which only {@code Robot} has:
 * <ol>
 *   <li>{@link #read()} (phase 2) takes the newest sample, as {@code Vision} does.</li>
 *   <li>{@link #track} (phase 3b, right after {@code follower.update()}) decodes a new sample,
 *       looks up the pose at its capture in the {@link PoseHistory}, and folds it into the
 *       tracker and the ball map. A frame is 20–50 ms old, so its capture time is already in the history.</li>
 * </ol>
 * Everything it exposes is then stable for phase 4. It writes nothing, requires nothing and never
 * schedules. Losing the camera costs the tracks and balls: the collect routines, the planner's floor
 * balls and the TeleOp collect assist then find no target and fall back (to presets, or the sticks).
 *
 * <p>The {@link FieldMap} is in the pose's frame, so it depends on where the robot started. The
 * autos set it ({@link #setFieldMap}) before their routine starts; without one (TeleOp, whose pose
 * starts at zero anywhere) walls and the HIVES are told from robots only by their width, and no ball is off the field.
 */
@Configurable
public class Mirror implements Subsystem {

    public enum Status {
        /** No camera, or it isn't answering. */
        OFFLINE,
        /** Connected but no result yet. */
        WAITING,
        /** The output isn't a mirror frame of this version: wrong pipeline, old script, or the
         *  check word altered on the way (24-bit integers not surviving the JSON). */
        NOT_MIRROR,
        /** The newest frame is older than {@link #MAX_AGE_MS}. */
        STALE,
        /** No pose at the frame's capture yet (before the first {@code cycle()}). */
        NO_POSE,
        TRACKING
    }

    /** Shutter-to-now beyond which a frame is not folded in. */
    public static long MAX_AGE_MS = 150;

    /**
     * Pixel radius → floor distance (in), measured on the dome with markers at known distances.
     * <b>Placeholder</b> (a straight 0.4 in/px line, as in the tests) until the domes arrive.
     */
    public static double[][] CALIBRATION_TABLE = {{150, 10}, {470, 138}};
    /** Image angle (rad, CCW from image +x) that is robot-forward. <b>Placeholder</b>: image up. */
    public static double FORWARD_IMAGE_ANGLE = Math.PI / 2;
    /** The mirror swaps left and right as seen in the image. <b>Unverified</b>. */
    public static boolean MIRRORED = false;
    /** The dome's axis from the robot's centre, inches (forward, left). <b>Placeholder</b>. */
    public static double CAMERA_X_IN = 0, CAMERA_Y_IN = 0;
    /** The mirror's height above the floor, for ball distances. <b>Placeholder</b> (the plan's
     *  ~19 in stack, less the dome); measure to the dome's middle. 0 turns the correction off. */
    public static double DOME_HEIGHT_IN = 17;

    private final MirrorSource source;
    private final MirrorCalibration calibration;
    private final LongSupplier wallClockMs;
    private RobotTracker tracker;
    private BallMap ballMap;

    // --- refreshed in read() / track(), stable for the cycle ---
    private Status status = Status.OFFLINE;
    private boolean online;
    private MirrorSample sample, processedSample;
    private MirrorFrame frame;
    private Pose lastPose;

    public static Mirror fromHardwareMap(HardwareMap hardwareMap) {
        return new Mirror(LimelightMirrorSource.fromHardwareMap(hardwareMap), calibration());
    }

    /** No mirror camera. */
    public static Mirror none() {
        return new Mirror(MirrorSource.NONE, calibration());
    }

    /** The calibration from this class's settings. */
    public static MirrorCalibration calibration() {
        return new MirrorCalibration(CALIBRATION_TABLE, FORWARD_IMAGE_ANGLE, MIRRORED,
                CAMERA_X_IN, CAMERA_Y_IN, DOME_HEIGHT_IN);
    }

    public Mirror(MirrorSource source, MirrorCalibration calibration) {
        // currentTimeMillis, not nanoTime: the Limelight's timestamps are wall clock (§7.4).
        this(source, calibration, System::currentTimeMillis);
    }

    /** @param wallClockMs injectable so tests can age a sample by hand. */
    public Mirror(MirrorSource source, MirrorCalibration calibration, LongSupplier wallClockMs) {
        this.source = source;
        this.calibration = calibration;
        this.wallClockMs = wallClockMs;
        setFieldMap(FieldMap.NONE);
    }

    /**
     * The walls and structures in the pose's frame; forgets every track and ball. Init or the start of a
     * routine, once the start is known ({@code AutoPaths.fieldMap}).
     */
    public void setFieldMap(FieldMap map) {
        tracker = new RobotTracker(calibration, map);
        ballMap = new BallMap(calibration, map);
    }

    @Override
    public void read() {
        online = source.online();
        sample = source.latest();
    }

    /** Phase 3b: fold a new frame into the tracker, placed with our pose at its capture. */
    public void track(PoseHistory poses) {
        long now = wallClockMs.getAsLong();
        lastPose = poses.poseAt(now);
        if (!online) {
            status = Status.OFFLINE;
            return;
        }
        if (sample == null) {
            status = Status.WAITING;
            return;
        }
        if (sample != processedSample) {
            processedSample = sample;
            frame = MirrorFrame.decode(sample.pythonOutput);
            if (frame == null) {
                status = Status.NOT_MIRROR;
                return;
            }
            if (now - sample.captureTimeMs() > MAX_AGE_MS) {
                status = Status.STALE;
                return;
            }
            Pose atCapture = poses.poseAt(sample.captureTimeMs());
            if (atCapture == null) {
                status = Status.NO_POSE;
                return;
            }
            tracker.update(frame, sample.captureTimeMs(), atCapture);
            ballMap.update(frame, sample.captureTimeMs(), atCapture);
            status = Status.TRACKING;
        } else if (status == Status.TRACKING && now - sample.captureTimeMs() > MAX_AGE_MS) {
            status = Status.STALE;                   // the camera stopped sending new results
        }
    }

    @Override
    public void write() {}

    @Override
    public void telemetry(TelemetryManager t) {
        if (status != Status.TRACKING) {
            t.addLine("mirror: " + status);
            return;
        }
        List<RobotTracker.Track> robots = robots();
        t.addLine(String.format("mirror: TRACKING frame %d age %dms | %d robots (%d obstacles)",
                frame.frame, wallClockMs.getAsLong() - sample.captureTimeMs(), robots.size(),
                frame.obstaclesSeen));
        for (RobotTracker.Track r : robots) {
            Alliance a = r.alliance();
            String range = lastPose == null ? ""
                    : String.format(" %.0f in away", Math.hypot(r.x() - lastPose.x(), r.y() - lastPose.y()));
            t.addLine(String.format("  #%d %s at (%.0f, %.0f)%s, %.0f in/s", r.id,
                    a == null ? "?" : a.toString(), r.x(), r.y(), range, Math.hypot(r.vx(), r.vy())));
        }
        t.addLine(ballLine());
    }

    /** "balls: 3 pollen, 1 red, 0 blue | nearest POLLEN at (40, 12) 28 in away". */
    private String ballLine() {
        int[] n = new int[MirrorFrame.BallType.values().length];
        BallMap.Piece nearest = null;
        for (BallMap.Piece p : balls()) {
            n[p.type.ordinal()]++;
            if (lastPose != null && (nearest == null
                    || p.distanceTo(lastPose.x(), lastPose.y()) < nearest.distanceTo(lastPose.x(), lastPose.y()))) {
                nearest = p;
            }
        }
        String line = String.format("balls: %d pollen, %d red, %d blue", n[0], n[1], n[2]);
        return nearest == null ? line : line + String.format(" | nearest %s at (%.0f, %.0f) %.0f in away",
                nearest.type, nearest.x(), nearest.y(), nearest.distanceTo(lastPose.x(), lastPose.y()));
    }

    @Override
    public void stop() {
        source.close();
    }

    // --- queries: safe in phase 4 ---

    public Status status() {
        return status;
    }

    /**
     * Other robots seen often enough to trust, in the pose's frame. Empty unless TRACKING: a
     * robot hidden behind another is coasted by the tracker, but a camera that stopped sending
     * means nothing is known.
     */
    public List<RobotTracker.Track> robots() {
        return status == Status.TRACKING ? tracker.confirmed() : Collections.<RobotTracker.Track>emptyList();
    }

    /**
     * The balls on the floor, in the pose's frame, including those out of view for now. Empty
     * unless TRACKING: with no new frames, nothing removes the ones collected or knocked away.
     */
    public List<BallMap.Piece> balls() {
        return status == Status.TRACKING ? ballMap.pieces() : Collections.<BallMap.Piece>emptyList();
    }

    /** {@link BallMap#nearestCollectible}, or null unless TRACKING. */
    public BallMap.Piece nearestCollectible(Alliance alliance, double x, double y) {
        return status == Status.TRACKING ? ballMap.nearestCollectible(alliance, x, y) : null;
    }

    /** The newest decoded frame (image terms), or null. For diagnostics. */
    public MirrorFrame frame() {
        return frame;
    }
}

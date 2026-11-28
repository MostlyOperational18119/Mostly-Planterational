package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.util.PoseHistory;
import org.firstinspires.ftc.teamcode.util.Subsystem;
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
 * The other robots around us, from the mirror camera: {@link RobotTracker}'s tracks, in the
 * pose's frame (inches, the follower's pose).
 *
 * <p>Two steps a cycle, because placing what the camera saw needs our pose <em>at the frame's
 * capture</em>, which only {@code Robot} has:
 * <ol>
 *   <li>{@link #read()} (phase 2) takes the newest sample, as {@code Vision} does.</li>
 *   <li>{@link #track} (phase 3b, right after {@code follower.update()}) decodes a new sample,
 *       looks up the pose at its capture in the {@link PoseHistory}, and folds it into the
 *       tracker. A frame is 20–50 ms old, so its capture time is already in the history.</li>
 * </ol>
 * Everything it exposes is then stable for phase 4. It writes nothing, requires nothing and never
 * schedules. Losing the camera costs nothing but the tracks: nothing depends on them yet.
 *
 * <p>The {@link FieldMap} is in the pose's frame, so it depends on where the robot started. The
 * autos set it ({@link #setFieldMap}) before their routine starts; without one (TeleOp, whose pose
 * starts at zero anywhere) walls and the HIVES are told from robots only by their width.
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

    private final MirrorSource source;
    private final MirrorCalibration calibration;
    private final LongSupplier wallClockMs;
    private RobotTracker tracker;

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
                CAMERA_X_IN, CAMERA_Y_IN);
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
        this.tracker = new RobotTracker(calibration, FieldMap.NONE);
    }

    /**
     * The walls and structures in the pose's frame; forgets every track. Init or the start of a
     * routine, once the start is known ({@code AutoPaths.fieldMap}).
     */
    public void setFieldMap(FieldMap map) {
        tracker = new RobotTracker(calibration, map);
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

    /** The newest decoded frame (image terms), or null. For balls and diagnostics. */
    public MirrorFrame frame() {
        return frame;
    }
}

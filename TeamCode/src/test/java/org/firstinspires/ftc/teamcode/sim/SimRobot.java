package org.firstinspires.ftc.teamcode.sim;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.ivy.Scheduler;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Battery;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Mirror;
import org.firstinspires.ftc.teamcode.subsystems.OutGate;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Vision;
import org.firstinspires.ftc.teamcode.util.HubManager;
import org.firstinspires.ftc.teamcode.vision.BallMap;
import org.firstinspires.ftc.teamcode.vision.MirrorSample;
import org.firstinspires.ftc.teamcode.vision.MirrorWorld;

import java.util.concurrent.locks.LockSupport;
import java.util.function.BooleanSupplier;

/**
 * The whole robot below the OpMode, with no Android: the real {@link Robot}, {@link Follower},
 * Foresight, subsystems and Scheduler, over a simulated drivetrain, localizer and motors.
 * Tier 2 of the Testing section of CLAUDE.md. Unit tests default to {@link SimForesight}.
 * The desktop simulator can supply the competition configuration.
 *
 * <p>Resets the static Scheduler on construction — one {@code SimRobot} per test.
 */
public final class SimRobot {

    /** Nominal loop period. Physics runs on real time, so this paces the test, not the sim. */
    private static final long LOOP_NANOS = 2_000_000L;
    private static final long MIRROR_FRAME_MS = 25;
    private static final long MIRROR_LATENCY_MS = 20;

    public final SimDrivetrain drivetrain = new SimDrivetrain();
    public final SimLocalizer localizer = new SimLocalizer(drivetrain);
    public final FakeMotor intakeMotor = new FakeMotor();
    public final FakeServo intakeServo = new FakeServo();
    public final FakeServo rampServo = new FakeServo();
    public final FakeMotor transferMotor = new FakeMotor();
    public final FakeMotor outtakeMotor = new FakeMotor();
    public final FakeServo outGateServo = new FakeServo();
    public final FakeVisionSource camera = new FakeVisionSource();
    /** What the battery reads, volts; set it to simulate sag. */
    public volatile double volts = Battery.NOMINAL_VOLTS;
    public final Battery battery = new Battery(() -> volts);
    /** The config the follower runs on, for tests of per-path modifiers. */
    public final ForesightConfig foresight;
    public final Follower follower;
    public final Robot robot;
    /** The simulated mirror camera, or null when disabled. */
    public final FakeMirrorSource mirrorCamera;
    private final MirrorWorld mirrorWorld;
    private long lastCaptureMs;
    private MirrorSample pendingFrame;

    public SimRobot(Pose start) {
        this(start, SimForesight.config());
    }

    public SimRobot(Pose start, ForesightConfig foresight) {
        this(start, foresight, null, false);
    }

    /**
     * With a mirror camera looking at {@code mirrorWorld}: a frame every 25 ms, delivered 20 ms
     * after capture, and the world's balls removed when the robot drives over them with the
     * intake running.
     */
    public SimRobot(Pose start, MirrorWorld mirrorWorld) {
        this(start, SimForesight.config(), mirrorWorld, false);
    }

    SimRobot(Pose start, ForesightConfig foresight, boolean nativeMirror) {
        this(start, foresight, null, nativeMirror);
    }

    private SimRobot(Pose start, ForesightConfig foresight, MirrorWorld mirrorWorld, boolean nativeMirror) {
        this.foresight = foresight;
        this.mirrorWorld = mirrorWorld;
        Scheduler.reset();
        mirrorCamera = mirrorWorld == null && !nativeMirror ? null : new FakeMirrorSource();
        if (mirrorCamera != null) mirrorCamera.online = true;
        follower = new Follower(localizer, drivetrain, new Foresight(foresight));
        Transfer transfer = new Transfer(transferMotor.motor);
        OutGate outGate = new OutGate(outGateServo.servo);
        robot = new Robot(HubManager.NONE, follower, battery,
                new Intake(intakeMotor.motor, intakeServo.servo, rampServo.servo,
                        battery::volts, () -> outGate.isOpen() || transfer.running()),
                transfer, new Outtake(outtakeMotor.motor, battery::volts),
                outGate, new Vision(camera),
                mirrorCamera == null ? Mirror.none()
                        : new Mirror(mirrorCamera, nativeMirror ? Mirror.calibration() : mirrorWorld.cal, System::currentTimeMillis));
        follower.setPose(start);
        follower.update();                  // as the OpModes do between init and the loop
    }

    public void cycle() {
        if (pendingFrame != null && System.currentTimeMillis() >= pendingFrame.parsedAtMs) {
            mirrorCamera.sample = pendingFrame;
            pendingFrame = null;
        }
        robot.cycle();
        if (mirrorWorld != null) captureMirrorFrame();
        LockSupport.parkNanos(LOOP_NANOS);
    }

    private void captureMirrorFrame() {
        Pose pose = pose();
        if (intakeMotor.power() > 0) {
            mirrorWorld.balls.removeIf(ball -> Math.hypot(ball[0] - pose.x(), ball[1] - pose.y())
                    <= BallMap.OUR_RADIUS_IN);
        }
        // Captured after the cycle recorded this pose; delivered later, with its wall-clock
        // capture time recovered from the latency, as the Limelight's are.
        long now = System.currentTimeMillis();
        if (now - lastCaptureMs >= MIRROR_FRAME_MS) {
            pendingFrame = new MirrorSample(mirrorWorld.output(pose), now + MIRROR_LATENCY_MS,
                    MIRROR_LATENCY_MS);
            lastCaptureMs = now;
        }
    }

    /** Cycles until {@code condition} holds or {@code timeoutMs} of wall time passes.
     *  @return whether the condition was met */
    public boolean cycleUntil(BooleanSupplier condition, long timeoutMs) {
        long deadline = System.nanoTime() + timeoutMs * 1_000_000L;
        while (!condition.getAsBoolean()) {
            if (System.nanoTime() > deadline) return false;
            cycle();
        }
        return true;
    }

    public void cycles(int n) {
        for (int i = 0; i < n; i++) cycle();
    }

    public Pose pose() {
        return follower.pose();
    }
}

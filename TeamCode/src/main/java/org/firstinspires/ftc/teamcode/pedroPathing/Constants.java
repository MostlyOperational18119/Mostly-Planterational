package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Pedro Pathing 3 configuration. A {@link Follower} is three parts — a localizer, a drivetrain
 * and a path-following algorithm (Foresight) — each with its own config below. AutoTune
 * ({@link Tuning}) measures all three and prints the Java to paste back here.
 */
public class Constants {

    /**
     * Whether the goBILDA Pinpoint and its dead wheels are on the chassis. True: the follower
     * localizes with {@link #localizerConfig}. False (a chassis without pods, or the Pinpoint
     * unplugged for a test): it runs on {@link StubLocalizer}, robot-centric TeleOp still
     * works, and every OpMode that needs a real pose refuses to start.
     */
    public static final boolean LOCALIZER_INSTALLED = true;

    /**
     * Whether {@link #foresightConfig} holds AutoTune's measurements. Foresight cannot even be
     * constructed without them, so while this is false the follower runs on
     * {@link UntunedAlgorithm}: TeleOp driving, hold-to-aim and the AutoTune pages work; path
     * following, {@code turnTo}/{@code hold} and {@code TestAuto} do not. Flip it once the
     * ForesightTuner's output is pasted into {@link #foresightConfig}.
     */
    public static final boolean FORESIGHT_TUNED = true;

    /** True when paths, {@code turnTo} and {@code hold} can work. */
    public static boolean canFollowPaths() {
        return LOCALIZER_INSTALLED && FORESIGHT_TUNED;
    }

    // Names from the robot configuration. Directions verified on the robot (right side
    // reversed); if pushing forward spins a wheel backwards, flip that wheel here. AutoTune's
    // Mecanum Tuner checks them interactively.
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("motorFL");
        c.backLeftName.set("motorBL");
        c.frontRightName.set("motorFR");
        c.backRightName.set("motorBR");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    /**
     * goBILDA Pinpoint Odometry Computer, I2C device {@code "pinpoint"}, two goBILDA 4-Bar pods.
     *
     * <p>Offsets are the Pinpoint's convention, measured from the centre of rotation: the
     * x (forward-measuring) pod's <em>sideways</em> offset, left +, and the y (strafe-measuring)
     * pod's <em>fore/aft</em> offset, forward +. Measured: forward pod 3 in right of centre,
     * strafe pod on the centreline fore/aft. Directions as verified in Pedro 2's Localization
     * Test. AutoTune's Pinpoint Tuner re-measures all four.
     *
     * <p>Constructing the localizer recalibrates the Pinpoint's IMU and sleeps 500 ms — init
     * only, and the robot must be still.
     */
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(1.6393933333749846);
        c.yPodOffset.set(3.9255040086160498);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    /**
     * Foresight, Pedro 3's path follower, as measured by AutoTune's Foresight Tuner. To
     * re-tune, run the tuner again and replace this block with its generated output.
     */
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(1.5824954461213385);
                Controller secondaryTranslationalForward = Controller.proportional(0.5846897822847392);
                Controller primaryTranslationalLateral = Controller.proportional(0.42377480635880427);
                Controller secondaryTranslationalLateral = Controller.proportional(0.15657346747820491);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.015032401099186774));
                c.brake.set(Controller.proportionalFeedforward(0.012777540934308758));

                c.headingFeedback.set(Controller.proportional(5.568314518805312));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04239595495345222, 0.0073758322161227565));

                c.linearBrakeCoefficients.set(Matrix.diag(0.07018434545797127, 0.044681628478991736));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0015735737766772197, 0.0020940500242045894));

                c.maxAchievableForwardVelocity.set(74.08716711416847);
                c.maxAchievableStrafeVelocity.set(58.214511661542566);
                c.naturalForwardDeceleration.set(51.19938994588005);
                c.naturalStrafeDeceleration.set(62.151008808499384);
            }
    );

    public static Drivetrain createDrivetrain(HardwareMap hardwareMap) {
        return new Mecanum(hardwareMap, drivetrainConfig);
    }

    public static Localizer createLocalizer(HardwareMap hardwareMap) {
        return LOCALIZER_INSTALLED ? new PinpointLocalizer(hardwareMap, localizerConfig)
                : new StubLocalizer();
    }

    public static Algorithm createAlgorithm() {
        return FORESIGHT_TUNED ? new Foresight(foresightConfig) : new UntunedAlgorithm();
    }

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new Follower(createLocalizer(hardwareMap), createDrivetrain(hardwareMap),
                createAlgorithm());
    }
}

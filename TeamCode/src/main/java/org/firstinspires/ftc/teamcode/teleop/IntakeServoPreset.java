package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.subsystems.Intake;

import java.util.Locale;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;

/** The live Intake fields in calibration menu order. */
enum IntakeServoPreset {
    INTAKE_UP(() -> Intake.INTAKE_UP, value -> Intake.INTAKE_UP = value, false),
    INTAKE_NECTAR(() -> Intake.INTAKE_NECTAR, value -> Intake.INTAKE_NECTAR = value, false),
    INTAKE_POLLEN(() -> Intake.INTAKE_POLLEN, value -> Intake.INTAKE_POLLEN = value, false),
    RAMP_UP(() -> Intake.RAMP_UP, value -> Intake.RAMP_UP = value, true),
    RAMP_DOWN(() -> Intake.RAMP_DOWN, value -> Intake.RAMP_DOWN = value, true);

    private final DoubleSupplier get;
    private final DoubleConsumer set;
    private final boolean ramp;

    IntakeServoPreset(DoubleSupplier get, DoubleConsumer set, boolean ramp) {
        this.get = get;
        this.set = set;
        this.ramp = ramp;
    }

    double position() {
        return get.getAsDouble();
    }

    void nudge(double step) {
        set.accept(Math.max(0, Math.min(1, position() + step)));
    }

    Command command(Intake intake) {
        return ramp ? intake.setRamp(this::position) : intake.setIntakeServo(this::position);
    }

    String declaration(double position) {
        return String.format(Locale.US, "public static double %s = %.3f;", name(), position);
    }
}

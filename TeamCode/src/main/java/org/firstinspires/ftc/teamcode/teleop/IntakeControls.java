package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.subsystems.Intake;

/** Shared by Drive and Intake Test. Each D-pad axis controls one servo. */
final class IntakeControls {
    private final Intake intake;
    private boolean direct;

    private final Command rampUp, rampDown, raiseIntake, pollen, nectar;

    IntakeControls(Intake intake) {
        this.intake = intake;
        rampUp = intake.rampUp();
        rampDown = intake.rampDown();
        raiseIntake = intake.intakeServoStart();
        pollen = intake.setForPollen();
        nectar = intake.setForNectar();
    }

    String guide(boolean init) {
        String selector = init ? "Layout: D-pad left Toggle | right Direct\n" : "";
        return selector + (direct
                ? "Direct: up/down ramp | left raise | right pollen | B+right nectar"
                : "Toggle: up ramp | right intake | B+right nectar");
    }

    void selectLayout(Gamepad pad) {
        // Consume all four latched presses during init so none move a servo at START.
        pad.dpadUpWasPressed();
        pad.dpadDownWasPressed();
        selectLayout(pad.dpadLeftWasPressed(), pad.dpadRightWasPressed());
    }

    void selectLayout(boolean left, boolean right) {
        if (left != right) direct = right;
    }

    void update(Gamepad pad) {
        onPress(pad.dpadUpWasPressed(), pad.dpadDownWasPressed(),
                pad.dpadLeftWasPressed(), pad.dpadRightWasPressed(), pad.b);
    }

    // B is sampled on the press. Releasing it keeps the selected height.
    void onPress(boolean up, boolean down, boolean left, boolean right, boolean bHeld) {
        if (direct) {
            if (up != down) (up ? rampUp : rampDown).schedule();
            if (left != right) {
                if (left) raiseIntake.schedule();
                else (bHeld ? nectar : pollen).schedule();
            }
            return;
        }

        if (up) (intake.rampPosition() == Intake.RAMP_DOWN ? rampUp : rampDown).schedule();
        if (right) {
            if (bHeld) nectar.schedule();
            else (intake.intakeServoPosition() == Intake.INTAKE_UP ? pollen : raiseIntake).schedule();
        }
    }
}

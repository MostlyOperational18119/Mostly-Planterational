package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.subsystems.Intake;

/** Shared by Drive and Intake Test. Each D-pad axis controls one servo. */
final class IntakeControls {
    static final String GUIDE = "D-pad up/down: ramp | left: raise intake | right: pollen | B+right: nectar";

    private final Command rampUp, rampDown, raiseIntake, pollen, nectar;

    IntakeControls(Intake intake) {
        rampUp = intake.rampUp();
        rampDown = intake.rampDown();
        raiseIntake = intake.intakeServoStart();
        pollen = intake.setForPollen();
        nectar = intake.setForNectar();
    }

    void update(Gamepad pad) {
        onPress(pad.dpadUpWasPressed(), pad.dpadDownWasPressed(),
                pad.dpadLeftWasPressed(), pad.dpadRightWasPressed(), pad.b);
    }

    // Sample B only on the right press. Releasing it keeps the selected height.
    void onPress(boolean up, boolean down, boolean left, boolean right, boolean bHeld) {
        if (up != down) (up ? rampUp : rampDown).schedule();
        if (left != right) {
            if (left) raiseIntake.schedule();
            else (bHeld ? nectar : pollen).schedule();
        }
    }
}

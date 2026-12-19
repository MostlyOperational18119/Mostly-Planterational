package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.subsystems.OutGate;

import java.util.Locale;
import java.util.function.DoubleConsumer;

/**
 * Centre a replacement servo with the horn disconnected before fitting the blocker.
 * Only this port is used. Constructing Robot or OutGate would command the old closed
 * position immediately. Recorded presets last until app restart unless copied to OutGate.
 */
@TeleOp(name = "Calibrate: Outtake Gate", group = "BIOBUZZ Test")
public class OutGateCalibration extends LinearOpMode {
    @Override
    public void runOpMode() {
        Scheduler.reset();
        ServoImplEx gate = hardwareMap.get(ServoImplEx.class, "outGate");
        gate.setPwmDisable();
        Controls controls = new Controls(gate::setPosition, gate::setPwmDisable);
        try {
            telemetry.addLine("Gate PWM off. Disconnect the horn before centring a replacement.");
            telemetry.addLine("After START, X commands the displayed position. Y releases.");
            telemetry.update();
            waitForStart();
            while (opModeIsActive()) {
                String saved = controls.update(gamepad1);
                if (saved != null) RobotLog.ii("OUT_GATE_PRESET", saved);
                telemetry.addData(controls.enabled ? "Commanded" : "PWM off / preview",
                        "%.3f", controls.position());
                telemetry.addLine("X apply and enable | Y release immediately");
                telemetry.addLine("D-pad left/right +/- 0.005 | LB/RB +/- 0.025");
                telemetry.addLine("A record OPEN | B record CLOSED");
                telemetry.addData("OPEN", "%.3f%s", OutGate.OPEN_POSITION, controls.openSaved ? " saved" : "");
                telemetry.addData("CLOSED", "%.3f%s", OutGate.CLOSED_POSITION, controls.closedSaved ? " saved" : "");
                telemetry.addLine("Copy recorded values to OutGate.java before restarting the app.");
                telemetry.update();
                idle();
            }
        } finally {
            gate.setPwmDisable();
        }
    }

    static final class Controls {
        private final DoubleConsumer move;
        private final Runnable release;
        // 200 steps across the SDK position range, starting on the current closed preset.
        // Only a preview: nothing is commanded until X.
        private int ticks = (int) Math.round(OutGate.CLOSED_POSITION * 200);
        private boolean ready, enabled, openSaved, closedSaved;

        Controls(DoubleConsumer move, Runnable release) {
            this.move = move;
            this.release = release;
        }

        double position() {
            return ticks / 200.0;
        }

        // Require neutral after START and between presses. Release always wins.
        String update(Gamepad pad) {
            if (pad.y) {
                if (enabled) release.run();
                enabled = ready = false;
                return null;
            }
            int buttons = (pad.x ? 1 : 0) + (pad.a ? 1 : 0) + (pad.b ? 1 : 0)
                    + (pad.dpad_left ? 1 : 0) + (pad.dpad_right ? 1 : 0)
                    + (pad.left_bumper ? 1 : 0) + (pad.right_bumper ? 1 : 0);
            boolean pressed = ready && buttons == 1;
            ready = buttons == 0;
            if (!pressed) return null;

            if (pad.a || pad.b) {
                if (!enabled) return null;
                if (pad.a) {
                    OutGate.OPEN_POSITION = position();
                    openSaved = true;
                } else {
                    OutGate.CLOSED_POSITION = position();
                    closedSaved = true;
                }
                return String.format(Locale.US, "public static double %s_POSITION = %.3f;",
                        pad.a ? "OPEN" : "CLOSED", position());
            }
            if (pad.x) {
                enabled = true;
            } else {
                int delta = pad.dpad_left ? -1 : pad.dpad_right ? 1 : pad.left_bumper ? -5 : 5;
                ticks = Math.max(0, Math.min(200, ticks + delta));
            }
            // REV setPosition enables this port with the requested pulse width.
            if (enabled) move.accept(position());
            return null;
        }
    }
}

package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.sim.FakeServo;
import org.firstinspires.ftc.teamcode.subsystems.OutGate;
import org.junit.After;
import org.junit.Test;

import java.util.function.Consumer;

public class OutGateCalibrationTest {
    private final double open = OutGate.OPEN_POSITION, closed = OutGate.CLOSED_POSITION;
    private final FakeServo gate = new FakeServo();
    private int releases;
    private final OutGateCalibration.Controls controls =
            new OutGateCalibration.Controls(gate.servo::setPosition, () -> releases++);

    @After public void restore() {
        OutGate.OPEN_POSITION = open;
        OutGate.CLOSED_POSITION = closed;
    }

    private String press(Consumer<Gamepad> button) {
        controls.update(new Gamepad());
        Gamepad pad = new Gamepad();
        button.accept(pad);
        String saved = controls.update(pad);
        controls.update(pad); // holding never repeats
        return saved;
    }

    @Test public void heldStartAndPreviewCannotMoveTheGate() {
        Gamepad held = new Gamepad();
        held.x = true;
        controls.update(held);
        press(p -> p.right_bumper = true);
        press(p -> p.dpad_left = true);
        assertNull(press(p -> p.b = true));
        assertEquals(closed, OutGate.CLOSED_POSITION, 0);
        assertTrue(gate.writes().isEmpty());
        press(p -> p.x = true);
        assertEquals(0.760, gate.position(), 1e-9);
        assertEquals(1, gate.writes().size());
    }

    @Test public void previewStartsAtTheClosedPresetWithoutMovingTheServo() {
        assertEquals(closed, controls.position(), 0.0025);
        assertEquals(0.740, controls.position(), 1e-9);
        controls.update(new Gamepad());
        assertTrue(gate.writes().isEmpty());
        assertEquals(0, releases);
        press(p -> p.x = true);
        assertEquals(0.740, gate.position(), 1e-9);
    }

    @Test public void releaseOverridesMotionAndRequiresRearming() {
        press(p -> p.x = true);
        press(p -> p.right_bumper = p.y = true);
        assertEquals(1, releases);
        press(p -> p.dpad_right = true);
        press(p -> p.x = p.left_bumper = true);
        assertEquals(1, gate.writes().size());
        press(p -> p.x = true);
        assertEquals(0.745, gate.position(), 1e-9);
    }

    @Test public void presetsRecordWithoutMovingAndStepsAreBounded() {
        press(p -> p.x = true);
        press(p -> p.left_bumper = true);
        assertEquals("public static double OPEN_POSITION = 0.715;", press(p -> p.a = true));
        assertEquals(0.715, OutGate.OPEN_POSITION, 1e-9);
        assertEquals(closed, OutGate.CLOSED_POSITION, 0);
        press(p -> p.dpad_right = true);
        assertEquals("public static double CLOSED_POSITION = 0.720;", press(p -> p.b = true));
        assertEquals(0.720, OutGate.CLOSED_POSITION, 1e-9);
        assertEquals(3, gate.writes().size());
        for (int i = 0; i < 25; i++) press(p -> p.right_bumper = true);
        assertEquals(1, gate.position(), 0);
        for (int i = 0; i < 45; i++) press(p -> p.left_bumper = true);
        assertEquals(0, gate.position(), 0);
    }
}

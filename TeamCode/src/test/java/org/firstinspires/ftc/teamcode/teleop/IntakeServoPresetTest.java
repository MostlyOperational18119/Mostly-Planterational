package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.Locale;

public class IntakeServoPresetTest {

    private double originalRampDown;
    private Locale originalLocale;

    @Before
    public void saveSettings() {
        originalRampDown = Intake.RAMP_DOWN;
        originalLocale = Locale.getDefault();
    }

    @After
    public void restoreSettings() {
        Intake.RAMP_DOWN = originalRampDown;
        Locale.setDefault(originalLocale);
    }

    @Test
    public void nudgeUpdatesTheLivePresetAndClampsAtBothEnds() {
        IntakeServoPreset preset = IntakeServoPreset.RAMP_DOWN;
        Intake.RAMP_DOWN = 0.61;
        assertEquals(0.61, preset.position(), 0);

        preset.nudge(0.005);
        assertEquals(0.615, Intake.RAMP_DOWN, 1e-9);
        preset.nudge(0.6);
        assertEquals(1.0, Intake.RAMP_DOWN, 0);
        preset.nudge(-1.5);
        assertEquals(0.0, Intake.RAMP_DOWN, 0);
    }

    @Test
    public void declarationUsesThreeDecimalPlacesAndAJavaDecimalPoint() {
        Locale.setDefault(Locale.GERMANY);
        assertEquals("public static double RAMP_DOWN = 0.610;",
                IntakeServoPreset.RAMP_DOWN.declaration(0.61));
    }
}

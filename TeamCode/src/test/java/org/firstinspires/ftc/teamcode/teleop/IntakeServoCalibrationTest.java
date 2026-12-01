package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.sim.SimRobot;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** The calibration command path on the real robot loop with fake hardware. */
public class IntakeServoCalibrationTest {

    private double originalRampDown;
    private double originalIntakeNectar;

    @Before
    public void savePresets() {
        originalRampDown = Intake.RAMP_DOWN;
        originalIntakeNectar = Intake.INTAKE_NECTAR;
    }

    @After
    public void restorePresets() {
        Scheduler.reset();
        Intake.RAMP_DOWN = originalRampDown;
        Intake.INTAKE_NECTAR = originalIntakeNectar;
    }

    @Test
    public void nudgedPresetsReachTheServosOnTheNextCycleWhileCollecting() {
        Intake.RAMP_DOWN = 0.61;
        Intake.INTAKE_NECTAR = 0.78;
        SimRobot sim = new SimRobot(Pose.zero());
        Intake intake = sim.robot.intake;
        Command collect = intake.collect();
        collect.schedule();
        sim.cycle();

        IntakeServoPreset ramp = IntakeServoPreset.RAMP_DOWN;
        ramp.nudge(0.005);
        ramp.command(intake).schedule();
        assertEquals(Intake.RAMP_UP, sim.rampServo.position(), 0);
        sim.cycle();
        assertEquals(0.615, sim.rampServo.position(), 1e-9);
        assertEquals(Intake.INTAKE_UP, sim.intakeServo.position(), 0);

        IntakeServoPreset nectar = IntakeServoPreset.INTAKE_NECTAR;
        nectar.nudge(-0.05);
        nectar.command(intake).schedule();
        assertEquals(Intake.INTAKE_UP, sim.intakeServo.position(), 0);
        sim.cycle();
        assertEquals(0.73, sim.intakeServo.position(), 1e-9);
        assertEquals(0.615, sim.rampServo.position(), 1e-9);
        assertTrue(collect.isScheduled());
        assertEquals(Intake.COLLECT_POWER, sim.intakeMotor.power(), 0);
    }
}

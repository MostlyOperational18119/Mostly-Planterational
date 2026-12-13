package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.sim.SimRobot;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.junit.After;
import org.junit.Test;

public class IntakeControlsTest {
    @After
    public void reset() {
        Scheduler.reset();
    }

    @Test
    public void rampAndIntakeMoveIndependentlyWhileCollecting() {
        SimRobot sim = new SimRobot(Pose.zero());
        IntakeControls controls = new IntakeControls(sim.robot.intake);
        controls.selectLayout(false, true); // Direct
        Command collect = sim.robot.intake.collect();
        collect.schedule();
        controls.onPress(false, true, false, true, false); // down + right
        sim.cycle();
        assertEquals(Intake.RAMP_DOWN, sim.rampServo.position(), 0);
        assertEquals(Intake.INTAKE_POLLEN, sim.intakeServo.position(), 0);

        controls.onPress(true, false, false, false, false);
        sim.cycle();
        assertEquals(Intake.RAMP_UP, sim.rampServo.position(), 0);
        assertEquals(Intake.INTAKE_POLLEN, sim.intakeServo.position(), 0);

        controls.onPress(false, true, false, false, false);
        sim.cycle();
        controls.onPress(false, false, true, false, false);
        sim.cycle();
        assertEquals(Intake.RAMP_DOWN, sim.rampServo.position(), 0);
        assertEquals(Intake.INTAKE_UP, sim.intakeServo.position(), 0);
        assertTrue(collect.isScheduled());
    }

    @Test
    public void nectarStaysSelectedUntilTheNextHeightPress() {
        SimRobot sim = new SimRobot(Pose.zero());
        IntakeControls controls = new IntakeControls(sim.robot.intake);
        controls.selectLayout(false, true); // Direct
        controls.onPress(false, false, false, true, true);
        sim.cycle();
        controls.onPress(false, false, false, false, false);
        sim.cycle();
        assertEquals(Intake.INTAKE_NECTAR, sim.intakeServo.position(), 0);
        controls.onPress(false, false, false, true, false);
        sim.cycle();
        assertEquals(Intake.INTAKE_POLLEN, sim.intakeServo.position(), 0);
    }

    @Test
    public void defaultTogglesOnlyUpAndRightWhileCollecting() {
        SimRobot sim = new SimRobot(Pose.zero());
        IntakeControls controls = new IntakeControls(sim.robot.intake);
        Command collect = sim.robot.intake.collect();
        collect.schedule();
        controls.onPress(true, false, false, false, false);
        sim.cycle();
        assertEquals(Intake.RAMP_DOWN, sim.rampServo.position(), 0);
        assertEquals(Intake.INTAKE_UP, sim.intakeServo.position(), 0);

        controls.onPress(false, false, false, true, false);
        sim.cycle();
        assertEquals(Intake.RAMP_DOWN, sim.rampServo.position(), 0);
        assertEquals(Intake.INTAKE_POLLEN, sim.intakeServo.position(), 0);

        controls.onPress(false, true, true, false, false); // down and left are unused
        sim.cycle();
        assertEquals(Intake.RAMP_DOWN, sim.rampServo.position(), 0);
        assertEquals(Intake.INTAKE_POLLEN, sim.intakeServo.position(), 0);

        controls.onPress(true, false, false, true, false);
        sim.cycle();
        assertEquals(Intake.RAMP_UP, sim.rampServo.position(), 0);
        assertEquals(Intake.INTAKE_UP, sim.intakeServo.position(), 0);
        assertTrue(collect.isScheduled());
    }

    @Test
    public void switchingBackToToggleKeepsServosStillAndRightRaisesFromNectar() {
        SimRobot sim = new SimRobot(Pose.zero());
        IntakeControls controls = new IntakeControls(sim.robot.intake);
        controls.selectLayout(false, true);
        controls.selectLayout(true, false);
        sim.cycle();
        assertEquals(Intake.RAMP_UP, sim.rampServo.position(), 0);
        assertEquals(Intake.INTAKE_UP, sim.intakeServo.position(), 0);
        controls.onPress(false, false, false, true, true);
        sim.cycle();
        assertEquals(Intake.INTAKE_NECTAR, sim.intakeServo.position(), 0);
        controls.onPress(false, false, false, true, false);
        sim.cycle();
        assertEquals(Intake.INTAKE_UP, sim.intakeServo.position(), 0);
    }
}

package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.junit.Test;

import java.io.BufferedReader;
import java.io.BufferedWriter;
import java.io.StringReader;
import java.io.StringWriter;

/** Exercise the desktop protocol and real robot cycle without Python or CAD. */
public class DesktopSimTest {
    @Test
    public void motorCacheFiltersEachWheelButAlwaysWritesSignChanges() {
        SimDrivetrain drive = new SimDrivetrain();
        drive.useMotorCache(0.01);
        drive.drive(new DrivePowers(0.2, 0, 0), false);
        drive.drive(new DrivePowers(0.21, 0, 0.005), false);
        // Left stays at .2, right changes to .215.
        assertEquals(0.2075, drive.forward(), 1e-9);
        assertEquals(0.0075, drive.turn(), 1e-9);
        drive.drive(new DrivePowers(0.003, 0, 0), false);
        drive.drive(new DrivePowers(-0.003, 0, 0), false);
        assertEquals(-0.003, drive.forward(), 1e-9);
        drive.stop();
        drive.drive(new DrivePowers(-0.002, 0, 0), false);
        assertEquals(-0.002, drive.forward(), 1e-9);
    }

    @Test
    public void heldButtonsToggleOnceAndReverseOverridesCollect() throws Exception {
        StringBuilder frames = new StringBuilder();
        // Collect + both toggles, hold, add eject, release, B + right, release.
        for (int buttons : new int[]{13, 13, 15, 0, 24, 0}) {
            frames.append("0 0 0 0 0 0 .5 0 0 ").append(buttons).append(" 0 0\n");
        }
        StringWriter response = new StringWriter();
        DesktopSim.run("manual", new BufferedReader(new StringReader(frames + "stop\n")),
                new BufferedWriter(response));
        String[] lines = response.toString().split("\n");
        assertEquals("ready", lines[0]);
        assertEquals(7, lines.length);
        for (int i = 1; i <= 6; i++) {
            String[] fields = lines[i].split(" ");
            assertEquals(11, fields.length);
            double power = i <= 2 ? Intake.COLLECT_POWER : i == 3 ? Intake.EJECT_POWER : 0;
            assertEquals(power, Double.parseDouble(fields[3]), 0);
            assertEquals(i < 5 ? Intake.INTAKE_POLLEN : Intake.INTAKE_NECTAR,
                    Double.parseDouble(fields[4]), 0);
            assertEquals(Intake.RAMP_DOWN, Double.parseDouble(fields[5]), 0);
        }
        assertTrue(Double.parseDouble(lines[6].split(" ")[0]) > 0);
    }

    @Test
    public void launchTogglesAndUsesFlywheelFeedback() throws Exception {
        StringBuilder frames = new StringBuilder();
        boolean first = true;
        for (int buttons : new int[]{32, 32, 0, 32, 0}) {
            frames.append("0 0 0 0 0 0 0 0 0 ").append(buttons)
                    .append(first ? " 0 2300\n" : " 2300 2300\n");
            first = false;
        }
        StringWriter response = new StringWriter();
        DesktopSim.run("manual", new BufferedReader(new StringReader(frames + "stop\n")),
                new BufferedWriter(response));
        String[] lines = response.toString().split("\n");
        assertEquals(2300, Double.parseDouble(lines[2].split(" ")[10]), 0);
        assertTrue(Double.parseDouble(lines[1].split(" ")[7])
                > Double.parseDouble(lines[2].split(" ")[7]));
        assertEquals(0, Double.parseDouble(lines[5].split(" ")[10]), 0);
    }

    @Test
    public void externalOdometryDoesNotIntegrateThroughAWall() {
        SimRobot sim = new SimRobot(Pose.zero());
        sim.robot.drive.teleopDrive(() -> 1, () -> 0, () -> 0, true).schedule();
        try {
            sim.localizer.observe(new Pose(12, 8, 0), 0, 0, 0);
            sim.cycles(5);
            assertTrue(sim.drivetrain.forward() > 0);
            assertEquals(12, sim.pose().x(), 1e-9);
            assertEquals(8, sim.pose().y(), 1e-9);
        } finally {
            com.pedropathing.ivy.Scheduler.reset();
            sim.robot.stop();
        }
    }
}

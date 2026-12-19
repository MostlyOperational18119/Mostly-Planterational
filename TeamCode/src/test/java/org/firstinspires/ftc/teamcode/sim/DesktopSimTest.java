package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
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
    @Test public void mirrorProtocolAlternatesCapturesWithOrdinaryCycles() throws Exception {
        String sensors = "0 0 0 0 0 0 0 0 0 0 0 0 24 112 0 0 12";
        StringBuilder frames = new StringBuilder("RED AUDIENCE 10 0 0 true\n");
        frames.append(sensors);
        for (int word : SimPlannerTest.MIRROR) frames.append(" ").append(word);
        frames.append("\n").append(sensors).append("\nstop\n");
        StringWriter response = new StringWriter();
        DesktopSim.run("auto", new BufferedReader(new StringReader(frames.toString())),
                new BufferedWriter(response));
        String[] lines = response.toString().split("\n");
        assertEquals(4, lines.length);
        assertEquals("ready", lines[1]);
        assertEquals(16, lines[3].split("\t")[0].split(" ").length);
    }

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
    public void desktopCarriesNormalizedWheelWritesAndZeroPowerMode() {
        SimDrivetrain drive = new SimDrivetrain();
        drive.useMotorCache(0);
        drive.drive(new DrivePowers(1, 1, 0), false);
        assertFalse(drive.braking());
        assertEquals(0, drive.wheel(0), 0);
        assertEquals(1, drive.wheel(1), 0);
        assertEquals(1, drive.wheel(2), 0);
        assertEquals(0, drive.wheel(3), 0);
        drive.drive(new DrivePowers(0, 0, 1), true);
        assertTrue(drive.braking());
        assertEquals(-1, drive.wheel(0), 0);
        assertEquals(1, drive.wheel(3), 0);
        drive.stop(false);
        assertFalse(drive.braking());
        for (int i = 0; i < 4; i++) assertEquals(0, drive.wheel(i), 0);
    }

    @Test
    public void heldButtonsToggleOnceAndReverseOverridesCollect() throws Exception {
        StringBuilder frames = new StringBuilder();
        // Collect + both toggles, hold, add eject, release, B + right, release.
        for (int buttons : new int[]{13, 13, 15, 0, 24, 0}) {
            frames.append("0 0 0 0 0 0 .5 0 0 ").append(buttons).append(" 0 0 12\n");
        }
        StringWriter response = new StringWriter();
        DesktopSim.run("manual", new BufferedReader(new StringReader(frames + "stop\n")),
                new BufferedWriter(response));
        String[] lines = response.toString().split("\n");
        assertEquals("ready", lines[0]);
        assertEquals(7, lines.length);
        for (int i = 1; i <= 6; i++) {
            String[] fields = lines[i].split(" ");
            assertEquals(16, fields.length);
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
                    .append(first ? " 0 2300 12\n" : " 2300 2300 12\n");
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

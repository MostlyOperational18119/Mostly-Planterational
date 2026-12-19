package org.firstinspires.ftc.teamcode.sim;

import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.auto.TestPaths;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.FieldMap;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.routines.ShootingRoutines;
import org.firstinspires.ftc.teamcode.routines.TestRoutines;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;

import java.io.BufferedReader;
import java.io.BufferedWriter;
import java.io.File;
import java.io.IOException;
import java.io.InputStreamReader;
import java.io.OutputStreamWriter;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.concurrent.TimeUnit;

/** Desktop entry point. Only the child process speaks MuJoCo, over private pipes. */
public final class DesktopSim {
    public static void main(String[] args) throws Exception {
        String executable = System.getenv("SIM_EXECUTABLE");
        if (executable == null) executable = new File("native/target/debug/field-sim").getAbsolutePath();
        List<String> argv = new ArrayList<>();
        argv.add(executable);
        argv.addAll(Arrays.asList(args));
        Process world = new ProcessBuilder(argv).redirectError(ProcessBuilder.Redirect.INHERIT).start();
        try (BufferedReader in = new BufferedReader(new InputStreamReader(world.getInputStream()));
             BufferedWriter out = new BufferedWriter(new OutputStreamWriter(world.getOutputStream()))) {
            String scenario = in.readLine();
            if (scenario == null) {
                if (world.waitFor() != 0) throw new IOException("Physics startup failed");
                return;
            }
            run(scenario, in, out);
            if (!world.waitFor(15, TimeUnit.SECONDS) || world.exitValue() != 0) {
                throw new IOException("Physics run failed");
            }
        } finally {
            if (world.isAlive()) world.destroyForcibly();
        }
    }

    static void run(String scenario, BufferedReader in, BufferedWriter out) throws IOException {
        SimPlanner planner = null;
        if (scenario.equals("auto")) {
            String[] setup = in.readLine().split(" ");
            planner = new SimPlanner(Alliance.valueOf(setup[0]), FieldMap.Start.valueOf(setup[1]),
                    Integer.parseInt(setup[2]), Integer.parseInt(setup[3]),
                    setup.length == 6 ? Integer.parseInt(setup[4]) : -1,
                    setup.length == 6 && Boolean.parseBoolean(setup[5]));
            out.write(planner.setup() + "\n");
            out.flush();
        }
        SimRobot sim = new SimRobot(planner == null ? TestPaths.START : planner.start,
                Constants.foresightConfig, planner != null && planner.hasMirror());
        sim.drivetrain.useMotorCache(Constants.drivetrainConfig.powerThreshold.get());
        double[] sticks = new double[3];
        Command routine;
        switch (scenario) {
            case "auto":
                routine = planner.routine(sim);
                break;
            case "out-back":
                routine = TestRoutines.outAndBack(sim.robot, new TestPaths());
                break;
            case "route":
                routine = route(sim, in);
                break;
            case "turn":
                routine = sim.robot.drive.turnTo(Math.PI / 2);
                break;
            case "manual":
                routine = sim.robot.drive.teleopDrive(() -> sticks[0], () -> sticks[1],
                        () -> sticks[2], true);
                break;
            default:
                throw new IOException("Unknown scenario " + scenario);
        }
        Command collect = sim.robot.intake.collect();
        Command eject = sim.robot.intake.eject();
        // Same manual launch sequence as DriveTeleOp. No simulated vision yet.
        double[] overrideRpm = {0};
        Command launch = Groups.parallel(sim.robot.outtake.spinAt(() ->
                overrideRpm[0] > 0 ? overrideRpm[0] : sim.robot.outtake.rpmFor(Double.NaN)),
                ShootingRoutines.feed(sim.robot));
        int previous = 0;
        try {
            // The first sensor sample starts the clock after both sides have loaded.
            out.write("ready\n");
            out.flush();
            boolean started = false, stopped = false;
            while (true) {
                String line = in.readLine();
                if (line == null) throw new IOException("Physics stopped without a final frame");
                if (line.equals("stop")) return;
                String[] sample = line.split(" ");
                if (sample.length != (planner == null ? 13 : 17)
                        && !(planner != null && planner.hasMirror() && sample.length == 49)) {
                    throw new IOException("Invalid sensor frame: " + line);
                }
                double[] v = new double[sample.length];
                for (int i = 0; i < v.length; i++) v[i] = Double.parseDouble(sample[i]);
                sim.outtakeMotor.setVelocity(v[10] * Outtake.TICKS_PER_REV / 60);
                overrideRpm[0] = v[11];
                sim.volts = v[planner == null ? 12 : 16];
                if (planner != null) {
                    planner.observe(sim, v);
                    if (!started) sim.robot.initCycle();
                } else {
                    sim.localizer.observe(new Pose(v[0], v[1], v[2]), v[3], v[4], v[5]);
                }
                System.arraycopy(v, 6, sticks, 0, 3);
                if (!started) {
                    routine.schedule();
                    started = true;
                }
                if (scenario.equals("manual")) {
                    int buttons = (int) v[9];
                    int pressed = buttons & ~previous;
                    previous = buttons;
                    if ((pressed & 32) != 0) {
                        if (launch.isScheduled()) launch.cancel();
                        else launch.schedule();
                    }
                    boolean reverse = !launch.isScheduled() && (buttons & 2) != 0;
                    hold(eject, reverse);
                    hold(collect, !launch.isScheduled() && !reverse && (buttons & 1) != 0);
                    if ((pressed & 4) != 0) {
                        if (sim.rampServo.position() == Intake.RAMP_UP) sim.robot.intake.rampDown().schedule();
                        else sim.robot.intake.rampUp().schedule();
                    }
                    if ((pressed & 8) != 0) {
                        if ((buttons & 16) != 0) sim.robot.intake.setForNectar().schedule();
                        else if (sim.intakeServo.position() == Intake.INTAKE_UP) sim.robot.intake.setForPollen().schedule();
                        else sim.robot.intake.intakeServoStart().schedule();
                    }
                }
                sim.robot.cycle();
                if (planner != null && !routine.isScheduled() && !stopped) {
                    // Match AutoBase while the simulator records the final coast.
                    sim.robot.stopMechanisms();
                    sim.robot.drive.stop();
                    stopped = true;
                }
                SimDrivetrain d = sim.drivetrain;
                out.write(d.forward() + " " + d.strafe() + " " + d.turn() + " "
                        + sim.intakeMotor.power() + " " + sim.intakeServo.position() + " "
                        + sim.rampServo.position() + " " + (routine.isScheduled() ? 1 : 0)
                        + " " + sim.outtakeMotor.power() + " " + sim.transferMotor.power()
                        + " " + sim.outGateServo.position() + " " + sim.robot.outtake.targetRpm()
                        + " " + (d.braking() ? 1 : 0)
                        + " " + d.wheel(0) + " " + d.wheel(1) + " " + d.wheel(2) + " " + d.wheel(3)
                        + (planner == null ? "" : planner.report(routine.isScheduled())) + "\n");
                out.flush();
            }
        } finally {
            Scheduler.reset();
            sim.robot.stop();
        }
    }

    /** Each leg holds its starting heading and turns in place on arrival. */
    private static Command route(SimRobot sim, BufferedReader in) throws IOException {
        List<Command> steps = new ArrayList<>();
        Pose from = TestPaths.START;
        int count = Integer.parseInt(in.readLine());
        for (int i = 0; i < count; i++) {
            String[] row = in.readLine().split(" ");
            Pose to = new Pose(Double.parseDouble(row[0]), Double.parseDouble(row[1]),
                    Double.parseDouble(row[2]));
            if (from.distance(to) > 1e-6) {
                steps.add(sim.robot.drive.follow(Paths.line(from, to).constant(from)));
            }
            if (Math.abs(from.heading() - to.heading()) > 1e-6) {
                steps.add(sim.robot.drive.turnTo(to.heading()));
            }
            from = to;
        }
        if (steps.isEmpty()) throw new IOException("Route has no motion");
        return Groups.sequential(steps.toArray(new Command[0]));
    }

    private static void hold(Command command, boolean held) {
        if (held && !command.isScheduled()) command.schedule();
        else if (!held && command.isScheduled()) command.cancel();
    }
}

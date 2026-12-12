package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.field.Alliance;

/**
 * Red alliance: the planner decides the whole auto ({@link PlannerAutoBase}). Pick the start
 * with dpad left/right during init.
 */
@Autonomous(name = "Red: Planner", group = "BIOBUZZ")
public class RedPlannerAuto extends PlannerAutoBase {

    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }
}

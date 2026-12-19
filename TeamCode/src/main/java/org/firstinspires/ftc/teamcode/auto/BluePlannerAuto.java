package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.field.Alliance;

/**
 * Blue alliance: the planner decides the whole auto ({@link PlannerAutoBase}). Pick the start
 * with dpad left/right during init.
 */
@Autonomous(name = "Blue: Planner", group = "BIOBUZZ")
public class BluePlannerAuto extends PlannerAutoBase {

    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }
}
